#!/usr/bin/env python3
import signal
import sys
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from geometry_msgs.msg import Twist
from std_msgs.msg import String, Bool, Float32MultiArray
from sensor_msgs.msg import Joy, BatteryState
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus
import yaml
from modules.Controller import Controller, Axis, Button
from modules.Topics import Topics, TwistTopic, BoolTopic
from modules.PadHeartbeat import PadHeartbeat
from modules.PadIndicator import PadIndicator
from modules.PadMotion import PadMotion
from modules.Ps5Features import (StallDetector, DropDetector, effort_start_fraction,
                                 click_zones, speed_bar, describe_drop,
                                 FLIPPER_MIN_TRAVEL)
from modules.PadFeedback import weapon_params

# no pad report for this long = link stalled: stop, and ignore the sticks until the operator
# presses the e-stop reset button. Centred sticks are NOT proof: after a pad power cycle the
# driver reports a held stick as 0.0 until it next moves, measured on .39 2026-10-14
PAD_STALE_S = 0.5
LINK_WARN_GAP_S = 2.0      # at most one link-quality tick this often
CEILING_WARN_GAP_S = 2.0   # at most one speed-ceiling cue this often

class Mapper(Node):
    def __init__(self, joy_topic, name="joy_manager"):
        super().__init__(name)
        self._name = name
        self._joy_topic = joy_topic
        self._publish_topics = []

        self._joy_subscriber = self.create_subscription(Joy, joy_topic, self._joy_callback, 10)
        controller = self.declare_parameter("controller", "NULL").value
        topics = self.declare_parameter("topics", "NULL").value

        # Robot-specific overrides (passed via launch arguments, -1.0 = use YAML default)
        # LaunchConfiguration passes strings, so convert to float
        self._speed_overrides = {
            'lin_increment': float(self.declare_parameter("lin_increment", -1.0).value),
            'ang_increment': float(self.declare_parameter("ang_increment", -1.0).value),
            'max_lin_speed': float(self.declare_parameter("max_lin_speed", -1.0).value),
            'max_ang_speed': float(self.declare_parameter("max_ang_speed", -1.0).value),
            'start_lin_throttle': float(self.declare_parameter("start_lin_throttle", -1.0).value),
            'start_ang_throttle': float(self.declare_parameter("start_ang_throttle", -1.0).value),
            'flipper_min_effort': float(self.declare_parameter("flipper_min_effort", -1.0).value),
            'flipper_max_effort': float(self.declare_parameter("flipper_max_effort", -1.0).value),
        }

        self._controller = self._configure_controller_mapping(open_yaml(controller)) if controller else None
        topics_map = open_yaml(topics) if topics else None
        self._topics = self._register_topics(topics_map) if topics else None

        self._pad = PadHeartbeat(self.get_logger())
        self._pad_stale = False
        self.create_timer(0.05, self._check_pad)

        # light bar and rumble: robot state the operator can see and feel on the pad
        self._feedback = self.declare_parameter("pad_feedback", True).value
        self._indicator = PadIndicator(self.get_logger(), self._feedback)
        self._last_throttle = None
        self._faulted = False
        self._pad_pct = None
        self._estop_engaged = False
        self._wait_centre = False
        self._moving = False
        self._last_joy = 0.0
        self._last_link_warn = 0.0
        self._last_ceiling = 0.0
        self._battery_sub = None
        if self._feedback:
            self.create_subscription(Bool, '/soft_estop/status', self._estop_callback, 10)
            self.create_subscription(Float32MultiArray, '/robot_status',
                                     self._status_callback, 10)
            self.create_subscription(DiagnosticArray, '/diagnostics',
                                     self._diagnostics_callback, 10)
            self.create_timer(0.1, self._update_indicator)
            self.create_timer(5.0, self._find_battery_topic)
            self.create_timer(30.0, self._poll_pad_battery)
            self._poll_pad_battery()   # once now, so the state is right from the first second
        self._setup_ps5_features(topics_map)

    def _joy_callback(self, msg: Joy):
        if not self._controller:
            self.get_logger().fatal('Axis and Button mappings must be defined.')
            rclpy.shutdown()
        elif not self._topics:
            self.get_logger().fatal('No topics specified')
            rclpy.shutdown()
        self._last_joy = time.monotonic()
        self._controller.update_states(**{'axes': msg.axes, 'buttons': msg.buttons})

        if self._pad_stale:
            age = self._pad.age()
            if age is None or age > PAD_STALE_S or not self._rearm_pressed():
                return
            self._pad_stale = False
            self.get_logger().info('pad link back and reset pressed: driving re-enabled')
        self._topics.publish(self._controller)
        if self._feedback:
            self._pad_cues()

    def _setup_ps5_features(self, topics_map):
        # DualSense extras. Their defaults come from a 'type: PadFeatures' block in the
        # topics file (topics_pro.yaml turns them on); without one they are all off.
        block = (topics_map or {}).get('ps5_features')
        block = block if isinstance(block, dict) and block.get('type') == 'PadFeatures' else {}

        def param(name, default):
            return self.declare_parameter(name, type(default)(block.get(name, default))).value

        flipper_feel = param('ps5_flipper_feel', False) and self._feedback
        self._speed_leds = param('ps5_speed_leds', False) and self._feedback
        drop_stop = param('ps5_drop_stop', False)
        click_strength = param('flipper_click_strength', 3)
        click_zone = param('flipper_click_zone', -1)
        stall_s = param('flipper_stall_s', 1.0)
        stall_deg = param('flipper_stall_deg', 2.0)
        stall_ramp = param('flipper_ramp_duty_s', 248.0)
        stall_start = param('flipper_start_effort', 26.0)
        self._speed_leds_flash = param('speed_leds_flash', True)
        detector = DropDetector(freefall_g=param('drop_freefall_g', 0.3),
                                freefall_s=param('drop_freefall_s', 0.12),
                                impact_g=param('drop_impact_g', 4.5),
                                calm_g=param('drop_calm_g', 2.0))

        self._flipper_cmd = 0.0
        self._stall = None
        if flipper_feel:
            self._stall = StallDetector(stall_s, stall_deg, ramp_duty_s=stall_ramp, start_effort=stall_start)
            self._setup_flipper_click(click_strength, click_zone)
        self._motion = None
        if drop_stop:
            self._motion = PadMotion(self.get_logger(), detector)
            self.get_logger().info(
                f'drop stop on: free fall < {detector.freefall_g} g for '
                f'{detector.freefall_s * 1000:.0f} ms, or impact >= {detector.impact_g} g '
                f'after <= {detector.calm_g} g')

    def _setup_flipper_click(self, strength, zone):
        # the click goes where the trigger flipper starts to push: past the axis
        # exclusion zone and the minimum travel Topics._flipper_effort ignores
        for topic in self._twist_topics():
            if not isinstance(topic.pitch, list):
                continue
            banded = topic._flipper_min_effort > 0.0
            try:
                frac = max(effort_start_fraction(self._controller[name]._exclusion,
                                                 self._controller[name]._scale,
                                                 FLIPPER_MIN_TRAVEL if banded else 0.0)
                           for name in topic.pitch)
            except (KeyError, TypeError, ValueError):
                return
            start, end = (zone - 1, zone) if zone > 0 else click_zones(frac)
            params = weapon_params(start, end, strength)
            self._indicator.set_flipper_click(params)
            self.get_logger().info(f'flipper trigger click at {frac * 100:.0f} % travel '
                                   f'(zones {start}-{end}, strength {strength})')
            return

    def _status_callback(self, msg: Float32MultiArray):
        self._indicator.driver_alive()
        if self._stall is None:
            return
        # index 30: flipper angle in degrees, 65535 when the board has none
        angle = float(msg.data[30]) if len(msg.data) > 30 else None
        held = (self._estop_engaged or self._faulted or self._pad_stale or self._wait_centre)
        effort = 0.0 if held else self._flipper_cmd
        now = time.monotonic()
        if self._stall.update(now, effort, angle):
            self.get_logger().info(f'flipper stalled: effort {effort:+.0f} for '
                                   f'{self._stall.stuck_for(now):.1f} s, angle stuck at '
                                   f'{angle:.0f} deg')
            self._indicator.flipper_stall()

    def _handle_drops(self):
        for event in self._motion.pop_events():
            what = describe_drop(event)
            age = self._pad.age()
            if self._pad_stale or age is None or age > PAD_STALE_S:
                self.get_logger().info(f'pad motion: {what}, ignored: pad link not live')
                continue
            trigger = self._bool_topic('trigger')
            if trigger is None:
                self.get_logger().warn(f'pad dropped ({what}) but no e-stop trigger is mapped')
                continue
            trigger._publisher.publish(Bool(data=True))
            self.get_logger().warn(f'pad dropped ({what}): soft e-stop triggered; '
                                   'reset to drive again')
            self._indicator.dropped()

    def _twist_topics(self):
        if not self._topics:
            return []
        return [t for t in self._topics._topics.values() if isinstance(t, TwistTopic)]

    def _bool_topic(self, suffix):
        if not self._topics:
            return None
        for topic in self._topics._topics.values():
            if isinstance(topic, BoolTopic) and topic.topic.rstrip('/').endswith(suffix):
                return topic
        return None

    def _estop_callback(self, msg: Bool):
        engaged = bool(msg.data)
        if self._estop_engaged and not engaged and not self._centred():
            self._wait_centre = True   # the driver holds the motors until they are centred
        self._estop_engaged = engaged
        self._indicator.set_estop(engaged)

    def _centred(self):
        return self._sticks_centred() if self._topics and self._controller else True

    def _poll_pad_battery(self):
        pct = self._indicator.poll_pad_battery()
        if pct is None or pct == self._pad_pct:
            return
        if self._pad_pct is None:
            self.get_logger().info(f'pad battery {pct}%')
        elif pct <= 20 < self._pad_pct:
            self.get_logger().warn(f'pad battery {pct}%: charge it, a flat pad stops the robot')
        self._pad_pct = pct

    def _diagnostics_callback(self, msg: DiagnosticArray):
        # /diagnostics is a shared bus: another node's warning is not ours to show
        for status in msg.status:
            if not status.name.startswith('roverrobotics_driver'):
                continue
            faulted = status.level >= DiagnosticStatus.ERROR
            if faulted != self._faulted:
                self._faulted = faulted
                if faulted:
                    self.get_logger().warn(f'driver reports an error: {status.message}')
                else:
                    self.get_logger().info(f'cleared: {status.message}')
            self._indicator.set_hardware_fault(faulted)

    def _battery_callback(self, msg: BatteryState):
        # percentage is 0-100 in this driver. Never infer charging from current: on a
        # VESC robot that is one motor's draw or regen, so the driver reports UNKNOWN
        soc = None if msg.percentage != msg.percentage else msg.percentage / 100.0
        charging = msg.power_supply_status in (BatteryState.POWER_SUPPLY_STATUS_CHARGING,
                                               BatteryState.POWER_SUPPLY_STATUS_FULL)
        self._indicator.set_battery(soc, charging)

    def _find_battery_topic(self):
        # the driver names it rover_<type>/battery_status, so look it up by type
        if self._battery_sub:
            return
        for name, types in self.get_topic_names_and_types():
            if 'sensor_msgs/msg/BatteryState' in types:
                self._battery_sub = self.create_subscription(
                    BatteryState, name, self._battery_callback, 10)
                self.get_logger().info(f'pad feedback: battery from {name}')
                return

    def _update_indicator(self):
        # only trust the moving flag while joy messages are actually arriving
        if time.monotonic() - self._last_joy > PAD_STALE_S:
            self._moving = False
        self._indicator.set_moving(self._moving)
        if self._wait_centre and self._centred():
            self._wait_centre = False
        self._indicator.set_wait_centre(self._wait_centre)
        self._indicator.set_link_stop(self._pad_stale)
        self._indicator.set_pad_stale(self._pad_stale)
        now = time.monotonic()
        if self._pad.degraded() and now - self._last_link_warn > LINK_WARN_GAP_S:
            self._last_link_warn = now
            self._indicator.tick_link_warn()
        self._indicator.update()

    def _pad_cues(self):
        # throttle step and speed-ceiling cues, straight off the topics we just published
        for topic in self._topics._topics.values():
            if not isinstance(topic, TwistTopic):
                continue
            self._moving = not topic._last_message_was_halt
            self._flipper_cmd = topic.last_flipper_effort
            if self._speed_leds:
                self._indicator.set_speed_level(speed_bar(topic._lin_throttle_coef,
                                                          topic.lin_ceiling))
                if topic.lin_blocked and self._speed_leds_flash:
                    self._indicator.flash_speed_leds()
            throttle = (topic._lin_throttle_coef, topic._ang_throttle_coef)
            if self._last_throttle is not None and throttle != self._last_throttle:
                self._indicator.tick_throttle()
            self._last_throttle = throttle
            now = time.monotonic()
            if topic.throttle_blocked:
                self._last_ceiling = now
                self._indicator.tick_ceiling()   # the D-pad asked past the ceiling
            elif topic.clamped and now - self._last_ceiling > CEILING_WARN_GAP_S:
                self._last_ceiling = now
                self._indicator.tick_ceiling()
            return

    def _check_pad(self):
        if self._motion:
            self._handle_drops()
        age = self._pad.age()
        if not self._topics or self._pad_stale or age is None or age <= PAD_STALE_S:
            return
        self._pad_stale = True
        self._flipper_cmd = 0.0
        self.get_logger().warn(f'no pad report for {age:.2f} s: stopping; sticks ignored until '
                               'the link is back and the reset button is pressed')
        for topic in self._topics._topics.values():
            if isinstance(topic, TwistTopic):
                topic._publisher.publish(Twist())

    def _rearm_pressed(self):
        # whatever button the config binds to the e-stop reset re-arms the pad path
        if not self._topics or not self._controller:
            return False
        for topic in self._topics._topics.values():
            if isinstance(topic, BoolTopic) and topic.topic.rstrip('/').endswith('reset'):
                try:
                    return bool(self._controller[topic.button].state)
                except KeyError:
                    return False
        return False

    def _sticks_centred(self):
        for topic in self._topics._topics.values():
            if isinstance(topic, TwistTopic):
                for ax in (topic.x, topic.yaw):
                    if abs(topic._convert_input(ax, self._controller)) > 0.05:
                        return False
        return True

    def _configure_controller_mapping(self, button_mappings: dict):
        return Controller(button_mappings, self.get_logger())

    def _register_topics(self, topics: dict):
        return Topics(self, topics, self._speed_overrides)

    def update_topics(self):
        for topic in self._topics:
            topic.publish_topic(self.state)


def blank_pad(mapper):
    # The light bar latches in hardware: if this process dies without clearing it,
    # the pad keeps showing the last colour and a dead robot still reads as green.
    try:
        mapper._indicator.close()
    except Exception:
        pass


def open_yaml(file_name):
    with open(file_name) as stream:
        return yaml.safe_load(stream)

def main(args=None):
    # systemd and launch send SIGTERM; without a handler Python exits without unwinding
    signal.signal(signal.SIGTERM, lambda *_: sys.exit(0))
    rclpy.init(args=args)
    mapper = Mapper('/joy')
    try:
        rclpy.spin(mapper)
    except (KeyboardInterrupt, ExternalShutdownException, SystemExit):
        pass
    finally:
        blank_pad(mapper)

if __name__ == '__main__':
    main()
