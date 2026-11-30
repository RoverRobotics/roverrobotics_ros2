#!/usr/bin/env python3
"""Rover Pro tracked simulation: /cmd_vel as the Pro driver reads it.

linear.x / angular.z go to the Gazebo TrackedVehicle system. angular.y is the raw
flipper effort (offset from the neutral byte 125, +-125 full power) and becomes a
flipper joint speed through the effort -> speed curve measured on the bench:

  |effort| < 26          no motion (the flipper stalls at the heavy angle)
  26 ... 35              fleet median, 15.7 ... 21.6 deg/s
  36 ... 55              bench sweep, 23.6 ... 37.8 deg/s (lowering), 24.1 ... 36.1 (raising)
  above 55               +0.7 deg/s per effort unit

Positive effort lowers the reported flipper angle, so it gives a negative joint
speed. Like the driver, both outputs go to zero when /cmd_vel stops for
cmd_timeout seconds.
"""

import bisect
import math

from geometry_msgs.msg import Twist
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import Float64

EFFORT = [26.0, 29.0, 32.0, 35.0, 36.0, 40.0, 45.0, 50.0, 55.0]
LOWER_DEG_S = [15.7, 17.7, 19.6, 21.6, 23.6, 26.8, 30.3, 34.1, 37.8]   # +effort
RAISE_DEG_S = [15.7, 17.7, 19.6, 21.6, 24.1, 26.6, 29.5, 32.8, 36.1]   # -effort
SLOPE_ABOVE_DEG_S = 0.7
MAX_EFFORT = 125.0


def flipper_speed_deg_s(effort, deadband=EFFORT[0]):
    """Flipper speed magnitude in deg/s for a raw effort (sign handled by caller)."""
    mag = min(abs(effort), MAX_EFFORT)
    if mag < deadband or mag == 0.0:
        return 0.0
    table = LOWER_DEG_S if effort > 0 else RAISE_DEG_S
    if mag <= EFFORT[0]:
        return table[0]
    if mag >= EFFORT[-1]:
        return table[-1] + SLOPE_ABOVE_DEG_S * (mag - EFFORT[-1])
    i = bisect.bisect_right(EFFORT, mag)
    e0, e1 = EFFORT[i - 1], EFFORT[i]
    v0, v1 = table[i - 1], table[i]
    return v0 + (v1 - v0) * (mag - e0) / (e1 - e0)


class ProSimCmdVel(Node):

    def __init__(self):
        super().__init__('pro_sim_cmd_vel')
        self.timeout = self.declare_parameter('cmd_timeout', 0.3).value
        self.deadband = self.declare_parameter('flipper_deadband', EFFORT[0]).value
        # +1 makes positive effort raise the joint angle instead
        self.sign = self.declare_parameter('flipper_effort_sign', -1.0).value
        rate = self.declare_parameter('rate', 50.0).value

        self.track_pub = self.create_publisher(Twist, '/rover_pro/tracks/cmd_vel', 10)
        self.flipper_pub = self.create_publisher(Float64, '/rover_pro/flipper/cmd_vel', 10)
        self.create_subscription(Twist, '/cmd_vel', self.on_cmd_vel, 10)
        self.last = Twist()
        self.last_time = None
        self.timed_out = True
        self.create_timer(1.0 / rate, self.tick)

    def on_cmd_vel(self, msg):
        if not all(math.isfinite(v) for v in (msg.linear.x, msg.angular.z, msg.angular.y)):
            self.get_logger().warn('non-finite cmd_vel ignored', throttle_duration_sec=2.0)
            return
        self.last = msg
        self.last_time = self.get_clock().now()

    def tick(self):
        if not rclpy.ok():
            return
        now = self.get_clock().now()
        fresh = (self.last_time is not None and
                 (now - self.last_time).nanoseconds * 1e-9 <= self.timeout)
        if not fresh and not self.timed_out and self.last_time is not None:
            self.get_logger().info('cmd_vel timeout: tracks and flipper stopped')
        self.timed_out = not fresh

        track = Twist()
        flipper = Float64()
        if fresh:
            track.linear.x = self.last.linear.x
            track.angular.z = self.last.angular.z
            effort = self.last.angular.y
            speed = math.radians(flipper_speed_deg_s(effort, self.deadband))
            flipper.data = math.copysign(speed, effort) * self.sign if speed else 0.0
        self.track_pub.publish(track)
        self.flipper_pub.publish(flipper)


def main():
    rclpy.init()
    node = ProSimCmdVel()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except Exception:
        if rclpy.ok():
            raise  # a real error; otherwise Ctrl-C raced the executor
    finally:
        if rclpy.ok():
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    try:
        main()
    except KeyboardInterrupt:
        # Ctrl-C during start-up or shutdown: exit quietly with 0 instead of dying by SIGINT
        # (launch would log that as "process has died, exit code -2")
        pass
