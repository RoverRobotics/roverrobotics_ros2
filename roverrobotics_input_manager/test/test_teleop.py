import pathlib
import sys

import pytest
import yaml

HERE = pathlib.Path(__file__).resolve().parent
SCRIPTS = HERE.parent / 'scripts'
DRIVER_CONFIG = HERE.parents[1] / 'roverrobotics_driver' / 'config'
sys.path.insert(0, str(SCRIPTS))

from geometry_msgs.msg import Twist  # noqa: E402
from modules.Controller import Axis, Button, Controller  # noqa: E402
from modules.Topics import BoolTopic, Topics, TwistTopic  # noqa: E402

PAD_CONFIGS = ['ps4_controller_config.yaml', 'ps4_controller_config_jp6.yaml',
               'ps5_controller_config.yaml', 'ps5_controller_config_jp6.yaml']
PS4 = 'ps4_controller_config.yaml'   # the map the launch files load


def load(name):
    return yaml.safe_load((DRIVER_CONFIG / name).read_text())


class Recorder:
    def __init__(self):
        self.sent = []

    def publish(self, msg):
        self.sent.append(msg)


class FakeLogger:
    def __init__(self):
        self.lines = []

    def warn(self, m):
        self.lines.append(m)

    warning = info = error = fatal = warn


class FakeNode:
    def __init__(self):
        self.publishers = {}
        self._logger = FakeLogger()

    def create_publisher(self, _type, topic, _qos):
        return self.publishers.setdefault(topic, Recorder())

    def get_logger(self):
        return self._logger


class Pad:

    def __init__(self, mapping, n_axes=8, n_buttons=14):
        self.m = mapping
        self.n_axes, self.n_buttons = n_axes, n_buttons

    def state(self, **held):
        axes = [0.0] * self.n_axes
        buttons = [0] * self.n_buttons
        for name, value in held.items():
            spec = self.m[name]
            if spec['type'] == 'axis':
                axes[spec['index']] = float(value)
            else:
                buttons[spec['index']] = int(value)
        return {'axes': axes, 'buttons': buttons}


def twist_setup(overrides=None, ceiling=True):
    node = FakeNode()
    topics = load('topics.yaml')
    if not ceiling:
        topics['joy_manager']['throttle'].pop('max_lin_speed')
        topics['joy_manager']['throttle'].pop('max_ang_speed')
    t = Topics(node, topics, overrides or {})
    ctrl = Controller(load(PS4))
    return node, t, ctrl, Pad(load(PS4))


def press(t, ctrl, pad, **held):
    ctrl.update_states(**pad.state(**held))
    t.publish(ctrl)


# ---------------- mapping files ----------------

@pytest.mark.parametrize('name', PAD_CONFIGS)
def test_pad_map_loads(name):
    assert len(Controller(load(name))) >= 19


@pytest.mark.parametrize('name', PAD_CONFIGS)
def test_topics_only_name_inputs_the_pad_has(name):
    pad = load(name)
    used = []
    for topic in load('topics.yaml').values():
        if topic['type'] == 'Bool':
            used.append(topic['button'])
        else:
            used += [topic['throttle']['lin_throttle_ctrl'], topic['throttle']['ang_throttle_ctrl']]
            for part in topic['data'].values():
                used += [v for v in part.values() if isinstance(v, str)]
    missing = [u for u in used if u not in pad]
    assert not missing


@pytest.mark.parametrize('name', PAD_CONFIGS)
def test_no_two_inputs_share_an_index(name):
    pad = load(name)
    for kind in ('axis', 'button'):
        idx = [v['index'] for v in pad.values() if v['type'] == kind]
        assert len(idx) == len(set(idx)), f'{kind} indices repeat: {sorted(idx)}'


@pytest.mark.parametrize('name', PAD_CONFIGS)
def test_estop_buttons_are_distinct(name):
    pad = load(name)
    topics = load('topics.yaml')
    trig = pad[topics['soft_estop_trigger']['button']]['index']
    reset = pad[topics['soft_estop_reset']['button']]['index']
    assert trig != reset


# ---------------- Controller ----------------

def test_axis_deadband_reads_zero():
    a = Axis({'type': 'axis', 'index': 0, 'exclusion': [-0.15, 0.15], 'scale': 2.0})
    a.update([0.1])
    assert a.state == 0
    a.update([0.5])
    assert a.state == pytest.approx(1.0)


def test_short_joy_message_holds_last_value_and_does_not_raise():
    log = FakeLogger()
    a = Axis({'type': 'axis', 'index': 5})
    a.update([0, 0, 0, 0, 0, 0.7], log)
    a.update([0, 0], log)
    assert a.state == pytest.approx(0.7)
    assert len(log.lines) == 1, 'warn once, not at the joy rate'
    b = Button({'type': 'button', 'index': 9})
    b.update([0] * 10)
    b.update([1, 1], log)
    assert b.state == 0


def test_latch_button_toggles_on_press_only():
    b = Button({'type': 'button', 'index': 0, 'latch': True, 'boolean': True})
    for raw in (1, 1, 1, 0, 0, 1):
        b.update([raw])
    assert b.state is False  # pressed twice


def test_unknown_mapping_key_is_rejected():
    with pytest.raises(ValueError):
        Axis({'type': 'axis', 'index': 0, 'sacle': 2})


# ---------------- TwistTopic ----------------

def test_full_stick_forward_is_scale_times_throttle():
    node, t, ctrl, pad = twist_setup()
    press(t, ctrl, pad, LEFT_JOY_VERT=1.0)
    msg = node.publishers['/cmd_vel'].sent[-1]
    assert msg.linear.x == pytest.approx(1.25)
    assert msg.angular.z == 0.0


def test_right_stick_turns_and_left_is_positive():
    node, t, ctrl, pad = twist_setup()
    press(t, ctrl, pad, RIGHT_JOY_HORIZ=1.0)
    assert node.publishers['/cmd_vel'].sent[-1].angular.z == pytest.approx(2.5)


def test_dpad_steps_once_per_press_not_while_held():
    node, t, ctrl, pad = twist_setup(ceiling=False)
    tw = t._topics['joy_manager']
    for _ in range(5):
        press(t, ctrl, pad, DPAD_VERT=1.0)   # held: one step only
    assert tw._lin_throttle_coef == pytest.approx(1.25)
    press(t, ctrl, pad)
    press(t, ctrl, pad, DPAD_VERT=1.0)
    assert tw._lin_throttle_coef == pytest.approx(1.5)


def test_throttle_never_goes_negative():
    node, t, ctrl, pad = twist_setup()
    tw = t._topics['joy_manager']
    for _ in range(10):
        press(t, ctrl, pad, DPAD_VERT=-1.0)
        press(t, ctrl, pad)
    assert tw._lin_throttle_coef == 0.0
    press(t, ctrl, pad, LEFT_JOY_VERT=1.0)
    assert node.publishers['/cmd_vel'].sent[-1].linear.x == 0.0, 'stick must not reverse the robot'


def test_speed_ceiling_clamps_and_refuses_dpad():
    node, t, ctrl, pad = twist_setup({'max_lin_speed': 1.875, 'start_lin_throttle': 1.0,
                                      'lin_increment': 0.25})
    tw = t._topics['joy_manager']
    # 1.0 -> 1.25 -> 1.5 fit under 1.875 / 1.25; the third press is refused
    refused = []
    for _ in range(3):
        press(t, ctrl, pad, DPAD_VERT=1.0)
        refused.append(tw.throttle_blocked)
        press(t, ctrl, pad)
    assert refused == [False, False, True]
    assert tw._lin_throttle_coef == pytest.approx(1.5)
    press(t, ctrl, pad, LEFT_JOY_VERT=1.0)
    assert node.publishers['/cmd_vel'].sent[-1].linear.x <= 1.875 + 1e-9


def test_reverse_is_clamped_too():
    node, t, ctrl, pad = twist_setup({'max_lin_speed': 0.5})
    press(t, ctrl, pad, LEFT_JOY_VERT=-1.0)
    assert node.publishers['/cmd_vel'].sent[-1].linear.x == pytest.approx(-0.5)
    assert t._topics['joy_manager'].clamped


def test_released_sticks_publish_one_halt():
    node, t, ctrl, pad = twist_setup()
    press(t, ctrl, pad, LEFT_JOY_VERT=1.0)
    for _ in range(5):
        press(t, ctrl, pad)
    sent = node.publishers['/cmd_vel'].sent
    assert sent[-1] == Twist()
    assert sum(1 for m in sent if m == Twist()) == 1


def test_overrides_below_zero_fall_back_to_topics_yaml():
    node, t, ctrl, pad = twist_setup({'max_lin_speed': -1.0, 'lin_increment': -1.0})
    tw = t._topics['joy_manager']
    assert tw._max_lin_speed == 2.5
    assert tw._lin_throttle_increment == 0.25


# ---------------- BoolTopic (soft e-stop buttons) ----------------

def test_estop_button_publishes_once_per_press():
    node, t, ctrl, pad = twist_setup()
    for held in ({'A': 1}, {'A': 1}, {'A': 1}, {}, {'A': 1}):
        press(t, ctrl, pad, **held)
    trig = node.publishers['/soft_estop/trigger'].sent
    assert len(trig) == 2 and all(m.data for m in trig)
    assert node.publishers['/soft_estop/reset'].sent == []


# ---------------- Mapper: link loss and re-arm ----------------

rclpy = pytest.importorskip('rclpy')


class FakeHeartbeat:
    def __init__(self, age):
        self._age = age

    def age(self):
        return self._age

    def degraded(self, window=2.0):
        return False


@pytest.fixture
def mapper():
    from sensor_msgs.msg import Joy
    rclpy.init(args=['--ros-args',
                     '-p', f'controller:={DRIVER_CONFIG / PS4}',
                     '-p', f'topics:={DRIVER_CONFIG / "topics.yaml"}',
                     '-p', 'pad_feedback:=false'])
    import joys_manager
    m = joys_manager.Mapper('/joy_test')
    rec = {}
    for name, topic in m._topics._topics.items():
        rec[topic.topic] = topic._publisher = Recorder()
    pad = Pad(load(PS4))

    def joy(**held):
        s = pad.state(**held)
        msg = Joy()
        msg.axes = s['axes']
        msg.buttons = s['buttons']
        m._joy_callback(msg)

    yield m, rec, joy
    m.destroy_node()
    rclpy.shutdown()


def test_link_loss_stops_the_robot(mapper):
    m, rec, joy = mapper
    m._pad = FakeHeartbeat(0.01)
    joy(LEFT_JOY_VERT=1.0)
    assert rec['/cmd_vel'].sent[-1].linear.x > 0
    m._pad = FakeHeartbeat(1.0)          # no HID report for a second
    m._check_pad()
    assert m._pad_stale
    assert rec['/cmd_vel'].sent[-1] == Twist()


def test_after_link_loss_held_stick_is_ignored_until_reset(mapper):
    m, rec, joy = mapper
    m._pad = FakeHeartbeat(1.0)
    m._check_pad()
    n = len(rec['/cmd_vel'].sent)
    m._pad = FakeHeartbeat(0.01)         # link back
    joy(LEFT_JOY_VERT=1.0)
    joy()
    joy(LEFT_JOY_VERT=1.0)
    assert len(rec['/cmd_vel'].sent) == n, 'nothing may be published before the reset press'
    joy(B=1)                              # e-stop reset button on the PS4 map
    assert not m._pad_stale
    joy(LEFT_JOY_VERT=1.0)
    assert rec['/cmd_vel'].sent[-1].linear.x > 0


def test_reset_press_while_link_still_stale_does_not_rearm(mapper):
    m, rec, joy = mapper
    m._pad = FakeHeartbeat(1.0)
    m._check_pad()
    joy(B=1)
    assert m._pad_stale


def test_estop_release_with_stick_held_waits_for_centre(mapper):
    from std_msgs.msg import Bool
    m, rec, joy = mapper
    m._pad = FakeHeartbeat(0.01)
    m._estop_callback(Bool(data=True))
    joy(LEFT_JOY_VERT=1.0)
    m._estop_callback(Bool(data=False))
    assert m._wait_centre
    joy()
    m._update_indicator()
    assert not m._wait_centre


def test_no_heartbeat_device_never_trips_link_loss(mapper):
    m, rec, joy = mapper
    m._pad = FakeHeartbeat(None)
    m._check_pad()
    assert not m._pad_stale
