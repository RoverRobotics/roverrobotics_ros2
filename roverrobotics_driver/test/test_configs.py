import ast
import pathlib
import re

import pytest
import yaml

PKG = pathlib.Path(__file__).resolve().parents[1]
CONFIG = PKG / 'config'
LAUNCH = PKG / 'launch'
DRIVER_SRC = PKG / 'src' / 'roverrobotics_ros2_driver.cpp'
PRO_PROTOCOL_SRC = PKG / 'library' / 'librover' / 'src' / 'protocol_pro.cpp'
DESCRIPTION = PKG.parent / 'roverrobotics_description'

ROBOT_CONFIGS = sorted(CONFIG.glob('*_config.yaml'))
ROBOT_CONFIGS = [p for p in ROBOT_CONFIGS
                 if 'roverrobotics_driver' in (yaml.safe_load(p.read_text()) or {})]
CAN_ROBOTS = {'max_130', 'max_150', 'mega', 'mini', 'miti', 'miti_65'}

ROBOT_TYPES = {'pro', 'zero2', 'mini_2wd', 'mini', 'miti', 'max', 'mega'}
CONTROL_MODES = {'TRACTION_CONTROL', 'INDEPENDENT_WHEEL', 'closed_loop', 'OPEN_LOOP'}
# the Rover Pro has its own three modes (control_mode in pro_config.yaml), and auto
# (firmware_closed_loop on FW 20009, open_loop on older firmware)
PRO_CONTROL_MODES = {'auto', 'open_loop', 'host_closed_loop', 'firmware_closed_loop'}
# not read by the driver
DOCUMENTATION_KEYS = {'drivetrain'}


def driver_params(path):
    data = yaml.safe_load(path.read_text())
    return data['roverrobotics_driver']['ros__parameters']


def flat_names(params, prefix=''):
    """ROS names of a parameter block: nested YAML maps become dotted names (fw: {kp: ..} -> fw.kp)"""
    names = set()
    for key, value in params.items():
        if isinstance(value, dict):
            names |= flat_names(value, f'{prefix}{key}.')
        else:
            names.add(f'{prefix}{key}')
    return names


def declared_parameters():
    src = DRIVER_SRC.read_text()
    return set(re.findall(r'declare_(?:parameter|number_)\(\s*"([a-z0-9_.]+)"', src))


def pro_firmware_tables():
    """Rover Pro firmware parameter tables in protocol_pro.cpp: layout -> [(name, protection)].
    PRO_FW_PARAMS is the newest layout; the driver declares its entries at run time as fw.<name>
    or fw_protection.<name>, and fw_layout_<layout>.<name> overrides one layout."""
    src = PRO_PROTOCOL_SRC.read_text()
    tables = {}
    for suffix, body in re.findall(r'const ProFwParamSpec PRO_FW_PARAMS(_[0-9A-F]{4})?\[[A-Z0-9_]+\] = \{(.*?)\n\};',
                                   src, re.S):
        rows = re.findall(r'\{"([a-z0-9_]+)",\s*"[A-Za-z0-9_]+",\s*(?:"[^"]*"\s*)+,(?:\s*-?\d+,){3}\s*(true|false)\}', body)
        tables[suffix.lstrip('_').lower() or 'newest'] = [(n, p == 'true') for n, p in rows]
    return tables


def pro_runtime_parameters():
    tables = pro_firmware_tables()
    names = {('fw_protection.' if prot else 'fw.') + n for n, prot in tables['newest']}
    for layout, rows in tables.items():
        layout = '0130' if layout == 'newest' else layout
        names |= {f'fw_layout_{layout}.{n}' for n, _ in rows}
    return names


def robot_id(path):
    return path.name.replace('_config.yaml', '')


@pytest.fixture(scope='module')
def declared():
    names = declared_parameters()
    assert len(names) > 40, 'parameter scan of the driver source found too little'
    return names


def test_robot_configs_found():
    assert {robot_id(p) for p in ROBOT_CONFIGS} >= CAN_ROBOTS | {'pro', 'zero', 'mini_2wd'}


@pytest.mark.parametrize('path', sorted(CONFIG.rglob('*.yaml')), ids=lambda p: str(p.relative_to(CONFIG)))
def test_every_yaml_parses(path):
    assert yaml.safe_load(path.read_text()) is not None


@pytest.mark.parametrize('path', ROBOT_CONFIGS, ids=robot_id)
def test_no_unknown_driver_parameters(path, declared):
    known = declared | (pro_runtime_parameters() if robot_id(path) == 'pro' else set())
    unknown = sorted(flat_names(driver_params(path)) - known - DOCUMENTATION_KEYS)
    assert not unknown, f'not declared by the driver, so silently ignored: {unknown}'


@pytest.mark.parametrize('path', ROBOT_CONFIGS, ids=robot_id)
def test_robot_type_and_control_mode(path):
    p = driver_params(path)
    assert p['robot_type'] in ROBOT_TYPES
    if 'control_mode' in p:
        modes = PRO_CONTROL_MODES if p['robot_type'] == 'pro' else CONTROL_MODES
        assert p['control_mode'] in modes


@pytest.mark.parametrize('path', ROBOT_CONFIGS, ids=robot_id)
def test_comm_type_matches_device_port(path):
    p = driver_params(path)
    assert p['comm_type'] in ('can', 'serial')
    port = p['device_port']
    if p['comm_type'] == 'serial':
        assert port.startswith('/dev/'), port
    else:
        assert not port.startswith('/dev/') and port, port
    assert (robot_id(path) in CAN_ROBOTS) == (p['comm_type'] == 'can')


@pytest.mark.parametrize('path', ROBOT_CONFIGS, ids=robot_id)
def test_geometry_is_physical(path):
    p = driver_params(path)
    if robot_id(path) in CAN_ROBOTS:
        assert 'wheel_radius' in p and 'wheel_base' in p
    if 'wheel_radius' in p:
        assert 0.03 <= p['wheel_radius'] <= 0.3, 'wheel_radius is in metres'
    if 'wheel_base' in p:
        assert 0.1 <= p['wheel_base'] <= 1.5, 'wheel_base is in metres'
    if 'robot_length' in p:
        assert 0.0 <= p['robot_length'] <= 1.5
    if 'gear_ratio' in p:
        assert 0.0 < p['gear_ratio'] <= 100.0
    if 'motor_pole_pairs' in p:
        assert 1 <= p['motor_pole_pairs'] <= 50
        assert float(p['motor_pole_pairs']).is_integer()


@pytest.mark.parametrize('path', ROBOT_CONFIGS, ids=robot_id)
def test_gains_and_trims(path):
    p = driver_params(path)
    for k in ('motor_control_p_gain', 'motor_control_i_gain', 'motor_control_d_gain'):
        if k in p:
            assert p[k] >= 0.0, k
    for k in ('wheel_trim_fl', 'wheel_trim_fr', 'wheel_trim_rl', 'wheel_trim_rr'):
        if k in p:
            assert 0.5 <= p[k] <= 1.5, k


@pytest.mark.parametrize('path', ROBOT_CONFIGS, ids=robot_id)
def test_values_the_driver_would_reject(path):
    p = driver_params(path)
    g = p.get
    assert 0.0 < g('rest_wheel_rpm', 8.0) <= 30.0
    band, band_rpm, rpd = g('brake_band_duty', 0.0), g('brake_band_rpm', 0.0), g('rpm_per_duty', 330.0)
    assert 0.0 <= band <= 0.5 and band_rpm >= 0.0 and rpd > 0.0
    if band > 0.0:
        assert 300.0 <= rpd <= 340.0, 'with the brake band on, rpm_per_duty outside 300-340 turns the band off'
    assert 0.0 <= g('release_hold_s', 0.0) <= 1.0
    assert g('ff_rpm_per_duty', 0.0) >= 0.0
    assert 0.0 <= g('ff_static_duty', 0.0) <= 0.2
    assert 0.0 <= g('ff_turn_duty', 0.0) <= 0.3
    assert 0.0 <= g('wheel_speed_filter', 0.0) <= 0.95
    assert 0.0 <= g('low_speed_trust_rpm', 0.0) <= 50.0
    v = g('ff_calibration_voltage', 0.0)
    assert v == 0.0 or 20.0 <= v <= 60.0
    d = g('ff_correction_decay', 0.0)
    assert d == 0.0 or 0.9 <= d <= 1.0
    assert g('max_linear_acceleration', 0.0) >= 0.0
    assert g('max_angular_acceleration', 0.0) >= 0.0
    assert 0.2 <= g('cmd_vel_timeout_sec', 0.3) <= 2.0, 'the stop-on-silence timeout'
    if g('ff_rpm_per_duty', 0.0) > 0.0:
        assert 'ff_static_duty' in p


@pytest.mark.parametrize('path', ROBOT_CONFIGS, ids=robot_id)
def test_battery_window(path):
    p = driver_params(path)
    if 'battery_max_cell_voltage' in p:
        assert 3.0 <= p['battery_min_cell_voltage'] < p['battery_max_cell_voltage'] <= 4.4
    if 'battery_voltage_multiplier' in p:
        assert 0.8 <= p['battery_voltage_multiplier'] <= 1.2


@pytest.mark.parametrize('path', ROBOT_CONFIGS, ids=robot_id)
def test_pad_speed_overrides(path):
    data = yaml.safe_load(path.read_text())
    if 'joy_manager' not in data:
        pytest.skip('no pad overrides')
    o = data['joy_manager']['ros__parameters']
    for k in ('lin_increment', 'ang_increment', 'max_lin_speed', 'max_ang_speed',
              'start_lin_throttle', 'start_ang_throttle'):
        if k in o:
            assert o[k] > 0.0, k
    pads = [yaml.safe_load((CONFIG / f).read_text())
            for f in ('ps4_controller_config.yaml', 'ps5_controller_config.yaml')]
    for pad in pads:
        if 'start_lin_throttle' in o and 'max_lin_speed' in o:
            assert o['start_lin_throttle'] * abs(pad['LEFT_JOY_VERT']['scale']) <= o['max_lin_speed'] + 1e-9
        if 'start_ang_throttle' in o and 'max_ang_speed' in o:
            assert o['start_ang_throttle'] * abs(pad['RIGHT_JOY_HORIZ']['scale']) <= o['max_ang_speed'] + 1e-9


# ---- launch files ----

LAUNCH_FILES = sorted(LAUNCH.glob('*.py'))


@pytest.mark.parametrize('path', LAUNCH_FILES, ids=lambda p: p.name)
def test_launch_file_is_valid_python(path):
    ast.parse(path.read_text(), filename=str(path))


@pytest.mark.parametrize('path', LAUNCH_FILES, ids=lambda p: p.name)
def test_launch_file_references_exist(path):
    text = path.read_text()
    known_configs = {p.name for p in CONFIG.rglob('*') if p.is_file()}
    missing = []
    for ref in re.findall(r"['\"]([A-Za-z0-9_./-]+\.(?:yaml|urdf|rviz))['\"]", text):
        name = pathlib.PurePosixPath(ref)
        if name.is_absolute():
            continue  # robot-local path
        if ref.startswith('urdf/'):
            if not (DESCRIPTION / ref).exists():
                missing.append(ref)
        elif name.name not in known_configs:
            missing.append(ref)
    assert not missing, f'{path.name} names files that do not exist: {missing}'
