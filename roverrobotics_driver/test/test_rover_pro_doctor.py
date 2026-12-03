"""rover_pro_doctor's summary from hand-made statuses (no ROS graph needed)."""
import importlib.machinery
import importlib.util
import os
from types import SimpleNamespace as S

HERE = os.path.dirname(os.path.abspath(__file__))
_loader = importlib.machinery.SourceFileLoader(
    'rover_pro_doctor', os.path.join(HERE, '..', 'scripts', 'rover_pro_doctor'))
_spec = importlib.util.spec_from_loader('rover_pro_doctor', _loader)
doctor = importlib.util.module_from_spec(_spec)
_loader.exec_module(doctor)


def status(name, level, message, **values):
    kvs = [S(key=k, value=str(v)) for k, v in values.items()]
    return S(name='rover_pro: ' + name, level=bytes([level]), message=message,
             hardware_id='RP-TEST-0001', values=kvs)


def all_ok():
    return {'rover_pro: ' + n: status(n, 0, 'ok', action='') for n in doctor.NAMES}


def test_no_data_is_stale():
    lines, worst = doctor.summarize({})
    assert worst == 3
    assert 'is the driver running' in lines[0]


def test_all_ok():
    lines, worst = doctor.summarize(all_ok())
    assert worst == 0
    assert lines[0].startswith('Rover Pro RP-TEST-0001: OK')
    assert '13 ok' in lines[0]


def test_worst_first_with_action_and_highlights():
    st = all_ok()
    st['rover_pro: flipper'] = status('flipper', 2, 'flipper angle invalid (POT1 5, POT2 9)',
                                      action='check the flipper pot connector', angle_deg='invalid (65535)',
                                      pot1=5, pot2=9)
    st['rover_pro: safety'] = status('safety', 1, 'soft e-stop active', action='release it', soft_estop='true')
    lines, worst = doctor.summarize(st, width=100)
    assert worst == 2
    body = [l for l in lines[2:] if not l.startswith(' ')]
    assert body[0].startswith('ERROR flipper')
    assert body[1].startswith('WARN  safety')
    text = '\n'.join(lines)
    assert '-> check the flipper pot connector' in text
    assert 'pot1=5' in text and 'angle_deg=invalid (65535)' in text


def test_missing_status_is_reported():
    st = all_ok()
    del st['rover_pro: polling']
    lines, worst = doctor.summarize(st)
    assert worst == 3
    assert any(l.startswith('MISS  polling') for l in lines)


def test_legacy_names_are_ignored():
    st = {'roverrobotics_driver: drivetrain': S(name='roverrobotics_driver: drivetrain', level=b'\x02',
                                                message='x', hardware_id='', values=[])}
    _, worst = doctor.summarize(st)
    assert worst == 3
