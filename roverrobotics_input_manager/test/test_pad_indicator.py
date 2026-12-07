import logging
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'scripts'))

from modules.PadIndicator import BATT_REST_S, PadIndicator  # noqa: E402


def rested_indicator():
    ind = PadIndicator(logging.getLogger('test'), enabled=False)
    ind.set_moving(False)
    ind._still_since -= BATT_REST_S + 1.0
    return ind


def test_sagged_value_ignored_while_moving():
    ind = rested_indicator()
    ind.set_battery(0.80, False)
    ind.set_moving(True)
    ind.set_battery(0.10, False)  # load sag
    assert ind._soc == 0.80


def test_unknown_reading_does_not_drop_the_rest_filter():
    # an unknown percentage (stale or booting board) shows nothing, but the
    # next reading taken while moving is still filtered
    for unknown in (None, float('nan')):
        ind = rested_indicator()
        ind.set_battery(0.80, False)
        ind.set_moving(True)
        ind.set_battery(unknown, False)
        assert ind._soc is None
        ind.set_battery(0.10, False)  # load sag
        assert ind._soc == 0.80, 'a sagged reading was taken while moving'


def test_first_reading_and_readings_at_rest_are_taken():
    ind = PadIndicator(logging.getLogger('test'), enabled=False)
    ind.set_moving(True)
    ind.set_battery(0.50, False)  # nothing known yet: taken even while moving
    assert ind._soc == 0.50
    ind.set_moving(False)
    ind._still_since -= BATT_REST_S + 1.0
    ind.set_battery(None, False)
    ind.set_battery(0.45, True)
    assert ind._soc == 0.45
    assert ind._charging
