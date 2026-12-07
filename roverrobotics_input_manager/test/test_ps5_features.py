import math
import os
import random
import sys
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'scripts'))

from modules.Ps5Features import (effort_start_fraction, click_zones, speed_bar, bar_bits,
                                 StallDetector, DropDetector, angle_change)
from modules.PadFeedback import weapon_params, vibration_params

RATE = 250.0          # DualSense sensor reports per second over Bluetooth
DT = 1.0 / RATE


def run(detector, samples, t0=0.0):
    """samples: iterable of (ax, ay, az) at RATE. Returns the events."""
    events = []
    for i, a in enumerate(samples):
        ev = detector.feed(t0 + i * DT, *a)
        if ev:
            events.append(ev)
    return events


def still(seconds, g=(0.0, 0.0, 1.0)):
    return [g] * int(seconds * RATE)


def held_in_hand(seconds, seed=1):
    rnd = random.Random(seed)
    return [(rnd.gauss(0, 0.05), rnd.gauss(0, 0.05), 1.0 + rnd.gauss(0, 0.05))
            for _ in range(int(seconds * RATE))]


class FlipperClick(unittest.TestCase):
    def test_pro_triggers(self):
        # ps5_controller_config.yaml: exclusion [0, 1], scale 1 (L2) / -1 (R2); the
        # flipper ignores the first 5 % of the active half: effort starts at 52.5 %
        for scale in (1, -1):
            self.assertAlmostEqual(effort_start_fraction([0.0, 1.0], scale), 0.525)
        self.assertEqual(click_zones(0.525), (4, 5))

    def test_no_min_travel(self):
        self.assertAlmostEqual(effort_start_fraction([0.0, 1.0], 1, 0.0), 0.5)

    def test_wider_exclusion(self):
        # exclusion down to -0.4: effort starts at 70 % of the travel
        self.assertAlmostEqual(effort_start_fraction([-0.4, 1.0], 1), 0.7)
        self.assertEqual(click_zones(0.7), (6, 7))

    def test_zone_limits(self):
        self.assertEqual(click_zones(0.0), (2, 3))
        self.assertEqual(click_zones(1.0), (7, 8))

    def test_weapon_bytes(self):
        # zones 4 and 5 -> 0x0030, strength 3 -> 2
        self.assertEqual(weapon_params(4, 5, 3), (0x30, 0x00, 2))
        self.assertEqual(weapon_params(7, 8, 8), (0x80, 0x01, 7))
        self.assertEqual(weapon_params(0, 0, 0), (0x0c, 0x00, 0))   # clamped to 2, 3, 1

    def test_vibration_bytes(self):
        p = vibration_params(0, 6, 40)
        self.assertEqual(len(p), 9)
        self.assertEqual((p[0], p[1]), (0xff, 0x03))
        amps = p[2] | p[3] << 8 | p[4] << 16 | p[5] << 24
        self.assertEqual(amps, sum(5 << (3 * i) for i in range(10)))
        self.assertEqual(p[8], 40)


class SpeedLeds(unittest.TestCase):
    def test_pro_steps(self):
        # Pro: start 0.66, step 0.22, ceiling 2.5 m/s / stick scale 1.25 = 2.0
        coefs = [0.0, 0.22, 0.44, 0.66, 0.88, 1.10, 1.32, 1.54, 1.76, 1.98]
        bars = [speed_bar(c, 2.0) for c in coefs]
        self.assertEqual(bars, [0, 1, 1, 2, 2, 3, 3, 4, 4, 5])
        self.assertEqual(bars, sorted(bars))

    def test_full_only_at_ceiling(self):
        self.assertEqual(speed_bar(2.0, 2.0), 5)
        self.assertEqual(speed_bar(1.7, 2.0), 4)

    def test_no_ceiling(self):
        self.assertEqual(speed_bar(1.0, None), 5)
        self.assertEqual(speed_bar(0.5, None), 2)

    def test_bits(self):
        self.assertEqual([bar_bits(n) for n in range(6)], [0x00, 0x04, 0x0A, 0x15, 0x1B, 0x1F])
        self.assertEqual(bar_bits(9), 31)


class Stall(unittest.TestCase):
    def feed(self, det, seconds, effort, angle_fn, t0=0.0, hz=60.0):
        fired = []
        for i in range(int(seconds * hz)):
            t = t0 + i / hz
            if det.update(t, effort, angle_fn(t)):
                fired.append(t)
        return fired

    def test_stuck_fires_once_after_1s(self):
        det = StallDetector(1.0, 2.0, ramp_duty_s=0)
        fired = self.feed(det, 3.0, 40.0, lambda t: 120.0)
        self.assertEqual(len(fired), 1)
        self.assertGreaterEqual(fired[0], 1.0)
        self.assertLess(fired[0], 1.05)

    def test_moving_does_not_fire(self):
        det = StallDetector(1.0, 2.0, ramp_duty_s=0)
        self.assertEqual(self.feed(det, 5.0, 40.0, lambda t: (100 + 20 * t) % 360), [])

    def test_wraparound_counts_as_moving(self):
        det = StallDetector(1.0, 2.0, ramp_duty_s=0)
        self.assertEqual(self.feed(det, 3.0, -30.0, lambda t: (1 - 10 * t) % 360), [])
        self.assertAlmostEqual(angle_change(359, 1), 2)

    def test_coarse_angle_refresh(self):
        # the angle register refreshes in steps; a moving flipper still moves per window
        det = StallDetector(1.0, 2.0, ramp_duty_s=0)
        self.assertEqual(self.feed(det, 5.0, 30.0, lambda t: 50 + 15 * math.floor(t / 0.55)), [])

    def test_hits_end_stop_then_stalls(self):
        det = StallDetector(1.0, 2.0, ramp_duty_s=0)
        fired = self.feed(det, 4.0, 50.0, lambda t: 100 + 30 * min(t, 2.0))
        self.assertEqual(len(fired), 1)
        self.assertGreaterEqual(fired[0], 3.0)

    def test_invalid_angle_and_release(self):
        det = StallDetector(1.0, 2.0, ramp_duty_s=0)
        self.assertEqual(self.feed(det, 3.0, 40.0, lambda t: 65535.0), [])
        self.assertEqual(self.feed(det, 3.0, 0.0, lambda t: 100.0), [])

    def test_release_rearms(self):
        det = StallDetector(1.0, 2.0, ramp_duty_s=0)
        first = self.feed(det, 2.0, 40.0, lambda t: 100.0)
        det.update(2.0, 0.0, 100.0)
        second = self.feed(det, 2.0, 40.0, lambda t: 100.0, t0=2.1)
        self.assertEqual((len(first), len(second)), (1, 1))

    def test_reversal_restarts_timer(self):
        det = StallDetector(1.0, 2.0, ramp_duty_s=0)
        self.assertEqual(self.feed(det, 0.8, 40.0, lambda t: 100.0), [])
        fired = self.feed(det, 0.8, -40.0, lambda t: 100.0, t0=0.8)
        self.assertEqual(fired, [])


class StallWithRamp(unittest.TestCase):
    """The board ramps flipper duty at 248 duty/s (8 duty per effort unit)."""

    def feed(self, det, secs, effort_fn, angle_fn, t0=0.0, rate=60.0):
        fired, n = [], int(secs * rate)
        for i in range(n):
            t = t0 + i / rate
            if det.update(t, effort_fn(t), angle_fn(t)):
                fired.append(t)
        return fired

    def test_start_delay_is_not_a_stall(self):
        # full effort from rest: duty passes 26 effort (208 duty) at 0.84 s, flipper moves from ~1.0 s
        det = StallDetector(1.0, 2.0)
        fired = self.feed(det, 4.0, lambda t: 55.0, lambda t: 100.0 if t < 1.0 else 100 + 37 * (t - 1.0))
        self.assertEqual(fired, [])

    def test_reversal_is_not_a_stall(self):
        # the driver passes neutral on a reversal, so the new direction ramps from 0 like a start
        det = StallDetector(1.0, 2.0)
        up = self.feed(det, 3.0, lambda t: 55.0, lambda t: 200 - 37 * t)
        down = self.feed(det, 4.0, lambda t: -55.0,
                         lambda t: 89.0 if t < 3.0 + 1.0 else 89 + 37 * (t - 4.0), t0=3.0)
        self.assertEqual((up, down), ([], []))

    def test_stall_after_reversal_fires(self):
        det = StallDetector(1.0, 2.0)
        self.feed(det, 3.0, lambda t: 55.0, lambda t: 200 - 37 * t)
        down = self.feed(det, 4.0, lambda t: -55.0, lambda t: 89.0, t0=3.0)
        self.assertEqual(len(down), 1)
        self.assertLess(down[0] - 3.0, 2.0)

    def test_real_stall_still_fires(self):
        # held by hand: full effort, angle never moves -> fires about 0.84 + 1.0 s after the press
        det = StallDetector(1.0, 2.0)
        fired = self.feed(det, 4.0, lambda t: 55.0, lambda t: 150.0)
        self.assertEqual(len(fired), 1)
        self.assertGreater(fired[0], 1.7)
        self.assertLess(fired[0], 2.0)

    def test_weak_effort_below_start_never_clocks(self):
        # effort 25 never ramps past the 26 start: the flipper cannot move, no stall cue either
        det = StallDetector(1.0, 2.0)
        self.assertEqual(self.feed(det, 5.0, lambda t: 25.0, lambda t: 150.0), [])


class Drop(unittest.TestCase):
    def test_drop_from_hand_is_free_fall(self):
        # 2.5 s in the hand, 0.4 s fall (80 cm), then the floor
        det = DropDetector()
        trace = held_in_hand(2.5) + still(0.4, (0.02, 0.03, 0.05)) + [(6.0, 4.0, 4.0)] * 3
        events = run(det, trace)
        self.assertEqual(len(events), 1)
        self.assertEqual(events[0]['kind'], 'free_fall')
        self.assertAlmostEqual(events[0]['duration_s'], 0.12, delta=2 * DT)

    def test_tumbling_drop_with_spin(self):
        # a spinning pad reads some centripetal acceleration while falling
        det = DropDetector()
        fall = [(0.2 * math.cos(i * 0.3), 0.2 * math.sin(i * 0.3), 0.05)
                for i in range(int(0.3 * RATE))]
        events = run(det, held_in_hand(2.5) + fall)
        self.assertEqual([e['kind'] for e in events], ['free_fall'])

    def test_short_dip_is_not_a_fall(self):
        det = DropDetector()
        events = run(det, held_in_hand(2.5) + still(0.08, (0, 0, 0.1)) + held_in_hand(1))
        self.assertEqual(events, [])

    def test_impact_from_calm(self):
        # knocked against something without falling first
        det = DropDetector()
        events = run(det, held_in_hand(2.5) + [(4.0, 4.0, 1.0)] * 2 + still(1.0))
        self.assertEqual([e['kind'] for e in events], ['impact'])
        self.assertGreaterEqual(events[0]['peak_g'], 4.5)

    def test_single_saturated_axis_is_not_impact(self):
        det = DropDetector()
        self.assertEqual(run(det, held_in_hand(2.5) + [(0.0, 0.0, 4.0)] * 3), [])

    def test_vigorous_shaking_does_not_trigger(self):
        # 20 s of hard shaking: three axes, 2-9 Hz, up to 3.5 g per axis (saturating
        # at 4 g), amplitude ramping in, with noise; then put down
        rnd = random.Random(7)
        trace = held_in_hand(2.5)
        for i in range(int(20 * RATE)):
            t = i * DT
            ramp = min(1.0, t / 0.6)
            f = 2.0 + 7.0 * (0.5 + 0.5 * math.sin(0.3 * t))
            a = [3.5 * ramp * math.sin(2 * math.pi * f * t + ph) + rnd.gauss(0, 0.1)
                 for ph in (0.0, 2.1, 4.2)]
            a[2] += 1.0
            trace.append(tuple(max(-4.0, min(4.0, v)) for v in a))
        trace += held_in_hand(2.0)
        self.assertEqual(run(DropDetector(), trace), [])

    def test_vertical_shaking_through_zero_g(self):
        # up-down pumping, 3 g at 1.5-6 Hz: |a| crosses 0 g twice per stroke
        trace = held_in_hand(2.5)
        for i in range(int(20 * RATE)):
            t = i * DT
            f = 1.5 + 4.5 * (0.5 + 0.5 * math.sin(0.4 * t))
            trace.append((0.0, 0.0, max(-4.0, min(4.0, 1.0 + 3.0 * math.sin(2 * math.pi * f * t)))))
        mags = [abs(a[2]) for a in trace]
        self.assertGreater(sum(m < 0.3 for m in mags), 100)    # the trace does reach ~0 g
        self.assertEqual(run(DropDetector(), trace), [])

    def test_driving_jolts_do_not_trigger(self):
        # thumbs on the sticks, the pad jolted in the hands: up to 2.5 g spikes
        rnd = random.Random(3)
        trace = []
        for i in range(int(30 * RATE)):
            g = (rnd.gauss(0, 0.2), rnd.gauss(0, 0.2), 1.0 + rnd.gauss(0, 0.2))
            if i % 400 < 5:
                g = (2.0, -1.0, 1.0)
            trace.append(g)
        self.assertEqual(run(DropDetector(), trace), [])

    def test_never_trips_on_reconnect(self):
        # a new pad: the first reports can be zero (kernel state before the first
        # input report) - nothing fires until arm_s of samples
        det = DropDetector()
        events = run(det, still(1.5, (0, 0, 0)) + [(5, 5, 5)] * 3 + held_in_hand(1))
        self.assertEqual(events, [])
        det.reset()
        events = run(det, still(0.5, (0, 0, 0)), t0=10.0)
        self.assertEqual(events, [])

    def test_link_gap_restarts_fall_timing(self):
        det = DropDetector()
        run(det, held_in_hand(2.5))
        # 60 ms low, a 200 ms gap, 60 ms low: neither run is long enough
        events = run(det, still(0.06, (0, 0, 0)), t0=2.5)
        events += run(det, still(0.06, (0, 0, 0)), t0=2.8)
        self.assertEqual(events, [])

    def test_holdoff(self):
        det = DropDetector()
        events = run(det, held_in_hand(2.5) + still(1.0, (0, 0, 0)) + [(5, 5, 5)] * 3)
        self.assertEqual(len(events), 1)


if __name__ == '__main__':
    unittest.main()
