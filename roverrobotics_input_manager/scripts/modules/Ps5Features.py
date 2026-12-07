import math
from collections import deque

# Decision logic for the Rover Pro's DualSense features: flipper trigger click,
# flipper stall cue, speed-level player LEDs and the dropped-pad stop. No ROS and
# no I/O here, so all of it runs under plain unit tests (test/test_ps5_features.py).

FLIPPER_MIN_TRAVEL = 0.05     # Topics._flipper_effort ignores trigger travel below this
PLAYER_LEDS = 5
FLIPPER_ANGLE_INVALID = 65535


# ---- flipper click position ----

def effort_start_fraction(exclusion, scale, min_travel=FLIPPER_MIN_TRAVEL):
    """Physical trigger position (0 = released, 1 = fully pressed) where the flipper
    effort starts.

    A DualSense trigger axis reads +1 released and -1 fully pressed (0 before the
    first touch, which the exclusion zone also swallows). The axis is zeroed inside
    its exclusion zone, and the flipper ignores |scale * raw| < min_travel, so the
    effort starts at the first raw value below both."""
    scale = abs(float(scale)) or 1.0
    m = min_travel / scale
    lo = min(exclusion) if exclusion else 1.0
    raw = lo if abs(lo) >= m else -m
    return max(0.0, min(1.0, (1.0 - raw) / 2.0))


def click_zones(fraction):
    """(start, end) zones of the DualSense 'weapon' effect so the click (the
    release at the end zone) lands where the effort starts. The effect takes start
    2-7 and end start+1..8, in tenths of the travel."""
    end = int(max(3, min(8, round(fraction * 10))))
    return end - 1, end


# ---- speed-level LEDs ----

def speed_bar(coef, ceiling, leds=PLAYER_LEDS):
    """Lit player LEDs for a linear throttle coefficient: 0 only when the throttle
    is 0, all of them only at (or within half a LED of) the ceiling."""
    if coef is None or coef <= 1e-9:
        return 0
    top = ceiling if ceiling and ceiling > 0 else 1.0
    return int(max(1, min(leds, round(leds * coef / top))))


# The bit-to-position order of the five player LEDs is not documented, and a "bar from
# the left" (bits 0..n) showed scattered LEDs on the bench (2026-11-23). Use the symmetric
# patterns the PS5 console, the Linux hid-playstation driver and SDL use for player 1..5;
# they read the same whatever the bit order is.
LEVEL_PATTERNS = (0x00, 0x04, 0x0A, 0x15, 0x1B, 0x1F)


def bar_bits(count):
    return LEVEL_PATTERNS[max(0, min(PLAYER_LEDS, int(count)))]


# ---- flipper stall ----

def angle_change(a, b):
    # degrees, wrapped: the board reports 0..359
    d = abs(a - b) % 360.0
    return min(d, 360.0 - d)


class StallDetector:
    """The flipper is commanded (|effort| >= min_effort) but its angle has moved less
    than min_change_deg for stall_s. Fires once per stall; moving again, releasing
    the trigger or reversing re-arms it.

    The board ramps flipper duty (248 duty/s on FW 20006/20007, 8 duty per effort
    unit), so after a start or a reversal the flipper only gets enough duty to move
    about 1 s (start at full effort) to 2.7 s (full reversal) later. The detector
    follows that ramp and starts the stall clock only once the ramped duty has passed
    start_effort in the commanded direction (bench 2026-11-23: a 1 s clock from the
    trigger press flagged every reversal as a stall)."""

    def __init__(self, stall_s=1.0, min_change_deg=2.0, min_effort=1.0,
                 ramp_duty_s=248.0, duty_per_effort=8.0, start_effort=26.0):
        self.stall_s = stall_s
        self.min_change_deg = min_change_deg
        self.min_effort = min_effort
        self.ramp_duty_s = ramp_duty_s
        self.duty_per_effort = duty_per_effort
        self.start_effort = start_effort
        self._duty = 0.0           # model of the board's ramped flipper duty
        self._t_model = None
        self.reset()

    def reset(self):
        self._ref_angle = None
        self._ref_t = None
        self._sign = 0
        self._fired = False

    def _ramp(self, t, effort):
        target = (effort or 0.0) * self.duty_per_effort
        if target * self._duty < 0 or target == 0:
            # the driver sends neutral on a reversal and neutral stops the board's ramp at once
            self._duty = 0.0
        if self.ramp_duty_s <= 0:
            self._duty = target                     # no ramp model
        elif self._t_model is not None:
            step = self.ramp_duty_s * max(0.0, t - self._t_model)
            self._duty += max(-step, min(step, target - self._duty))
        # first sample: the board starts from 0 duty
        self._t_model = t
        return self._duty

    def ramped_duty(self):
        return self._duty

    def update(self, t, effort, angle):
        duty = self._ramp(t, effort)
        if (angle is None or angle != angle or angle >= 360.0 or angle < 0.0
                or effort is None or abs(effort) < self.min_effort):
            self.reset()
            return False
        sign = 1 if effort > 0 else -1
        # not yet enough ramped duty in the commanded direction to move: no clock
        if duty * sign < self.start_effort * self.duty_per_effort:
            self.reset()
            self._sign = sign
            return False
        if self._ref_angle is None or sign != self._sign:
            self.reset()
            self._ref_angle, self._ref_t, self._sign = angle, t, sign
            return False
        if angle_change(angle, self._ref_angle) >= self.min_change_deg:
            self._ref_angle, self._ref_t, self._fired = angle, t, False
            return False
        if not self._fired and t - self._ref_t >= self.stall_s:
            self._fired = True
            return True
        return False

    def stuck_for(self, t):
        return 0.0 if self._ref_t is None else t - self._ref_t


# ---- dropped pad ----

class DropDetector:
    """Free fall or impact from the pad's accelerometer, in g.

    Free fall: |a| < freefall_g on every sample for freefall_s. Hand shaking passes
    through 0 g for a few ms per swing, never for 100+ ms; a pad dropped from
    7 cm is already 120 ms into its fall.
    Impact: |a| >= impact_g with no sample above calm_g in the calm_s before it
    (ignoring the last 20 ms, the rising edge). Shaking hard enough to reach
    impact_g has already gone past calm_g on the swings before, so it is ignored.
    Each axis saturates at 4 g, so an impact_g above 4 needs two axes involved.

    Nothing fires until arm_s of continuous samples after reset() (a new or
    reconnected pad), and a gap over max_gap_s restarts the timing. After an event
    the detector is silent for holdoff_s."""

    def __init__(self, freefall_g=0.3, freefall_s=0.12, impact_g=4.5, calm_g=2.0,
                 calm_s=0.5, arm_s=2.0, max_gap_s=0.1, holdoff_s=3.0):
        self.freefall_g = freefall_g
        self.freefall_s = freefall_s
        self.impact_g = impact_g
        self.calm_g = calm_g
        self.calm_s = calm_s
        self.arm_s = arm_s
        self.max_gap_s = max_gap_s
        self.holdoff_s = holdoff_s
        self.reset()

    def reset(self):
        self._start = None
        self._last_t = None
        self._ff_start = None
        self._ff_min = None
        self._history = deque()
        self._quiet_until = None

    def armed(self, t):
        return self._start is not None and t - self._start >= self.arm_s

    def feed(self, t, ax, ay, az):
        if self._start is None:
            self._start = t
        elif t < self._last_t or t - self._last_t > self.max_gap_s:
            # a link gap restarts the timing; only a new pad (reset()) restarts the arming
            self._ff_start = None
            self._history.clear()
        self._last_t = t
        mag = math.sqrt(ax * ax + ay * ay + az * az)
        event = None
        quiet = self._quiet_until is not None and t < self._quiet_until

        if mag < self.freefall_g:
            if self._ff_start is None:
                self._ff_start, self._ff_min = t, mag
            self._ff_min = min(self._ff_min, mag)
            if (t - self._ff_start >= self.freefall_s and self.armed(t) and not quiet):
                event = {'kind': 'free_fall', 'duration_s': t - self._ff_start,
                         'min_g': self._ff_min, 'g': mag}
        else:
            self._ff_start = None

        if event is None and mag >= self.impact_g and self.armed(t) and not quiet:
            before = [m for (ht, m) in self._history if ht <= t - 0.02]
            pre_max = max(before) if before else 0.0
            if before and pre_max <= self.calm_g:
                event = {'kind': 'impact', 'peak_g': mag, 'pre_max_g': pre_max}

        self._history.append((t, mag))
        while self._history and self._history[0][0] < t - self.calm_s:
            self._history.popleft()
        if event:
            self._quiet_until = t + self.holdoff_s
            self._ff_start = None
        return event


def describe_drop(event):
    if event['kind'] == 'free_fall':
        return (f"free fall {event['duration_s'] * 1000:.0f} ms, "
                f"min |a| {event['min_g']:.2f} g")
    return f"impact |a| {event['peak_g']:.2f} g, |a| before it at most {event['pre_max_g']:.2f} g"
