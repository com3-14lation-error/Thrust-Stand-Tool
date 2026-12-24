"""Pure calculations for the static thrust stand GUI (no Qt, no serial): testable."""
import math
from collections import deque

PWM_LIMIT = 2000   # highest ESC command (must match stand_protocol.PWM_MAX and the Mega firmware)

SMOOTHING_WINDOWS = (1, 3, 5, 10)   # fresh Nano samples; 1 = off


def finite(v):
    return isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v)


class MovingAverage:
    """Trailing mean of the last N fresh samples (display/log smoothing only)."""

    def __init__(self, window=1):
        self.set_window(window)

    def set_window(self, window):
        window = int(window)
        if window < 1:
            raise ValueError('window must be >= 1')
        self.window = window
        self.values = deque(maxlen=window)

    def push(self, value):
        if not finite(value):
            self.values.clear()      # never average across an invalid sample
            return float('nan')
        self.values.append(float(value))
        return sum(self.values) / len(self.values)

    def reset(self):
        self.values.clear()


def mean_std(values):
    vals = [float(v) for v in values if finite(v)]
    if not vals:
        return float('nan'), float('nan'), 0
    m = sum(vals) / len(vals)
    sd = math.sqrt(sum((v - m) ** 2 for v in vals) / len(vals)) if len(vals) > 1 else 0.0
    return m, sd, len(vals)


def fit_kt(rpms, thrusts):
    """Least-squares fit of T = k * n^2 (through the origin).

    Returns (k in g/rpm^2, R^2, points used); (nan, nan, n) when fewer than 2 points.
    """
    pts = [(r, t) for r, t in zip(rpms, thrusts) if finite(r) and finite(t) and r > 0]
    if len(pts) < 2:
        return float('nan'), float('nan'), len(pts)
    sxx = sum(r ** 4 for r, _ in pts)
    sxy = sum(t * r ** 2 for r, t in pts)
    if sxx <= 0:
        return float('nan'), float('nan'), len(pts)
    k = sxy / sxx
    mean_t = sum(t for _, t in pts) / len(pts)
    ss_tot = sum((t - mean_t) ** 2 for _, t in pts)
    ss_res = sum((t - k * r ** 2) ** 2 for r, t in pts)
    r2 = 1.0 - ss_res / ss_tot if ss_tot > 0 else float('nan')
    return k, r2, len(pts)


def check_error(measured, expected, tolerance_pc):
    """Known-weight check. Returns (error_g, error_percent, within_tolerance)."""
    if not (finite(measured) and finite(expected)) or expected == 0:
        raise ValueError('Need a finite measurement and a non-zero known mass')
    err = measured - expected
    pc = 100.0 * err / abs(expected)
    return err, pc, abs(pc) <= tolerance_pc


def throttle_pct(pwm):
    """Percent of the standard 1000-2000 us ESC range."""
    return max(0.0, min(100.0, (pwm - 1000.0) / 10.0))


# --- automated test plans -------------------------------------------------------
def smoothstep(x):
    x = max(0.0, min(1.0, x))
    return x * x * (3 - 2 * x)


def sweep_levels(start, end, step):
    if step <= 0 or end < start:
        return []
    levels = list(range(int(start), int(end), int(step)))
    if not levels or levels[-1] != end:
        levels.append(int(end))
    return levels


class TestPlan:
    """A PWM-versus-time schedule the PC plays to the Mega (which has no built-in ramps).

    Segments: (kind, pwm_from, pwm_to, duration_s, label). kind 'ramp' moves
    linearly or smoothly between the two values; kind 'hold' keeps pwm_to and
    produces one captured operating point when it ends.
    """

    def __init__(self, segments, smooth=False, name=''):
        self.segments = [s for s in segments if s[3] > 0 or s[0] == 'hold']
        self.smooth = smooth
        self.name = name
        self.total_s = sum(s[3] for s in self.segments)

    @classmethod
    def ramp(cls, target, up_s, hold_s, down_s, smooth=False):
        segs = [('ramp', 1000, target, up_s, f'Ramp up to {target} µs')]
        if hold_s > 0:
            segs.append(('hold', target, target, hold_s, f'Hold {target} µs'))
        segs.append(('ramp', target, 1000, down_s, 'Ramp down to idle'))
        return cls(segs, smooth, ('Smooth' if smooth else 'Linear') + ' ramp')

    @classmethod
    def sweep(cls, start, end, step, step_hold_s, approach_s, extra_top_s, down_s):
        levels = sweep_levels(start, end, step)
        segs = [('ramp', 1000, levels[0], approach_s, f'Approach {levels[0]} µs')]
        prev = levels[0]
        for lvl in levels:
            if lvl != prev:
                segs.append(('ramp', prev, lvl, 0.3, f'Step to {lvl} µs'))
            segs.append(('hold', lvl, lvl, step_hold_s, f'Hold {lvl} µs'))
            prev = lvl
        if extra_top_s > 0:
            segs.append(('ramp', prev, prev, extra_top_s, f'Extra time at {prev} µs'))
        segs.append(('ramp', prev, 1000, down_s, 'Ramp down to idle'))
        return cls(segs, False, 'Step sweep')

    def at(self, t):
        """(pwm, segment index, segment) at t seconds; index None once finished."""
        if t < 0:
            t = 0.0
        acc = 0.0
        for i, seg in enumerate(self.segments):
            kind, a, b, dur, _label = seg
            if t < acc + dur:
                frac = (t - acc) / dur if dur > 0 else 1.0
                if kind == 'ramp':
                    frac = smoothstep(frac) if self.smooth else frac
                    return round(a + (b - a) * frac), i, seg
                return int(b), i, seg
            acc += dur
        return 1000, None, None

    def levels_preview(self):
        """PWM bars for the step preview widget."""
        out = []
        for kind, a, b, dur, _l in self.segments:
            if kind == 'hold':
                out.append(b)
            else:
                n = max(1, min(12, int(dur)))
                out.extend(round(a + (b - a) * (i + 1) / n) for i in range(n))
        return out

    def hold_start(self, index):
        return sum(s[3] for s in self.segments[:index])


# --- closed-loop target thrust (ported from the V24 auto_thrust controller) -----
class ThrustController:
    """Moves PWM in bounded steps until the measured thrust reaches a target.

    Bench aid only, not a safety-rated controller. emergency_limit (g) must be a
    verified stand capacity above the target; reaching it stops the motor.
    """

    def __init__(self, target, max_pwm, step, interval_ms, emergency_limit):
        values = [target, max_pwm, step, interval_ms, emergency_limit]
        if not all(finite(float(v)) for v in values):
            raise ValueError('All settings must be numbers.')
        if not 1 <= target < emergency_limit:
            raise ValueError('Target must be positive and below the max-thrust safety limit.')
        if not (1050 <= max_pwm <= PWM_LIMIT and int(max_pwm) == max_pwm):
            raise ValueError(f'Throttle ceiling must be a whole number from 1050 to {PWM_LIMIT} µs.')
        if not (1 <= step <= 50 and int(step) == step):
            raise ValueError('PWM step must be a whole number from 1 to 50 µs.')
        if not (100 <= interval_ms <= 2000 and int(interval_ms) == interval_ms):
            raise ValueError('Update interval must be 100-2000 ms.')
        self.target = float(target)
        self.max_pwm = int(max_pwm)
        self.step = int(step)
        self.interval = interval_ms / 1000.0
        self.limit = float(emergency_limit)
        self.start = self.last_change = 0.0
        self.pwm = 1000
        self.filtered = None
        self.ack_mismatch = None

    def begin(self, now):
        self.start = now
        self.last_change = now - self.interval
        self.pwm = 1000
        self.filtered = None
        self.ack_mismatch = None

    def set_target(self, target):
        if not finite(target) or not 1 <= target < self.limit:
            raise ValueError('New target must be positive and below the max-thrust safety limit.')
        self.target = float(target)
        self.last_change -= self.interval

    def safety(self, now, g, applied):
        if not finite(g):
            return 'Thrust reading is not valid'
        if g >= self.limit:
            return f'Thrust {g:.0f} g reached the {self.limit:g} g limit'
        if not 1000 <= applied <= self.max_pwm:
            return 'ESC output outside the throttle ceiling'
        if applied != self.pwm:
            if self.ack_mismatch is None:
                self.ack_mismatch = now
            if now - self.ack_mismatch > 0.75:
                return 'Mega did not confirm the requested PWM'
        else:
            self.ack_mismatch = None
        return None

    def update(self, now, g, applied):
        """Feed one fresh sample. Returns (action text, new pwm or None)."""
        self.filtered = g if self.filtered is None else 0.5 * g + 0.5 * self.filtered
        if applied != self.pwm:
            return 'Waiting for Mega PWM report', None
        if now - self.last_change < self.interval:
            return 'Settling', None
        error = self.target - self.filtered
        if error > 0 and g >= self.target:
            return 'Holding (raw thrust above target)', None
        if error < 0 and g <= self.target:
            return 'Holding (raw thrust below target)', None
        e = abs(error)
        amount = 0 if e <= 2.0 else min(self.step, max(1, round(e * 0.04)))
        if amount == 0:
            return 'Target reached, holding', None
        direction = 1 if error > 0 else -1
        new = max(1000, min(self.max_pwm, self.pwm + direction * amount))
        if new == self.pwm:
            return ('At throttle ceiling' if direction > 0 else 'At idle'), None
        self.pwm = new
        self.last_change = now
        return ('Increasing PWM' if direction > 0 else 'Reducing PWM'), new
