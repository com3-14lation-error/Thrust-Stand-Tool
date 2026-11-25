"""Pure utilities for aligning GSV-8DS six-axis output to Arduino thrust timestamps.

Measurements are NOT hardware-synchronized. Timestamps are host PC receipt times.
Unmatched / stale data must be represented as missing, not repeated without a flag.
"""
import math

AXIS_NAMES = ('Fx', 'Fy', 'Fz', 'Mx', 'My', 'Mz')
AXIS_UNITS = ('N', 'N', 'N', 'Nm', 'Nm', 'Nm')


def aligned_sixaxis(frames, target_time, *, max_delta_s=0.06, max_age_s=0.5, now=None):
    """Return first six values of nearest valid frame or None.

    frames: (pc_receipt_monotonic, channels_tuple) entries in chronological order.
    The matching limit is an *estimated PC-time* window, not an ADC-time guarantee.
    """
    if not frames or not math.isfinite(target_time):
        return None
    if now is None:
        import time
        now = time.perf_counter()
    if now - frames[-1][0] > max_age_s:
        return None
    match = min(frames, key=lambda frame: abs(frame[0]-target_time))
    if abs(match[0]-target_time) > max_delta_s or len(match[1]) < 6:
        return None
    six = tuple(float(x) for x in match[1][:6])
    return six if all(math.isfinite(x) for x in six) else None


def recent_rate_hz(frames, now, window_s=2.0):
    """Host-received frame rate, not physical ADC sampling frequency."""
    if not frames:
        return 0.0
    recent = [ts for ts, _ in frames if 0 <= now-ts <= window_s]
    if len(recent) < 2 or recent[-1] == recent[0]:
        return 0.0
    return (len(recent)-1) / (recent[-1]-recent[0])
