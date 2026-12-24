"""GUI-only software tare for six-axis GSV-8DS outputs.

The DAQ applies its stored sensor-specific matrix. This module never writes to
the GSV device, modifies the factory calibration, or performs a second matrix.
"""
import math
import statistics


def compute_zero_offsets(frames, now, *, indices=tuple(range(6)),
                         window_s=1.5, min_samples=5, max_last_age_s=0.5):
    """Return (six means, six sample standard deviations, frame count).

    Sample timestamps are PC receipt times, not hardware ADC timestamps.
    Values are expected in CH1–CH6 device output order.
    Only requested indices are calculated; others remain zero in returned arrays.
    """
    indices = tuple(indices)
    if not indices or any(i < 0 or i > 5 for i in indices):
        raise ValueError('Choose one or more of Fx, Fy, Fz, Mx, My, Mz')
    if not frames or now - frames[-1][0] > max_last_age_s:
        raise ValueError('DAQ is stale: reconnect and wait for fresh measurements')
    recent = [vals for ts, vals in frames if 0 <= now-ts <= window_s
              and len(vals) >= 6 and all(math.isfinite(float(vals[i])) for i in indices)]
    if len(recent) < min_samples:
        raise ValueError(f'Need {min_samples} fresh DAQ frames in the last {window_s:g} s')
    mean, std = [0.0]*6, [0.0]*6
    for i in indices:
        axis = [float(vals[i]) for vals in recent]
        mean[i] = statistics.fmean(axis)
        std[i] = statistics.stdev(axis) if len(axis) >= 2 else 0.0
    return mean, std, len(recent)


def zero_corrected(values, offsets):
    """Subtract GUI-only offsets; does not modify device-provided values."""
    if len(values) < 6 or len(offsets) != 6:
        raise ValueError('Expected six axis values and six GUI offsets')
    return tuple(float(values[i])-float(offsets[i]) for i in range(6))
