"""Pure-Python K6D40/GSV torque VERIFICATION utilities.

These helpers never write factory calibration or DAQ settings.
The GSV channel must already supply calibrated torque in N m.
"""
import math

G = 9.80665


def expected_torque_nm(mass_kg, arm_mm, direction=1):
    mass = float(mass_kg)
    arm = float(arm_mm)
    if not (math.isfinite(mass) and math.isfinite(arm) and mass > 0 and arm > 0):
        raise ValueError('Mass and perpendicular lever arm must be positive finite numbers.')
    if direction not in (-1, 1):
        raise ValueError('Direction must be +1 or -1.')
    force_n = mass * G
    torque = force_n * arm / 1000.0
    # Conservative pre-check for the 50 N / 5 Nm rated K6D40 variant.
    # This does not validate fixture stresses, cross-axis loads, or other model ratings.
    if force_n > 40.0 or torque > 4.0:
        raise ValueError('Exceeds conservative 80%-of-rating verification limits: 40 N or 4 Nm.')
    return direction * torque


def calculate_error(measured_nm, expected_nm, tolerance_percent):
    measured = float(measured_nm)
    expected = float(expected_nm)
    tolerance = float(tolerance_percent)
    if not (math.isfinite(measured) and math.isfinite(expected) and math.isfinite(tolerance)):
        raise ValueError('Measurements and tolerance must be finite.')
    if expected == 0 or not (0 < tolerance <= 100):
        raise ValueError('Expected torque must be nonzero and tolerance in (0, 100].')
    error_nm = measured - expected
    error_percent = 100.0 * error_nm / abs(expected)
    return error_nm, error_percent, abs(error_percent) <= tolerance


def average_recent_torque(frames, channel_index, sign, zero_offset_nm, now, window_s=1.5,
                          min_samples=5, max_last_age_s=0.5):
    """Average valid DAQ frames from last window in PC-receipt monotonic time.

    Returns (mean_in_Nm, sample_count, oldest_time, newest_time, stddev_nm). Each frame
    is (receipt_monotonic_seconds, tuple_of_eight_calibrated_channels).
    """
    if not (0 <= channel_index < 8 and sign in (-1, 1)):
        raise ValueError('Invalid channel/sign.')
    values = []
    for ts, channels in frames:
        if now-window_s <= ts <= now and len(channels) > channel_index:
            value = channels[channel_index]
            if math.isfinite(value):
                values.append((ts, sign*value - zero_offset_nm))
    if len(values) < min_samples:
        raise ValueError(f'Insufficient fresh DAQ samples: {len(values)} (need {min_samples}).')
    if now-values[-1][0] > max_last_age_s:
        raise ValueError('DAQ readings are stale; check connection.')
    if values[-1][0]-values[0][0] < 0.35:
        raise ValueError('Wait until at least 0.35 s of samples are available.')
    mean = sum(v for _, v in values)/len(values)
    deviation = math.sqrt(sum((v-mean)**2 for _, v in values)/len(values))
    return mean, len(values), values[0][0], values[-1][0], deviation
