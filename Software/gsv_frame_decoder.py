"""Decode ONLY newly buffered ME-Systeme gsv86lib ReadMultiple() frames.

The returned timestamp is created inside the library on the host as the
measurement frame is decoded. It is NOT an ADC timestamp. Conversion to an
approximate monotonic host time enables display and cross-device alignment.
"""
from datetime import datetime
import math


def decode_gsv_buffer_frame(frame, receive_monotonic_s, receive_epoch_s):
    """Return (monotonic_s, host_time_iso, 8 values, overload, axis_error).

    Expected manufacturer frame: [host_timestamp_string, {'channel0': v, ...},
                                  inputOverload, sixAxisError]
    Requires channels 0..5 (Fx,Fy,Fz,Mx,My,Mz in the confirmed configuration).
    Absent channels 6..7 become NaN, not reused values.
    """
    if not isinstance(frame, (list, tuple)) or len(frame) < 4:
        return None
    date_string, fields, overload, axis_error = frame[:4]
    if not isinstance(fields, dict):
        return None
    vals = []
    for i in range(8):
        raw = fields.get(f'channel{i}', float('nan'))
        try:
            number = float(raw)
        except (TypeError, ValueError):
            number = float('nan')
        vals.append(number)
    if not all(math.isfinite(v) for v in vals[:6]):
        return None
    # The library produces datetime.now() during parsing, at millisecond
    # precision. Map it to perf_counter() using an approximately simultaneous
    # wallclock/perf_counter snapshot. Fall back when date isn't plausible.
    receive_stamp = datetime.now().astimezone().isoformat(timespec='milliseconds')
    capture_monotonic = float(receive_monotonic_s)
    if isinstance(date_string, str):
        try:
            dt = datetime.fromisoformat(date_string)
            capture_epoch = dt.timestamp()
            delta_s = capture_epoch - receive_epoch_s
            if -3.0 <= delta_s <= 0.1:
                capture_monotonic = receive_monotonic_s + delta_s
                receive_stamp = dt.astimezone().isoformat(timespec='milliseconds')
        except (ValueError, OverflowError, OSError):
            pass
    return capture_monotonic, receive_stamp, tuple(vals), bool(overload), bool(axis_error)
