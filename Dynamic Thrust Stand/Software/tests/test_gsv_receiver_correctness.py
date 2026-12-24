import ast
import math
from pathlib import Path
import time
from datetime import datetime, timedelta

from gsv_frame_decoder import decode_gsv_buffer_frame


def make_frame(channels=6, overload=False, sixaxis_error=False, age_ms=20):
    timestamp = (datetime.now()-timedelta(milliseconds=age_ms)).strftime('%Y-%m-%d %H:%M:%S.%f')[:-3]
    return [timestamp, {f'channel{i}': i + 0.125 for i in range(channels)}, overload, sixaxis_error]


def test_decodes_all_six_channels_and_absent_7_8():
    tmono, twall = time.perf_counter(), time.time()
    result = decode_gsv_buffer_frame(make_frame(), tmono, twall)
    assert result is not None
    ts, iso, values, overload, axis_error = result
    assert abs((tmono-ts)-.02) < .05
    assert len(values) == 8
    assert values[:6] == tuple(i + .125 for i in range(6))
    assert math.isnan(values[6]) and math.isnan(values[7])
    assert not overload and not axis_error


def test_detects_both_invalid_flags():
    res = decode_gsv_buffer_frame(make_frame(overload=True, sixaxis_error=True), time.perf_counter(), time.time())
    assert res[-2:] == (True, True)


def test_rejects_missing_mandatory_axes():
    assert decode_gsv_buffer_frame(make_frame(channels=5), time.perf_counter(), time.time()) is None


def test_rejects_bad_payload():
    assert decode_gsv_buffer_frame(('2026-01-01', None, False, False), 2.0, 1.0) is None


def test_new_receiver_uses_buffer_queue_not_cached_readvalue():
    path = Path(__file__).resolve().parents[1] / 'pushpak_motor_test_gui_final_voltagefix.py'
    source = path.read_text(encoding='utf-8')
    tree = ast.parse(source)
    klass = next(x for x in tree.body if isinstance(x, ast.ClassDef) and x.name == 'GSVDAQThread')
    run = next(x for x in klass.body if isinstance(x, ast.FunctionDef) and x.name == 'run')
    methods = {n.func.attr for n in ast.walk(run) if isinstance(n, ast.Call) and isinstance(n.func, ast.Attribute)}
    assert 'ReadValue' not in methods
    assert 'ReadMultiple' in methods
    assert 'GetSerialError' not in methods  # invoked with a safe getattr() fallback
