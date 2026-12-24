import math
from collections import deque
from sixaxis_helpers import AXIS_NAMES, AXIS_UNITS, aligned_sixaxis, recent_rate_hz


def test_axis_order_and_units():
    assert AXIS_NAMES == ('Fx', 'Fy', 'Fz', 'Mx', 'My', 'Mz')
    assert AXIS_UNITS == ('N', 'N', 'N', 'Nm', 'Nm', 'Nm')


def test_align_closest_frame():
    frames = deque([(10.0, (1,2,3,4,5,6,7,8)), (10.01, (11,12,13,14,15,16,17,18))])
    assert aligned_sixaxis(frames, 10.009, now=10.02) == (11.,12.,13.,14.,15.,16.)


def test_reject_missing_and_stale():
    frames = [(10.0, (1,2,3,4,5,6))]
    assert aligned_sixaxis([], 10, now=10) is None
    assert aligned_sixaxis(frames, 12, now=12) is None
    assert aligned_sixaxis(frames, 10.5, now=10.51, max_delta_s=.05, max_age_s=1) is None


def test_reject_nan_channels():
    assert aligned_sixaxis([(10.0,(1,2,3,4,math.nan,6))], 10.0, now=10) is None


def test_rate_is_pc_received_not_requested():
    frames = [(i/100, (0,)*8) for i in range(200)]
    assert abs(recent_rate_hz(frames, 2.0) - 100.0) < .1
    assert recent_rate_hz([], 3) == 0
