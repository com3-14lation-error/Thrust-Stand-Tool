"""Regression tests for optional PC-only six-axis noise smoothing."""
import math
import pytest
from daq_display_filter import SixAxisMovingAverage, ALLOWED_FILTER_WINDOWS


def test_allowed_windows():
    assert ALLOWED_FILTER_WINDOWS == (1, 5, 10, 20)
    with pytest.raises(ValueError):
        SixAxisMovingAverage(3)


def test_off_returns_original_unmodified():
    f = SixAxisMovingAverage(1)
    raw = (1.234567, -2.0, 3.0, .125, -.375, 4.0, 999.0, 888.0)
    assert f.push(raw) == raw[:6]
    assert f.sample_count == 1


def test_means_rolling_window_only_last_n_fresh_frames():
    f = SixAxisMovingAverage(5)
    for i in range(1, 6):
        result = f.push((i,)*6)
    assert result == (3.,)*6
    assert f.push((6,)*6) == (4.,)*6
    assert f.sample_count == 5


def test_each_axis_averaged_independently():
    f = SixAxisMovingAverage(5)
    f.push((0.,1.,2.,3.,4.,5.))
    assert f.push((10.,11.,12.,13.,14.,15.)) == (5.,6.,7.,8.,9.,10.)


def test_changing_filter_clears_old_history():
    f = SixAxisMovingAverage(10)
    for _ in range(10):
        f.push((100.,)*6)
    f.set_window(1)
    assert f.sample_count == 0
    assert f.push((1.,)*6) == (1.,)*6
    f.set_window(20)
    assert f.push((2.,)*6) == (2.,)*6


def test_nan_and_bad_channel_count_do_not_pollute():
    f = SixAxisMovingAverage(5)
    assert f.push((1.,)*6) == (1.,)*6
    with pytest.raises(ValueError):
        f.push((math.nan,)*6)
    with pytest.raises(ValueError):
        f.push((math.inf,)*6)
    with pytest.raises(ValueError):
        f.push((1.,)*5)
    assert f.sample_count == 1
    assert f.push((3.,)*6) == (2.,)*6
