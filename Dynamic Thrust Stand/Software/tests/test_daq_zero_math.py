import math
import pytest
from daq_zero_math import compute_zero_offsets, zero_corrected

def test_zero_all_6():
    frames=[(20+i*.01, (1.0,2.0,3.0,.01,.02,.03,88,99)) for i in range(10)]
    means,std,n=compute_zero_offsets(frames,20.15)
    assert n==10
    assert means == [1.0,2.0,3.0,.01,.02,.03]
    assert zero_corrected(frames[-1][1],means) == (0.,0.,0.,0.,0.,0.)

def test_zero_only_mz_preserves_other_channels():
    frames=[(5+i*.02, (1,2,3,.1,.2,.3,7,8)) for i in range(10)]
    means,_,_=compute_zero_offsets(frames,5.22,indices=(5,))
    assert means[:5]==[0.]*5
    assert means[5]==.3
    assert zero_corrected(frames[-1][1],means)==(1.,2.,3.,.1,.2,0.)

@pytest.mark.parametrize('frames,now', [([],1), ([(1,(0,)*6)],3)])
def test_rejects_stale_and_missing(frames,now):
    with pytest.raises(ValueError):compute_zero_offsets(frames,now)

def test_rejects_nonfinite_and_too_few():
    frames=[(7+i*.01,(0,0,0,0,0,math.nan,0,0)) for i in range(10)]
    with pytest.raises(ValueError):compute_zero_offsets(frames,7.15,indices=(5,))


def test_reject_invalid_axis_selection():
    with pytest.raises(ValueError):compute_zero_offsets([(1,(0,)*6)],1.0,indices=(9,))
