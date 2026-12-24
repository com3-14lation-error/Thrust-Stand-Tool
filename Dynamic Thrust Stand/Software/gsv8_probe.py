"""Show ONLY new calibrated DAQ frames, no Arduino/GSVmulti while running.
Usage: py gsv8_probe.py COM4 100
"""
import sys
import time
from gsv86lib import gsv86

port = sys.argv[1] if len(sys.argv)>1 else 'COM4'
sps = float(sys.argv[2]) if len(sys.argv)>2 else 100.
dev = gsv86(port, 115200)
count = 0
try:
    dev.writeDataRate(sps)
    dev.StartTransmission()
    t0 = time.perf_counter()
    while time.perf_counter()-t0 < 10:
        batch = dev.ReadMultiple(max_count=512)
        if not batch:
            time.sleep(.01)
            continue
        count += len(batch)
        for _ts, channels, overrange, axis_error in batch[:2]:
            print('Received:', [channels.get(f'channel{i}') for i in range(6)],
                  'Overload:', overrange, '6-axis error:', axis_error)
        time.sleep(.01)
    elapsed=time.perf_counter()-t0
    print(f'New frames={count}, elapsed={elapsed:.2f}s, mean={count/elapsed:.1f} frames/s')
finally:
    try: dev.StopTransmission()
    finally:
        close=getattr(dev,'close',None)
        if callable(close):close()
