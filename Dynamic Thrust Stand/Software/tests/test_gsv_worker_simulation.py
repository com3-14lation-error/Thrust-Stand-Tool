"""End-to-end producer test using a simulated manufacturer's GSV buffer API.
No physical DAQ or Qt is needed. No 'ReadValue' method is implemented in fake.
"""
import ast
import csv
from datetime import datetime
import math
from pathlib import Path
import sys
import time
import types
from daq_display_filter import SixAxisMovingAverage, ALLOWED_FILTER_WINDOWS


def test_only_fresh_buffered_frames_and_cleanup(tmp_path, monkeypatch):
    source = (Path(__file__).resolve().parents[1] / 'pushpak_motor_test_gui_final_voltagefix.py').read_text(encoding='utf-8')
    tree = ast.parse(source)
    worker_class = next(node for node in tree.body
                        if isinstance(node, ast.ClassDef) and node.name == 'GSVDAQThread')
    code = compile(ast.Module(body=[worker_class], type_ignores=[]), '<isolated-GSVDAQThread>', 'exec')

    class FakeSignal:
        def __init__(self): self.messages=[]
        def emit(self, data): self.messages.append(data)
    class FakeQThread:
        def __init__(self):pass
        def msleep(self, n):pass
        def wait(self, n):return True
    fake_workers=[]
    class FakeGSV:
        def __init__(self, port, baud):
            assert (port, baud) == ('COM4', 115200)
            self.calls=0
            self.finished=False
            fake_workers.append(self)
        def writeDataRate(self, rate):assert rate==100.0
        def StartTransmission(self):pass
        def ReadMultiple(self, max_count):
            assert max_count==512
            self.calls+=1
            if self.calls==4:
                worker.running=False
            timestamp=datetime.now().strftime('%Y-%m-%d %H:%M:%S.%f')[:-3]
            return [[timestamp,{f'channel{i}':float(self.calls+i) for i in range(6)},False,False]]
        def StopTransmission(self):self.finished=True
        def close(self):self.closed=True
        def GetSerialError(self):return None
    monkeypatch.setitem(sys.modules,'gsv86lib',types.SimpleNamespace(gsv86=FakeGSV))
    namespace={'__name__':'testing','__file__':str(tmp_path/'main.py'),
               'QThread':FakeQThread,'pyqtSignal':lambda t: FakeSignal(),
               'Path':Path,'datetime':datetime,'time':time,'csv':csv,'math':math,
               'SixAxisMovingAverage':SixAxisMovingAverage, 'ALLOWED_FILTER_WINDOWS':ALLOWED_FILTER_WINDOWS}
    exec(code,namespace)
    # static class signals are sufficient for this single worker in isolation
    worker=namespace['GSVDAQThread']('COM4',115200,100)
    worker.run()
    assert len(worker.frame_signal.messages)==4
    assert all(len(m)==1 for m in worker.frame_signal.messages)
    assert [batch[0][1][0] for batch in worker.frame_signal.messages]==[1.0,2.0,3.0,4.0]
    assert fake_workers[0].finished and fake_workers[0].closed
    csv_files=list((tmp_path/'daq_logs').glob('gsv8_*.csv'))
    assert len(csv_files)==1
    with csv_files[0].open(newline='') as f:
        rows=list(csv.DictReader(f))
    assert len(rows)==4
    assert [r['CH1'] for r in rows]==['1.0','2.0','3.0','4.0']
    assert [float(r['Filtered_Fx']) for r in rows]==[1,1.5,2,2.5]
    assert [r['Filter_Window_Fresh_Frames'] for r in rows]==['10']*4
