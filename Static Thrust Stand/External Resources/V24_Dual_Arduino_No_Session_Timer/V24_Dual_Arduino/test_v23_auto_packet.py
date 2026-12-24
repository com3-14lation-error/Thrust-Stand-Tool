"""Regression: a valid Nano DATA packet during AUTO must not call observe() or abort."""
import sys, types, time
try: import serial
except ImportError:
    serial=types.ModuleType('serial');sys.modules['serial']=serial
    tools=types.ModuleType('serial.tools');ports=types.ModuleType('serial.tools.list_ports')
    ports.comports=lambda:[];tools.list_ports=ports;serial.tools=tools
    sys.modules['serial.tools']=tools;sys.modules['serial.tools.list_ports']=ports
from thrust_rpm_gui import App
from auto_thrust import ThrustController
class Var:
    def __init__(self):self.val=None
    def set(self,x):self.val=x
    def get(self):return self.val
class DummyLink:port='COM_NANO'
a=App.__new__(App);link=DummyLink()
a.links={'nano':link};a.verified={'nano'};a.latest={};a.files={};a.t0=time.monotonic()-1
a.vars={x:Var() for x in ('nano','thrust','rpm','raw','serial_diag')}
a.hist={x:[] for x in ('nt','g','rpm')}
a.tare_ok=True;a.stop_pending=False
a.auto=ThrustController(500,1200,5,100,900)
a.auto.begin(time.monotonic());a.auto_last_sample=None
a.write=lambda *args:None
a.event=lambda *args:None
a.abort_auto=lambda reason: (_ for _ in ()).throw(AssertionError('Auto aborted: '+str(reason)))
a.packet(link,'nano','DATA,10000,-2221,0.00060,0.0059,0.0,1',time.monotonic(),'test timestamp')
assert a.auto is not None and a.latest['nano'][1]['thrust_g']==0.6
print('PASS: Nano packet parsed during AUTO without observe() exception')
