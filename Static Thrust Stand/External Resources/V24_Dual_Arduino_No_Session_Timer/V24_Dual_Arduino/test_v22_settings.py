"""Headless smoke tests of persistent emergency limit UI methods."""
import tempfile, json, math, sys, types
# Minimal stub for importing the GUI in a test environment without pyserial.
try:
 import serial
except ImportError:
 serial=types.ModuleType("serial");sys.modules["serial"]=serial
 tools=types.ModuleType("serial.tools");ports=types.ModuleType("serial.tools.list_ports")
 ports.comports=lambda:[];tools.list_ports=ports;serial.tools=tools
 sys.modules["serial.tools"]=tools;sys.modules["serial.tools.list_ports"]=ports
from pathlib import Path
from unittest.mock import patch
from thrust_rpm_gui import App

class FakeEntry:
    def __init__(self):self.s=''
    def get(self):return self.s
    def delete(self,*args):self.s=''
    def insert(self,*args):self.s=str(args[-1])
class FakeVar:
    def __init__(self):self.s=''
    def set(self,s):self.s=s

with tempfile.TemporaryDirectory() as tmp:
    a=App.__new__(App)
    a.auto=None;a.limit_entry=FakeEntry();a.limit_status=FakeVar();a.event=lambda *args:None
    a.safety_config_path=lambda: Path(tmp)/'SAFETY_SETUP.json'
    assert a.stored_emergency_limit() is None
    a.limit_entry.insert(0,'900')
    with patch('thrust_rpm_gui.messagebox.askyesno',return_value=True):
        a.save_emergency_limit()
    assert a.emergency_limit()==900
    assert json.loads(a.safety_config_path().read_text())['max_verified_thrust_g']==900
    b=App.__new__(App);b.safety_config_path=a.safety_config_path
    b.limit_entry=FakeEntry();b.limit_status=FakeVar()
    b.load_emergency_limit_ui()
    assert b.emergency_limit()==900
    b.limit_entry.insert(0,'1000')
    try:b.emergency_limit();assert False,'unsaved edit accepted'
    except ValueError as e:assert 'unsaved' in str(e).lower()
    with patch('thrust_rpm_gui.messagebox.askyesno',return_value=False):
        a.limit_entry.delete(0,'end');a.limit_entry.insert(0,'1234');a.save_emergency_limit()
    assert a.stored_emergency_limit()==900
print('PASS: save, persist, reload, reject unsaved changes, cancel save')
