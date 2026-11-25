"""No-hardware regression tests: python -m unittest discover -s tests -v"""
import ast
import csv
import io
import math
from collections import deque
from datetime import datetime
from pathlib import Path
import time
import unittest

ROOT=Path(__file__).resolve().parents[1]
import sys
sys.path.insert(0, str(ROOT))
from sixaxis_helpers import AXIS_NAMES, AXIS_UNITS, aligned_sixaxis
GUI=(ROOT/'pushpak_motor_test_gui_final_voltagefix.py').read_text(encoding='utf-8')
FW=(ROOT/'..' / 'Firmware' / 'Pushpak_Motor_Test_Rig'/'Pushpak_Motor_Test_Rig.ino').read_text(encoding='utf-8')
AST=ast.parse(GUI)
GUI_CLASS=next(x for x in AST.body if isinstance(x,ast.ClassDef) and x.name=='ScientificTachRig')
FUNCS={'is_daq_torque','daq_torque_from_frame','current_daq_torque_offset_nm','fresh_daq_sample','log_latest_sample','csv_number','extra_csv_header','extra_csv_row','filtered_daq_frame','_trim_history','_refresh_channel_labels','is_daq_thrust','daq_thrust_from_frame'}
CLASS=ast.ClassDef(name='RigBase', bases=[], keywords=[], body=[x for x in GUI_CLASS.body if isinstance(x,ast.FunctionDef) and x.name in FUNCS], decorator_list=[])
import bisect
NAMESPACE={'bisect': bisect, 'time': time, 'math':math, 'datetime':datetime, 'aligned_sixaxis':aligned_sixaxis, 'AXIS_NAMES': AXIS_NAMES, 'AXIS_UNITS': AXIS_UNITS}
exec(compile(ast.fix_missing_locations(ast.Module(body=[CLASS],type_ignores=[])),'test_extracted.py','exec'), NAMESPACE)

class Combo:
    def __init__(self,idx=0,label='100'): self.idx,self.label=idx,label
    def currentIndex(self): return self.idx
    def currentText(self): return self.label
class Check:
    def __init__(self,on=True):self.on=on
    def isChecked(self):return self.on
class Curve:
    def setData(self,x,y):self.data=(x,y)
class RigStub(NAMESPACE['RigBase']):
    def __init__(self,daq=True):
        self.torque_source_combo=Combo(int(daq))
        self.thrust_source_combo=Combo(0)  # Arduino thrust in these tests
        self.daq_thrust_channel_combo=Combo(2,'CH3 · Fz')
        self.daq_thrust_sign_combo=Combo(0,'+1')
        self.daq_rate_combo=Combo(0,'100')
        self.daq_channel_combo=Combo(5,'CH6')
        self.daq_sign_combo=Combo(0,'+1')
        self.daq_calibrated_chk=Check(True)
        self.daq_tare_offset_nm=0.0
        self.daq_tare_active=False
        self.daq_sixaxis_zero=[0.0]*6
        self.daq_sixaxis_zero_active=[False]*6
        self.daq_connected=True
        self.daq_frames=deque(maxlen=3000)
        self.daq_filter_window=10
        self.daq_filtered_frames=deque(maxlen=3000)
        self.latest_sample=dict(pwm=1200,rpm=1500,volt=24,curr=2,thrust=105,torque=.5,arduino_torque=.5,
            arduino_recv_monotonic=time.perf_counter(),thrust_sample_monotonic=time.perf_counter()-0.03,
            thrust_sequence=15,airspeed=2,raw_v=43,raw_c=21)
        self.last_data_time=time.time()
        self.last_logged_thrust_sequence=None
        self.log_index=0
        self.elapsed_start=time.perf_counter()-1
        self.sample_period_s=.02
        keys='time_h timestamp_h pwm_h rpm_h volt_h curr_h thrust_h torque_h airspeed_h adc_v_h adc_i_h refresh_h pwm_s_h rpm_s_h volt_s_h curr_s_h thrust_s_h torque_s_h airspeed_s_h thrust_seq_h thrust_fresh_h thrust_age_h torque_source_h daq_age_h daq_delta_h daq_channel_h daq_rate_h daq_tare_h daq_tare_active_h thrust_source_h sixaxis_aligned_h sixaxis_filtered_h sixaxis_filter_window_h sixaxis_gui_zero_h'.split()
        for name in keys: setattr(self,name,[])
        self.HISTORY_ATTRS=tuple(keys)
        self.MAX_HISTORY_ROWS=10**6
        self.GRAMS_PER_NEWTON=1000.0/9.80665
        self._history_trim_warned=False
        self.chart_rows={}
        self.graphs={}
        self.curves={x:Curve() for x in ['pwm','rpm','voltage','current','thrust','torque','airspeed']}

class MethodBTests(unittest.TestCase):
    def test_channel6_daq_selected_and_thrust_kept(self):
        rig=RigStub()
        rig.daq_frames.append((time.perf_counter()-.005,tuple([1,2,3,4,5,.123,7,8])))
        rig.log_latest_sample()
        self.assertAlmostEqual(rig.torque_h[0], .123)
        self.assertEqual(rig.thrust_h[0],105)
        self.assertEqual(rig.torque_source_h[0],'GSV-8DS')
        self.assertEqual(len(rig.sixaxis_aligned_h[0]), 6)
    def test_unverified_nm_never_invented(self):
        rig=RigStub();rig.daq_calibrated_chk.on=False
        self.assertTrue(math.isnan(rig.daq_torque_from_frame((time.perf_counter(),(1,2,3,4,5,.3,7,8)))))
    def test_offline_daq_no_arduino_fallback(self):
        rig=RigStub();rig.daq_connected=False
        rig.log_latest_sample()
        self.assertTrue(math.isnan(rig.torque_h[0]));self.assertEqual(rig.csv_number(rig.torque_h[0]),'')
        self.assertEqual(rig.sixaxis_aligned_h[0], ('',)*6)
    def test_stale_daq_no_false_pair(self):
        rig=RigStub();rig.daq_frames.append((time.perf_counter()-2,(1,2,3,4,5,.3,7,8)))
        rig.log_latest_sample()
        self.assertTrue(math.isnan(rig.torque_h[0]))
    def test_combined_log_keeps_original_and_filtered_torque_separate(self):
        rig=RigStub()
        ts=time.perf_counter()-.01
        rig.daq_frames.append((ts,(1,2,3,4,5,.30,7,8)))
        rig.daq_filtered_frames.append((ts,(1.0,2.0,3.0,4.0,5.0,.20)))
        rig.log_latest_sample()
        self.assertAlmostEqual(rig.torque_h[0],.30)  # original DAQ
        self.assertAlmostEqual(rig.torque_s_h[0],.20) # smoothed measurement
        self.assertAlmostEqual(rig.sixaxis_aligned_h[0][5],.30)
        self.assertAlmostEqual(rig.sixaxis_filtered_h[0][5],.20)
        self.assertEqual(rig.sixaxis_filter_window_h[0],10)
        self.assertEqual(len(rig.extra_csv_header()),len(rig.extra_csv_row(0)))

    def test_no_filtered_frame_is_not_faked(self):
        rig=RigStub()
        rig.daq_frames.append((time.perf_counter()-.01,(1,2,3,4,5,.25,7,8)))
        rig.log_latest_sample()
        self.assertAlmostEqual(rig.torque_h[0],.25)
        self.assertTrue(math.isnan(rig.torque_s_h[0]))
        self.assertEqual(rig.sixaxis_filtered_h[0],('',)*6)

    def test_arduino_source_keeps_original_value(self):
        rig=RigStub(False);rig.log_latest_sample()
        self.assertEqual(rig.torque_h[0],.5)
        self.assertEqual(rig.torque_source_h[0],'Arduino')
    def test_thrust_sequence_new_only_once(self):
        rig=RigStub();rig.daq_frames.append((time.perf_counter(),(1,2,3,4,5,.3,7,8)))
        rig.log_latest_sample();rig.log_latest_sample()
        rig.latest_sample['thrust_sequence']=16;rig.log_latest_sample()
        self.assertEqual(rig.thrust_fresh_h,[1,0,1])
    def test_gui_software_tare_applied_and_logged(self):
        rig=RigStub()
        rig.daq_tare_active=True
        rig.daq_tare_offset_nm=0.012
        rig.daq_frames.append((time.perf_counter(), (1,2,3,4,5,.512,7,8)))
        rig.log_latest_sample()
        self.assertAlmostEqual(rig.torque_h[0],.5)
        self.assertEqual(rig.daq_tare_active_h[0],1)
        self.assertAlmostEqual(rig.daq_tare_h[0],.012)
        self.assertIn('DAQ_GUI_Tare_Offset_Nm',rig.extra_csv_header())
        self.assertIn('GSV_Mz_GUIZeroOffset_Nm',rig.extra_csv_header())

    def test_device_zero_and_torque_software_tare_not_double_subtracted(self):
        rig=RigStub()
        rig.daq_sixaxis_zero[5] = 0.20
        rig.daq_sixaxis_zero_active[5] = True
        rig.daq_tare_active = True
        rig.daq_tare_offset_nm = .01
        rig.daq_frames.append((time.perf_counter(), (1,2,3,4,5,.71,7,8)))
        rig.log_latest_sample()
        self.assertAlmostEqual(rig.torque_h[0], .50)
        self.assertEqual(rig.sixaxis_aligned_h[0][5], .71)
        self.assertEqual(rig.sixaxis_gui_zero_h[0][5], .20)
        self.assertAlmostEqual(rig.daq_tare_h[0], .21)
        self.assertEqual(rig.daq_tare_active_h[0], 1)

    def test_negative_torque_sign_and_raw_zero(self):
        rig=RigStub();rig.daq_sign_combo.idx=1
        rig.daq_sixaxis_zero[5] = .1
        self.assertAlmostEqual(rig.daq_torque_from_frame((time.perf_counter(),(1,2,3,4,5,.4,7,8))),-.3)

    def test_torque_sign_selection(self):
        rig=RigStub();rig.daq_sign_combo.idx=1
        self.assertEqual(rig.daq_torque_from_frame((time.perf_counter(),(1,2,3,4,5,.3,7,8))),-.3)
    def test_csv_metadata_header_row(self):
        rig=RigStub();rig.log_latest_sample()
        self.assertEqual(len(rig.extra_csv_header()),len(rig.extra_csv_row(0)))
        self.assertIn('Thrust_Sequence',rig.extra_csv_header())
    def test_thrust_from_gsv_force_in_grams(self):
        rig=RigStub(); rig.thrust_source_combo.idx=1
        ts=time.perf_counter()-.005
        frame=(1,2,12.0,4,5,.3,7,8)          # Fz = 12.0 N
        rig.daq_frames.append((ts,frame)); rig.daq_filtered_frames.append((ts,frame))
        rig.daq_sixaxis_zero[2]=2.0          # software zero 2.0 N
        rig.log_latest_sample()
        grams=(12.0-2.0)*1000/9.80665
        self.assertAlmostEqual(rig.thrust_h[0],grams,places=3)
        self.assertAlmostEqual(rig.thrust_s_h[0],grams,places=3)
        self.assertEqual(rig.thrust_source_h[0],'GSV-8DS CH3 · Fz')
        self.assertEqual(rig.extra_csv_row(0)[0],'GSV-8DS CH3 · Fz')
    def test_gsv_thrust_sign_and_offline(self):
        rig=RigStub(); rig.thrust_source_combo.idx=1; rig.daq_thrust_sign_combo.idx=1
        ts=time.perf_counter()-.005
        rig.daq_frames.append((ts,(1,2,-5.0,4,5,.3,7,8))); rig.daq_filtered_frames.append((ts,(1,2,-5.0,4,5,.3,7,8)))
        rig.log_latest_sample()
        self.assertAlmostEqual(rig.thrust_h[0],5.0*1000/9.80665,places=3)
        off=RigStub(); off.thrust_source_combo.idx=1; off.daq_connected=False
        off.log_latest_sample()
        self.assertTrue(math.isnan(off.thrust_h[0]))   # never falls back to the Arduino value
        self.assertEqual(off.csv_number(off.thrust_h[0]),'')
    def test_arduino_thrust_still_default_path(self):
        rig=RigStub(); rig.log_latest_sample()
        self.assertEqual(rig.thrust_h[0],105); self.assertEqual(rig.thrust_source_h[0],'Arduino')
    def test_firmware_bypass_preserves_serial1(self):
        for needle in ["cmd == 'h'", 'STATUS:ARDUINO_TORQUE_DISABLED',
                       'STATUS:ARDUINO_TORQUE_ENABLED', 'sendData(Serial, true)',
                       'sendData(Serial1, false)', 'if (bypassArduinoTorque) return;',
                       'thrustSequence++']:
            self.assertIn(needle, FW)
    def test_gsv_python_api_and_rate_options(self):
        for needle in ['from gsv86lib import gsv86', 'writeDataRate(float(self.rate))',
                       "addItems(['10', '20', '50', '100', '200'])", "self.thread.send('h1' if self.is_daq_torque() else 'h0')"]:
            self.assertIn(needle,GUI)

if __name__=='__main__':unittest.main()
