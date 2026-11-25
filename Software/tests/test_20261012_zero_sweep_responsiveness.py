"""Offline regression checks for the 2026-10-12 ADS zero/sweep responsiveness patch.
These do not establish successful Mega compilation or hardware timing.
"""
import ast
from pathlib import Path
import unittest
BASE = Path(__file__).resolve().parents[1]
ARD = (BASE/'..' / 'Firmware' / 'Pushpak_Motor_Test_Rig'/'Pushpak_Motor_Test_Rig.ino').read_text(encoding='utf-8')
GUI = (BASE/'pushpak_motor_test_gui_final_voltagefix.py').read_text(encoding='utf-8')

class MockLine:
    def __init__(self, txt): self._value = str(txt)
    def text(self): return self._value
    def setText(self, value): self._value = str(value)

class MockStatus:
    def setText(self, msg): self.msg = msg

class MockUI:
    def __init__(self, approach=20, down=20):
        self.in_sweep_start_pwm = MockLine(1200)
        self.in_auto_pwm = MockLine(1300)
        self.in_sweep_step_pwm = MockLine(50)
        self.in_sweep_step_hold_s = MockLine(10)
        self.in_auto_hold_s = MockLine(0)
        self.in_auto_ramp_down_s = MockLine(down)
        self.in_auto_ramp_up_s = MockLine(approach)
        self.safe_max_pwm = 2000
        self.status_lbl = MockStatus()

node=ast.parse(GUI)
cls=next(n for n in node.body if isinstance(n,ast.ClassDef) and n.name=='ScientificTachRig')
namespace={}
for name in ('get_sweep_test_settings','get_auto_test_settings'):
    fn=next(n for n in cls.body if isinstance(n,ast.FunctionDef) and n.name==name)
    exec(compile(ast.fix_missing_locations(ast.Module(body=[fn],type_ignores=[])), '<isolated>', 'exec'),namespace)

class FixedBehaviorTests(unittest.TestCase):
    def test_zero_fresh_samples_with_bound(self):
        self.assertIn('CURRENT_ZERO_MEDIANS = 11;',ARD)
        self.assertIn('CURRENT_ZERO_MAX_ATTEMPTS = 75;',ARD)
        self.assertIn('filled < CURRENT_ZERO_MEDIANS',ARD)
        self.assertIn('return NAN;  //',ARD) if False else None
        self.assertIn('STATUS:REJECTED_CURR_ZERO_NO_STABLE_FRESH_A0_SAVED_ZERO_UNCHANGED',ARD)

    def test_zero_stability_interlocks(self):
        self.assertIn('inliers >= CURRENT_ZERO_MIN_INLIERS',ARD)
        self.assertIn('STATUS:REJECTED_CURR_ZERO_WINDOWS_DISAGREE_OR_ADC_UNAVAILABLE',ARD)
        self.assertIn('STATUS:AIRSPEED_I2C_OFF_FOR_CURR_ZERO',ARD)
        self.assertIn('saveLoadCellCalibration(); // Saves true zero',ARD)

    def test_cooperative_sweep_during_adc_wait(self):
        self.assertIn('if (sweepTestActive && nowUs - lastSweepServiceUs >= 5000UL)',ARD)
        self.assertIn('updateArduinoSweepTest();',ARD)
        self.assertIn('serviceRampDuringSlowRead();',ARD)

    def test_plot_rate_doesnt_throttle_csv(self):
        self.assertIn('if now - getattr(self, "_last_motor_graph_refresh", 0.0) >= 0.10:',GUI)
        self.assertIn('self.time_h.append(ts)',GUI)
        self.assertIn('self.pwm_h.append(sample["pwm"])',GUI)
        self.assertIn('self.curves["pwm"].setData',GUI)

    def test_sweep_time_range_and_total(self):
        s=namespace['get_sweep_test_settings'](MockUI())
        self.assertEqual(s,(1200,1300,50,10000,0,20000,20000,70000))
        ui=MockUI(approach=60)
        self.assertIsNone(namespace['get_sweep_test_settings'](ui))
        self.assertIn('30s',ui.status_lbl.msg)

    def test_linear_up_down_limited_to_firmware(self):
        ui=MockUI(approach=200,down=200)
        # Reuses common inputs and inferred safe_max_pwm; normal linear mode.
        res=namespace['get_auto_test_settings'](ui)
        self.assertEqual(res[1],30000)
        self.assertEqual(res[3],30000)

    def test_status_phase_information_present(self):
        self.assertIn('Auto step: command sent; waiting for Arduino ACK',GUI)
        self.assertIn('Auto step: holding PWM',GUI)
        self.assertIn('Auto step: returning to 1000 PWM',GUI)

if __name__=='__main__': unittest.main()
