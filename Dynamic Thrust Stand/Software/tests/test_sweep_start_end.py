"""Offline contract checks for the explicit-start PWM step sweep."""
import ast
from pathlib import Path
import unittest

BASE = Path(__file__).resolve().parents[1]
GUI = (BASE / 'pushpak_motor_test_gui_final_voltagefix.py').read_text(encoding='utf-8')
ARD = (BASE / '..' / 'Firmware' / 'Pushpak_Motor_Test_Rig' /
       'Pushpak_Motor_Test_Rig.ino').read_text(encoding='utf-8')

class FakeLineEdit:
    def __init__(self, value): self.value = str(value)
    def text(self): return self.value
    def setText(self, value): self.value = str(value)

class FakeStatus:
    def setText(self, text): self.text = text

class FakeUI:
    def __init__(self, start=1200, end=1300, step=50, step_hold=10, extra_top=0,
                 down=20, approach=20):
        self.in_sweep_start_pwm = FakeLineEdit(start)
        self.in_auto_pwm = FakeLineEdit(end)
        self.in_sweep_step_pwm = FakeLineEdit(step)
        self.in_sweep_step_hold_s = FakeLineEdit(step_hold)
        self.in_auto_hold_s = FakeLineEdit(extra_top)
        self.in_auto_ramp_down_s = FakeLineEdit(down)
        self.in_auto_ramp_up_s = FakeLineEdit(approach)
        self.safe_max_pwm = 2000
        self.status_lbl = FakeStatus()

# Compile ONLY the sweep-settings function, avoiding PyQt in this environment.
module = ast.parse(GUI)
clss = next(n for n in module.body if isinstance(n, ast.ClassDef) and n.name == 'ScientificTachRig')
func = next(n for n in clss.body if isinstance(n, ast.FunctionDef) and n.name == 'get_sweep_test_settings')
namespace = {}
exec(compile(ast.fix_missing_locations(ast.Module(body=[func],type_ignores=[])), '<isolated GUI settings>', 'exec'), namespace)
get_settings = namespace['get_sweep_test_settings']

class SweepTests(unittest.TestCase):
    def test_user_example(self):
        s = get_settings(FakeUI())
        self.assertEqual(s, (1200, 1300, 50, 10000, 0, 20000, 20000, 70000))
    def test_partial_final_increment(self):
        s = get_settings(FakeUI(start=1200,end=1325))
        self.assertEqual(s[-1], 80000)  # 1200,1250,1300,1325; four holds
    def test_equal_start_end_holds_once(self):
        s = get_settings(FakeUI(start=1200,end=1200))
        self.assertEqual(s[-1], 50000)
    def test_reject_start_after_end(self):
        ui = FakeUI(start=1400,end=1300)
        self.assertIsNone(get_settings(ui))
        self.assertIn('START PWM', ui.status_lbl.text)
    def test_reject_excess_target(self):
        self.assertIsNone(get_settings(FakeUI(end=2200)))
    def test_reject_invalid_step(self):
        self.assertIsNone(get_settings(FakeUI(step=0)))
    def test_reject_invalid_time(self):
        self.assertIsNone(get_settings(FakeUI(step_hold=0)))
    def test_command_transport_allowlist_and_interlocks(self):
        self.assertIn("} else if (cmd == 'W') {", ARD)
        self.assertIn("cmd == 'w' || cmd == 'W' || cmd == 'p'", ARD)
        self.assertIn("cmd == 'w' || cmd == 'W' || cmd == 'c'", ARD)
        self.assertIn("cmd == 'w' || cmd == 'W' || cmd == 'm'", ARD)
        self.assertIn("STATUS:REJECTED_SWEEP_RANGE_START_FROM_IDLE", ARD)
        self.assertIn("STATUS:REJECTED_ARM_FIRST", ARD)
    def test_range_hold_includes_end_point(self):
        self.assertIn('if (sweepRangeMode && now - sweepPhaseStartMs < sweepStepHoldMs) return;', ARD)
        self.assertIn('sweepTestPhase = 3; // approach/start ramp', ARD)
        self.assertIn('STATUS:AUTO_TEST_ARDUINO_START_SWEEP_RANGE', ARD)
    def test_gui_ack_extended_and_first_step(self):
        self.assertIn('QTimer.singleShot(5000, lambda: self.check_auto_test_started(run_id))', GUI)
        self.assertIn('"STATUS:SWEEP_STEP_PWM_" in msg', GUI)
        self.assertIn('command = (f"W{start_pwm};{target_pwm};{step_pwm};{step_hold_ms};"', GUI)

if __name__ == '__main__': unittest.main()
