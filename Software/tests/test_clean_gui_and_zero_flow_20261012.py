"""Offline regression checks for simplified operator UI and safe zeroing.
These static tests do not claim real Windows or Arduino hardware verification.
"""
import ast
from pathlib import Path
import unittest

ROOT = Path(__file__).resolve().parents[1]
GUI = (ROOT / 'pushpak_motor_test_gui_final_voltagefix.py').read_text(encoding='utf-8')
FW = (ROOT / '..' / 'Firmware' / 'Pushpak_Motor_Test_Rig' /
      'Pushpak_Motor_Test_Rig.ino').read_text(encoding='utf-8')

class CleanGuiTests(unittest.TestCase):
    def test_syntax(self):
        ast.parse(GUI)
    def test_seven_primary_cards_only(self):
        code = GUI.split('    def init_ui(self):',1)[1].split('        ctrl_row = QHBoxLayout()',1)[0]
        self.assertIn('self.raw_diagnostics_strip.hide()', code)
        self.assertIn('self.raw_curr_card',code)
        self.assertIn('self.raw_volt_card',code)
        self.assertIn('self.airspeed_card',code)
    def test_log_and_daq_notes_start_collapsed(self):
        self.assertIn("self.tabs.addTab(self.log_page, 'EVENT LOG')", GUI)  # log has its own page
        self.assertIn('self.daq_help_notice.hide()', GUI)
        self.assertIn("self.tabs.addTab(self.motor_advanced_panel, 'MOTOR SETUP')", GUI)
    def test_auto_step_inputs_unchanged(self):
        for token in ('self.in_sweep_start_pwm','self.in_auto_pwm','self.in_sweep_step_pwm',
                      'self.in_sweep_step_hold_s','self.in_auto_ramp_up_s',
                      'self.in_auto_ramp_down_s','self.start_auto_test'):
            self.assertIn(token,GUI)
        self.assertIn('Hold/step (s)', GUI)
        self.assertIn('Step (µs)', GUI)
    def test_zero_no_clamp_entry_and_preserves_failures(self):
        snippet=GUI.split('    def zero_current(self):',1)[1].split('    def send_manual_pwm',1)[0]
        self.assertIn('No clamp-meter number is needed',snippet)
        self.assertIn('NO current flows through its sensing path',snippet)
        self.assertIn('self.send_cmd("c")',snippet)
        self.assertNotIn('self.curr_card.val_lbl.setText("0.00A")', snippet)
        self.assertIn('REJECTED_CURR_ZERO_WINDOWS_DISAGREE_OR_ADC_UNAVAILABLE',FW)
    def test_cal_current_requires_reference(self):
        snippet=GUI.split('    def calibrate_current(self):',1)[1].split('    def apply_torque_mode',1)[0]
        self.assertIn('known_a',snippet)
        self.assertIn('bI;',snippet)
    def test_firmware_two_confirmed_windows_and_saved_zero(self):
        cmd=FW.split("} else if (cmd == 'c') {",1)[1].split("} else if (cmd == 'a') {",1)[0]
        self.assertIn('readCurrentZeroRaw()',cmd)
        self.assertIn('confirmedPair',cmd)
        self.assertLess(cmd.index('if (!confirmedPair)'), cmd.index('saveLoadCellCalibration()'))
        self.assertIn('escArmed',cmd)
        self.assertIn('currentPWM > 1000',cmd)

if __name__=='__main__': unittest.main()
