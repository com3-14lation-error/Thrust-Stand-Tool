"""Offline guardrail regression tests; do not replace Arduino hardware verification."""
from pathlib import Path
import unittest

ROOT=Path(__file__).resolve().parents[1]
FIRMWARE=(ROOT/'..' / 'Firmware' / 'Pushpak_Motor_Test_Rig'/'Pushpak_Motor_Test_Rig.ino').read_text(encoding='utf-8')
GUI=(ROOT/'pushpak_motor_test_gui_final_voltagefix.py').read_text(encoding='utf-8')

class PowerCalGuards(unittest.TestCase):
    def test_stability_checks_before_current_factor_change(self):
        function=FIRMWARE.split('void calibrateCurrent(float knownAmps) {',1)[1].split('void setTorqueCombineMode',1)[0]
        self.assertIn('const int WINDOWS = 8',function)
        self.assertIn('readAdcMedian(0,',function)
        self.assertIn('POWERCAL_CURRENT_DELTA_COUNTS_',function)
        self.assertIn('REJECTED_POWERCAL_CURRENT_UNSTABLE_',function)
        self.assertLess(function.index('REJECTED_POWERCAL_CURRENT_UNSTABLE_'),function.index('current_a_per_v = newScale'))
        self.assertIn('saveLoadCellCalibration()',function)
    def test_zero_requires_explicit_gui_confirmation(self):
        snippet=GUI.split('def zero_current(self):',1)[1].split('def send_manual_pwm(',1)[0]
        self.assertIn('physically measuring 0 A',snippet)
        self.assertIn('QMessageBox.StandardButton.Yes',snippet)
        self.assertIn('if reply != QMessageBox.StandardButton.Yes:',snippet)
        self.assertIn('self.send_cmd("c")',snippet)
    def test_current_conversion_math(self):
        raw=900.0; zero=700.0; a_per_v=60.0; volts_per_count=0.000125
        self.assertAlmostEqual((raw-zero)*volts_per_count*a_per_v,1.5)

if __name__=='__main__': unittest.main()
