from pathlib import Path
import unittest
ROOT = Path(__file__).resolve().parents[1]
FW = (ROOT/'..' / 'Firmware' / 'Pushpak_Motor_Test_Rig'/'Pushpak_Motor_Test_Rig.ino').read_text(encoding='utf-8')
GUI = (ROOT/'pushpak_motor_test_gui_final_voltagefix.py').read_text(encoding='utf-8')
class ZeroRetryTests(unittest.TestCase):
 def test_retry_invalid_adc_without_zeroing_it(self):
  z = FW.split('float readCurrentZeroRaw() {',1)[1].split('void processPower()',1)[0]
  self.assertIn('raw == Adafruit_ADS1115::INVALID_ADC',z)
  self.assertIn('reportAdcErrorThrottled();',z)
  self.assertIn('STATUS:CURR_ZERO_WAITING_FOR_STABLE_A0',z)
  self.assertIn('CURRENT_ZERO_MIN_INLIERS',z)
  self.assertIn('return NAN;',z)
 def test_no_save_before_two_confirmed_windows(self):
  z = FW.split("} else if (cmd == 'c') {",1)[1].split("} else if (cmd == 'a')",1)[0]
  self.assertLess(z.index('if (!confirmedPair)'),z.index('currentOffset = idleNoiseOffset'))
  self.assertLess(z.index('currentOffset = idleNoiseOffset'),z.index('saveLoadCellCalibration()'))
  self.assertIn('REJECTED_CURR_ZERO_DISARM_AND_VERIFY_ZERO_AMPS',z)
 def test_gui_waits_and_does_not_force_zero(self):
  zero = GUI.split('def zero_current(self):',1)[1].split('def send_manual_pwm(',1)[0]
  self.assertNotIn('self.current_card.setText("0.00")',zero)
  self.assertIn('self.send_cmd("c")',zero)
  self.assertIn('ZERO CURRENT: retrying fresh ADC readings',GUI)
if __name__=='__main__': unittest.main()
