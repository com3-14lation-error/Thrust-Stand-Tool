from pathlib import Path
import unittest
FW=(Path(__file__).resolve().parents[1]/'..' / 'Firmware' / 'Pushpak_Motor_Test_Rig'/'Pushpak_Motor_Test_Rig.ino').read_text(encoding='utf-8')
class ZeroPersistenceTests(unittest.TestCase):
 def test_old_v2_and_new_v3_supported(self):
  self.assertIn('CALDATA_MAGIC_V2',FW)
  self.assertIn('CALDATA_MAGIC_V3',FW)
  self.assertIn('CAL_EEPROM_V2_UPGRADED_V3_ZERO_REQUIRED',FW)
 def test_current_zero_confirmation_persisted(self):
  chunk=FW.split('void saveLoadCellCalibration() {',1)[1].split('void loadLoadCellCalibration()',1)[0]
  self.assertIn('data.currentZeroValid = currentZeroConfirmed ? 1 : 0',chunk)
  self.assertIn('data.currentZeroRaw = currentOffset',chunk)
  chunk2=FW.split("} else if (cmd == 'c') {",1)[1].split("} else if (cmd == 'a')",1)[0]
  self.assertIn('currentZeroConfirmed = true',chunk2)
  self.assertIn('saveLoadCellCalibration()',chunk2)
 def test_unzeroed_current_calibration_rejected(self):
  chunk=FW.split('void calibrateCurrent(float knownAmps) {',1)[1].split('void setTorqueCombineMode',1)[0]
  self.assertIn('if (!currentZeroConfirmed)',chunk)
if __name__=='__main__': unittest.main()
