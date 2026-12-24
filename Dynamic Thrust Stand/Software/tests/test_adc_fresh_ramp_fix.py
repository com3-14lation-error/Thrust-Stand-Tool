from pathlib import Path
import unittest
FW=(Path(__file__).resolve().parents[1]/'..' / 'Firmware' / 'Pushpak_Motor_Test_Rig'/'Pushpak_Motor_Test_Rig.ino').read_text(encoding='utf-8')
class ADCSampleFreshnessTests(unittest.TestCase):
    def test_fresh_conversion_with_i2c_error_detection(self):
        drv=FW.split('class Adafruit_ADS1115 {',1)[1].split('Adafruit_ADS1115 ads;',1)[0]
        self.assertIn('writeRegister(0x01, cfg)',drv)
        self.assertIn('readRegister(0x01, status)',drv)
        self.assertIn('if (status & 0x8000)',drv)
        self.assertIn('readRegister(0x00, result)',drv)
        self.assertIn('120UL',drv)
        self.assertNotIn('delayMicroseconds(3500)',drv)
        self.assertIn('INVALID_ADC',drv)
        self.assertIn('return INVALID_ADC;',drv)
    def test_ramps_use_single_fresh_conversion(self):
        process=FW.split('void processPower() {',1)[1].split('void processThrust()',1)[0]
        self.assertIn('readAdcMedian(0, 1)',process)
        self.assertIn('int voltSamples = 1',process)
        self.assertIn('if (!currentAdcOk) return;',process)
        self.assertIn('isfinite(adcVoltRaw)',process)
    def test_invalid_calibration_rejected(self):
        self.assertIn('REJECTED_POWERCAL_CURRENT_ADC_READ_FAILED',FW)
        self.assertIn('REJECTED_POWERCAL_VOLT_ADC_READ_FAILED',FW)
        self.assertIn('REJECTED_CURR_ZERO_NO_STABLE_FRESH_A0_SAVED_ZERO_UNCHANGED',FW)
    def test_math_matches_user_screenshot(self):
        self.assertAlmostEqual((5481-653.43)*.000125*83.146530,50.17,places=2)
        self.assertAlmostEqual((955-653.43)*.000125*83.146530,3.13,places=2)
if __name__=='__main__': unittest.main()
