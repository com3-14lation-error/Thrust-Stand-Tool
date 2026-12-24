from pathlib import Path
import unittest
P = Path(__file__).resolve().parents[1]
FW = (P/'..' / 'Firmware' / 'Pushpak_Motor_Test_Rig'/'Pushpak_Motor_Test_Rig.ino').read_text(encoding='utf-8')
GUI = (P/'pushpak_motor_test_gui_final_voltagefix.py').read_text(encoding='utf-8')
class PowerRecoveryTests(unittest.TestCase):
    def test_channel_is_verified_ready_and_retried(self):
        driver=FW.split('class Adafruit_ADS1115 {')[1].split('Adafruit_ADS1115 ads;')[0]
        self.assertIn('for (uint8_t attempt = 0; attempt < 3; ++attempt)',driver)
        self.assertIn('(status & cfgMask) != (cfg & cfgMask)',driver)
        self.assertIn('if (status & 0x8000)', driver)
        self.assertIn('return (int16_t)result', driver)
    def test_true_zero_is_shorter_and_stability_checked(self):
        self.assertIn('const int CURRENT_ZERO_MEDIANS = 11;',FW)
        self.assertIn('CURRENT_ZERO_MAX_ATTEMPTS = 75;',FW)
        zero=FW.split('float readCurrentZeroRaw() {')[1].split('void processPower()',1)[0]
        self.assertNotIn('readAdcMedian(0)',zero)
        self.assertIn('ads.readADC_SingleEnded(0)',zero)
        self.assertIn('STATUS:CURR_ZERO_WAITING_FOR_STABLE_A0',zero)
        self.assertIn('REJECTED_CURR_ZERO_WINDOWS_DISAGREE',FW)
        self.assertIn('saveLoadCellCalibration()',FW)
    def test_optional_adc_health_in_usb_telemetry(self):
        data=FW.split('void sendData(Stream &port, bool usbFreshness) {',1)[1].split('void sendCalibrationData',1)[0]
        self.assertIn('adcCurrentHealthy ? 1 : 0',data)
        self.assertIn('adcVoltageHealthy ? 2 : 0',data)
        self.assertIn('port.print(thrustSequence)',data)
    def test_gui_no_false_zero_and_marks_invalid_data(self):
        zero=GUI.split('    def zero_current(self):')[1].split('    def send_manual_pwm',1)[0]
        self.assertNotIn('self.curr_card.val_lbl.setText("0.00A")',zero)
        self.assertIn('requires two agreeing stable A0 windows',zero)
        self.assertIn('adc_flags =',GUI)
        self.assertIn('if current_ok else "-- A"',GUI)
        self.assertIn('if voltage_ok else "-- V"',GUI)
        self.assertIn('"curr": self.display_curr if current_ok else float("nan")',GUI)
        self.assertIn('AUTO TEST BLOCKED - VOLTAGE/CURRENT ADC INVALID',GUI)
if __name__ == '__main__': unittest.main()
