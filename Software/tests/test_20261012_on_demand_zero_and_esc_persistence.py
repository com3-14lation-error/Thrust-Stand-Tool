"""Offline regression checks for on-demand zero and selected ESC input Hz retention.
Does not assert on-hardware ESC initialization, current sensor accuracy, or Arduino compilation.
"""
import ast
from pathlib import Path
import unittest
ROOT=Path(__file__).resolve().parents[1]
FW=(ROOT/'..' / 'Firmware' / 'Pushpak_Motor_Test_Rig'/'Pushpak_Motor_Test_Rig.ino').read_text(encoding='utf-8')
GUI=(ROOT/'pushpak_motor_test_gui_final_voltagefix.py').read_text(encoding='utf-8')

class SafeZeroTests(unittest.TestCase):
    def test_zero_requires_motor_disarmed_and_no_active_test(self):
        cmd=FW.split("} else if (cmd == 'c') {",1)[1].split("} else if (cmd == 'a') {",1)[0]
        for key in ('escArmed', 'currentPWM > 1000', 'autoTestActive', 'sweepTestActive',
                    'rampActive', 'externalFcLogging', 'isStopping', 'timedAction != ACTION_NONE'):
            self.assertIn(key,cmd)
        self.assertIn('REJECTED_CURR_ZERO_DISARM_AND_VERIFY_ZERO_AMPS',cmd)
    def test_airspeed_automatically_paused_before_zero_window(self):
        cmd=FW.split("} else if (cmd == 'c') {",1)[1].split("} else if (cmd == 'a') {",1)[0]
        self.assertIn('disableAirspeedBus(F("STATUS:AIRSPEED_I2C_OFF_FOR_CURR_ZERO"))',cmd)
        self.assertLess(cmd.index('disableAirspeedBus('),cmd.index('readCurrentZeroRaw()'))
        self.assertNotIn('REJECTED_CURR_ZERO_DISABLE_AIRSPEED_I2C_FIRST',cmd)
    def test_eeprom_offset_only_updated_after_two_windows_agree(self):
        cmd=FW.split("} else if (cmd == 'c') {",1)[1].split("} else if (cmd == 'a') {",1)[0]
        self.assertLess(cmd.index('REJECTED_CURR_ZERO_WINDOWS_DISAGREE'),cmd.index('currentOffset = idleNoiseOffset'))
        self.assertLess(cmd.index('currentOffset = idleNoiseOffset'),cmd.index('saveLoadCellCalibration()'))
        self.assertIn('STATUS:POWERCAL_CURRENT_ZERO_CONFIRMED',FW)
    def test_gui_button_main_and_calibration_panel(self):
        self.assertIn('ZERO CURRENT (ON DEMAND)',GUI)
        self.assertIn('1. ZERO CURRENT',GUI)
        self.assertIn('self.current_zero_pending',GUI)
        self.assertIn('STATUS:POWERCAL_CURRENT_ZERO_CONFIRMED',GUI)
        self.assertIn('ZERO CURRENT: NO VALID ZERO',GUI)
    def test_gui_requires_explicit_0a_consent(self):
        zero=GUI.split('    def zero_current(self):',1)[1].split('    def send_manual_pwm',1)[0]
        self.assertIn('Mauch current sensor must be POWERED',zero)
        self.assertIn('No clamp-meter number is needed for ZERO CURRENT',zero)
        self.assertIn('so NO current flows through its sensing path',zero)
        self.assertIn('self.is_armed',zero)
        self.assertIn('self.auto_test_running',zero)
        self.assertNotIn('self.curr_card.val_lbl.setText("0.00A")',zero)

class FrequencySettingTests(unittest.TestCase):
    def test_dedicated_esc_eeprom_record(self):
        self.assertIn('ESC_FREQ_EEPROM_ADDR = 96',FW)
        self.assertIn('ESC_FREQ_EEPROM_MAGIC',FW)
        self.assertIn('stored.inverse != (uint16_t)~stored.hz',FW)
        self.assertIn('EEPROM.put(ESC_FREQ_EEPROM_ADDR, stored)',FW)
    def test_low_pwm_and_saved_frequency_on_boot(self):
        setup=FW.split('void setup() {',1)[1].split('void loop() {',1)[0]
        self.assertIn('pwmFrequency = loadEscFrequency()',setup)
        self.assertIn('initPWM()',setup)
        self.assertIn('writePWM(ESC_DISARM_US)',setup)
        self.assertIn('STATUS:PWM_FREQ_RESTORED_',setup)
    def test_frequency_saved_only_on_user_selection(self):
        cmd=FW.split("} else if (cmd == 'f') {",1)[1].split("} else if (cmd == 'q') {",1)[0]
        self.assertIn('currentPWM > 1000',cmd)
        self.assertIn('escArmed = false',cmd)
        self.assertIn('saveEscFrequency(pwmFrequency)',cmd)
        self.assertIn('STATUS:PWM_FREQ_SAVED_NEXT_BOOT',cmd)
    def test_gui_restore_frequency_field(self):
        self.assertIn('STATUS:PWM_FREQ_RESTORED_', GUI)
        ast.parse(GUI)

if __name__=='__main__': unittest.main()
