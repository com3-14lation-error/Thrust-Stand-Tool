import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
FW = (ROOT/'..' / 'Firmware' / 'Pushpak_Motor_Test_Rig'/'Pushpak_Motor_Test_Rig.ino').read_text(encoding='utf-8')
GUI = (ROOT/'pushpak_motor_test_gui_final_voltagefix.py').read_text(encoding='utf-8')

class AirspeedI2CIsolationRegression(unittest.TestCase):
    def test_defaults_to_no_airspeed_transactions(self):
        self.assertIn('bool airspeedI2cEnabled = false;', FW)
        self.assertIn('if (!airspeedI2cEnabled) { airspeedHealthy = false; return; }', FW)
        self.assertIn('STATUS:AIRSPEED_I2C_OFF_ENABLE_FROM_GUI_AFTER_ADC_CHECK', FW)

    def test_checked_four_byte_read_and_status_bits(self):
        self.assertIn('received != 4 || Wire.available() < 4', FW)
        self.assertIn('const uint8_t sensorStatus = b1 >> 6;', FW)
        self.assertIn('if (sensorStatus != 0)', FW)
        self.assertIn('AIRSPEED_I2C_FAILED_DISABLED_CHECK_BUS', FW)

    def test_disable_airspeed_when_ads_becomes_unreliable(self):
        self.assertIn('AIRSPEED_DISABLED_ADC_FAULT_CHECK_BUS', FW)
        self.assertIn('AIRSPEED_DISABLED_CURRENT_RAW_STEP_VERIFY_GND_PSU', FW)
        self.assertIn('CURRENT_ADC_UNTRUSTED_RESTART_AFTER_FIX', FW)
        self.assertIn('REJECTED_CURRENT_ADC_UNTRUSTED_FIX_BUS_RESTART', FW)

    def test_cmd_only_enables_airspeed_while_motor_disarmed(self):
        self.assertIn("cmd == 'i'", FW)
        self.assertIn('escArmed || currentPWM > 1000 || rampActive', FW)
        self.assertIn('STATUS:REJECTED_AIRSPEED_ENABLE_MOTOR_MUST_BE_DISARMED', FW)
        self.assertIn("cmd == 'h' || cmd == 'i'", FW)

    def test_airspeed_tare_only_when_fresh_and_valid(self):
        self.assertIn('if (airspeedI2cEnabled && airspeedHealthy)', FW)
        self.assertIn('if (good < AIRSPEED_TARE_MIN_GOOD)', FW)

    def test_airspeed_only_tare_command(self):
        cmd = FW.split("} else if (cmd == 'd') {", 1)[1].split("} else if (cmd == 'c') {", 1)[0]
        self.assertIn('currentPWM > 1000', cmd)
        self.assertIn('!airspeedI2cEnabled || !airspeedHealthy', cmd)
        self.assertNotIn('thrust_scale.tare', cmd)
        self.assertIn("cmd == 'i' || cmd == 'd'", FW)
        body = FW.split('bool tareAirspeed() {', 1)[1].split('void updateSensors() {', 1)[0]
        # the offset changes only after every acceptance check has passed
        self.assertLess(body.index('AIRSPEED_TARE_MAX_SPREAD'), body.index('pressure_offset = average;'))
        self.assertLess(body.index('AIRSPEED_TARE_MAX_DEVIATION'), body.index('pressure_offset = average;'))
        self.assertIn("self.send_cmd('d')", GUI)

    def test_telemetry_has_sensor_validity_bit(self):
        self.assertIn('(airspeedFresh ? 4 : 0)', FW)
        self.assertIn('AIRSPEED_FRESH_MAX_MS', FW)
        self.assertIn('bool airspeedFresh =', FW)

    def test_gui_displays_missing_as_unavailable(self):
        self.assertIn("'i0' if self.airspeed_bus_enabled else 'i1'", GUI)
        self.assertIn("airspeed = float('nan')", GUI)
        self.assertIn('"-- m/s"', GUI)
        self.assertIn('ENABLE AIRSPEED I2C (MOTOR DISARMED)', GUI)

    def test_preserves_motor_and_daq(self):
        for term in ['updateMotor()', 'processThrust()', 'readAdcMedian(0, 1)',
                     'Wire.setClock(100000UL)', 'POWER', 'CURRENT_DEADBAND_A']:
            self.assertIn(term, FW if term != 'POWER' else FW + GUI)
        self.assertIn('class GSVDAQThread', GUI)
        self.assertIn('dynamic_capture', GUI)

if __name__ == '__main__':
    unittest.main()
