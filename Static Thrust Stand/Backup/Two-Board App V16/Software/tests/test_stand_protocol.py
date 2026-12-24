"""The GUI understands exactly what the supplied Nano / Mega firmware prints."""
import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
import stand_protocol as proto  # noqa: E402

FW = ROOT.parent / 'Firmware'


class NanoParsing(unittest.TestCase):
    def test_calibrated_data(self):
        m = proto.parse_nano('DATA,12345,-81234,0.25000,2.4517,5400.0,2')
        self.assertEqual(m['kind'], 'data')
        self.assertAlmostEqual(m['thrust_g'], 250.0)
        self.assertEqual((m['ms'], m['raw'], m['ppr'], m['rpm']), (12345, -81234, 2, 5400.0))
        self.assertTrue(m['calibrated'])

    def test_uncalibrated_raw(self):
        m = proto.parse_nano('RAW,99,1234,0.0')
        self.assertEqual(m['kind'], 'data')
        self.assertFalse(m['calibrated'])
        self.assertNotEqual(m['thrust_g'], m['thrust_g'])   # NaN, never a made-up thrust

    def test_malformed_and_non_finite(self):
        for line in ('DATA,1,2,3', 'DATA,1,2,nan,0,0,1', 'DATA,a,2,3,4,5,6', 'RAW,1,2'):
            self.assertEqual(proto.parse_nano(line)['kind'], 'bad', line)

    def test_replies(self):
        self.assertEqual(proto.parse_nano('ACK,TARE'), {'kind': 'ack', 'what': 'TARE', 'value': ''})
        self.assertEqual(proto.parse_nano('ACK,CALG,-412345.5')['value'], '-412345.5')
        self.assertEqual(proto.parse_nano('CAL,UNCALIBRATED'), {'kind': 'cal', 'value': 'UNCALIBRATED'})
        self.assertEqual(proto.parse_nano('STATE,TARING')['state'], 'TARING')
        self.assertEqual(proto.parse_nano('ERR,HX711_NOT_READY')['reason'], 'HX711_NOT_READY')
        self.assertTrue(proto.parse_nano('INFO,NANO_THRUST_RPM_V15')['is_nano'])


class MegaParsing(unittest.TestCase):
    def test_motor_report(self):
        m = proto.parse_mega('MOTOR,5000,MANUAL,1350,50')
        self.assertEqual((m['kind'], m['state'], m['pwm'], m['freq']), ('motor', 'MANUAL', 1350, 50))

    def test_motor_out_of_range_rejected(self):
        for line in ('MOTOR,1,FLYING,1000,50', 'MOTOR,1,MANUAL,2100,50', 'MOTOR,1,MANUAL,1000,20', 'MOTOR,1,MANUAL'):
            self.assertEqual(proto.parse_mega(line)['kind'], 'bad', line)

    def test_firmware_versions(self):
        self.assertTrue(proto.parse_mega('INFO,MEGA_ESC_V16')['supported'])
        self.assertTrue(proto.parse_mega('INFO,MEGA_ESC_V15_2')['supported'])   # older, same protocol
        self.assertFalse(proto.parse_mega('INFO,MEGA_ESC_V15')['supported'])
        self.assertEqual(proto.parse_mega('STOPPED,HEARTBEAT_TIMEOUT')['reason'], 'HEARTBEAT_TIMEOUT')
        self.assertEqual(proto.parse_mega('ERR,ARM_FIRST')['reason'], 'ARM_FIRST')

    def test_board_of_detects_swapped_ports(self):
        self.assertEqual(proto.board_of('MOTOR,1,DISARMED,1000,50'), 'mega')
        self.assertEqual(proto.board_of('INFO,MEGA_ESC_V15_2'), 'mega')
        self.assertEqual(proto.board_of('DATA,1,2,0.1,1,0,1'), 'nano')
        self.assertIsNone(proto.board_of('ERR,UNKNOWN_COMMAND'))


class Commands(unittest.TestCase):
    def test_runpwm_limits(self):
        self.assertEqual(proto.cmd_runpwm(1234.4), 'RUNPWM,1234')
        for bad in (999, 2001):
            with self.assertRaises(ValueError):
                proto.cmd_runpwm(bad)

    def test_settings_commands(self):
        self.assertEqual(proto.cmd_freq(400), 'FREQ,400')
        self.assertEqual(proto.cmd_calibrate(500), 'CALG,500')
        self.assertEqual(proto.cmd_ppr(2), 'PPR,2')
        self.assertEqual(proto.cmd_rate(20), 'RATE,20')
        with self.assertRaises(ValueError):
            proto.cmd_rate(15)


@unittest.skipUnless(FW.exists(), 'external firmware not present')
class MatchesFirmware(unittest.TestCase):
    """Guard against the firmware and this module drifting apart."""

    def test_mega_constants_and_commands(self):
        fw = (FW / 'Static_Stand_Mega' / 'Static_Stand_Mega.ino').read_text(encoding='utf-8')
        self.assertIn(f'ESC_MAX_US = {proto.PWM_MAX};', fw)
        self.assertIn(f'ESC_MIN_US = {proto.PWM_MIN};', fw)
        for cmd in ('"STOP"', '"DISARM"', '"HB"', '"ID"', '"ARM"', '"ESCARM"', '"REINIT"', '"FREQ,"', '"RUNPWM,"',
                    '"GETMOTOR"'):
            self.assertIn(cmd, fw)
        for state in proto.MEGA_STATES:
            self.assertIn(f'"{state}"', fw)
        self.assertIn('HB_TIMEOUT_MS = 1500;', fw)     # Mega stops itself; our heartbeat is far faster
        self.assertIn('HB_REQUIRED_MS = 750;', fw)
        self.assertLess(proto.MEGA_HEARTBEAT_S, 0.75)
        ids = [l for l in fw.splitlines() if 'F("INFO,' in l]
        self.assertTrue(ids)
        for l in ids:
            text = l.split('F("', 1)[1].split('")', 1)[0]
            self.assertEqual(proto.board_of(text), 'mega')
            self.assertTrue(proto.parse_mega(text)['supported'], text)

    def test_nano_commands_and_lines(self):
        fw = (FW / 'Static_Stand_Nano' / 'Static_Stand_Nano.ino').read_text(encoding='utf-8')
        self.assertIn('F("INFO,NANO_THRUST_RPM_V16")', fw)
        self.assertTrue(proto.parse_nano('INFO,NANO_THRUST_RPM_V16')['is_nano'])
        for reason in proto.NANO_ERRORS:
            self.assertIn(f'F("{reason}")', fw)
        for cmd in ('"TARE"', '"CALG,"', '"GETCAL"', '"PPR,"', '"GETPPR"', '"RATE,"', '"GETRATE"'):
            self.assertIn(cmd, fw)
        self.assertIn('F("DATA,")', fw)
        self.assertIn('F("RAW,")', fw)


if __name__ == '__main__':
    unittest.main()
