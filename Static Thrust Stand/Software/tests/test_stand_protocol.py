"""The GUI understands exactly what the single-Mega firmware (Static_Stand_Mega_Combined) prints."""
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
        self.assertTrue(proto.parse_mega('INFO,STATIC_STAND_MEGA_V18')['supported'])
        for old in ('INFO,MEGA_ESC_V16', 'INFO,MEGA_ESC_V15_2', 'INFO,NANO_THRUST_RPM_V16'):
            m = proto.parse_mega(old)
            self.assertFalse(m['supported'], old)
            self.assertTrue(m['problem'], old)
        self.assertEqual(proto.parse_mega('STOPPED,HEARTBEAT_TIMEOUT')['reason'], 'HEARTBEAT_TIMEOUT')
        self.assertEqual(proto.parse_mega('ERR,ARM_FIRST')['reason'], 'ARM_FIRST')

    def test_motor_frequency_up_to_400(self):
        self.assertEqual(proto.parse_mega('MOTOR,1,DISARMED,1000,400')['kind'], 'motor')
        self.assertEqual(proto.parse_mega('MOTOR,1,DISARMED,1000,490')['kind'], 'bad')


class SingleBoardLines(unittest.TestCase):
    def test_aux(self):
        m = proto.parse_nano('AUX,1234,4521.3,4498.0,16.512,23.401,386.40,4.912')
        self.assertEqual(m['kind'], 'aux')
        self.assertEqual((m['ms'], m['rpm'], m['rpm2']), (1234, 4521.3, 4498.0))
        self.assertAlmostEqual(m['watts'], 386.40)
        self.assertAlmostEqual(m['vcc'], 4.912)
        for bad in ('AUX,1,2,3', 'AUX,1,0,0,nan,0,0,5'):
            self.assertEqual(proto.parse_nano(bad)['kind'], 'bad', bad)

    def test_pwrcal_and_ppr2(self):
        m = proto.parse_nano('PWRCAL,15.70000,52.40000,0.50120')
        self.assertEqual((m['kind'], m['vmult'], m['ampv'], m['aofs']), ('pwrcal', 15.7, 52.4, 0.5012))
        self.assertEqual(proto.parse_nano('PPR2,7'), {'kind': 'ppr2', 'value': '7'})

    def test_routing(self):
        cases = {'INFO,STATIC_STAND_MEGA_V18': 'id', 'MOTOR,1,DISARMED,1000,50': 'motor',
                 'STATUS,BOOT_ESC_SIGNAL_OFF_UNTIL_ARM': 'motor', 'STOPPED,USER': 'motor',
                 'DATA,1,2,0.1,1,0,1': 'measure', 'RAW,1,2,0': 'measure', 'AUX,1,0,0,0,0,0,5': 'measure',
                 'STATE,TARING': 'measure', 'ACK,TARE': 'measure', 'ACK,PPR2,7': 'measure',
                 'ACK,IZERO,0.5': 'power', 'ACK,VMULT,15.7': 'power', 'PWRCAL,1,1,0': 'measure',
                 'ERR,ARM_FIRST': 'motor', 'ERR,HX711_NOT_READY': 'measure', 'ERR,INVALID_AMPV': 'power',
                 'ERR,UNKNOWN_COMMAND': 'other'}
        for line, where in cases.items():
            self.assertEqual(proto.route(line), where, line)


class Commands(unittest.TestCase):
    def test_runpwm_limits(self):
        self.assertEqual(proto.cmd_runpwm(1234.4), 'RUNPWM,1234')
        for bad in (999, 2001):
            with self.assertRaises(ValueError):
                proto.cmd_runpwm(bad)

    def test_settings_commands(self):
        self.assertEqual(proto.cmd_freq(400), 'FREQ,400')
        with self.assertRaises(ValueError):
            proto.cmd_freq(490)
        self.assertEqual(proto.cmd_ppr2(7), 'PPR2,7')
        self.assertEqual(proto.cmd_vmult(15.7), 'VMULT,15.7')
        self.assertEqual(proto.cmd_ampv('52.4'), 'AMPV,52.4')
        self.assertEqual(proto.cmd_aofs(0.5012), 'AOFS,0.5012')
        for bad in (lambda: proto.cmd_vmult(0), lambda: proto.cmd_aofs(6), lambda: proto.cmd_ampv('x')):
            with self.assertRaises(ValueError):
                bad()
        self.assertEqual(proto.cmd_calibrate(500), 'CALG,500')
        self.assertEqual(proto.cmd_ppr(2), 'PPR,2')
        self.assertEqual(proto.cmd_rate(20), 'RATE,20')
        with self.assertRaises(ValueError):
            proto.cmd_rate(15)


FW_COMBINED = FW / 'Static_Stand_Mega_Combined' / 'Static_Stand_Mega_Combined.ino'


@unittest.skipUnless(FW_COMBINED.exists(), 'firmware not present')
class MatchesFirmware(unittest.TestCase):
    """Guard against the firmware and this module drifting apart."""

    def setUp(self):
        self.fw = FW_COMBINED.read_text(encoding='utf-8')

    def test_limits_and_timing(self):
        fw = self.fw
        self.assertIn(f'ESC_MAX_US = {proto.PWM_MAX};', fw)
        self.assertIn(f'ESC_MIN_US = {proto.PWM_MIN};', fw)
        self.assertIn(f'FREQ_MIN = {proto.FREQ_MIN};', fw)
        self.assertIn(f'FREQ_MAX = {proto.FREQ_MAX};', fw)
        self.assertIn('HB_TIMEOUT_MS = 1500;', fw)     # Mega stops itself; our heartbeat is far faster
        self.assertIn('HB_REQUIRED_MS = 750;', fw)
        self.assertLess(proto.MEGA_HEARTBEAT_S, 0.75)
        for state in proto.MEGA_STATES:
            self.assertIn(f'"{state}"', fw)

    def test_commands(self):
        for cmd in ('"STOP"', '"DISARM"', '"HB"', '"ID"', '"ARM"', '"ESCARM"', '"REINIT"', '"FREQ,"', '"RUNPWM,"',
                    '"GETMOTOR"', '"TARE"', '"CALG,"', '"GETCAL"', '"PPR,"', '"GETPPR"', '"PPR2,"', '"GETPPR2"',
                    '"RATE,"', '"GETRATE"', '"VMULT,"', '"AMPV,"', '"AOFS,"', '"IZERO"', '"GETPWR"'):
            self.assertIn(cmd, self.fw)
        for query in proto.SETTINGS_QUERIES:
            self.assertIn(f'"{query}"', self.fw)

    def test_lines_and_errors(self):
        fw = self.fw
        ids = [l for l in fw.splitlines() if 'F("INFO,' in l]
        self.assertTrue(ids)
        for l in ids:
            text = l.split('F("', 1)[1].split('")', 1)[0]
            self.assertEqual(proto.route(text), 'id')
            self.assertTrue(proto.parse_mega(text)['supported'], text)
        self.assertIn(f'F("STATUS,{proto.BOOT_STATUS}")', fw)
        for head in ('DATA,', 'RAW,', 'AUX,', 'MOTOR,', 'PWRCAL,'):
            self.assertIn(f'F("{head}")', fw)
        for reason in list(proto.NANO_ERRORS) + list(proto.MEGA_ERRORS) + list(proto.POWER_ERRORS):
            self.assertIn(f'F("{reason}")', fw)
        for what in ('TARE', 'CALG,', 'PPR,', 'PPR2,', 'RATE,') + tuple(a + ',' for a in proto.POWER_ACKS):
            self.assertIn(f'F("ACK,{what}', fw)



class ApdTelemetryLines(unittest.TestCase):
    def test_tlm_line(self):
        m = proto.parse_nano('TLM,5000,41,523,48300,12,2410,3,1,1047')
        self.assertEqual(m['kind'], 'tlm')
        self.assertEqual((m['temp_c'], m['mah'], m['erpm'], m['age_ms']), (41, 523, 48300, 12))
        self.assertEqual((m['ok'], m['crc_bad'], m['missed'], m['dshot']), (2410, 3, 1, 1047))
        off = proto.parse_nano('TLM,10,0,0,0,-1,0,0,0,OFF')
        self.assertIsNone(off['age_ms'])
        self.assertIsNone(off['dshot'])
        for bad in ('TLM,1,2,3', 'TLM,1,x,0,0,0,0,0,0,OFF'):
            self.assertEqual(proto.parse_nano(bad)['kind'], 'bad', bad)

    def test_hx711_pins_follow_the_firmware(self):
        """Both current builds share one HX711 wiring; V17 read other pins. The sketches must agree."""
        firmware = Path(__file__).resolve().parents[2] / 'Firmware'
        for sketch in proto.ESC_TYPE_FIRMWARE.values():
            text = (firmware / sketch / f'{sketch}.ino').read_text(encoding='utf-8')
            for pin in ('HX_DT = 24;', 'HX_SCK = 22;', 'RPM_OPT_PIN = 20;', 'ESC_PIN = 11;'):
                self.assertIn(pin, text, sketch)
        for fw in ('STATIC_STAND_MEGA_V18', 'STATIC_STAND_MEGA_APD_V1', ''):
            self.assertEqual(proto.hx711_pins(fw), 'DT D24, SCK D22')
        self.assertEqual(proto.hx711_pins('INFO,STATIC_STAND_MEGA_V17'), 'DT D4, SCK D5')

    def test_routing_and_firmware_type(self):
        self.assertEqual(proto.route('TLM,1,0,0,0,-1,0,0,0,OFF'), 'measure')
        self.assertEqual(proto.route('ERR,NOT_USED_APD_BUILD'), 'power')
        self.assertTrue(proto.parse_mega('INFO,STATIC_STAND_MEGA_APD_V1')['supported'])
        self.assertEqual(proto.firmware_esc_type('STATIC_STAND_MEGA_APD_V1'), proto.ESC_APD)
        self.assertEqual(proto.firmware_esc_type('INFO,STATIC_STAND_MEGA_V18'), proto.ESC_OTHER)
        self.assertNotIn('GETPWR', proto.settings_queries('STATIC_STAND_MEGA_APD_V1'))
        self.assertIn('GETPWR', proto.settings_queries('STATIC_STAND_MEGA_V18'))

    def test_esc_type_problem(self):
        self.assertEqual(proto.esc_type_problem(proto.ESC_APD, 'STATIC_STAND_MEGA_APD_V1'), '')
        self.assertEqual(proto.esc_type_problem(proto.ESC_OTHER, 'STATIC_STAND_MEGA_V18'), '')
        self.assertEqual(proto.esc_type_problem(proto.ESC_APD, ''), '')          # not identified yet
        self.assertIn('Static_Stand_Mega_APD_Telemetry',
                      proto.esc_type_problem(proto.ESC_APD, 'STATIC_STAND_MEGA_V18'))
        self.assertIn('Static_Stand_Mega_Combined',
                      proto.esc_type_problem(proto.ESC_OTHER, 'STATIC_STAND_MEGA_APD_V1'))


FW_APD = FW / 'Static_Stand_Mega_APD_Telemetry' / 'Static_Stand_Mega_APD_Telemetry.ino'


@unittest.skipUnless(FW_APD.exists(), 'APD firmware not present')
class MatchesApdFirmware(unittest.TestCase):
    """The APD build keeps the V18 lines the GUI relies on, plus TLM."""

    def setUp(self):
        self.fw = FW_APD.read_text(encoding='utf-8')

    def test_limits_and_commands(self):
        fw = self.fw
        for const in (f'ESC_MAX_US = {proto.PWM_MAX};', f'ESC_MIN_US = {proto.PWM_MIN};',
                      f'FREQ_MIN = {proto.FREQ_MIN};', f'FREQ_MAX = {proto.FREQ_MAX};',
                      'HB_TIMEOUT_MS = 1500;', 'HB_REQUIRED_MS = 750;', f'TLM_STALE_MS = {proto.TLM_STALE_MS};'):
            self.assertIn(const, fw)
        for state in proto.MEGA_STATES:
            self.assertIn(f'"{state}"', fw)
        for cmd in ('"STOP"', '"DISARM"', '"HB"', '"ID"', '"ARM"', '"ESCARM"', '"REINIT"', '"FREQ,"', '"RUNPWM,"',
                    '"GETMOTOR"', '"TARE"', '"CALG,"', '"GETCAL"', '"PPR,"', '"GETPPR"', '"PPR2,"', '"GETPPR2"',
                    '"RATE,"', '"GETRATE"'):
            self.assertIn(cmd, fw)
        for query in proto.APD_SETTINGS_QUERIES:
            self.assertIn(f'"{query}"', fw)

    def test_lines_and_errors(self):
        fw = self.fw
        ids = [l for l in fw.splitlines() if 'F("INFO,' in l]
        self.assertTrue(ids)
        for l in ids:
            text = l.split('F("', 1)[1].split('")', 1)[0]
            self.assertTrue(text.startswith(proto.APD_ID_PREFIX), text)
            self.assertTrue(proto.parse_mega(text)['supported'], text)
        self.assertIn(f'F("STATUS,{proto.BOOT_STATUS}")', fw)
        for head in ('DATA,', 'RAW,', 'AUX,', 'MOTOR,', 'TLM,'):
            self.assertIn(f'F("{head}")', fw)
        self.assertNotIn('F("PWRCAL,")', fw)
        for reason in list(proto.NANO_ERRORS) + list(proto.MEGA_ERRORS) + list(proto.APD_ERRORS):
            self.assertIn(f'F("{reason}")', fw)
        for what in ('TARE', 'CALG,', 'PPR,', 'PPR2,', 'RATE,'):
            self.assertIn(f'F("ACK,{what}', fw)
        for status in ('TLM_OK', 'TLM_LOST', 'ARM_LOW', 'ARM_IDLE', 'ARM_SIGNAL_COMPLETE'):
            self.assertIn(f'F("STATUS,{status}', fw)


if __name__ == '__main__':
    unittest.main()
