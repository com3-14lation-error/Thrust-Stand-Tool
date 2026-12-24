import csv
import json
import tempfile
import unittest
from pathlib import Path

from dynamic_capture import DynamicRecorder, nearest_match


class DynamicCaptureTests(unittest.TestCase):
    def test_nearest_match_and_gap(self):
        rows = [(1.00, 'a'), (1.02, 'b'), (1.04, 'c')]
        pair, diff = nearest_match(rows, 1.016, 0.01)
        self.assertEqual(pair[1], 'b')
        self.assertAlmostEqual(diff, .004)
        pair, diff = nearest_match(rows, 1.15, 0.06)
        self.assertIsNone(pair)
        self.assertAlmostEqual(diff, -.11)

    def test_all_fresh_daq_and_only_new_thrust_and_csv_pair(self):
        with tempfile.TemporaryDirectory() as t:
            rec = DynamicRecorder(t, 'Auto Linear Ramp', daq_sps=100, filter_samples=5)
            s = rec.start_mono
            for i in range(30):
                ts = s + .01 * i
                raw = (.1, .2, .3, .004, .005, .05 + i/1000)
                rec.add_daq(ts, raw, raw, (0,0,0,0,0,0.001), True, -1,
                            torque_signed_offset=-.001,filter_samples=5)
            for seq, moment in ((1,.01),(1,.02),(2,.11),(2,.12),(3,.22)):
                packet = {
                    'pwm': 1200, 'rpm': 2800, 'thrust': 50 + 10 * seq,
                    'volt': 40, 'curr': 3, 'airspeed': 0,
                    'arduino_torque': 0, 'thrust_sequence': seq,
                    'thrust_sample_monotonic': s + moment - .005,
                }
                rec.add_arduino(packet, s + moment)
            rec.add_command('o1500;20000;1000;3000', 'Auto ramp', s+.012)
            folder = rec.close()
            with (folder/'daq_frames.csv').open(newline='') as f:
                daq = list(csv.DictReader(f))
            with (folder/'thrust_samples.csv').open(newline='') as f:
                thrust = list(csv.DictReader(f))
            with (folder/'arduino_packets.csv').open(newline='') as f:
                packets = list(csv.DictReader(f))
            with (folder/'approximate_thrust_torque_pairs.csv').open(newline='') as f:
                pairs = list(csv.DictReader(f))
            with (folder/'commands.csv').open(newline='') as f:
                commands = list(csv.DictReader(f))
            self.assertEqual(len(daq), 30)
            self.assertEqual(len(thrust), 3)
            self.assertEqual(len(packets), 5)
            self.assertEqual(len(pairs), 3)
            self.assertEqual(len(commands), 1)
            self.assertEqual(daq[0]['Mz_GUIOutputSignedCorrected_Nm'], str(-.05+.001))
            self.assertEqual(pairs[0]['PairStatus'], 'APPROXIMATE_PC_TIMESTAMP_PAIR')
            self.assertTrue(all(p['NOT_HardwareSynchronized'] == '1' for p in pairs))
            info = json.loads((folder/'session_info.json').read_text(encoding='utf-8'))
            self.assertEqual(info['fresh_thrust_samples'], 3)
            self.assertEqual(info['daq_frames'], 30)
            self.assertEqual(info['Arduino_thrust'].split(',')[0], 'HX711')

    def test_unverified_device_no_valid_corrected_torque(self):
        with tempfile.TemporaryDirectory() as td:
            rec = DynamicRecorder(td, 'Test')
            rec.add_daq(rec.start_mono, [0,0,0,0,0,.1], [0,0,0,0,0,.1], [0]*6, False, 1)
            folder = rec.close()
            with (folder/'daq_frames.csv').open(newline='') as f:
                row = list(csv.DictReader(f))[0]
            self.assertEqual(row['Mz_GUIOutputSignedCorrected_Nm'], '')

    def test_no_fake_missing_pair(self):
        with tempfile.TemporaryDirectory() as td:
            rec = DynamicRecorder(td, 'Test')
            pkt = {'thrust_sequence':1,'thrust_sample_monotonic':rec.start_mono+.12,
                   'thrust':100,'pwm':1100,'rpm':1000}
            rec.add_arduino(pkt, rec.start_mono+.13)
            folder = rec.close()
            with (folder/'approximate_thrust_torque_pairs.csv').open(newline='') as f:
                row = list(csv.DictReader(f))[0]
            self.assertEqual(row['PairStatus'], 'NO_CLOSE_DAQ_FRAME')
            self.assertEqual(row['DAQ_Mz_Raw_Nm'], '')

if __name__ == '__main__': unittest.main()
