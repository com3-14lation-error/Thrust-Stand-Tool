import csv
import json
import tempfile
import time
import unittest
from dynamic_capture import DynamicRecorder


class DynamicTimingQualityTests(unittest.TestCase):
    def test_timing_report_with_missed_and_matched_frames(self):
        with tempfile.TemporaryDirectory() as td:
            rec = DynamicRecorder(td, 'Linear Ramp')
            s = rec.start_mono
            for i in range(6):
                rec.add_daq(s + i*.01, [0,0,0,0,0,.20+i*.001], [0]*6, [0]*6, True, 1)
            for i, stamp in enumerate((s+.02, s+.25), 1):
                packet = {'thrust_sequence':i, 'thrust_sample_monotonic':stamp,
                          'thrust':i*100, 'pwm':1200, 'rpm':2000}
                rec.add_arduino(packet, stamp+.01)
            folder = rec.close()
            report = json.loads((folder/'timing_quality.json').read_text(encoding='utf-8'))
            self.assertEqual(report['DAQ_frames'], 6)
            self.assertEqual(report['fresh_thrust_samples'], 2)
            self.assertEqual(report['approximate_pairs_within_60ms'], 1)
            self.assertEqual(report['unmatched_fresh_thrust_samples'], 1)
            self.assertEqual(report['pair_coverage_percent'], 50.0)
            self.assertIn('NOT actual sensor', report['important_limitation'])
            with (folder/'approximate_thrust_torque_pairs.csv').open(newline='') as f:
                rows = list(csv.DictReader(f))
            self.assertEqual([r['PairStatus'] for r in rows],
                             ['APPROXIMATE_PC_TIMESTAMP_PAIR', 'NO_CLOSE_DAQ_FRAME'])

    def test_extended_ramp_pairing_large_recording(self):
        # 100 SPS for 10 minutes, 10 SPS thrust. Exercise efficient pairing.
        with tempfile.TemporaryDirectory() as td:
            rec = DynamicRecorder(td, 'Smooth Ramp', 100, 5)
            s = rec.start_mono
            for i in range(60000):
                rec.add_daq(s+i*.01, [0,0,0,0,0,.1], [0]*6, [0]*6, True, 1)
            for i in range(6000):
                stamp = s+i*.1+.002
                rec.add_arduino({'thrust_sequence':i+1, 'thrust_sample_monotonic':stamp,
                                 'thrust':100,'pwm':1100,'rpm':2500}, stamp+.005)
            started = time.perf_counter()
            folder = rec.close()
            duration = time.perf_counter()-started
            report = json.loads((folder/'timing_quality.json').read_text(encoding='utf-8'))
            self.assertEqual(report['DAQ_frames'], 60000)
            self.assertEqual(report['approximate_pairs_within_60ms'], 6000)
            self.assertLess(duration, 15, 'Pairing should not take quadratic time')

if __name__ == '__main__':
    unittest.main()
