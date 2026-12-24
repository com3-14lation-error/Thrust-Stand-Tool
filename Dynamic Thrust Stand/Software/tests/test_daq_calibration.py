"""No-hardware tests of DAQ check math and safeguards."""
import math
import unittest

from daq_calibration_math import expected_torque_nm, calculate_error, average_recent_torque


class DAQVerificationTests(unittest.TestCase):
    def test_half_kg_at_100_mm(self):
        self.assertAlmostEqual(expected_torque_nm(.5, 100), .4903325, places=6)

    def test_negative_direction(self):
        self.assertAlmostEqual(expected_torque_nm(.5, 100, -1), -.4903325, places=6)

    def test_error_calculation_and_pass_fail(self):
        expected=expected_torque_nm(.5,100)
        err_nm, err_percent, accepted=calculate_error(.485,expected,2.0)
        self.assertTrue(accepted)
        self.assertAlmostEqual(err_percent,100*(.485-expected)/expected)
        self.assertFalse(calculate_error(.44,expected,2)[2])
        self.assertFalse(calculate_error(-.485,expected,2)[2])

    def test_invalid_load_and_limit(self):
        for m, arm in [(0,100),(-1,100),(.5,0),(5,100),(1,500),(math.nan,100)]:
            with self.subTest(m=m,arm=arm), self.assertRaises(ValueError):
                expected_torque_nm(m,arm)

    def test_good_recent_samples_10_sps(self):
        now=100.0
        frames=[(now-1.4+i*.1, (0,0,0,0,0,.50,0,0)) for i in range(15)]
        average,n,t0,t1,std=average_recent_torque(frames,5,1,.01,now)
        self.assertAlmostEqual(average,.49)
        self.assertEqual(n,15)
        self.assertAlmostEqual(std,0)
        self.assertGreater(t1-t0,1.3)

    def test_tare_and_sign_handling(self):
        now=500
        frames=[(now-1.1+i*.1,(0,0,0,0,0,-.55,0,0)) for i in range(12)]
        avg,*_=average_recent_torque(frames,5,-1,.05,now)
        self.assertAlmostEqual(avg,.50)

    def test_stale_or_insufficient_rejected(self):
        now=10
        with self.assertRaisesRegex(ValueError,'stale'):
            average_recent_torque([(now-1.4+i*.1,(0,0,0,0,0,.5,0,0)) for i in range(8)],5,1,0,now)
        with self.assertRaisesRegex(ValueError,'Insufficient'):
            average_recent_torque([(now-.3+i*.1,(0,0,0,0,0,.5,0,0)) for i in range(4)],5,1,0,now)
        with self.assertRaisesRegex(ValueError,'0.35'):
            average_recent_torque([(now-.1+i*.01,(0,0,0,0,0,.5,0,0)) for i in range(10)],5,1,0,now)

    def test_error_validation(self):
        for actual,expected,tol in [(0,0,2),(0.5,0.5,0),(math.nan,.5,2)]:
            with self.assertRaises(ValueError):
                calculate_error(actual,expected,tol)

if __name__ == '__main__': unittest.main()
