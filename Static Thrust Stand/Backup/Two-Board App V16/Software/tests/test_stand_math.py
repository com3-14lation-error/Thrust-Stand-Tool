import math
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from stand_math import (MovingAverage, TestPlan, ThrustController, check_error, fit_kt, mean_std,  # noqa: E402
                        sweep_levels, throttle_pct)


class Basics(unittest.TestCase):
    def test_moving_average_resets_on_invalid(self):
        f = MovingAverage(3)
        self.assertEqual([f.push(v) for v in (3, 6, 9, 12)], [3, 4.5, 6, 9])
        self.assertTrue(math.isnan(f.push(float('nan'))))
        self.assertEqual(f.push(1), 1)

    def test_mean_std_ignores_blanks(self):
        m, sd, n = mean_std([1, '', float('nan'), 3])
        self.assertEqual((m, sd, n), (2, 1, 2))

    def test_fit_kt(self):
        rpm = [3000, 5000, 7000, 9000]
        k, r2, n = fit_kt(rpm, [2e-6 * r * r for r in rpm])
        self.assertAlmostEqual(k, 2e-6)
        self.assertAlmostEqual(r2, 1.0)
        self.assertEqual(n, 4)
        self.assertTrue(math.isnan(fit_kt([1000], [5])[0]))

    def test_check_error(self):
        err, pc, ok = check_error(505, 500, 1.0)
        self.assertEqual((err, pc, ok), (5, 1.0, True))
        self.assertFalse(check_error(510, 500, 1.0)[2])

    def test_throttle_pct(self):
        self.assertEqual(throttle_pct(1600), 60)


class Plans(unittest.TestCase):
    def test_sweep_levels_include_end(self):
        self.assertEqual(sweep_levels(1100, 1250, 50), [1100, 1150, 1200, 1250])
        self.assertEqual(sweep_levels(1100, 1220, 50), [1100, 1150, 1200, 1220])

    def test_sweep_plan_holds_each_level(self):
        p = TestPlan.sweep(1100, 1200, 50, 2, 1, 0, 1)
        holds = [s for s in p.segments if s[0] == 'hold']
        self.assertEqual([h[2] for h in holds], [1100, 1150, 1200])
        self.assertEqual(p.at(0)[0], 1000)
        self.assertEqual(p.at(0.5)[0], 1050)
        self.assertEqual(p.at(1.5)[0], 1100)
        pwm, idx, _ = p.at(p.total_s + 0.1)
        self.assertEqual((pwm, idx), (1000, None))
        self.assertLessEqual(max(p.levels_preview()), 1200)

    def test_smooth_ramp_is_monotonic_and_ends(self):
        p = TestPlan.ramp(1400, 4, 2, 4, smooth=True)
        ups = [p.at(t / 10)[0] for t in range(0, 41)]
        self.assertEqual(ups, sorted(ups))
        self.assertEqual(p.at(5)[0], 1400)
        self.assertEqual(p.at(10.5)[0], 1000)


class Controller(unittest.TestCase):
    def test_rejects_unsafe_settings(self):
        with self.assertRaises(ValueError):
            ThrustController(600, 1500, 10, 200, 500)   # target above limit
        with self.assertRaises(ValueError):
            ThrustController(300, 2100, 10, 200, 500)   # ceiling above Mega max

    def test_reaches_target_on_a_simple_motor(self):
        ctl = ThrustController(300, 1600, 20, 100, 1000)
        t = 0.0
        ctl.begin(t)
        applied = 1000
        for _ in range(400):
            t += 0.1
            g = 1.5 * (applied - 1000)          # toy motor: 1.5 g per µs
            self.assertIsNone(ctl.safety(t, g, applied))
            _action, pwm = ctl.update(t, g, applied)
            if pwm is not None:
                applied = pwm
        self.assertAlmostEqual(1.5 * (applied - 1000), 300, delta=3)

    def test_limit_trip(self):
        ctl = ThrustController(300, 1600, 20, 100, 400)
        ctl.begin(0)
        self.assertIn('limit', ctl.safety(1, 400, 1000))


if __name__ == '__main__':
    unittest.main()
