"""Drive the real window with simulated Nano / Mega links and a fake clock.

No hardware and no real serial ports: each board is a fake link that records
what the GUI sends, and the test feeds back the lines the firmware would print.
"""
import os
import sys
import tempfile
import unittest
from pathlib import Path

os.environ.setdefault('QT_QPA_PLATFORM', 'offscreen')
ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from PyQt6.QtCore import QSettings  # noqa: E402
from PyQt6.QtWidgets import QApplication, QMessageBox  # noqa: E402

import static_thrust_stand_gui as gui  # noqa: E402

APP = QApplication.instance() or QApplication([])


class FakeLink:
    def __init__(self):
        self.sent = []

    def isRunning(self):
        return True

    def send(self, text):
        self.sent.append(text)
        return True

    def stop(self):
        return True


class Clock:
    def __init__(self):
        self.t = 1000.0

    def __call__(self):
        return self.t


class Rig:
    """The window plus a toy stand: thrust = 1.5 g/µs above idle, rpm = 20 rpm/µs."""

    def __init__(self, test):
        self.tmp = tempfile.TemporaryDirectory()
        tmp = Path(self.tmp.name)
        test.addCleanup(self.tmp.cleanup)
        self.clock = Clock()
        self._patches = [(gui, 'now_s', gui.now_s), (gui, 'APP_DIR', gui.APP_DIR),
                         (gui, 'QSettings', gui.QSettings),
                         (QMessageBox, 'question', QMessageBox.question),
                         (QMessageBox, 'warning', QMessageBox.warning)]
        gui.now_s = self.clock
        gui.APP_DIR = tmp
        gui.QSettings = lambda _org, _app: QSettings(str(tmp / 'settings.ini'), QSettings.Format.IniFormat)
        QMessageBox.question = staticmethod(lambda *a, **k: QMessageBox.StandardButton.Yes)
        self.warnings = []
        QMessageBox.warning = staticmethod(lambda *a, **k: self.warnings.append(a[2] if len(a) > 2 else ''))
        test.addCleanup(self.restore)
        self.w = gui.StaticThrustStand()
        for timer in (self.w.control_timer, self.w.log_timer, self.w.clock_timer):
            timer.stop()
        self.nano, self.mega = FakeLink(), FakeLink()
        self.nano_ms = 0
        self.mega_state = 'DISARMED'
        self.mega_pwm = 1000
        self.thrust_offset = 0.0
        self.last_nano = self.last_mega = 0.0
        for name, link in (('nano', self.nano), ('mega', self.mega)):
            b = self.w.boards[name]
            b.link, b.port, b.opened_at = link, 'COM' + ('5' if name == 'nano' else '19'), self.clock.t
            self.w.port_combos[name].setCurrentText(b.port)
        test.addCleanup(self.w.close)

    def restore(self):
        for obj, attr, value in self._patches:
            setattr(obj, attr, value)

    def nano_line(self, line):
        self.w.on_line('nano', line, self.clock.t)

    def mega_line(self, line):
        self.w.on_line('mega', line, self.clock.t)

    def boot(self):
        self.mega_line('INFO,MEGA_ESC_V16')
        self.nano_line('INFO,NANO_THRUST_RPM_V16')
        self.nano_line('ACK,TARE')
        self.step(0.3)

    def firmware(self):
        """Apply the commands the GUI sent, like the Mega firmware would."""
        while self.mega.sent:
            cmd = self.mega.sent.pop(0)
            self.mega_log.append(cmd)
            if cmd in ('STOP', 'DISARM'):
                self.mega_state, self.mega_pwm = 'DISARMED', 1000
            elif cmd == 'ARM':
                self.mega_state = 'ARMED_IDLE'        # skip the 5 s arming wait
            elif cmd.startswith('RUNPWM,') and self.mega_state in ('ARMED_IDLE', 'MANUAL'):
                self.mega_pwm = int(cmd.split(',')[1])
                self.mega_state = 'MANUAL' if self.mega_pwm > 1000 else 'ARMED_IDLE'
                self.mega_line(f'MOTOR,1,{self.mega_state},{self.mega_pwm},50')

    mega_log = None

    def step(self, seconds, dt=0.05, nano=True, mega=True):
        if self.mega_log is None:
            self.mega_log = []
        for _ in range(int(round(seconds / dt))):
            self.clock.t += dt
            self.firmware()
            if mega and self.clock.t - self.last_mega >= 0.1:
                self.last_mega = self.clock.t
                self.mega_line(f'MOTOR,1,{self.mega_state},{self.mega_pwm},50')
            if nano and self.clock.t - self.last_nano >= 0.1:
                self.last_nano = self.clock.t
                self.nano_ms += 100
                g = 1.5 * (self.mega_pwm - 1000) + self.thrust_offset
                self.nano_line(f'DATA,{self.nano_ms},{int(g * 400)},{g / 1000:.5f},{g * 0.00980665:.4f},'
                               f'{20.0 * (self.mega_pwm - 1000):.1f},2')
            self.w.control_tick()
            self.w.log_latest_sample()
            self.firmware()


class Simulation(unittest.TestCase):
    def test_boards_verify_and_mega_is_stopped_first(self):
        rig = Rig(self)
        rig.boot()
        self.assertTrue(rig.w.boards['mega'].verified and rig.w.boards['nano'].verified)
        self.assertEqual(rig.mega_log[0], 'STOP')               # starts disarmed
        self.assertIn('HB', rig.mega_log)                       # heartbeat flowing
        self.assertIn('GETCAL', rig.nano.sent)                  # settings requested
        self.assertTrue(rig.w.tare_ok)

    def test_throttle_needs_arm_and_nano(self):
        rig = Rig(self)
        rig.boot()
        self.assertFalse(rig.w.send_direct_pwm(1200))           # not armed
        rig.w.request_arm('ARM')
        rig.step(0.3)
        self.assertTrue(rig.w.is_armed)
        self.assertTrue(rig.w.send_direct_pwm(1200))
        rig.step(0.3)
        self.assertEqual(rig.w.applied_pwm, 1200)
        self.assertAlmostEqual(rig.w.nano_sample['thrust_g'], 300, delta=1)
        # Nano goes silent while the motor runs -> STOP
        rig.step(1.0, nano=False)
        self.assertIn('STOP', rig.mega_log[-6:])
        self.assertEqual(rig.mega_state, 'DISARMED')
        self.assertTrue(rig.w.stop_banner.isVisibleTo(rig.w))

    def test_ceiling_clamps_commands(self):
        rig = Rig(self)
        rig.boot()
        rig.w.limits['max_pwm'] = 1300
        rig.w._apply_ceiling()
        rig.w.request_arm('ARM')
        rig.step(0.3)
        self.assertFalse(rig.w.send_direct_pwm(1400))
        self.assertNotIn('RUNPWM,1400', rig.mega_log)
        self.assertEqual(rig.w.pwm_slider.maximum(), 1300)

    def test_thrust_limit_trips_stop(self):
        rig = Rig(self)
        rig.boot()
        rig.w.limits['thrust_g'] = 250
        rig.w.request_arm('ARM')
        rig.step(0.3)
        rig.w.send_direct_pwm(1200)                             # toy stand: 300 g
        rig.step(0.5)
        self.assertEqual(rig.mega_state, 'DISARMED')
        self.assertIn('Thrust', rig.w.stop_banner_lbl.text())

    def test_step_sweep_captures_one_point_per_step_and_saves(self):
        rig = Rig(self)
        rig.boot()
        w = rig.w
        w.auto_mode.setCurrentText('Step Sweep')
        for edit, value in ((w.in_sweep_start_pwm, '1100'), (w.in_auto_pwm, '1200'), (w.in_sweep_step_pwm, '50'),
                            (w.in_sweep_step_hold_s, '2'), (w.in_auto_ramp_up_s, '1'), (w.in_auto_hold_s, '0'),
                            (w.in_auto_ramp_down_s, '1'), (w.in_capture_avg_s, '1')):
            edit.setText(value)
        w.request_arm('ARM')
        rig.step(0.3)
        w.start_auto_test()
        self.assertIsNotNone(w.auto)
        rig.step(12)
        self.assertIsNone(w.auto)
        self.assertEqual([round(p['pwm']) for p in w.points], [1100, 1150, 1200])
        for p in w.points:
            self.assertAlmostEqual(p['thrust'], 1.5 * (p['pwm'] - 1000), delta=2)
        self.assertEqual(rig.mega_state, 'DISARMED')            # idles then disarms at the end
        self.assertTrue(max(int(c.split(',')[1]) for c in rig.mega_log if c.startswith('RUNPWM')) <= 1200)
        for worker in list(w._csv_threads):
            worker.wait()
        APP.processEvents()
        logs = list((gui.APP_DIR / 'auto_logs').glob('auto_test_*.csv'))
        self.assertEqual(len([p for p in logs if p.name.endswith('_points.csv')]), 1)
        self.assertEqual(len(logs), 2)
        w.refresh_curves()
        self.assertEqual(w.curve_stat_cards['points'].val_lbl.text(), '3')

    def test_target_thrust_reaches_and_holds(self):
        rig = Rig(self)
        rig.boot()
        w = rig.w
        w.limits['thrust_g'] = 1000
        w.auto_mode.setCurrentText('Target Thrust')
        for edit, value in ((w.in_target_g, '300'), (w.in_ctl_step, '20'), (w.in_ctl_interval, '200'),
                            (w.in_auto_hold_s, '3'), (w.in_capture_avg_s, '1')):
            edit.setText(value)
        w.request_arm('ARM')
        rig.step(0.3)
        w.start_auto_test()
        self.assertIsNotNone(w.auto)
        rig.step(40)
        self.assertIsNone(w.auto, w.auto_step_status.text())
        self.assertEqual(len(w.points), 1)
        self.assertAlmostEqual(w.points[0]['thrust'], 300, delta=5)

    def test_auto_test_aborts_when_nano_restarts(self):
        rig = Rig(self)
        rig.boot()
        w = rig.w
        w.auto_mode.setCurrentText('Linear Ramp')
        w.in_auto_pwm.setText('1300')
        w.request_arm('ARM')
        rig.step(0.3)
        w.start_auto_test()
        rig.step(2)
        rig.nano_line('INFO,NANO_THRUST_RPM_V16')
        self.assertIsNone(w.auto)
        rig.step(0.2)
        self.assertEqual(rig.mega_state, 'DISARMED')

    def test_swapped_ports_are_flagged(self):
        rig = Rig(self)
        rig.nano_line('MOTOR,1,DISARMED,1000,50')
        self.assertEqual(rig.w.boards['nano'].wrong_board, 'mega')
        self.assertFalse(rig.w.boards['nano'].verified)
        rig.w._refresh_connection_ui()
        self.assertTrue(rig.w.btn_banner_swap.isVisibleTo(rig.w))

    def test_stale_mega_sends_stop_not_heartbeat(self):
        rig = Rig(self)
        rig.boot()
        rig.w.request_arm('ARM')
        rig.step(0.3)
        rig.w.send_direct_pwm(1200)
        rig.step(0.3)
        rig.mega_log.clear()
        rig.step(1.5, mega=False)
        self.assertIn('STOP', rig.mega_log)
        self.assertNotIn('HB', rig.mega_log[rig.mega_log.index('STOP'):])

    def test_full_range_with_new_mega_and_capped_with_v15_2(self):
        rig = Rig(self)
        rig.boot()                                              # V16 Mega
        self.assertEqual(rig.w.safe_max_pwm, 2000)
        self.assertEqual(rig.w.pwm_slider.maximum(), 2000)
        rig.w.request_arm('ARM')
        rig.step(0.3)
        self.assertTrue(rig.w.send_direct_pwm(1900))
        rig.step(0.3)
        self.assertEqual(rig.w.applied_pwm, 1900)
        rig2 = Rig(self)
        rig2.mega_line('INFO,MEGA_ESC_V15_2')
        self.assertEqual(rig2.w.safe_max_pwm, 1600)
        self.assertEqual(rig2.w.pwm_slider.maximum(), 1600)

    def test_old_mega_firmware_not_verified(self):
        rig = Rig(self)
        rig.mega_line('INFO,MEGA_ESC_V15')
        self.assertFalse(rig.w.boards['mega'].verified)
        self.assertIn('too old', rig.w.boards['mega'].unsupported)

    def test_calibration_flow_sends_commands(self):
        rig = Rig(self)
        rig.boot()
        rig.nano.sent.clear()
        rig.w.tare_load_cell()
        self.assertIn('TARE', rig.nano.sent)
        self.assertFalse(rig.w.tare_ok)
        rig.nano_line('ACK,TARE')
        rig.nano_line('ACK,CALG,-412345.500000')
        self.assertEqual(rig.w.cal_stored['factor'].text(), '-412,345.5')


if __name__ == '__main__':
    unittest.main()
