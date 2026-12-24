"""Drive the real window with a simulated single-Mega link and a fake clock.

No hardware and no real serial port: the Mega is a fake link that records what
the GUI sends, and the test feeds back the lines the V18 firmware would print.
"""
import csv
import os
import sys
import tempfile
import unittest
from pathlib import Path

os.environ.setdefault('QT_QPA_PLATFORM', 'offscreen')
ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from PyQt6.QtCore import QCoreApplication, QEvent, QSettings, Qt  # noqa: E402
from PyQt6.QtTest import QTest  # noqa: E402
from PyQt6.QtWidgets import QApplication, QMessageBox, QPushButton  # noqa: E402

import static_thrust_stand_gui as gui  # noqa: E402

APP = QApplication.instance() or QApplication([])


class FakeLink:
    port = 'COM19'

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
    """The window plus a toy stand: thrust 1.5 g/µs, 20 rpm/µs above idle, 16 V and 0.02 A/µs."""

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
        self.link = FakeLink()
        self.ms = 0
        self.mega_state = 'DISARMED'
        self.mega_pwm = 1000
        self.thrust_offset = 0.0
        self.last_data = self.last_mega = 0.0
        self.log = []
        self.apd = False               # True: act like the APD 120F3 build (TLM lines, telemetry only when armed)
        self.esc_amps = None           # APD: fixed ESC current reading instead of 0.02 A per us
        self.tlm_ok = True             # APD: the ESC answers telemetry requests
        self.w.link = self.link
        for name in gui.BOARDS:
            b = self.w.boards[name]
            b.link, b.port, b.opened_at = self.link, 'COM19', self.clock.t
        self.w.port_combo.setCurrentText('COM19')
        test.addCleanup(self.dispose)

    def dispose(self):
        # Delete the window: every live window slows down the next one's app-wide stylesheet.
        self.w.close()
        APP.processEvents()                 # deliver queued 'CSV saved' signals first
        self.w.deleteLater()
        QCoreApplication.sendPostedEvents(None, QEvent.Type.DeferredDelete)

    def restore(self):
        for obj, attr, value in self._patches:
            setattr(obj, attr, value)

    def line(self, text):
        self.w.on_line(text, self.clock.t)

    def boot(self, pwrcal='15.7,52.4,0.5', fw='STATIC_STAND_MEGA_V18'):
        self.line(f'INFO,{fw}')
        self.line('STATUS,BOOT_ESC_SIGNAL_OFF_UNTIL_ARM')
        if pwrcal:
            self.line(f'PWRCAL,{pwrcal}')
        self.line('ACK,TARE')
        self.step(0.3)

    def firmware(self):
        """Apply the commands the GUI sent, like the Mega firmware would."""
        while self.link.sent:
            cmd = self.link.sent.pop(0)
            self.log.append(cmd)
            if cmd in ('STOP', 'DISARM'):
                self.mega_state, self.mega_pwm = 'DISARMED', 1000
            elif cmd == 'ARM':
                self.mega_state = 'ARMED_IDLE'        # skip the 5 s arming wait
            elif cmd.startswith('RUNPWM,') and self.mega_state in ('ARMED_IDLE', 'MANUAL'):
                self.mega_pwm = int(cmd.split(',')[1])
                self.mega_state = 'MANUAL' if self.mega_pwm > 1000 else 'ARMED_IDLE'
                self.line(f'MOTOR,1,{self.mega_state},{self.mega_pwm},50')

    def step(self, seconds, dt=0.05, thrust=True, mega=True, aux=True):
        for _ in range(int(round(seconds / dt))):
            self.clock.t += dt
            self.firmware()
            if mega and self.clock.t - self.last_mega >= 0.1:
                self.last_mega = self.clock.t
                self.line(f'MOTOR,1,{self.mega_state},{self.mega_pwm},50')
            if self.clock.t - self.last_data >= 0.1:
                self.last_data = self.clock.t
                self.ms += 100
                d = self.mega_pwm - 1000
                g = 1.5 * d + self.thrust_offset
                if thrust:
                    self.line(f'DATA,{self.ms},{int(g * 400)},{g / 1000:.5f},{g * 0.00980665:.4f},'
                              f'{20.0 * d:.1f},2')
                if aux and self.apd:
                    signal = self.mega_state != 'DISARMED'
                    live = signal and self.tlm_ok
                    amps = (0.02 * d if self.esc_amps is None else self.esc_amps) if live else 0.0
                    volts = 16.0 if live else 0.0
                    self.line(f'AUX,{self.ms},{20.0 * d:.1f},{20.0 * d + 30 if live else 0:.1f},{volts:.3f},'
                              f'{amps:.3f},{volts * amps:.2f},4.950')
                    self.line(f'TLM,{self.ms},{38 if live else 0},{d if live else 0},{(20 * d + 30) * 7 if live else 0},'
                              f'{10 if live else -1},{self.ms // 20},0,0,{d * 2 + 48 if signal and d else (0 if signal else "OFF")}')
                elif aux:
                    amps = 0.02 * d
                    self.line(f'AUX,{self.ms},{20.0 * d:.1f},{20.0 * d + 30:.1f},16.000,{amps:.3f},'
                              f'{16 * amps:.2f},4.950')
            self.w.control_tick()
            self.w.log_latest_sample()
            self.firmware()


class Simulation(unittest.TestCase):
    def test_board_verifies_and_is_stopped_first(self):
        rig = Rig(self)
        rig.boot()
        self.assertTrue(rig.w.boards['mega'].verified and rig.w.boards['nano'].verified)
        self.assertEqual(rig.log[0], 'STOP')                   # starts disarmed
        self.assertIn('HB', rig.log)                            # heartbeat flowing
        for query in ('GETCAL', 'GETPPR', 'GETPPR2', 'GETRATE', 'GETPWR'):
            self.assertIn(query, rig.log)                       # settings requested on the same port
        self.assertTrue(rig.w.tare_ok)
        self.assertTrue(rig.w.board_fresh('nano') and rig.w.board_fresh('mega') and rig.w.aux_fresh())
        rig.w._refresh_connection_ui()
        self.assertFalse(rig.w.conn_banner.isVisibleTo(rig.w))

    def test_throttle_needs_arm_and_load_cell(self):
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
        # HX711 goes silent while the motor runs (AUX and MOTOR keep coming) -> STOP
        rig.step(1.0, thrust=False)
        self.assertIn('STOP', rig.log[-8:])
        self.assertEqual(rig.mega_state, 'DISARMED')
        self.assertTrue(rig.w.stop_banner.isVisibleTo(rig.w))

    def test_power_and_second_speed_are_shown_and_logged(self):
        rig = Rig(self)
        rig.boot()
        rig.w.request_arm('ARM')
        rig.step(0.3)
        rig.w.send_direct_pwm(1200)
        rig.step(0.5)
        w = rig.w
        self.assertEqual(w.power_card.val_lbl.text().replace(' ', ''), '64.0W')     # 16 V x 4 A
        self.assertEqual(w.rpm2_card.val_lbl.text().replace(' ', ''), '4030rpm')
        self.assertTrue(w.eff_card.val_lbl.text().startswith('4.69'))                 # 300 g / 64 W
        self.assertAlmostEqual(w.watts_h[-1], 64.0)
        self.assertAlmostEqual(w.amps_h[-1], 4.0)
        self.assertAlmostEqual(w.rpm2_h[-1], 4030.0)

    def test_uncalibrated_power_is_not_logged_as_watts(self):
        rig = Rig(self)
        rig.boot(pwrcal='1.00000,1.00000,0.00000')
        rig.line('STATE,PWR_UNCALIBRATED')
        self.assertFalse(rig.w.pwr_calibrated)
        rig.step(0.3)
        self.assertNotEqual(rig.w.watts_h[-1], rig.w.watts_h[-1])                   # NaN
        self.assertIn('NOT calibrated', rig.w.session_lbl.text())

    def test_ceiling_clamps_commands(self):
        rig = Rig(self)
        rig.boot()
        rig.w.limits['max_pwm'] = 1300
        rig.w._apply_ceiling()
        rig.w.request_arm('ARM')
        rig.step(0.3)
        self.assertFalse(rig.w.send_direct_pwm(1400))
        self.assertNotIn('RUNPWM,1400', rig.log)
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

    def test_current_limit_trips_stop(self):
        rig = Rig(self)
        rig.boot()
        rig.w.limits['amps'] = 3.0
        rig.w.request_arm('ARM')
        rig.step(0.3)
        rig.w.send_direct_pwm(1200)                             # toy stand: 4 A
        rig.step(0.5)
        self.assertEqual(rig.mega_state, 'DISARMED')
        self.assertIn('Current', rig.w.stop_banner_lbl.text())

    def test_current_limit_ignored_while_power_uncalibrated(self):
        rig = Rig(self)
        rig.boot(pwrcal='1.00000,1.00000,0.00000')
        rig.w.limits['amps'] = 3.0
        rig.w.request_arm('ARM')
        rig.step(0.3)
        rig.w.send_direct_pwm(1200)                             # 4 "A" = 4 pin volts, not amps
        rig.step(0.5)
        self.assertEqual(rig.mega_state, 'MANUAL')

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
            d = p['pwm'] - 1000
            self.assertAlmostEqual(p['thrust'], 1.5 * d, delta=2)
            self.assertAlmostEqual(p['watts'], 16 * 0.02 * d, delta=0.5)
            self.assertAlmostEqual(p['eff'], 1.5 / 0.32, delta=0.1)
        self.assertEqual(rig.mega_state, 'DISARMED')            # idles then disarms at the end
        self.assertTrue(max(int(c.split(',')[1]) for c in rig.log if c.startswith('RUNPWM')) <= 1200)
        for worker in list(w._csv_threads):
            worker.wait()
        APP.processEvents()
        logs = list((gui.APP_DIR / 'auto_logs').glob('auto_test_*.csv'))
        points = [p for p in logs if p.name.endswith('_points.csv')]
        self.assertEqual(len(points), 1)
        self.assertEqual(len(logs), 2)
        with open([p for p in logs if p not in points][0], newline='', encoding='utf-8') as f:
            rows = list(csv.DictReader(f))
        self.assertIn('Power(W)', rows[0])
        self.assertTrue(any(r['Efficiency(g/W)'] for r in rows))
        with open(points[0], newline='', encoding='utf-8') as f:
            self.assertEqual(len(list(csv.DictReader(f))), 3)
        w.refresh_curves()
        self.assertEqual(w.curve_stat_cards['points'].val_lbl.text(), '3')
        self.assertTrue(w.curve_stat_cards['eff'].val_lbl.text().startswith('4.6'))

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

    def test_auto_test_aborts_when_mega_restarts(self):
        rig = Rig(self)
        rig.boot()
        w = rig.w
        w.auto_mode.setCurrentText('Linear Ramp')
        w.in_auto_pwm.setText('1300')
        w.request_arm('ARM')
        rig.step(0.3)
        w.start_auto_test()
        rig.step(2)
        rig.line('INFO,STATIC_STAND_MEGA_V18')
        self.assertIsNotNone(w.auto)                            # an ID reply alone is not a restart
        rig.line('STATUS,BOOT_ESC_SIGNAL_OFF_UNTIL_ARM')
        self.assertIsNone(w.auto)
        self.assertFalse(w.tare_ok)
        rig.step(0.2)
        self.assertEqual(rig.mega_state, 'DISARMED')

    def test_two_board_firmware_is_refused(self):
        for line, words in (('INFO,MEGA_ESC_V16', 'two-board'), ('INFO,NANO_THRUST_RPM_V16', 'Nano')):
            rig = Rig(self)
            rig.line(line)
            mega = rig.w.boards['mega']
            self.assertFalse(mega.verified)
            self.assertIn(words, mega.unsupported)
            rig.w._refresh_connection_ui()
            self.assertIn(words, rig.w.conn_banner_lbl.text())
            rig.line('MOTOR,1,DISARMED,1000,50')                # never trusted without the right ID
            self.assertIsNone(mega.last_data)

    def test_stale_mega_sends_stop_not_heartbeat(self):
        rig = Rig(self)
        rig.boot()
        rig.w.request_arm('ARM')
        rig.step(0.3)
        rig.w.send_direct_pwm(1200)
        rig.step(0.3)
        rig.log.clear()
        rig.step(1.5, mega=False)
        self.assertIn('STOP', rig.log)
        self.assertNotIn('HB', rig.log[rig.log.index('STOP'):])

    def test_full_range(self):
        rig = Rig(self)
        rig.boot()
        self.assertEqual(rig.w.safe_max_pwm, 2000)
        self.assertEqual(rig.w.pwm_slider.maximum(), 2000)
        rig.w.request_arm('ARM')
        rig.step(0.3)
        self.assertTrue(rig.w.send_direct_pwm(1900))
        rig.step(0.3)
        self.assertEqual(rig.w.applied_pwm, 1900)

    def test_frequency_above_400_not_sent(self):
        rig = Rig(self)
        rig.boot()
        rig.log.clear()
        rig.w.in_freq.setText('490')
        rig.w.send_pwm_freq()
        rig.w.in_freq.setText('400')
        rig.w.send_pwm_freq()
        rig.step(0.1)
        self.assertNotIn('FREQ,490', rig.log)
        self.assertIn('FREQ,400', rig.log)

    def test_calibration_and_sensor_settings_use_the_one_port(self):
        rig = Rig(self)
        rig.boot()
        w = rig.w
        rig.link.sent.clear()
        w.tare_load_cell()
        self.assertIn('TARE', rig.link.sent)
        self.assertFalse(w.tare_ok)
        rig.line('ACK,TARE')
        rig.line('ACK,CALG,-412345.500000')
        self.assertEqual(w.cal_stored['factor'].text(), '-412,345.5')
        w.pole_pairs_combo.setCurrentText('7')
        w.send_pole_pairs()
        w.in_vmult.setText('15.7')
        w.send_power_value('VMULT', w.in_vmult)
        w.in_ampv.setText('52.4')
        w.send_power_value('AMPV', w.in_ampv)
        w.zero_current()
        for cmd in ('PPR2,7', 'VMULT,15.7', 'AMPV,52.4', 'IZERO'):
            self.assertIn(cmd, rig.link.sent)
        rig.line('ACK,PPR2,7')
        self.assertEqual(w.cal_stored['pp'].text(), '7')
        rig.line('ACK,IZERO,0.50120')
        self.assertIn('GETPWR', rig.link.sent)
        rig.line('PWRCAL,15.70000,52.40000,0.50120')
        self.assertTrue(w.pwr_calibrated)
        self.assertIn('0.5012', w.pwr_stored_lbl.text())

    def test_settings_refused_while_armed(self):
        rig = Rig(self)
        rig.boot()
        rig.w.request_arm('ARM')
        rig.step(0.3)
        rig.link.sent.clear()
        rig.w.zero_current()
        rig.w.in_vmult.setText('15.7')
        rig.w.send_power_value('VMULT', rig.w.in_vmult)
        self.assertNotIn('IZERO', rig.link.sent)
        self.assertNotIn('VMULT,15.7', rig.link.sent)
        self.assertTrue(rig.warnings)


class ThrustCardCapture(unittest.TestCase):
    def rig(self):
        rig = Rig(self)
        rig.boot()
        rig.step(1.0)
        rig.w.show()                 # lay the window out so clicks land where a user's would
        QApplication.processEvents()
        return rig

    @staticmethod
    def click(widget, pos=None):
        QTest.mouseClick(widget, Qt.MouseButton.LeftButton, pos=pos or widget.rect().center())

    def test_click_captures_only_while_switch_is_on(self):
        rig = self.rig()
        w = rig.w
        self.assertTrue(w.thrust_capture_switch.isChecked())
        self.click(w.thrust_card)
        self.assertEqual((len(w.points), w.points_table.rowCount()), (1, 1))
        self.assertIn('POINT 1', w.thrust_card.title_lbl.text())
        self.assertIn('POINT 1 CAPTURED', w.status_lbl.text())
        w.thrust_card._end_flash()
        self.assertEqual(w.thrust_card.title_lbl.text(), 'THRUST')
        self.click(w.thrust_card.val_lbl.num)                   # on the number itself
        self.assertEqual(len(w.points), 2)
        self.click(w.thrust_capture_switch)                     # the switch toggles, it does not capture
        self.assertFalse(w.thrust_capture_switch.isChecked())
        self.assertEqual(len(w.points), 2)
        self.click(w.thrust_card)
        self.assertEqual(len(w.points), 2)
        button = [b for b in w.findChildren(QPushButton) if b.text() == '+ Capture now'][0]
        button.click()                                          # the button works with the switch off
        self.assertEqual(len(w.points), 3)
        self.assertFalse(w.ui_settings.value('thrust_click_capture', True, type=bool))
        self.click(w.thrust_capture_switch)
        button.click()                                          # and with it on
        self.assertEqual(len(w.points), 4)

    def test_double_click_counts_once_and_other_cards_do_nothing(self):
        rig = self.rig()
        w = rig.w
        self.click(w.thrust_card)
        QTest.mouseDClick(w.thrust_card, Qt.MouseButton.LeftButton)
        QTest.mouseRelease(w.thrust_card, Qt.MouseButton.LeftButton)
        self.assertEqual(len(w.points), 1)
        QTest.mouseClick(w.thrust_card, Qt.MouseButton.RightButton)
        self.click(w.rpm_card)
        self.assertEqual(len(w.points), 1)

    def test_switch_never_takes_keyboard_focus(self):
        self.assertEqual(self.rig().w.thrust_capture_switch.focusPolicy(), Qt.FocusPolicy.NoFocus)

    def test_no_data_is_reported(self):
        w = Rig(self).w
        self.click(w.thrust_card)
        self.assertEqual(w.points, [])
        self.assertIn('NOT CAPTURED', w.thrust_card.title_lbl.text())
        self.assertIn('NO DATA', w.status_lbl.text())


class AutoCapture(unittest.TestCase):
    """The ESC stays disarmed on the Mega: a flight controller turns the motor."""

    def rig(self, mode, **fields):
        rig = Rig(self)
        rig.boot()
        rig.external = 0             # throttle (µs above idle) the flight controller applies
        plain = rig.line

        def line(text):              # sensors follow the external throttle; the Mega still reports DISARMED
            p = text.split(',')
            d = rig.external
            if p[0] == 'DATA':
                g = 1.5 * d
                text = f'DATA,{p[1]},{int(g * 400)},{g / 1000:.5f},{g * 0.00980665:.4f},{20.0 * d:.1f},2'
            elif p[0] == 'AUX':
                text = f'AUX,{p[1]},{20.0 * d:.1f},{20.0 * d + 30:.1f},16.000,{0.02 * d:.3f},{0.32 * d:.2f},4.950'
            plain(text)
        rig.line = line
        rig.step(1.0)
        rig.w.auto_capture_mode.set_index(mode)
        for key, value in fields.items():
            rig.w.auto_capture_fields[key][0].setText(value)
        rig.w.auto_capture_switch.setChecked(True)
        return rig

    def test_timed(self):
        rig = self.rig(0, interval='5')
        rig.external = 200
        rig.step(16)
        w = rig.w
        self.assertEqual(len(w.points), 3)
        self.assertAlmostEqual(w.points[-1]['thrust'], 300, delta=0.5)
        self.assertNotEqual(w.points[-1]['pwm'], w.points[-1]['pwm'])     # NaN: throttle not known
        self.assertEqual(w.points_table.item(0, 1).text(), '--')
        self.assertIn('not driven by the Mega', w.points[-1]['label'])
        self.assertNotIn('ARM', rig.log)                                  # it never touches the ESC
        w.auto_capture_switch.setChecked(False)
        rig.step(10)
        self.assertEqual(len(w.points), 3)

    def test_on_change_averages_only_settled_readings(self):
        rig = self.rig(1, thrust='50', rpm='100', delay='3')
        w = rig.w
        rig.step(6)
        self.assertEqual(w.points, [])
        for d in (100, 200, 300):
            rig.external = d
            rig.step(8)
        self.assertEqual([round(p['thrust']) for p in w.points], [150, 300, 450])
        self.assertTrue(all(p['thrust_sd'] < 0.5 for p in w.points))
        self.assertTrue(w.ui_settings.value('autocap_delay') == '3')
        path = Path(rig.tmp.name) / 'points.csv'
        self.assertTrue(w._write_points_csv(path, w.points))
        with open(path, newline='', encoding='utf-8') as f:
            rows = list(csv.DictReader(f))
        self.assertEqual((len(rows), rows[0]['PWM_us']), (3, ''))
        w.refresh_curves()

    def test_watch_choice(self):
        """Thrust only, speed only, or both; an unused field is not checked."""
        for watch, points in ((0, 0), (1, 1), (2, 1)):
            rig = Rig(self)
            rig.boot()
            w = rig.w
            w.auto_capture_mode.set_index(1)
            w.auto_capture_watch.set_index(watch)
            w._refresh_auto_capture_fields()
            if watch == 1:
                w.auto_capture_fields['thrust'][0].setText('')
            self.assertEqual([k for k, (_e, h) in w.auto_capture_fields.items() if not h.isHidden()],
                             [['thrust', 'delay'], ['rpm', 'delay'], ['thrust', 'rpm', 'delay']][watch])
            w.auto_capture_switch.setChecked(True)
            self.assertIsNotNone(w.auto_capture)
            t = w.auto_capture['last_tick']
            for i in range(120):                                # speed steps by 500 rpm, thrust stays put
                rig.clock.t = t + 0.1 * i
                w.thrust_h.append(100.0)
                w.rpm_h.append(1000.0 if i < 20 else 1500.0)
                w.rpm2_h.append(float('nan'))
                w.time_h.append(rig.clock.t - w.elapsed_start)
                w.pwm_h.append(1000)
                w._auto_capture_tick(rig.clock.t)
            self.assertEqual(len(w.points), points, watch)

    def test_settings_stay_hidden_until_opened(self):
        w = Rig(self).w
        self.assertTrue(w.auto_capture_panel.isHidden())
        w.btn_auto_capture.click()
        self.assertFalse(w.auto_capture_panel.isHidden())
        w.auto_capture_switch.setChecked(True)
        w.btn_auto_capture.click()                              # hiding keeps it running, and the button says so
        self.assertTrue(w.auto_capture_panel.isHidden())
        self.assertIsNotNone(w.auto_capture)
        self.assertIn('ON', w.btn_auto_capture.text())
        w.auto_capture_switch.setChecked(False)
        self.assertNotIn('ON', w.btn_auto_capture.text())

    def test_waits_when_data_stops_and_clear_is_safe(self):
        rig = self.rig(0, interval='5')
        rig.step(3)
        rig.w.clear_data()
        rig.step(3)
        self.assertEqual(len(rig.w.points), 1)
        rig.clock.t += 30                                       # link silent
        rig.w.log_latest_sample()
        rig.w.update_clock()
        self.assertEqual(rig.w.auto_capture_status.text(), 'Waiting for data')
        rig.step(4)
        self.assertEqual(len(rig.w.points), 1)                  # the interval restarts, nothing stale is kept
        rig.step(2)
        self.assertEqual(len(rig.w.points), 2)

    def test_bad_settings_do_not_start(self):
        for mode, fields in ((0, {'interval': '0'}), (0, {'interval': 'x'}), (1, {'thrust': '0'}), (1, {'rpm': '0'}),
                             (1, {'delay': '0'})):
            w = self.rig(mode, **fields).w
            self.assertFalse(w.auto_capture_switch.isChecked())
            self.assertIsNone(w.auto_capture)
            self.assertIn('NOT STARTED', w.status_lbl.text())
            self.assertTrue(w.auto_capture_status.text())

    def test_armed_points_keep_the_throttle_and_auto_tests_pause_it(self):
        rig = Rig(self)
        rig.boot()
        w = rig.w
        w.auto_capture_fields['interval'][0].setText('2')
        w.auto_capture_switch.setChecked(True)
        rig.mega_state, rig.mega_pwm = 'MANUAL', 1200
        rig.step(3)
        self.assertEqual(len(w.points), 1)
        self.assertAlmostEqual(w.points[0]['pwm'], 1200, delta=15)
        w.auto = {'mode': 'x', 'kind': 'plan'}
        for _ in range(60):
            w.log_latest_sample()
            rig.clock.t += 0.05
        self.assertEqual(len(w.points), 1)
        self.assertIn('Paused', w.auto_capture_status.text())
        w.auto = None


class ApdEscType(unittest.TestCase):
    """ESC type APD 120F3 with the DShot + telemetry firmware."""

    def apd_rig(self, correction=False):
        rig = Rig(self)
        if not correction:
            rig.w.reset_amps_correction()        # most tests check the plain ESC value
        rig.apd = True
        rig.w.esc_type_combo.setCurrentIndex(gui.proto.ESC_TYPES.index(gui.proto.ESC_APD))
        rig.boot(pwrcal=None, fw='STATIC_STAND_MEGA_APD_V1')
        return rig

    def test_type_is_saved_and_changes_the_screens(self):
        rig = self.apd_rig()
        w = rig.w
        self.assertEqual(w.ui_settings.value('esc_type'), 'apd')
        self.assertFalse(w.esc_tlm_card.isHidden())                      # takes the load-cell card's place
        self.assertTrue(w.cell_card.isHidden())
        self.assertTrue(w.power_frame.isHidden())                        # no Mauch calibration card
        self.assertIn('ESC', w.rpm2_card.title_lbl.text())
        self.assertIn('D19', w.wiring_notice.text())
        self.assertNotIn('GETPWR', rig.log)                              # the APD build has no Mauch sensor
        for query in ('GETCAL', 'GETPPR', 'GETPPR2', 'GETRATE'):
            self.assertIn(query, rig.log)
        w._refresh_connection_ui()
        self.assertFalse(w.conn_banner.isVisibleTo(w))
        self.assertNotIn('NOT calibrated', w.session_lbl.text())

    def test_no_power_until_armed_then_telemetry(self):
        rig = self.apd_rig()
        w = rig.w
        rig.step(0.3)
        self.assertEqual(w.power_card.val_lbl.text().replace(' ', ''), '--W')
        self.assertNotEqual(w.rpm2_h[-1], w.rpm2_h[-1])                  # NaN, not a made-up 0 rpm
        w.request_arm('ARM')
        rig.step(0.3)
        self.assertTrue(w.is_armed)
        w.send_direct_pwm(1200)
        rig.step(0.5)
        self.assertEqual(w.power_card.val_lbl.text().replace(' ', ''), '64.0W')     # 16 V x 4 A from the ESC
        self.assertEqual(w.rpm2_card.val_lbl.text().replace(' ', ''), '4030rpm')
        self.assertEqual(w.esc_tlm_card.val_lbl.text().replace(' ', ''), '38°C')     # ESC temperature field
        self.assertIn('ESC TEMPERATURE', w.esc_tlm_card.title_lbl.text().upper())
        self.assertIn('peak 38 °C', w.esc_tlm_card.note_lbl.text())
        self.assertIn('200 mAh', w.power_card.note_lbl.text())
        self.assertAlmostEqual(w.watts_h[-1], 64.0)
        self.assertEqual(w.esc_temp_h[-1], 38.0)
        self.assertEqual(w.esc_mah_h[-1], 200)
        # temperature is a live chart channel and a captured-point column in APD mode
        self.assertFalse(w.channel_chips['esc_temp'].isHidden())
        self.assertTrue(w.channel_chips['esc_temp'].isChecked())
        xs, ys = w.curves['esc_temp'].getData()
        self.assertEqual(ys[-1], 38.0)
        point = w.capture_operating_point(manual=True)
        self.assertAlmostEqual(point['esc_temp'], 38.0)
        col = [c[1] for c in w.POINT_COLUMNS].index('esc_temp')
        self.assertFalse(w.points_table.isColumnHidden(col))
        self.assertEqual(w.points_table.item(0, col).text(), '38')

    def test_telemetry_lost_is_not_logged_as_power(self):
        rig = self.apd_rig()
        w = rig.w
        w.request_arm('ARM')
        rig.step(0.3)
        w.send_direct_pwm(1200)
        rig.step(0.3)
        rig.tlm_ok = False
        rig.line('STATUS,TLM_LOST')
        rig.step(0.3)
        self.assertNotEqual(w.watts_h[-1], w.watts_h[-1])
        self.assertNotEqual(w.esc_temp_h[-1], w.esc_temp_h[-1])          # stale temperature is not logged
        self.assertEqual(w.esc_tlm_card.val_lbl.text().replace(' ', ''), '--°C')
        self.assertIn('TELEMETRY LOST', w.status_lbl.text())
        self.assertIn('check the T wire', w.rpm2_card.note_lbl.text())

    def test_run3_correction_is_built_in_and_reset_is_one_click(self):
        rig = self.apd_rig(correction=True)
        w = rig.w
        w.request_arm('ARM')
        rig.step(0.3)
        rig.esc_amps = 21.468
        w.send_direct_pwm(1800)
        rig.step(1)
        self.assertAlmostEqual(w.amps_h[-1], 45.70)
        self.assertAlmostEqual(w.watts_h[-1], 16 * 45.70)
        asked = []
        QMessageBox.question = staticmethod(lambda *a, **k: asked.append(a))
        buttons = {b.text(): b for b in w.amps_frame.findChildren(QPushButton)}
        buttons['Reset to 0'].click()
        self.assertEqual(asked, [])
        rig.step(0.3)
        self.assertAlmostEqual(w.amps_h[-1], 21.468)
        self.assertEqual(w._load_amps_readings(), [])                    # stays reset after a restart
        self.assertIn('21.468 = 45.7', w.log_txt.toPlainText())
        buttons['Load Run 3'].click()
        rig.step(0.3)
        self.assertAlmostEqual(w.amps_h[-1], 45.70)

    def running(self, pwm=1800, amps=25.0):
        rig = self.apd_rig()
        rig.w.request_arm('ARM')
        rig.step(0.3)
        rig.esc_amps = amps
        rig.w.send_direct_pwm(pwm)
        rig.step(4)
        return rig

    def add(self, rig, esc, meter):
        rig.esc_amps = esc
        rig.step(4)
        rig.w.in_meter_amps.setText(str(meter))
        rig.w.add_amps_reading()

    def test_watt_meter_readings_correct_the_current(self):
        rig = self.running()
        w = rig.w
        self.assertAlmostEqual(w.amps_h[-1], 25.0)                       # unchanged until a reading is added
        self.add(rig, 25.0, 45.0)
        rig.step(0.3)
        self.assertAlmostEqual(w.amps_h[-1], 45.0)
        self.assertAlmostEqual(w.watts_h[-1], 16 * 45.0)
        self.assertAlmostEqual(w.amps_raw_h[-1], 25.0)
        self.assertIn('45.00 A · corrected', w.power_card.note_lbl.text())
        self.add(rig, 5.0, 23.0)
        rig.esc_amps = 15.0
        rig.step(4)
        self.assertAlmostEqual(w.amps_h[-1], 34.0)
        self.assertAlmostEqual(w.capture_operating_point(manual=True)['amps'], 34.0)
        self.assertEqual(w._load_amps_readings(), w.amps_readings)       # kept for the next start
        self.add(rig, 40.0, 5.0)                                         # nonsense is refused
        self.assertEqual(len(w.amps_readings), 2)
        self.assertIn('slope', rig.warnings[-1])
        w.reset_amps_correction()
        rig.step(0.3)
        self.assertAlmostEqual(w.amps_h[-1], 40.0)

    def test_stuck_zero_current_is_not_shown_as_zero(self):
        rig = self.running(1400, 0.04)
        w = rig.w
        self.assertNotEqual(w.amps_h[-1], w.amps_h[-1])
        self.assertAlmostEqual(w.amps_raw_h[-1], 0.04)
        self.assertEqual(w.power_card.val_lbl.text().replace(' ', ''), '--W')
        self.assertIn('too low', w.power_card.note_lbl.text())
        self.add(rig, 0.04, 7.0)                                         # cannot be calibrated here
        self.assertEqual(w.amps_readings, [])
        rig.esc_amps = 3.0                                               # one false spike is not shown
        rig.step(0.1)
        rig.esc_amps = 0.04
        rig.step(0.3)
        self.assertFalse([v for v in w.amps_h[-6:] if v == v])
        point = w.capture_operating_point(manual=True)
        self.assertNotEqual(point['watts'], point['watts'])
        w.send_direct_pwm(1000)
        rig.step(0.5)
        self.assertAlmostEqual(w.amps_h[-1], 0.04)                       # motor stopped: about 0 A is right

    def test_meter_current_typed_into_a_point(self):
        rig = self.running(1400, 0.04)
        w = rig.w
        w.capture_operating_point(manual=True)
        rig.esc_amps = 25.0
        rig.step(4)
        w.capture_operating_point(manual=True)
        original = gui.QInputDialog.getDouble
        self.addCleanup(setattr, gui.QInputDialog, 'getDouble', original)
        for row, value in ((0, 7.0), (1, 45.0)):
            gui.QInputDialog.getDouble = staticmethod(lambda *a, v=value, **k: (v, True))
            w.points_table.cellDoubleClicked.emit(row, 0)
        cols = [c[1] for c in w.POINT_COLUMNS]
        self.assertEqual(w.points_table.item(0, cols.index('amps')).text(), '7.00')
        self.assertEqual(w.points_table.item(0, cols.index('watts')).text(), '112.0')
        self.assertAlmostEqual(w.points[0]['eff'], w.points[0]['thrust'] / 112.0)
        w.take_amps_from_points()
        self.assertEqual(w.amps_readings, [(25.0, 45.0)])                # the unusable low point is left out
        path = Path(rig.tmp.name) / 'p.csv'
        self.assertTrue(w._write_points_csv(path, w.points))
        with open(path, newline='', encoding='utf-8') as f:
            rows = list(csv.DictReader(f))
        self.assertEqual((rows[0]['Current_ESC_Raw_A'], rows[0]['Current_WattMeter_A']), ('', '7.0'))
        self.assertAlmostEqual(float(rows[1]['Current_ESC_Raw_A']), 25.0)

    def test_current_limit_uses_the_corrected_value(self):
        rig = self.running()
        w = rig.w
        w.limits['amps'] = 40.0
        rig.step(0.5)
        self.assertTrue(w.is_armed)                                      # 25 A as the ESC reports it
        self.assertTrue(w._set_amps_readings([(25.0, 45.0)]))
        rig.step(0.5)
        self.assertFalse(w.is_armed)
        self.assertEqual(rig.mega_state, 'DISARMED')
        self.assertIn('Current 45.0 A', w.log_txt.toPlainText())

    def test_history_csv_names_the_esc_speed(self):
        rig = self.apd_rig()
        rig.w.request_arm('ARM')
        rig.step(0.3)
        rig.w.send_direct_pwm(1200)
        rig.step(0.5)
        path = Path(rig.tmp.name) / 'h.csv'
        gui.StaticThrustStand._write_history_csv(rig.w._history_snapshot(len(rig.w.time_h)), path,
                                                 len(rig.w.time_h))
        with open(path, newline='', encoding='utf-8') as f:
            rows = list(csv.reader(f))
        head = rows[0]
        self.assertIn('RPM_ESC', head)
        self.assertNotIn('RPM_BackEMF', head)
        self.assertEqual(float(rows[-1][head.index('ESC_Temp(C)')]), 38.0)

    def test_scaling_factor_field_sends_factor(self):
        rig = Rig(self)
        rig.boot()
        w = rig.w
        rig.step(0.5)
        w.in_factor.setText('abc')
        w.set_load_cell_factor()
        self.assertTrue(rig.warnings)                    # not a number: refused, nothing sent
        self.assertFalse([c for c in rig.link.sent if c.startswith('FACTOR')])
        w.in_factor.setText('-70100.9')
        w.set_load_cell_factor()
        self.assertEqual(rig.warnings[1:], [])
        self.assertIn('FACTOR,-70100.9', rig.link.sent)
        rig.line('ACK,FACTOR,-70100.900000')
        self.assertAlmostEqual(w.nano_factor, -70100.9)
        self.assertEqual(w.cal_stored['factor'].text(), '-70,100.9')
        self.assertIn('entered', w.cal_status_lbl.text())

    def test_temperature_limit_trips_stop(self):
        rig = self.apd_rig()
        w = rig.w
        self.assertFalse(w.limit_widgets['esc_temp'].isHidden())
        w.limits['esc_temp'] = 35                     # the toy ESC runs at 38 °C
        w.request_arm('ARM')
        rig.step(0.3)
        w.send_direct_pwm(1200)
        rig.step(0.6)
        self.assertIn('STOP', rig.log)
        self.assertEqual(rig.mega_state, 'DISARMED')
        self.assertIn('ESC temperature 38 °C reached the 35 °C limit', w.stop_banner_lbl.text())

    def test_temperature_below_limit_keeps_running(self):
        rig = self.apd_rig()
        w = rig.w
        w.limits['esc_temp'] = 80
        w.request_arm('ARM')
        rig.step(0.3)
        w.send_direct_pwm(1200)
        rig.step(0.6)
        self.assertEqual(rig.mega_state, 'MANUAL')
        self.assertIn('38 / 80 °C', w.limit_rows['esc_temp'][0].text())

    def test_temperature_limit_kept_but_hidden_for_other_esc(self):
        rig = Rig(self)
        w = rig.w
        self.assertTrue(w.limit_widgets['esc_temp'].isHidden())
        from ui_widgets import LimitsDialog
        d = LimitsDialog(w, {'thrust_g': 0, 'rpm': 0, 'amps': 0, 'esc_temp': 90, 'max_pwm': 1000},
                         hidden=('esc_temp',))
        self.assertNotIn('esc_temp', d.boxes)
        self.assertEqual(d.values()['esc_temp'], 90)  # saved value survives an edit in Other-ESC mode
        d.deleteLater()

    def test_mismatch_blocks_arming(self):
        rig = Rig(self)                                  # ESC type 'Other ESC' (default) ...
        rig.apd = True
        rig.boot(pwrcal=None, fw='STATIC_STAND_MEGA_APD_V1')   # ... but the Mega runs the APD build
        w = rig.w
        w._refresh_connection_ui()
        self.assertTrue(w.conn_banner.isVisibleTo(w))
        self.assertIn('Static_Stand_Mega_Combined', w.conn_banner_lbl.text())
        rig.link.sent.clear()
        w.request_arm('ARM')
        rig.step(0.2)
        self.assertNotIn('ARM', rig.log)
        self.assertFalse(w.is_armed)
        self.assertTrue(rig.warnings)

    def test_type_cannot_change_while_armed(self):
        rig = self.apd_rig()
        rig.w.request_arm('ARM')
        rig.step(0.3)
        rig.w.esc_type_combo.setCurrentIndex(gui.proto.ESC_TYPES.index(gui.proto.ESC_OTHER))
        self.assertEqual(rig.w.esc_type, 'apd')
        self.assertEqual(rig.w.esc_type_combo.currentIndex(), gui.proto.ESC_TYPES.index(gui.proto.ESC_APD))
        self.assertTrue(rig.warnings)

    def test_other_esc_is_unchanged(self):
        rig = Rig(self)
        rig.boot()
        w = rig.w
        self.assertEqual(w.esc_type, 'other')
        self.assertFalse(w.power_frame.isHidden())
        self.assertTrue(w.esc_tlm_card.isHidden())
        self.assertFalse(w.cell_card.isHidden())
        self.assertIn('GETPWR', rig.log)
        self.assertIn('BACK-EMF', w.rpm2_card.title_lbl.text().upper())
        self.assertTrue(w.channel_chips['esc_temp'].isHidden())          # no ESC temperature without APD
        self.assertTrue(w.points_table.isColumnHidden([c[1] for c in w.POINT_COLUMNS].index('esc_temp')))


if __name__ == '__main__':
    unittest.main()
