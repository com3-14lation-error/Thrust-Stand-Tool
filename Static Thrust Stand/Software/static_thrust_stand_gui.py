r"""Pushpak static thrust stand GUI.

One Arduino Mega 2560 on one serial port (firmware Static_Stand_Mega_Combined V18):
ESC signal on D11, HX711 load cell, E18-D80NK optical and Hobbywing back-EMF RPM
sensors, Mauch current / voltage sensor.
ESC type "APD 120F3" (Hardware page) expects the APD build instead
(Static_Stand_Mega_APD_Telemetry): DShot300 and the ESC's own telemetry replace
the Mauch and Hobbywing sensors.

Internally the link is followed as two channels with their own freshness checks:
  'nano' - measurement: thrust samples (DATA/RAW) from the load cell (the name is
           kept from the earlier two-board stand, where a Nano did this)
  'mega' - ESC control: MOTOR reports
The motor may run only while both are fresh. The two-board program is kept in
..\Backup\Two-Board App V16.

The look and workflow follow the Pushpak dynamic-stand program. The Mega has no
built-in ramps, so every ramp, sweep and closed-loop test is played from this PC
as a stream of RUNPWM commands, kept alive by a heartbeat. All protocol text is
in stand_protocol.py.
"""
import sys
import csv
import json
import time
import math
import bisect
import functools
import types
import threading
from collections import deque
from pathlib import Path
from datetime import datetime

import serial
import serial.tools.list_ports
from PyQt6.QtWidgets import *
from PyQt6.QtCore import *
from PyQt6.QtGui import *
import pyqtgraph as pg

import stand_protocol as proto
from stand_math import (ChangeDetector, ESC_AMPS_MIN, ESC_AMPS_RUN3, MovingAverage, SMOOTHING_WINDOWS, TestPlan, ThrustController, check_error,
                        efficiency, finite, fit_kt, mean_std, sweep_levels, throttle_pct,
                        correct_current, fit_current)
import theme
import ui_widgets as ui
try:
    from PyQt6.QtSvg import QSvgRenderer
except ImportError:  # icons are optional
    QSvgRenderer = None


# Logs are written next to the program (next to the .exe when packaged).
APP_DIR = (Path(sys.executable).resolve().parent if getattr(sys, 'frozen', False)
           else Path(__file__).resolve().parent)
BOARDS = ('nano', 'mega')       # logical channels of the one Mega link (see the module docstring)
BOARD_NAMES = {'nano': 'Load cell', 'mega': 'Arduino Mega'}
BOARD_ROLES = {'nano': 'thrust measurement', 'mega': 'ESC control'}
AUX_STALE_MIN_S = 0.6


def now_s():
    return time.perf_counter()


def stamp():
    return time.strftime('%H:%M:%S')


class SerialLink(QThread):
    """One Arduino serial port. Emits complete lines with their PC receipt time."""
    line_signal = pyqtSignal(str, float)
    connection_signal = pyqtSignal(bool, str)   # connected, error text

    def __init__(self, name, port, baud=proto.BAUD):
        super().__init__()
        self.name, self.port, self.baud = name, port, baud
        self.running = True
        self.ser = None
        self._lock = threading.Lock()

    def run(self):
        error = ''
        try:
            self.ser = serial.Serial(self.port, self.baud, timeout=0.05, write_timeout=0.2)
            self.ser.reset_input_buffer()
            self.connection_signal.emit(True, '')
            pending = b''
            while self.running:
                waiting = self.ser.in_waiting
                if waiting:
                    pending += self.ser.read(waiting)
                    *complete, pending = pending.split(b'\n')
                    if len(pending) > 4096:
                        pending = b''
                    t = now_s()
                    for raw in complete:
                        text = raw.decode('ascii', errors='replace').strip()
                        if text:
                            self.line_signal.emit(text, t)
                else:
                    self.msleep(2)
        except Exception as exc:   # unplugged, port busy, ...
            error = str(exc) or type(exc).__name__
        finally:
            if self.ser is not None:
                try:
                    self.ser.close()
                except Exception:
                    pass
            self.connection_signal.emit(False, error)

    def send(self, text):
        ser = self.ser
        if ser is None or not ser.is_open:
            return False
        try:
            with self._lock:
                ser.write(f'{text}\n'.encode('ascii'))
            return True
        except (serial.SerialException, OSError):
            return False

    def stop(self):
        self.running = False
        return self.wait(2000)


class Board:
    """What the GUI knows about one board's link."""

    def __init__(self, name):
        self.name = name
        self.link = None
        self.port = ''
        self.opened_at = None
        self.verified = False
        self.firmware = ''
        self.last_rx = None       # any line
        self.last_data = None     # DATA/RAW ('nano' channel) or MOTOR ('mega' channel)
        self.rx_count = 0
        self.last_lines = deque(maxlen=6)
        self.unsupported = ''
        self.last_probe = 0.0
        self.settings_requested = False
        self.booted = False       # start-up message seen: firmware (not bootloader) running
        self.error = ''

    @property
    def connected(self):
        return bool(self.link and self.link.isRunning())

    def reset(self):
        port, link = self.port, self.link
        self.__init__(self.name)
        self.port, self.link = port, link


class SpaceStopFilter(QObject):
    """Space triggers STOP on every page, even while a button or field has focus."""

    def __init__(self, on_stop):
        super().__init__()
        self.on_stop = on_stop

    def eventFilter(self, obj, event):
        if event.type() in (QEvent.Type.KeyPress, QEvent.Type.KeyRelease) and event.key() == Qt.Key.Key_Space:
            if event.type() == QEvent.Type.KeyPress and not event.isAutoRepeat():
                self.on_stop()
            return True
        return False


class CsvExportThread(QThread):
    """Writes a history snapshot off the GUI thread so the Mega heartbeat never stalls."""
    done_signal = pyqtSignal(str, str)

    def __init__(self, writer, snapshot, path, end_index):
        super().__init__()
        self.writer, self.snapshot = writer, snapshot
        self.path, self.end_index = str(path), end_index

    def run(self):
        try:
            Path(self.path).parent.mkdir(parents=True, exist_ok=True)
            self.writer(self.snapshot, self.path, self.end_index)
            self.done_signal.emit(self.path, '')
        except Exception as exc:
            self.done_signal.emit(self.path, str(exc) or type(exc).__name__)


class StaticThrustStand(QMainWindow):
    NAV_ICONS = {
        'live': 'M3 12h4l3-8 4 16 3-8h4',
        'curves': 'M3 20c4 0 6-2 8-6s4-9 10-10M3 20h18M3 4v16',
        'hw': 'M9 3v3M15 3v3M9 18v3M15 18v3M3 9h3M3 15h3M18 9h3M18 15h3M6 6h12v12H6z',
        'motor': 'M12 9a3 3 0 1 0 0 6a3 3 0 1 0 0-6M12 2v4M12 18v4M2 12h4M18 12h4M5 5l3 3M16 16l3 3M5 19l3-3M16 8l3-3',
        'cal': 'M12 3v4M12 17v4M3 12h4M17 12h4M12 7a5 5 0 1 0 0 10a5 5 0 1 0 0-10',
        'log': 'M6 3h9l4 4v14H6zM9 12h7M9 16h7M9 8h3',
    }
    PAGES = (('live', 'Live test'), ('curves', 'Thrust curves'), ('hw', 'Hardware'),
             ('motor', 'Motor setup'), ('cal', 'Calibration'), ('log', 'Event log'))
    PAGE_HW = 2
    CHANNELS = (('thrust', 'Thrust', 'g', True), ('rpm', 'Speed', 'rpm', True),
                ('rpm2', 'Speed BEMF', 'rpm', False), ('amps', 'Current', 'A', True),
                ('volts', 'Voltage', 'V', False), ('watts', 'Power', 'W', False),
                ('esc_temp', 'ESC temp', '°C', True), ('pwm', 'PWM', 'µs', True))   # ESC temp: APD only
    TEST_MODES = ('Linear Ramp', 'Smooth Ramp', 'Step Sweep', 'Target Thrust')
    POINT_COLUMNS = (('#', None), ('PWM µs', 'pwm'), ('Throttle %', 'pct'), ('RPM', 'rpm'),
                     ('RPM BEMF', 'rpm2'), ('Thrust g', 'thrust'), ('Thrust N', 'thrust_n'), ('± g', 'thrust_sd'),
                     ('V', 'volts'), ('A', 'amps'), ('W', 'watts'), ('g/W', 'eff'),
                     ('ESC °C', 'esc_temp'))                                            # ESC °C: APD only

    def __init__(self):
        super().__init__()
        self.setWindowTitle('Pushpak Static Thrust Stand - single Mega')
        self.resize(1500, 940)
        self.setMinimumSize(1200, 720)
        self.ui_settings = QSettings('Pushpak', 'StaticThrustStand')
        theme.set_mode(self.ui_settings.value('theme', 'dark'))
        QApplication.instance().setStyleSheet(theme.stylesheet())

        self.boards = {name: Board(name) for name in BOARDS}
        self.link = None                  # the one SerialLink, shared by both channels
        self.limits = self._load_limits()
        self._limit_tripped = False
        self._rpm_breach_count = 0
        self._temp_breach_count = 0
        self._last_limits_refresh = 0.0
        self._limit_values = {}
        self.points = []
        self.compare_points = []
        self._csv_threads = []

        # Mega / ESC state, from its MOTOR reports
        self.mega_state = 'DISARMED'
        self.applied_pwm = 1000
        self.esc_freq = None
        self.mega_max_pwm = proto.PWM_MAX
        self.requested_pwm = 1000
        self.stop_pending = False
        self._arm_request_id = 0
        self._last_heartbeat = 0.0
        self._pwm_mismatch_since = None
        self.manual_ramp = None           # (from, to, t0, duration_s, smooth)
        self._disarm_at = None            # disarm shortly after a finished test reached idle
        self._quick_test_id = 0

        # load-cell / measurement state ('nano' channel)
        self.nano_sample = None           # last DATA/RAW dict
        self.nano_rate_hz = 10
        self.nano_ppr = None
        self.nano_factor = None           # counts per kg
        self.nano_calibrated = None
        self.nano_state = ''
        self.tare_ok = False
        self.thrust_filter = MovingAverage(1)
        self.thrust_smooth = float('nan')
        self.nano_recent = deque(maxlen=400)   # (t, thrust_g, raw) of fresh samples
        self.nano_times = deque(maxlen=60)
        self.peak_thrust = (float('nan'), None)
        self.peak_rpm = (float('nan'), None)
        self.zero_check = None
        self._amps_breach_count = 0

        # second RPM sensor and Mauch power sensor, from AUX lines
        self.aux = None                   # last AUX dict (+ 't')
        self.bemf_pp = None               # Hobbywing pulses per revolution (motor pole pairs)
        self.pwr_cal = None               # (vmult, ampv, aofs) stored in the Mega
        self.pwr_calibrated = None        # False until VMULT and AMPV have been set
        self.peak_watts = (float('nan'), None)

        # APD: (ESC amps, watt-meter amps) readings that correct the ESC's own current reading
        self.amps_readings = self._load_amps_readings()
        self.amps_fit = fit_current(self.amps_readings) if self.amps_readings else None
        self._last_raw_amps = 0.0

        # ESC type the stand is set up for: 'other' (PWM firmware V18, Mauch + Hobbywing sensors) or
        # 'apd' (APD 120F3: DShot300 + ESC telemetry build). Chosen on the Hardware page.
        esc_type = str(self.ui_settings.value('esc_type', proto.ESC_OTHER))
        self.esc_type = esc_type if esc_type in proto.ESC_TYPES else proto.ESC_OTHER
        self.tlm = None                   # last TLM dict (+ 't'): APD build only
        self.peak_esc_temp = float('nan')

        # auto capture of operating points: None, or the running mode and its timers (perf_counter times)
        self.auto_capture = None

        # automated test
        self.auto = None
        self.auto_run_id = 0

        self.sample_period_s = 0.1
        self.elapsed_start = now_s()
        self._reset_history()
        self._history_trim_warned = False
        self._last_graph_refresh = 0.0
        self._last_logged_nano_ms = None

        pg.setConfigOptions(antialias=True)
        self.init_ui()
        self._space_filter = SpaceStopFilter(self.on_stop_pressed)
        QApplication.instance().installEventFilter(self._space_filter)

        self.control_timer = QTimer(self)        # heartbeat, safety, PC-played ramps
        self.control_timer.timeout.connect(self.control_tick)
        self.control_timer.start(50)
        self.log_timer = QTimer(self)
        self.log_timer.timeout.connect(self.log_latest_sample)
        self.log_timer.start(int(self.sample_period_s * 1000))
        self.clock_timer = QTimer(self)
        self.clock_timer.timeout.connect(self.update_clock)
        self.clock_timer.start(1000)

    # ================================================================== UI ==
    def init_ui(self):
        root = QWidget()
        self.setCentralWidget(root)
        root_lay = QHBoxLayout(root)
        root_lay.setContentsMargins(0, 0, 0, 0)
        root_lay.setSpacing(0)

        self.thrust_card = ui.MetricCard('Thrust', '-- g', 'thrust', 'Load cell · HX711')
        self.rpm_card = ui.MetricCard('Speed · optical', '-- rpm', 'rpm', '-- rad/s')
        self.rpm2_card = ui.MetricCard('Speed · back-EMF', '-- rpm', 'rpm2', 'Hobbywing sensor')
        self.power_card = ui.MetricCard('Electrical power', '-- W', 'watts', '-- V · -- A')
        self.eff_card = ui.MetricCard('Efficiency', '-- g/W', None, 'Thrust per electrical watt')
        self.esc_card = ui.MetricCard('ESC output', '1000µs', 'pwm', 'Mega offline')
        self.peak_thrust_card = ui.MetricCard('Peak thrust', '-- g', None, 'Since Clear', accent=True)
        self.peak_rpm_card = ui.MetricCard('Peak speed', '-- rpm', None, 'Since Clear')
        self.cell_card = ui.MetricCard('Load cell', '--', None, 'Raw HX711 counts')
        self.esc_tlm_card = ui.MetricCard('ESC temperature', '-- °C', 'esc_temp',
                                          'APD telemetry')               # APD: in place of cell_card
        self.metric_cards = [self.thrust_card, self.rpm_card, self.rpm2_card,
                             self.power_card, self.eff_card, self.esc_card,
                             self.peak_thrust_card, self.peak_rpm_card, self.cell_card, self.esc_tlm_card]
        # Click the thrust card = Capture now, when its own switch is on (the button always works).
        self.thrust_capture_switch = ui.Switch(
            'Capture', self.ui_settings.value('thrust_click_capture', True, type=bool))
        self.thrust_card.add_switch(self.thrust_capture_switch)
        self.thrust_card.clicked.connect(self.capture_from_thrust_card)
        self.thrust_capture_switch.toggled.connect(self._thrust_capture_toggled)
        self._thrust_capture_toggled(self.thrust_capture_switch.isChecked())
        self.pwm_card = QWidget()
        self.pwm_card.val_lbl = ui.ValueLabel('1000µs', size=18)

        root_lay.addWidget(self._build_nav())
        main = QWidget()
        main_lay = QVBoxLayout(main)
        main_lay.setContentsMargins(24, 18, 24, 0)
        main_lay.setSpacing(14)
        root_lay.addWidget(main, 1)
        main_lay.addLayout(self._build_header())
        self._build_banners(main_lay)

        self.tabs = QTabWidget()
        self.tabs.tabBar().hide()
        self.tabs.setDocumentMode(True)
        main_lay.addWidget(self.tabs, 1)
        self.graphs, self.curves, self.chart_rows, self.chart_names = {}, {}, {}, {}
        self.tabs.addTab(self._build_live_page(), 'LIVE TEST')
        self.tabs.addTab(self._build_curves_page(), 'THRUST CURVES')
        self.tabs.addTab(self._build_hardware_page(), 'HARDWARE')
        self.tabs.addTab(self._build_motor_setup_page(), 'MOTOR SETUP')
        self.tabs.addTab(self._build_calibration_page(), 'CALIBRATION')
        self.tabs.addTab(self._build_log_page(), 'EVENT LOG')
        self.tabs.currentChanged.connect(self._on_page_changed)
        self._go_page(0)
        self._on_page_changed(0)

        main_lay.addWidget(self._build_footer())
        self._apply_esc_type()
        self._apply_ceiling()
        self.on_auto_mode_changed(self.auto_mode.currentText())
        self._apply_theme(self.ui_settings.value('theme', 'dark'))
        self._refresh_connection_ui()

    # --- shell -------------------------------------------------------------
    def _scroll_page(self, content):
        scroll = QScrollArea()
        scroll.setWidgetResizable(True)
        scroll.setFrameShape(QFrame.Shape.NoFrame)
        scroll.setWidget(content)
        return scroll

    def _page(self):
        content = QWidget()
        lay = QVBoxLayout(content)
        lay.setContentsMargins(0, 2, 6, 18)
        lay.setSpacing(16)
        return content, lay

    def _field(self, label, widget, label_widget=None):
        box = QVBoxLayout()
        box.setContentsMargins(0, 0, 0, 0)
        box.setSpacing(6)
        lbl = label_widget or QLabel(label)
        lbl.setObjectName('help')
        box.addWidget(lbl)
        box.addWidget(widget)
        return box

    def _button_box(self, button):
        box = QVBoxLayout()
        box.addStretch(1)
        box.addWidget(button)
        return box

    def _build_nav(self):
        nav = QFrame()
        nav.setObjectName('navRail')
        nav.setFixedWidth(224)
        lay = QVBoxLayout(nav)
        lay.setContentsMargins(14, 20, 14, 16)
        lay.setSpacing(18)
        brand = QHBoxLayout()
        brand.setSpacing(10)
        self.brand_logo = QLabel()
        self.brand_logo.setFixedSize(30, 30)
        brand.addWidget(self.brand_logo)
        names = QVBoxLayout()
        names.setSpacing(0)
        name = QLabel('PUSHPAK')
        name.setStyleSheet('font-size: 15px; font-weight: 700;')
        font = name.font()
        font.setLetterSpacing(QFont.SpacingType.PercentageSpacing, 115)
        name.setFont(font)
        names.addWidget(name)
        names.addWidget(ui.help_text('Static thrust stand'))
        brand.addLayout(names)
        brand.addStretch(1)
        lay.addLayout(brand)

        self.nav_buttons = []
        nav_list = QVBoxLayout()
        nav_list.setSpacing(2)
        for key, label in self.PAGES:
            b = QPushButton(label)
            b.setObjectName('nav')
            b.setCheckable(True)
            b.setCursor(Qt.CursorShape.PointingHandCursor)
            b.icon_key = key
            b.clicked.connect(lambda _=False, i=len(self.nav_buttons): self._go_page(i))
            nav_list.addWidget(b)
            self.nav_buttons.append(b)
        lay.addLayout(nav_list)
        lay.addStretch(1)

        hw = QFrame()
        hw.setObjectName('inset')
        hw_lay = QVBoxLayout(hw)
        hw_lay.setContentsMargins(12, 12, 12, 10)
        hw_lay.setSpacing(8)
        hw_lay.addWidget(ui.caption('Hardware'))
        self.nav_dots, self.nav_states = {}, {}
        for board, title in (('mega', 'Mega · ESC'), ('nano', 'Load cell')):
            row = QHBoxLayout()
            row.setSpacing(8)
            dot = ui.dot('bad')
            state = QLabel('Offline')
            state.setObjectName('mono')
            state.setStyleSheet('font-size: 11px;')
            row.addWidget(dot)
            row.addWidget(QLabel(title))
            row.addStretch(1)
            row.addWidget(state)
            hw_lay.addLayout(row)
            self.nav_dots[board], self.nav_states[board] = dot, state
        manage = QPushButton('Manage connections ›')
        manage.setProperty('role', 'link')
        manage.clicked.connect(lambda: self._go_page(self.PAGE_HW))
        hw_lay.addWidget(manage, 0, Qt.AlignmentFlag.AlignLeft)
        lay.addWidget(hw)

        lay.addWidget(ui.caption('Theme'))
        self.theme_seg = ui.Segmented(['Light', 'Dark'], 1)
        self.theme_seg.changed.connect(lambda i: self._apply_theme('light' if i == 0 else 'dark'))
        lay.addWidget(self.theme_seg)
        return nav

    def _build_header(self):
        header = QHBoxLayout()
        header.setSpacing(10)
        titles = QVBoxLayout()
        titles.setSpacing(2)
        self.page_title = ui.heading('Live test', 'h1')
        self.session_lbl = QLabel('')
        self.session_lbl.setObjectName('sub')
        titles.addWidget(self.page_title)
        titles.addWidget(self.session_lbl)
        header.addLayout(titles, 1)

        self.btn_arm = ui.ArmToggle()
        self.btn_arm.clicked.connect(self.toggle_arm)
        header.addWidget(self.btn_arm)
        btn_csv = QPushButton('Export CSV')
        btn_csv.setMinimumHeight(46)
        btn_csv.setToolTip('Save every logged row of this session to a CSV file.')
        btn_csv.clicked.connect(self.save_csv)
        header.addWidget(btn_csv)
        btn_stop = QPushButton()
        btn_stop.setObjectName('stop')
        btn_stop.setMinimumHeight(46)
        btn_stop.setMinimumWidth(176)
        btn_stop.setCursor(Qt.CursorShape.PointingHandCursor)
        btn_stop.setToolTip('Cut the throttle to 1000 µs and disarm the ESC. Shortcut: Space (works on every page).')
        stop_lay = QHBoxLayout(btn_stop)
        stop_lay.setContentsMargins(20, 0, 14, 0)
        stop_lay.setSpacing(10)
        for text, style in (('■', 'font-size: 14px;'), ('STOP', 'font-size: 15px; font-weight: 800;'),
                            ('SPACE', f'font-family: {theme.MONO}; font-size: 10px; padding: 2px 6px;'
                                      'border-radius: 4px; background: rgba(0,0,0,0.25);')):
            part = QLabel(text)
            part.setStyleSheet('color: #FFFFFF; background: transparent;' + style)
            part.setAttribute(Qt.WidgetAttribute.WA_TransparentForMouseEvents)
            stop_lay.addWidget(part)
        btn_stop.clicked.connect(self.on_stop_pressed)
        header.addWidget(btn_stop)
        return header

    def _build_banners(self, lay):
        def banner(tone):
            frame = QFrame()
            frame.setObjectName('banner')
            theme.set_tone(frame, tone)
            row = QHBoxLayout(frame)
            row.setContentsMargins(16, 10, 12, 10)
            row.setSpacing(12)
            text = QLabel()
            text.setWordWrap(True)
            row.addWidget(text, 1)
            return frame, row, text

        self.stop_banner, row, self.stop_banner_lbl = banner('bad')
        ack = QPushButton('Acknowledge')
        ack.clicked.connect(self.stop_banner.hide)
        row.addWidget(ack)
        self.stop_banner.hide()
        lay.addWidget(self.stop_banner)

        self.conn_banner, row, self.conn_banner_lbl = banner('warn')
        choose = QPushButton('Choose port')
        choose.clicked.connect(lambda: self._go_page(self.PAGE_HW))
        self.btn_banner_connect = QPushButton('Connect')
        theme.set_role(self.btn_banner_connect, 'primary')
        self.btn_banner_connect.clicked.connect(self.connect_missing)
        row.addWidget(choose)
        row.addWidget(self.btn_banner_connect)
        lay.addWidget(self.conn_banner)

    def _build_footer(self):
        footer = QFrame()
        footer.setObjectName('footer')
        row = QHBoxLayout(footer)
        row.setContentsMargins(0, 8, 0, 10)
        row.setSpacing(22)
        self.status_lbl = QLabel('STATUS: READY')
        self.status_lbl.setMinimumWidth(200)
        self.status_lbl.setSizePolicy(QSizePolicy.Policy.Ignored, QSizePolicy.Policy.Preferred)
        self.health_lbl = QLabel('LINK: DISCONNECTED')
        theme.set_tone(self.health_lbl, 'bad')
        self.footer_info = QLabel('')
        self.clock_lbl = QLabel(datetime.now().strftime('%H:%M:%S'))
        self.clock_lbl.setMinimumWidth(64)
        keys = QLabel('Space = STOP · Left/Right = target ±10 µs · Enter = apply')
        row.addWidget(self.status_lbl, 1)
        row.addWidget(self.health_lbl)
        row.addWidget(self.footer_info)
        row.addWidget(self.clock_lbl)
        row.addWidget(keys)
        return footer

    def _go_page(self, index):
        self.tabs.setCurrentIndex(index)

    def _on_page_changed(self, index):
        for i, b in enumerate(self.nav_buttons):
            b.setChecked(i == index)
        self.page_title.setText(self.nav_buttons[index].text())
        if index == 1:
            self.refresh_curves()

    # --- live page ------------------------------------------------------------
    def _build_live_page(self):
        content, lay = self._page()
        row1 = QHBoxLayout()
        row1.setSpacing(16)
        row1.addWidget(self._build_throttle_card(), 0)
        grid = QGridLayout()
        grid.setSpacing(12)
        for i, metric in enumerate(self.metric_cards[:9]):
            grid.addWidget(metric, i // 3, i % 3)
        grid.addWidget(self.esc_tlm_card, 2, 2)        # shares the load-cell card's place (one is hidden)
        row1.addLayout(grid, 1)
        lay.addLayout(row1)

        row2 = QHBoxLayout()
        row2.setSpacing(16)
        row2.addWidget(self._build_chart_card(), 1)
        row2.addWidget(self._build_limits_card(), 0)
        lay.addLayout(row2)

        row3 = QHBoxLayout()
        row3.setSpacing(16)
        row3.addWidget(self._build_sweep_card(), 0)
        row3.addWidget(self._build_points_card(), 1)
        lay.addLayout(row3)
        lay.addStretch(1)
        return self._scroll_page(content)

    def _build_throttle_card(self):
        frame, lay = ui.card()
        frame.setFixedWidth(360)
        top = QHBoxLayout()
        top.addWidget(ui.heading('Throttle'))
        top.addStretch(1)
        self.throttle_mode = ui.Segmented(['Step', 'Ramp'], int(self.ui_settings.value('throttle_mode', 1)) % 2)
        self.mode_direct, self.mode_ramp = self.throttle_mode.buttons
        self.mode_direct.setToolTip('Jump straight to the target PWM.')
        self.mode_ramp.setToolTip('Move smoothly to the target over the ramp time (played from this PC).')
        self.throttle_mode.changed.connect(self._refresh_ramp_options)
        top.addWidget(self.throttle_mode)
        lay.addLayout(top)

        target_row = QHBoxLayout()
        left = QVBoxLayout()
        left.setSpacing(0)
        left.addWidget(ui.caption('Target'))
        target_line = QHBoxLayout()
        target_line.setSpacing(6)
        self.in_pwm = QLineEdit('1200')
        self.in_pwm.setObjectName('bigTarget')
        self.in_pwm.setFixedWidth(128)
        self.pwm_validator = QIntValidator(1000, proto.PWM_MAX, self)
        self.in_pwm.setValidator(self.pwm_validator)
        self.in_pwm.setToolTip('Type a PWM value and press Enter or Apply.')
        self.in_pwm.textEdited.connect(self._target_text_edited)
        self.in_pwm.returnPressed.connect(self.send_manual_pwm)
        target_line.addWidget(self.in_pwm)
        us = QLabel('µs')
        us.setObjectName('unit')
        target_line.addWidget(us, 0, Qt.AlignmentFlag.AlignBottom)
        target_line.addStretch(1)
        left.addLayout(target_line)
        target_row.addLayout(left, 1)
        right = QVBoxLayout()
        right.setSpacing(2)
        right.addWidget(ui.caption('Throttle'), 0, Qt.AlignmentFlag.AlignRight)
        self.throttle_pct_lbl = QLabel('20%')
        self.throttle_pct_lbl.setObjectName('readout')
        self.throttle_pct_lbl.setStyleSheet('font-size: 22px;')
        theme.set_tone(self.throttle_pct_lbl, 'accent')
        right.addWidget(self.throttle_pct_lbl, 0, Qt.AlignmentFlag.AlignRight)
        right.addWidget(ui.caption('Output now'), 0, Qt.AlignmentFlag.AlignRight)
        right.addWidget(self.pwm_card.val_lbl, 0, Qt.AlignmentFlag.AlignRight)
        target_row.addLayout(right)
        lay.addLayout(target_row)

        self.pwm_slider = QSlider(Qt.Orientation.Horizontal)
        self.pwm_slider.setRange(1000, proto.PWM_MAX)
        self.pwm_slider.setSingleStep(10)
        self.pwm_slider.setPageStep(50)
        self.pwm_slider.setValue(1200)
        self.pwm_slider.setMinimumHeight(26)
        self.pwm_slider.valueChanged.connect(self._slider_moved)
        lay.addWidget(self.pwm_slider)
        self.tick_row = QHBoxLayout()
        self.tick_labels = []
        for i in range(5):
            lbl = QLabel('')
            lbl.setObjectName('mono')
            theme.set_tone(lbl, 'muted')
            lbl.setStyleSheet('font-size: 11px;')
            self.tick_row.addWidget(lbl)
            self.tick_labels.append(lbl)
            if i < 4:
                self.tick_row.addStretch(1)
        lay.addLayout(self.tick_row)

        nudges = QHBoxLayout()
        nudges.setSpacing(6)
        for delta in (-50, -10, 10, 50):
            b = QPushButton(f'{delta:+d}'.replace('-', '−'))
            b.setStyleSheet(f'font-family: {theme.MONO};')
            b.clicked.connect(lambda _=False, d=delta: self.nudge_target(d))
            nudges.addWidget(b)
        lay.addLayout(nudges)

        self.ramp_options = QWidget()
        ramp_lay = QHBoxLayout(self.ramp_options)
        ramp_lay.setContentsMargins(0, 0, 0, 0)
        ramp_lay.setSpacing(10)
        self.in_ramp_ms = QLineEdit(str(self.ui_settings.value('ramp_ms', '5000')))
        self.ramp_shape = QComboBox()
        self.ramp_shape.addItems(['Linear PWM', 'Smooth S-Curve'])
        ramp_lay.addLayout(self._field('Ramp time (ms)', self.in_ramp_ms), 1)
        ramp_lay.addLayout(self._field('Profile', self.ramp_shape), 1)
        lay.addWidget(self.ramp_options)

        self.throttle_hint = ui.help_text('')
        lay.addWidget(self.throttle_hint)
        buttons = QHBoxLayout()
        buttons.setSpacing(8)
        self.btn_idle = QPushButton('Idle')
        self.btn_idle.setToolTip('Return to 1000 µs (the ESC stays armed).')
        self.btn_idle.clicked.connect(self.go_idle)
        self.btn_apply = QPushButton('Apply 1200 µs')
        self.btn_apply.setMinimumHeight(44)
        theme.set_role(self.btn_apply, 'primary')
        self.btn_apply.clicked.connect(self.send_manual_pwm)
        buttons.addWidget(self.btn_idle, 1)
        buttons.addWidget(self.btn_apply, 2)
        lay.addLayout(buttons)
        self._target_text_edited(self.in_pwm.text())
        self._refresh_ramp_options()
        return frame

    def _build_chart_card(self):
        frame, lay = ui.card()
        top = QHBoxLayout()
        top.setSpacing(8)
        top.addWidget(ui.heading('Live channels'))
        top.addStretch(1)
        chips = QHBoxLayout()
        chips.setSpacing(8)
        self.channel_chips = {}
        visible = self.ui_settings.value('chart_channels', None)
        visible = set(visible) if isinstance(visible, list) else {k for k, _n, _u, on in self.CHANNELS if on}
        for key, name, _unit, _on in self.CHANNELS:
            chip = QPushButton(f'●  {name}')
            chip.setObjectName('chip')
            chip.setCheckable(True)
            chip.setChecked(key in visible)
            chip.setCursor(Qt.CursorShape.PointingHandCursor)
            chip.toggled.connect(self._channels_changed)
            chips.addWidget(chip)
            self.channel_chips[key] = chip
        self.window_seg = ui.Segmented(['10 s', '30 s', '60 s'], 1)
        try:
            saved_window = int(self.ui_settings.value('chart_window', 30))
        except (TypeError, ValueError):
            saved_window = 30
        self.chart_window_s = saved_window if saved_window in (10, 30, 60) else 30
        self.window_seg.set_index((10, 30, 60).index(self.chart_window_s))
        self.window_seg.changed.connect(self._window_changed)
        top.addWidget(self.window_seg)
        btn_scale = QPushButton('Auto-scale')
        btn_scale.setToolTip("Fit every channel's vertical range to its data.")
        btn_scale.clicked.connect(self.auto_zoom_graphs)
        top.addWidget(btn_scale)
        btn_clear = QPushButton('Clear')
        btn_clear.setToolTip('Clear the logged history, charts and peaks (export first if needed).')
        btn_clear.clicked.connect(self.confirm_clear_data)
        top.addWidget(btn_clear)
        lay.addLayout(top)
        chips.addStretch(1)
        lay.addLayout(chips)

        rows = QVBoxLayout()
        rows.setSpacing(10)
        for key, name, unit, _on in self.CHANNELS:
            rows.addWidget(self._add_channel_row(key, name, unit))
        lay.addLayout(rows)
        axis = QHBoxLayout()
        axis.addSpacing(122)
        self.chart_left_lbl = QLabel(f'−{self.chart_window_s} s')
        now_lbl = QLabel('now')
        for lbl in (self.chart_left_lbl, now_lbl):
            lbl.setObjectName('mono')
            theme.set_tone(lbl, 'muted')
            lbl.setStyleSheet('font-size: 11px;')
        axis.addWidget(self.chart_left_lbl)
        axis.addStretch(1)
        axis.addWidget(now_lbl)
        lay.addLayout(axis)
        lay.addStretch(1)
        self._channels_changed()
        return frame

    def _add_channel_row(self, key, name, unit):
        row = QWidget()
        h = QHBoxLayout(row)
        h.setContentsMargins(0, 0, 0, 0)
        h.setSpacing(12)
        info = QVBoxLayout()
        info.setSpacing(1)
        name_lbl = ui.help_text(name)
        info.addWidget(name_lbl)
        self.chart_names[key] = name_lbl
        value = QLabel('--')
        value.setObjectName('readout')
        rng = QLabel('')
        rng.setObjectName('mono')
        rng.setStyleSheet('font-size: 10px;')
        theme.set_tone(rng, 'muted')
        info.addWidget(value)
        info.addWidget(rng)
        info.addStretch(1)
        info_box = QWidget()
        info_box.setFixedWidth(110)
        info_box.setLayout(info)
        h.addWidget(info_box)
        g = pg.PlotWidget()
        g.setFixedHeight(96)
        g.setMenuEnabled(False)
        g.setMouseEnabled(x=False, y=False)
        g.hideButtons()
        theme.style_plot(g, 'spark')
        curve = g.plot(pen=pg.mkPen(theme.c(key), width=2))
        curve.setClipToView(True)
        curve.setDownsampling(auto=True, method='peak')
        h.addWidget(g, 1)
        self.graphs[key] = g
        self.curves[key] = curve
        self.chart_rows[key] = (row, value, rng, unit)
        return row

    def _build_limits_card(self):
        frame, lay = ui.card()
        frame.setFixedWidth(330)
        top = QHBoxLayout()
        top.addWidget(ui.heading('Safety limits'))
        top.addStretch(1)
        self.limits_dot = ui.dot('')
        self.limits_state = QLabel('')
        self.limits_state.setStyleSheet('font-size: 12px; font-weight: 600;')
        top.addWidget(self.limits_dot)
        top.addWidget(self.limits_state)
        lay.addLayout(top)
        self.limit_rows = {}
        self.limit_widgets = {}
        for key, name in (('thrust_g', 'Thrust'), ('rpm', 'Speed'), ('amps', 'Current'), ('esc_temp', 'ESC temp'),
                          ('max_pwm', 'Throttle')):
            row_widget = QWidget()
            box = QVBoxLayout(row_widget)
            box.setContentsMargins(0, 0, 0, 0)
            box.setSpacing(6)
            line = QHBoxLayout()
            line.addWidget(QLabel(name))
            line.addStretch(1)
            value = QLabel('--')
            value.setObjectName('mono')
            line.addWidget(value)
            box.addLayout(line)
            bar = QProgressBar()
            bar.setRange(0, 1000)
            bar.setTextVisible(False)
            bar.setFixedHeight(8)
            box.addWidget(bar)
            lay.addWidget(row_widget)
            self.limit_rows[key] = (value, bar)
            self.limit_widgets[key] = row_widget
        self.limits_note = ui.help_text('')
        lay.addWidget(self.limits_note)
        lay.addWidget(ui.help_text('Also stops when thrust samples or ESC reports stop while the motor runs. '
                                   'The Mega stops by itself if this PC goes silent for 1.5 s.'))
        lay.addStretch(1)
        bottom = QHBoxLayout()
        bottom.addWidget(ui.help_text('Crossing a limit while the motor runs sends STOP automatically.'), 1)
        edit = QPushButton('Edit limits')
        edit.clicked.connect(self.edit_limits)
        bottom.addWidget(edit)
        lay.addLayout(bottom)
        self._refresh_limits_card()
        return frame

    def _build_sweep_card(self):
        frame, lay = ui.card(spacing=12)
        frame.setFixedWidth(360)
        top = QHBoxLayout()
        top.addWidget(ui.heading('Automated test'))
        top.addStretch(1)
        self.sweep_summary = QLabel('')
        self.sweep_summary.setObjectName('mono')
        theme.set_tone(self.sweep_summary, 'muted')
        self.sweep_summary.setStyleSheet('font-size: 12px;')
        top.addWidget(self.sweep_summary)
        lay.addLayout(top)

        self.auto_mode = QComboBox()
        self.auto_mode.addItems(self.TEST_MODES)
        saved_mode = self.ui_settings.value('auto_mode', 'Step Sweep')
        self.auto_mode.setCurrentText(saved_mode if saved_mode in self.TEST_MODES else 'Step Sweep')
        self.auto_mode.currentTextChanged.connect(self.on_auto_mode_changed)
        lay.addLayout(self._field('Test type', self.auto_mode))

        def edit(key, default, tip=''):
            e = QLineEdit(str(self.ui_settings.value(f'auto_{key}', default)))
            e.setToolTip(tip)
            e.settings_key = key
            return e
        self.in_sweep_start_pwm = edit('start', '1100')
        self.in_auto_pwm = edit('to', '1500')
        self.in_sweep_step_pwm = edit('step', '50')
        self.in_sweep_step_hold_s = edit('step_hold', '5')
        self.in_auto_ramp_up_s = edit('up', '5')
        self.in_auto_hold_s = edit('hold', '0')
        self.in_auto_ramp_down_s = edit('down', '5')
        self.in_target_g = edit('target_g', '500', 'Thrust the controller holds (below the max-thrust limit).')
        self.in_ctl_step = edit('ctl_step', '10', 'Largest PWM change per update (1-50 µs).')
        self.in_ctl_interval = edit('ctl_interval', '200', 'Time between PWM changes (100-2000 ms).')
        self.in_capture_avg_s = edit('capture_avg', '3', 'Captured points average the last N seconds of each hold.')
        self.sweep_labels = {}
        self.sweep_fields = {}
        for e, text in ((self.in_sweep_start_pwm, 'From (µs)'), (self.in_auto_pwm, 'To (µs)'),
                        (self.in_sweep_step_pwm, 'Step (µs)'), (self.in_sweep_step_hold_s, 'Hold/step (s)'),
                        (self.in_auto_ramp_up_s, 'To start (s)'), (self.in_auto_hold_s, 'Extra top (s)'),
                        (self.in_auto_ramp_down_s, 'Return (s)'), (self.in_target_g, 'Target (g)'),
                        (self.in_ctl_step, 'PWM step (µs)'), (self.in_ctl_interval, 'Update (ms)'),
                        (self.in_capture_avg_s, 'Average (s)')):
            lbl = QLabel(text)
            holder = QWidget()
            holder.setLayout(self._field('', e, lbl))
            self.sweep_labels[e] = lbl
            self.sweep_fields[e] = holder
            e.textChanged.connect(self._update_sweep_preview)
        self.sweep_grid = QGridLayout()
        self.sweep_grid.setHorizontalSpacing(10)
        self.sweep_grid.setVerticalSpacing(10)
        lay.addLayout(self.sweep_grid)

        self.lbl_sweep_description = ui.help_text('')
        lay.addWidget(self.lbl_sweep_description)
        self.step_preview = ui.StepPreview()
        lay.addWidget(self.step_preview)
        self.auto_step_status = ui.help_text('Auto step: idle (shown PWM is the Mega-reported output)')
        lay.addWidget(self.auto_step_status)
        self.sweep_hint = QLabel('')
        self.sweep_hint.setWordWrap(True)
        theme.set_tone(self.sweep_hint, 'warn')
        lay.addWidget(self.sweep_hint)
        self.btn_auto_test = QPushButton('Run test')
        self.btn_auto_test.setMinimumHeight(44)
        theme.set_role(self.btn_auto_test, 'primary')
        self.btn_auto_test.clicked.connect(self.on_auto_button)
        lay.addWidget(self.btn_auto_test)
        return frame

    MODE_FIELDS = {
        'Step Sweep': ('in_sweep_start_pwm', 'in_auto_pwm', 'in_sweep_step_pwm', 'in_sweep_step_hold_s',
                       'in_auto_ramp_up_s', 'in_auto_hold_s', 'in_auto_ramp_down_s', 'in_capture_avg_s'),
        'Linear Ramp': ('in_auto_pwm', 'in_auto_ramp_up_s', 'in_auto_hold_s', 'in_auto_ramp_down_s',
                        'in_capture_avg_s'),
        'Target Thrust': ('in_target_g', 'in_ctl_step', 'in_ctl_interval', 'in_auto_hold_s', 'in_capture_avg_s'),
    }
    MODE_FIELDS['Smooth Ramp'] = MODE_FIELDS['Linear Ramp']

    def _build_points_card(self):
        frame, lay = ui.card(spacing=12)
        top = QHBoxLayout()
        top.setSpacing(8)
        top.addWidget(ui.heading('Captured points'))
        top.addStretch(1)
        btn_capture = QPushButton('+ Capture now')
        btn_capture.setToolTip('Average the last few seconds (Average field) into one row.')
        btn_capture.clicked.connect(lambda: self.capture_operating_point(manual=True))
        btn_curves = QPushButton('Curves ›')
        btn_curves.setToolTip('Plot these points on the Thrust curves page.')
        btn_curves.clicked.connect(lambda: self._go_page(1))
        btn_export = QPushButton('Export')
        btn_export.clicked.connect(self.export_points)
        btn_clear = QPushButton('Clear')
        btn_clear.clicked.connect(self.clear_points)
        self.btn_auto_capture = QPushButton()
        self.btn_auto_capture.setToolTip('Auto capture: show or hide its settings. Hiding them does not stop it.')
        self.btn_auto_capture.clicked.connect(
            lambda: self._show_auto_capture_panel(self.auto_capture_panel.isHidden()))
        for b in (btn_capture, self.btn_auto_capture, btn_curves, btn_export, btn_clear):
            top.addWidget(b)
        lay.addLayout(top)
        lay.addWidget(self._build_auto_capture_panel())
        self.points_table = QTableWidget(0, len(self.POINT_COLUMNS))
        self.points_table.setHorizontalHeaderLabels([c[0] for c in self.POINT_COLUMNS])
        self.points_table.verticalHeader().hide()
        self.points_table.setAlternatingRowColors(True)
        self.points_table.setEditTriggers(QAbstractItemView.EditTrigger.NoEditTriggers)
        self.points_table.setSelectionBehavior(QAbstractItemView.SelectionBehavior.SelectRows)
        self.points_table.horizontalHeader().setSectionResizeMode(QHeaderView.ResizeMode.Stretch)
        self.points_table.setMinimumHeight(220)
        self.points_table.cellDoubleClicked.connect(lambda row, _col: self.enter_meter_current(row))
        lay.addWidget(self.points_table, 1)
        self.points_empty = ui.help_text('Points from a step sweep land here automatically, one row per step. '
                                         'Use + Capture now, or click the Thrust card, at any steady throttle, '
                                         'or let the Auto button capture them for you.')
        self.points_empty.setAlignment(Qt.AlignmentFlag.AlignCenter)
        lay.addWidget(self.points_empty)
        return frame

    def _show_auto_capture_panel(self, show):
        self.auto_capture_panel.setVisible(show)
        self._refresh_auto_capture_button()

    def _refresh_auto_capture_button(self):
        on = self.auto_capture is not None
        self.btn_auto_capture.setText(('Auto: ON' if on else 'Auto')
                                      + (' ▾' if self.auto_capture_panel.isHidden() else ' ▴'))
        theme.set_role(self.btn_auto_capture, 'primary' if on else '')

    def _build_auto_capture_panel(self):
        """Hidden until its button is clicked, so it takes no room when it is not used."""
        row = QHBoxLayout()
        row.setSpacing(10)
        self.auto_capture_switch = ui.Switch('Auto capture', False)     # always starts off
        self.auto_capture_switch.setToolTip(
            'Adds operating points by itself. It only reads the sensors: the motor can be driven from here,\n'
            'or by a flight controller while this ESC stays disarmed. Paused during automated tests.')
        self.auto_capture_switch.toggled.connect(self._auto_capture_toggled)
        row.addWidget(self.auto_capture_switch)
        self.auto_capture_mode = ui.Segmented(
            ['Timed', 'On change'], int(self.ui_settings.value('autocap_mode', 0)) % 2)
        self.auto_capture_mode.buttons[0].setToolTip('One point every Interval seconds.')
        self.auto_capture_mode.buttons[1].setToolTip(
            'One point each time thrust or speed changes, once the readings have settled.')
        self.auto_capture_mode.changed.connect(self._refresh_auto_capture_fields)
        row.addWidget(self.auto_capture_mode)
        self.auto_capture_watch = ui.Segmented(
            ['Thrust', 'Speed', 'Both'], int(self.ui_settings.value('autocap_watch', 2)) % 3)
        for b, tip in zip(self.auto_capture_watch.buttons, (
                'Only a thrust change triggers a capture.',
                'Only a speed change triggers a capture (optical or back-EMF sensor).',
                'Watch thrust and speed together: a change in either one triggers a capture.')):
            b.setToolTip(tip)
        self.auto_capture_watch.changed.connect(self._refresh_auto_capture_fields)
        row.addWidget(self.auto_capture_watch)
        row.addStretch(1)
        fields = QHBoxLayout()
        fields.setSpacing(10)
        self.auto_capture_fields = {}
        for key, label, default, tip in (
                ('interval', 'Interval (s)', '10', 'Time between points, 1-3600 s.'),
                ('thrust', 'Thrust change (g)', '50',
                 'Thrust change that counts as a new point.'),
                ('rpm', 'Speed change (rpm)', '100',
                 'Speed change that counts as a new point, on either speed sensor.'),
                ('delay', 'Settle delay (s)', '4',
                 'Readings must stay steady this long before the point is captured, 1-60 s.\n'
                 'The delay restarts while they are still changing.')):
            saved = str(self.ui_settings.value(f'autocap_{key}', default))
            e = QLineEdit(default if saved == '0' else saved)       # 0 meant 'ignore' before the watch choice
            e.setToolTip(tip)
            e.setFixedWidth(84)
            holder = QWidget()
            holder.setLayout(self._field(label, e))
            self.auto_capture_fields[key] = (e, holder)
            fields.addWidget(holder)
        fields.addStretch(1)
        self._refresh_auto_capture_fields()
        self.auto_capture_status = ui.help_text('')
        self.auto_capture_panel = QWidget()
        box = QVBoxLayout(self.auto_capture_panel)
        box.setContentsMargins(0, 0, 0, 0)
        box.setSpacing(8)
        box.addLayout(row)
        box.addLayout(fields)
        box.addWidget(self.auto_capture_status)
        self._show_auto_capture_panel(False)
        return self.auto_capture_panel

    # --- thrust curves page ------------------------------------------------------
    def _build_curves_page(self):
        content, lay = self._page()
        frame, card = ui.card()
        top = QHBoxLayout()
        top.addWidget(ui.heading('Thrust curves from captured points'), 1)
        btn_load = QPushButton('Compare with saved run…')
        btn_load.setToolTip('Overlay an operating-points CSV exported earlier (grey markers).')
        btn_load.clicked.connect(self.load_compare_points)
        self.btn_clear_compare = QPushButton('Remove comparison')
        self.btn_clear_compare.clicked.connect(self.clear_compare_points)
        btn_export = QPushButton('Export points')
        btn_export.clicked.connect(self.export_points)
        for b in (btn_load, self.btn_clear_compare, btn_export):
            top.addWidget(b)
        card.addLayout(top)
        card.addWidget(ui.help_text(
            'Each marker is one captured operating point (the average of a steady hold). Run a Step Sweep '
            'or use + Capture now on the Live test page. The thrust coefficient fits T = kT · n² through '
            'the origin, with n in thousands of rpm.'))
        stats = QHBoxLayout()
        stats.setSpacing(12)
        self.curve_stat_cards = {}
        for key, title, note in (('points', 'Points', 'This session'),
                                 ('kt', 'Thrust coefficient kT', 'g per (1000 rpm)²'),
                                 ('r2', 'Fit quality R²', '1.000 = perfect T ∝ n²'),
                                 ('max', 'Max thrust', '--'),
                                 ('eff', 'Best efficiency', 'g/W · needs power data'),
                                 ('compare', 'Comparison', 'No saved run loaded')):
            m = ui.MetricCard(title, '--', None, note, accent=(key == 'kt'))
            stats.addWidget(m)
            self.curve_stat_cards[key] = m
        card.addLayout(stats)
        lay.addWidget(frame)

        frame, card = ui.card()
        grid = QGridLayout()
        grid.setSpacing(12)
        self.curve_plots = {}
        for ix, (key, title, xlab, ylab, color) in enumerate((
                ('thrust_pwm', 'Thrust vs PWM', 'PWM (µs)', 'Thrust (g)', 'thrust'),
                ('rpm_pwm', 'Speed vs PWM', 'PWM (µs)', 'Speed (rpm)', 'rpm'),
                ('thrust_rpm', 'Thrust vs speed', 'Speed (rpm)', 'Thrust (g)', 'thrust'),
                ('power_pwm', 'Electrical power vs PWM', 'PWM (µs)', 'Power (W)', 'watts'),
                ('eff_thrust', 'Efficiency vs thrust', 'Thrust (g)', 'Efficiency (g/W)', 'amps'))):
            plot = pg.PlotWidget(title=title)
            plot.addLegend(offset=(10, 10))
            theme.style_plot(plot)
            plot.setLabel('bottom', xlab)
            plot.setLabel('left', ylab)
            plot.setMinimumHeight(300)
            plot.setMenuEnabled(False)
            run = plot.plot([], [], pen=pg.mkPen(theme.c(color), width=2), symbol='o', symbolSize=8,
                            symbolBrush=theme.c(color), symbolPen=None, name='This session')
            cmp_curve = plot.plot([], [], pen=pg.mkPen(theme.c('compare'), width=1.5, style=Qt.PenStyle.DashLine),
                                  symbol='t', symbolSize=8, symbolBrush=theme.c('compare'), symbolPen=None,
                                  name='Comparison')
            fit = None
            if key == 'thrust_rpm':
                fit = plot.plot([], [], pen=pg.mkPen(theme.c('accent'), width=1.5, style=Qt.PenStyle.DotLine),
                                name='kT · n² fit')
            self.curve_plots[key] = (plot, run, cmp_curve, fit, color)
            grid.addWidget(plot, ix // 2, ix % 2)
        card.addLayout(grid)
        lay.addWidget(frame)
        lay.addStretch(1)
        return self._scroll_page(content)

    # --- hardware page ------------------------------------------------------------
    def _build_hardware_page(self):
        content, lay = self._page()
        cols = QHBoxLayout()
        cols.setSpacing(16)
        lay.addLayout(cols)
        ports = [p.device for p in serial.tools.list_ports.comports()]
        frame, card = ui.card()
        card.addWidget(ui.heading('Arduino Mega 2560 · stand controller'))
        self.mega_help = ui.help_text('')
        card.addWidget(self.mega_help)
        self.port_combo = QComboBox()
        self.port_combo.setEditable(True)
        self.port_combo.addItems(ports)
        saved = self.ui_settings.value('stand_port', '') or self.ui_settings.value('mega_port', '')
        if saved:
            self.port_combo.setCurrentText(saved)
        self.baud_combo = QComboBox()
        self.baud_combo.addItems(['115200', '57600', '230400'])
        self.baud_combo.setToolTip('The supplied firmware uses 115200.')
        btn_refresh = QPushButton('Refresh ports')
        btn_refresh.clicked.connect(self.refresh_ports)
        row = QHBoxLayout()
        row.addLayout(self._field('Port', self.port_combo), 2)
        row.addLayout(self._field('Baud rate', self.baud_combo), 1)
        row.addLayout(self._button_box(btn_refresh))
        card.addLayout(row)
        self.esc_type_combo = QComboBox()
        for key in proto.ESC_TYPES:
            self.esc_type_combo.addItem(proto.ESC_TYPE_NAMES[key], key)
        self.esc_type_combo.setCurrentIndex(proto.ESC_TYPES.index(self.esc_type))
        self.esc_type_combo.setToolTip('Which ESC and which Mega firmware the stand is set up for. '
                                       'Change it only while disarmed.')
        self.esc_type_combo.currentIndexChanged.connect(self.change_esc_type)
        card.addLayout(self._field('ESC type', self.esc_type_combo))
        self.esc_type_help = ui.help_text('')
        card.addWidget(self.esc_type_help)
        self.conn_button = QPushButton('CONNECT MEGA')
        self.conn_button.setMinimumHeight(44)
        theme.set_role(self.conn_button, 'primary')
        self.conn_button.clicked.connect(self.toggle_connection)
        card.addWidget(self.conn_button)
        self.conn_status = QLabel('MEGA: DISCONNECTED')
        self.conn_status.setWordWrap(True)
        card.addWidget(self.conn_status)
        card.addStretch(1)
        cols.addWidget(frame, 1)

        frame, card = ui.card()
        card.addWidget(ui.heading('Sensors on the Mega'))
        self.sensor_help = ui.help_text('')
        card.addWidget(self.sensor_help)
        grid = QGridLayout()
        grid.setHorizontalSpacing(14)
        grid.setVerticalSpacing(8)
        self.board_status, self.sensor_status, self.sensor_titles = {}, {}, {}
        for ix, (key, title) in enumerate((('mega', 'ESC control'), ('nano', 'Load cell · HX711'),
                                           ('opt', 'Speed · E18 optical'), ('bemf', 'Speed · Hobbywing back-EMF'),
                                           ('pwr', 'Power · Mauch sensor'), ('tlm', 'ESC telemetry link'))):
            name = QLabel(title)
            self.sensor_titles[key] = name
            value = QLabel('--')
            value.setWordWrap(True)
            value.setObjectName('mono')
            grid.addWidget(name, ix, 0)
            grid.addWidget(value, ix, 1)
            if key in BOARDS:
                self.board_status[key] = value
            else:
                self.sensor_status[key] = value
        grid.setColumnStretch(1, 1)
        card.addLayout(grid)
        card.addStretch(1)
        cols.addWidget(frame, 1)

        row = QHBoxLayout()
        row.setSpacing(16)
        frame, card = ui.card()
        card.addWidget(ui.heading('Logging and display'))
        self.refresh_combo = QComboBox()
        self.refresh_combo.addItems(['0.05', '0.10', '0.20', '0.50'])
        self.refresh_combo.setCurrentText(f'{self.sample_period_s:.2f}')
        self.refresh_combo.currentTextChanged.connect(self.change_refresh_rate)
        self.smooth_combo = QComboBox()
        self.smooth_combo.addItems(['OFF (raw)', '3 samples', '5 samples', '10 samples'])
        try:
            smooth_index = int(self.ui_settings.value('thrust_smoothing', 0))
        except (TypeError, ValueError):
            smooth_index = 0
        self.smooth_combo.setCurrentIndex(smooth_index if 0 <= smooth_index < 4 else 0)
        self.smooth_combo.currentIndexChanged.connect(self.change_thrust_smoothing)
        self.change_thrust_smoothing(self.smooth_combo.currentIndex())
        two = QHBoxLayout()
        two.addLayout(self._field('Log a row every (s)', self.refresh_combo), 1)
        two.addLayout(self._field('Thrust display smoothing', self.smooth_combo), 1)
        card.addLayout(two)
        card.addWidget(ui.help_text(
            'Rows combine the latest thrust sample, the latest speed / power line and the latest ESC report by '
            'PC receipt time; the age of each is logged. Smoothing averages fresh thrust samples for the display '
            'and the "Smooth" column; the raw value is always logged too. The Mega sends 1-20 samples/s '
            '(Motor setup page).'))
        card.addStretch(1)
        row.addWidget(frame, 1)

        frame, card = ui.card()
        card.addWidget(ui.heading('Diagnostics'))
        self.btn_show_diagnostics = QPushButton('Show last received lines')
        self.btn_show_diagnostics.setCheckable(True)
        self.btn_show_diagnostics.toggled.connect(self.toggle_raw_diagnostics)
        card.addWidget(self.btn_show_diagnostics, 0, Qt.AlignmentFlag.AlignLeft)
        self.rx_view = QLabel('')
        self.rx_view.setObjectName('console')
        self.rx_view.setWordWrap(True)
        self.rx_view.setTextInteractionFlags(Qt.TextInteractionFlag.TextSelectableByMouse)
        self.rx_view.hide()
        card.addWidget(self.rx_view)
        self.btn_wiring = QPushButton('Wiring reference  ▸')
        self.btn_wiring.setProperty('role', 'link')
        self.btn_wiring.setCheckable(True)
        self.btn_wiring.toggled.connect(self.toggle_wiring)
        card.addWidget(self.btn_wiring, 0, Qt.AlignmentFlag.AlignLeft)
        self.wiring_notice = QLabel('')
        self.wiring_notice.setObjectName('console')
        self.wiring_notice.hide()
        card.addWidget(self.wiring_notice)
        card.addStretch(1)
        row.addWidget(frame, 1)
        lay.addLayout(row)
        lay.addStretch(1)
        return self._scroll_page(content)

    # --- motor setup page -----------------------------------------------------------
    def _build_motor_setup_page(self):
        content, lay = self._page()
        row = QHBoxLayout()
        row.setSpacing(16)
        lay.addLayout(row)

        frame, card = ui.card()
        card.addWidget(ui.heading('ESC'))
        self.esc_help = ui.help_text('')
        card.addWidget(self.esc_help)
        btn_esc_arm = QPushButton('ESC ARM 10s')
        btn_esc_arm.clicked.connect(lambda: self.request_arm('ESCARM'))
        btn_reinit = QPushButton('REINITIALIZE PWM')
        theme.set_role(btn_reinit, 'warn')
        btn_reinit.clicked.connect(self.reinit_pwm)
        self.btn_reinit = btn_reinit
        two = QHBoxLayout()
        two.addWidget(btn_esc_arm)
        two.addWidget(btn_reinit)
        card.addLayout(two)
        card.addWidget(ui.help_text('Quick checks (ESC must be armed):'))
        btn_test = QPushButton('TEST 1200 2s')
        btn_test.clicked.connect(self.test_motor_pulse)
        btn_direct = QPushButton('DIRECT 1200')
        theme.set_role(btn_direct, 'warn')
        btn_direct.clicked.connect(lambda: self.send_direct_pwm(1200))
        two = QHBoxLayout()
        two.addWidget(btn_test)
        two.addWidget(btn_direct)
        card.addLayout(two)
        card.addStretch(1)
        row.addWidget(frame, 1)

        frame, card = ui.card()
        card.addWidget(ui.heading('Mega status'))
        grid = QGridLayout()
        grid.setSpacing(12)
        self.mega_info, self.mega_info_captions = {}, {}
        for ix, (key, title) in enumerate((('fw', 'Firmware'), ('state', 'State'), ('pwm', 'Output'),
                                           ('freq', 'PWM frequency'), ('vcc', 'Mega supply (USB 5 V)'))):
            box = QVBoxLayout()
            box.setSpacing(2)
            cap = ui.caption(title)
            self.mega_info_captions[key] = cap
            box.addWidget(cap)
            val = QLabel('--')
            val.setObjectName('readout')
            box.addWidget(val)
            grid.addLayout(box, ix // 2, ix % 2)
            self.mega_info[key] = val
        card.addLayout(grid)
        btn_id = QPushButton('Identify Mega again')
        btn_id.setToolTip('Ask the Mega for its firmware ID (stops the motor if it is running).')
        btn_id.clicked.connect(self.reidentify_mega)
        card.addWidget(btn_id, 0, Qt.AlignmentFlag.AlignLeft)
        card.addStretch(1)
        row.addWidget(frame, 1)

        frame, card = ui.card()
        self.setup_heading = ui.heading('PWM output and sensors')
        card.addWidget(self.setup_heading)
        self.in_freq = QLineEdit('50')
        btn_set_freq = QPushButton('Set')
        btn_set_freq.clicked.connect(self.send_pwm_freq)
        self.rpm_ppr_combo = QComboBox()
        self.rpm_ppr_combo.setEditable(True)
        self.rpm_ppr_combo.addItems(['1', '2', '3', '4', '6'])
        btn_set_rpm_ppr = QPushButton('Set')
        btn_set_rpm_ppr.clicked.connect(self.send_rpm_ppr)
        self.pole_pairs_combo = QComboBox()
        self.pole_pairs_combo.setEditable(True)
        self.pole_pairs_combo.addItems(['6', '7', '10', '12', '14'])
        self.pole_pairs_combo.setCurrentText('7')
        btn_set_pp = QPushButton('Set')
        btn_set_pp.clicked.connect(self.send_pole_pairs)
        self.rate_combo = QComboBox()
        self.rate_combo.addItems([str(r) for r in proto.NANO_RATES])
        self.rate_combo.setCurrentText('10')
        btn_set_rate = QPushButton('Set')
        btn_set_rate.clicked.connect(self.send_nano_rate)
        self.setup_rows = {}
        for key, label, edit, btn, note in (
                ('freq', 'ESC PWM frequency (Hz)', self.in_freq, btn_set_freq,
                 f'{proto.FREQ_MIN}-{proto.FREQ_MAX} Hz, Mega disarmed. Use a rate your ESC accepts.'),
                ('ppr', 'Optical sensor: pulses per revolution', self.rpm_ppr_combo, btn_set_rpm_ppr,
                 'Marks the E18-D80NK sees per turn: usually the number of propeller blades '
                 '(or reflective marks). Saved in the Mega.'),
                ('pp', 'Back-EMF sensor: motor pole pairs', self.pole_pairs_combo, btn_set_pp,
                 'Hobbywing pulses per turn = magnets ÷ 2 (count the magnets in the bell, or check the motor '
                 'data sheet: "14P" means 7). Saved in the Mega.'),
                ('rate', 'Report rate (samples/s)', self.rate_combo, btn_set_rate,
                 'Thrust, speed and power lines per second. Automated tests need 5 or more. '
                 'Speeds update 4 times a second.')):
            line = QHBoxLayout()
            label_lbl = QLabel(label)
            line.addLayout(self._field(label, edit, label_lbl), 1)
            line.addLayout(self._button_box(btn))
            card.addLayout(line)
            note_lbl = ui.help_text(note)
            card.addWidget(note_lbl)
            self.setup_rows[key] = (label_lbl, note_lbl, edit, btn, label, note)
        card.addStretch(1)
        lay.addWidget(frame)
        lay.addStretch(1)
        return self._scroll_page(content)

    # --- calibration page -------------------------------------------------------------
    def _build_calibration_page(self):
        content, lay = self._page()
        callout = QLabel('')
        self.cal_callout = callout
        callout.setObjectName('callout')
        callout.setWordWrap(True)
        lay.addWidget(callout)

        frame, card = ui.card()
        card.addWidget(ui.heading('Live calibration readings'))
        live = QGridLayout()
        live.setSpacing(12)
        self.cal_live = {}
        for ix, (key, title) in enumerate((('thrust', 'Thrust (g)'), ('raw', 'Raw HX711 counts'),
                                           ('rpm', 'Speed (rpm)'), ('state', 'Load-cell state'))):
            box = QFrame()
            box.setObjectName('inset')
            b = QVBoxLayout(box)
            b.setContentsMargins(14, 12, 14, 12)
            b.addWidget(ui.caption(title))
            value = QLabel('--')
            value.setObjectName('bigValue')
            value.setStyleSheet('font-size: 22px;')
            b.addWidget(value)
            live.addWidget(box, 0, ix)
            self.cal_live[key] = value
        card.addLayout(live)
        lay.addWidget(frame)

        frame, card = ui.card()
        card.addWidget(ui.heading('Stored in the Mega'))
        factors = QGridLayout()
        factors.setSpacing(12)
        self.cal_stored = {}
        for ix, (key, title) in enumerate((('factor', 'Thrust factor (counts/kg)'), ('ppr', 'Optical pulses/rev'),
                                           ('pp', 'Motor pole pairs'), ('rate', 'Report rate'),
                                           ('tare', 'Tare this session'))):
            b = QVBoxLayout()
            b.setSpacing(2)
            b.addWidget(ui.caption(title))
            value = QLabel('--')
            value.setObjectName('readout')
            b.addWidget(value)
            factors.addLayout(b, 0, ix)
            self.cal_stored[key] = value
        card.addLayout(factors)
        lay.addWidget(frame)

        steps = QHBoxLayout()
        steps.setSpacing(16)
        box, blay = ui.card()
        blay.addWidget(ui.heading('Load cell'))
        btn_tare = QPushButton('1. TARE LOAD CELL')
        btn_tare.clicked.connect(self.tare_load_cell)
        btn_cal = QPushButton('2. CAL THRUST')
        theme.set_role(btn_cal, 'primary')
        btn_cal.clicked.connect(self.calibrate_load_cell)
        btn_read = QPushButton('SHOW / REFRESH ALL')
        btn_read.clicked.connect(self.read_nano_settings)
        for b in (btn_tare, btn_cal, btn_read):
            blay.addWidget(b)
        factor_row = QHBoxLayout()
        factor_row.addWidget(QLabel('Scaling factor'))
        self.in_factor = QLineEdit()
        self.in_factor.setObjectName('mono')
        self.in_factor.setPlaceholderText('counts/kg, e.g. -70100.9')
        factor_row.addWidget(self.in_factor, 1)
        btn_factor = QPushButton('Set factor')
        btn_factor.clicked.connect(self.set_load_cell_factor)
        factor_row.addWidget(btn_factor)
        blay.addLayout(factor_row)
        blay.addWidget(ui.help_text(
            'TARE averages 10 HX711 samples as the new zero (kept until the Mega restarts; it also tares '
            'itself at every start-up). CAL THRUST averages 10 samples with the mass applied and saves '
            'counts/kg in EEPROM. If the same load cell and HX711 were calibrated before (e.g. on the old '
            'Nano), type that factor in Scaling factor and press Set factor instead: no weighing needed. '
            'Needs Mega firmware with the FACTOR command.'))
        blay.addStretch(1)
        steps.addWidget(box, 1)

        box, clay = ui.card()
        clay.addWidget(ui.heading('Known-weight check'))
        clay.addWidget(ui.help_text(
            'Optional, after calibrating: checks the reading against a second known mass without changing '
            'anything in the Mega. The result is saved under thrust_calibration_checks.'))
        grid = QGridLayout()
        grid.setHorizontalSpacing(12)
        grid.setVerticalSpacing(8)
        self.check_mass = QDoubleSpinBox()
        self.check_mass.setRange(1, 200000)
        self.check_mass.setDecimals(1)
        self.check_mass.setValue(float(self.ui_settings.value('check_mass_g', 500)))
        self.check_tol = QDoubleSpinBox()
        self.check_tol.setRange(0.1, 25)
        self.check_tol.setDecimals(1)
        self.check_tol.setValue(1.0)
        grid.addLayout(self._field('Known mass (g)', self.check_mass), 0, 0)
        grid.addLayout(self._field('Allowed error (%)', self.check_tol), 0, 1)
        self.btn_check_zero = QPushButton('1. CHECK ZERO (unloaded)')
        self.btn_check_zero.clicked.connect(self.check_zero)
        self.btn_check_weight = QPushButton('2. CAPTURE WEIGHT / VERIFY / SAVE CSV')
        theme.set_role(self.btn_check_weight, 'primary')
        self.btn_check_weight.clicked.connect(self.verify_known_weight)
        grid.addWidget(self.btn_check_zero, 1, 0)
        grid.addWidget(self.btn_check_weight, 1, 1)
        clay.addLayout(grid)
        res = QHBoxLayout()
        self.check_expected = QLabel('Expected: -- g')
        self.check_measured = QLabel('Measured: -- g')
        self.check_error_lbl = QLabel('Error: -- %')
        for w in (self.check_expected, self.check_measured, self.check_error_lbl):
            w.setObjectName('mono')
            res.addWidget(w)
        clay.addLayout(res)
        self.check_status = ui.help_text('Unload the stand, then CHECK ZERO.')
        clay.addWidget(self.check_status)
        clay.addStretch(1)
        steps.addWidget(box, 2)
        lay.addLayout(steps)

        self.power_frame = self._build_power_card()
        lay.addWidget(self.power_frame)
        self.amps_frame = self._build_amps_card()
        lay.addWidget(self.amps_frame)

        self.cal_status_lbl = QLabel('Calibration status: connect the Mega, then press SHOW / REFRESH ALL.')
        self.cal_status_lbl.setObjectName('console')
        self.cal_status_lbl.setWordWrap(True)
        lay.addWidget(self.cal_status_lbl)
        lay.addStretch(1)
        return self._scroll_page(content)

    def _build_power_card(self):
        frame, card = ui.card()
        card.addWidget(ui.heading('Mauch power sensor'))
        card.addWidget(ui.help_text(
            'V = pin volts × voltage scale.  A = (pin volts − zero offset) × current scale.  Take both scales '
            'from the calibration sheet that came with your Mauch sensor (V/V and A/V), then check against a '
            'multimeter and adjust. Until both scales are set, V and A show plain pin volts. ZERO CURRENT '
            'measures the offset with the ESC battery disconnected or the motor stopped (Mega disarmed).'))
        live = QHBoxLayout()
        live.setSpacing(12)
        self.pwr_live = {}
        for key, title in (('volts', 'Voltage'), ('amps', 'Current'), ('watts', 'Power'), ('state', 'State')):
            box = QFrame()
            box.setObjectName('inset')
            b = QVBoxLayout(box)
            b.setContentsMargins(14, 10, 14, 10)
            b.addWidget(ui.caption(title))
            value = QLabel('--')
            value.setObjectName('bigValue')
            value.setStyleSheet('font-size: 20px;')
            b.addWidget(value)
            live.addWidget(box, 1)
            self.pwr_live[key] = value
        card.addLayout(live)
        row = QHBoxLayout()
        row.setSpacing(12)
        self.in_vmult = QLineEdit(str(self.ui_settings.value('pwr_vmult', '')))
        self.in_vmult.setPlaceholderText('e.g. 15.7')
        self.in_ampv = QLineEdit(str(self.ui_settings.value('pwr_ampv', '')))
        self.in_ampv.setPlaceholderText('e.g. 52.4')
        self.in_aofs = QLineEdit(str(self.ui_settings.value('pwr_aofs', '')))
        self.in_aofs.setPlaceholderText('e.g. 0.50')
        for label, edit, cmd in (('Voltage scale (V per pin volt)', self.in_vmult, 'VMULT'),
                                 ('Current scale (A per pin volt)', self.in_ampv, 'AMPV'),
                                 ('Zero offset (pin volts at 0 A)', self.in_aofs, 'AOFS')):
            btn = QPushButton('Set')
            btn.clicked.connect(lambda _=False, c=cmd, e=edit: self.send_power_value(c, e))
            box = QHBoxLayout()
            box.addLayout(self._field(label, edit), 1)
            box.addLayout(self._button_box(btn))
            row.addLayout(box, 1)
        card.addLayout(row)
        buttons = QHBoxLayout()
        btn_zero = QPushButton('ZERO CURRENT (no current flowing)')
        btn_zero.clicked.connect(self.zero_current)
        buttons.addWidget(btn_zero)
        buttons.addStretch(1)
        self.pwr_stored_lbl = QLabel('Stored: --')
        self.pwr_stored_lbl.setObjectName('mono')
        buttons.addWidget(self.pwr_stored_lbl)
        card.addLayout(buttons)
        return frame

    # --- ESC current correction (APD) ----------------------------------------------------------
    def _build_amps_card(self):
        frame, card = ui.card()
        card.addWidget(ui.heading('ESC current correction'))
        card.addWidget(ui.help_text(
            'Corrects the current from the ESC telemetry with readings from your watt meter. Hold a steady '
            'throttle, type what the watt meter shows, then Add reading. Use at least three throttles, from about '
            '55 % up to the highest you test. Or double-click a captured point, type its watt-meter current '
            f'there, and use Take from captured points. While the ESC reports less than {ESC_AMPS_MIN:g} A with the '
            'motor running, its value is not usable and current, power and g/W show --.'))
        row = QHBoxLayout()
        row.setSpacing(12)
        self.amps_live_lbl = QLabel('--')
        self.amps_live_lbl.setObjectName('readout')
        row.addLayout(self._field('ESC reports now', self.amps_live_lbl), 1)
        self.in_meter_amps = QLineEdit()
        self.in_meter_amps.setObjectName('mono')
        self.in_meter_amps.setPlaceholderText('e.g. 45.0')
        self.in_meter_amps.returnPressed.connect(self.add_amps_reading)
        row.addLayout(self._field('Watt meter shows (A)', self.in_meter_amps), 1)
        for text, slot in (('Add reading', self.add_amps_reading),
                           ('Take from captured points', self.take_amps_from_points),
                           ('Remove selected', self.remove_amps_reading), ('Load Run 3', self.load_run3_readings),
                           ('Reset to 0', self.reset_amps_correction)):
            btn = QPushButton(text)
            btn.clicked.connect(lambda _=False, f=slot: f())
            if text == 'Add reading':
                theme.set_role(btn, 'primary')
            elif text == 'Load Run 3':
                btn.setToolTip('Use the watt-meter readings of 23 Dec 2026, Run 3 (60 to 100 % throttle).')
            elif text == 'Reset to 0':
                btn.setToolTip('Remove the correction at once: the ESC current is then used as it is.')
            row.addLayout(self._button_box(btn))
        card.addLayout(row)
        self.amps_table = QTableWidget(0, 4)
        self.amps_table.setHorizontalHeaderLabels(['ESC A', 'Watt meter A', 'Corrected A', 'Error A'])
        self.amps_table.verticalHeader().hide()
        self.amps_table.setEditTriggers(QAbstractItemView.EditTrigger.NoEditTriggers)
        self.amps_table.setSelectionBehavior(QAbstractItemView.SelectionBehavior.SelectRows)
        self.amps_table.horizontalHeader().setSectionResizeMode(QHeaderView.ResizeMode.Stretch)
        self.amps_table.setFixedHeight(200)
        card.addWidget(self.amps_table)
        self.amps_fit_lbl = QLabel('')
        self.amps_fit_lbl.setObjectName('mono')
        self.amps_fit_lbl.setWordWrap(True)
        card.addWidget(self.amps_fit_lbl)
        self._refresh_amps_card()
        return frame

    def _load_amps_readings(self):
        saved = self.ui_settings.value('apd_amps_readings')
        if saved is None:                    # never changed or reset on this PC
            return list(ESC_AMPS_RUN3)
        try:
            pairs = [(float(e), float(m)) for e, m in json.loads(saved)]
            if pairs:
                fit_current(pairs)
            return pairs
        except (TypeError, ValueError):
            return []

    def _set_amps_readings(self, pairs):
        """Use these readings from now on; rows and points already recorded are not changed."""
        pairs = sorted(pairs)
        try:
            fit = fit_current(pairs) if pairs else None
        except ValueError as exc:
            QMessageBox.warning(self, 'ESC current correction', f'Not changed: {exc}. Check the watt-meter '
                                'readings, or clear them and start again.')
            return False
        self.amps_readings, self.amps_fit = pairs, fit
        self.ui_settings.setValue('apd_amps_readings', json.dumps(pairs))
        self._refresh_amps_card()
        self.log('ESC current correction: ' + self._amps_fit_text())
        return True

    def _amps_fit_text(self):
        if not self.amps_fit:
            return 'none, the ESC reading is used as it is'
        adds = [m - e for e, m in self.amps_fit]
        lo, hi = min(adds), max(adds)
        return ('adds ' + (f'{lo:+.1f} A' if hi - lo < 0.05 else f'{lo:+.1f} to {hi:+.1f} A, depending on the current'))

    def _refresh_amps_card(self):
        self.amps_table.setRowCount(len(self.amps_readings))
        for r, (esc, meter) in enumerate(self.amps_readings):
            fixed = self.correct_amps(esc)
            for c, text in enumerate((f'{esc:.2f}', f'{meter:.2f}', f'{fixed:.2f}', f'{fixed - meter:+.2f}')):
                item = QTableWidgetItem(text)
                item.setTextAlignment(Qt.AlignmentFlag.AlignRight | Qt.AlignmentFlag.AlignVCenter)
                self.amps_table.setItem(r, c, item)
        text = 'Correction: ' + self._amps_fit_text()
        if self.amps_fit:
            lo, hi = self.amps_readings[0][1], self.amps_readings[-1][1]
            text += (f'\nChecked {f"at {lo:.0f} A only" if len(self.amps_readings) == 1 else f"from {lo:.0f} to {hi:.0f} A"}'
                     f' · largest error {max(abs(self.correct_amps(e) - m) for e, m in self.amps_readings):.1f} A'
                     f'\nBelow about {max(0.0, self.correct_amps(ESC_AMPS_MIN)):.0f} A there is no usable reading, '
                     'so the current limit cannot act there.')
        self.amps_fit_lbl.setText(text)

    def correct_amps(self, esc_amps):
        if not self.amps_fit:
            return esc_amps
        return correct_current(self.amps_fit, esc_amps)

    def _steady_esc_amps(self):
        """(mean ESC amps over the Average window, reason it cannot be used)."""
        if not (self.running_apd() and self.aux_fresh() and self.tlm_fresh() and self.time_h):
            return None, 'No ESC telemetry. Arm and run the motor first.'
        if self.applied_pwm <= 1000:
            return None, 'The motor is not running.'
        start = bisect.bisect_left(self.time_h, self.time_h[-1] - self._capture_window_s())
        if len({p for p in self.pwm_h[start:] if finite(p)}) > 1:
            return None, 'The throttle changed during the last few seconds. Wait until it is steady.'
        raw = self._usable_mean(self.amps_raw_h[start:])
        if not finite(raw):
            return None, (f'The ESC reports less than {ESC_AMPS_MIN:g} A here, which is not usable. '
                          'Use a higher throttle.')
        return raw, ''

    def _capture_window_s(self):
        try:
            return max(0.2, float(self.in_capture_avg_s.text()))
        except ValueError:
            return 3.0

    @staticmethod
    def _usable_mean(raw):
        """Mean ESC amps; NaN when over 10 % of it is the stuck near-zero value (the mean would be wrong)."""
        vals = [v for v in raw if finite(v)]
        if not vals or sum(v < ESC_AMPS_MIN for v in vals) > 0.1 * len(vals):
            return float('nan')
        return sum(vals) / len(vals)

    @staticmethod
    def _parse_amps(text):
        try:
            value = float(text.strip().replace(',', '.'))
        except ValueError:
            return None
        return value if finite(value) and 0 < value <= 500 else None

    def add_amps_reading(self):
        meter = self._parse_amps(self.in_meter_amps.text())
        if meter is None:
            QMessageBox.warning(self, 'ESC current correction', 'Type the watt-meter current in amps, e.g. 45.0.')
            return
        raw, why = self._steady_esc_amps()
        if raw is None:
            QMessageBox.warning(self, 'ESC current correction', why)
            return
        if self._set_amps_readings(self.amps_readings + [(round(raw, 3), meter)]):
            self.in_meter_amps.clear()
            self.status_lbl.setText(f'STATUS: ESC {raw:.1f} A = WATT METER {meter:.1f} A ADDED')

    def take_amps_from_points(self):
        metered = [p for p in self.points if finite(p.get('amps_meter'))]
        new = [(round(p['amps_raw'], 3), p['amps_meter']) for p in metered if finite(p.get('amps_raw'))]
        new = [pair for pair in new if pair not in self.amps_readings]
        if not new:
            QMessageBox.warning(self, 'ESC current correction',
                                'No new readings. Double-click a captured point and type its watt-meter current '
                                f'first. Points where the ESC reports less than {ESC_AMPS_MIN:g} A cannot be used.')
            return
        if self._set_amps_readings(self.amps_readings + new):
            self.status_lbl.setText(f'STATUS: {len(new)} WATT-METER READING(S) ADDED')

    def remove_amps_reading(self):
        rows = {i.row() for i in self.amps_table.selectedIndexes()}
        if rows:
            self._set_amps_readings([p for i, p in enumerate(self.amps_readings) if i not in rows])

    def reset_amps_correction(self):
        """One click, no question: the removed readings stay in the event log."""
        if self.amps_readings:
            self.log('Removed watt-meter readings (ESC A = meter A): '
                     + ', '.join(f'{e:g} = {m:g}' for e, m in self.amps_readings))
        self._set_amps_readings([])
        self.status_lbl.setText('STATUS: CURRENT CORRECTION RESET TO 0 - ESC VALUE USED AS IT IS')

    def load_run3_readings(self):
        if self._set_amps_readings(list(ESC_AMPS_RUN3)):
            self.status_lbl.setText('STATUS: CURRENT CORRECTION FROM RUN 3 LOADED')

    def enter_meter_current(self, row):
        """APD: replace a captured point's current with the watt-meter value; power and g/W follow."""
        if self.esc_type != proto.ESC_APD or not 0 <= row < len(self.points):
            return
        point = self.points[row]
        now = point['amps'] if finite(point['amps']) else 0.0
        meter, ok = QInputDialog.getDouble(
            self, f'Point {row + 1}', f'Watt-meter current at point {row + 1} (A):', now, 0.0, 500.0, 2)
        if not ok or meter <= 0 or not any(p is point for p in self.points):
            return
        point['amps'] = point['amps_meter'] = meter
        point['watts'] = point['volts'] * meter
        point['eff'] = efficiency(point['thrust'], point['watts'])
        row = next(i for i, p in enumerate(self.points) if p is point)
        for col, (_title, key) in enumerate(self.POINT_COLUMNS):
            if key in ('amps', 'watts', 'eff'):
                self.points_table.item(row, col).setText(self._point_text(key, point[key]))
        self.log(f'Point {row + 1}: watt-meter current {meter:g} A entered')
        self.status_lbl.setText(f'STATUS: POINT {row + 1} USES THE WATT-METER CURRENT')
        self.refresh_curves()

    # --- ESC type --------------------------------------------------------------------------
    WIRING_TEXT = {
        proto.ESC_OTHER: (
            'MEGA 2560, everything on one board (Hardware\\Wiring, Rev C)\n'
            '  ESC signal → D11 · ESC signal GND → power-header GND (twist S and G)\n'
            '  HX711 SCK → D22 · DT → D24 · VCC → end-header 5V · GND → top-header GND\n'
            '  Load cell E+/E−/A+/A− → HX711 only\n'
            '  E18-D80NK black → D20 · brown → end-header 5V · blue → ICSP pin 6 (GND)\n'
            '  Hobbywing RPM signal → D2 · + → ICSP pin 2 (5V) · − → end-header GND\n'
            '  Mauch current → A0 · voltage → A1 · GND → power-header GND\n'
            '  Mauch 5V → power-header 5V only if the sensor needs supply\n'
            '  Power: USB only. Keep a physical way to cut the ESC battery.'),
        proto.ESC_APD: (
            'MEGA 2560 + APD 120F3 (Hardware\\Wiring\\APD_120F3_Telemetry)\n'
            '  ESC S → D11 (DShot300) · ESC T → D19 (RX1, telemetry) · ESC G → power-header GND\n'
            '  (twist T, S and G together, run them along the power leads)\n'
            '  HX711 SCK → D22 · DT → D24 · VCC → end-header 5V · GND → ICSP pin 6\n'
            '  Load cell E+/E−/A+/A− → HX711 only\n'
            '  E18-D80NK (optional) black → D20 · brown → ICSP pin 2 (5V) · blue → end-header GND\n'
            '  No Mauch or Hobbywing sensor: pack → XT90 → ESC directly\n'
            '  Power: USB only. Keep a physical way to cut the ESC battery.'),
    }

    def running_apd(self):
        """The Mega runs the APD build (falls back to the chosen ESC type before it is identified)."""
        fw = self.boards['mega'].firmware
        return proto.firmware_esc_type(fw) == proto.ESC_APD if fw else self.esc_type == proto.ESC_APD

    def tlm_fresh(self, max_age=None):
        """APD build: the ESC telemetry in the last TLM line is recent."""
        m = self.tlm
        if m is None or m['age_ms'] is None or m['age_ms'] > proto.TLM_STALE_MS:
            return False
        return now_s() - m['t'] <= (max_age if max_age is not None else max(AUX_STALE_MIN_S, self.nano_stale_s()))

    @property
    def power_ok(self):
        """Volts / amps in AUX are real values: fresh ESC telemetry (APD) or a calibrated Mauch sensor."""
        return self.tlm_fresh() if self.running_apd() else bool(self.pwr_calibrated)

    def change_esc_type(self, index):
        new = self.esc_type_combo.itemData(index)
        if new not in proto.ESC_TYPES or new == self.esc_type:
            return
        if self.mega_state != 'DISARMED' or self.auto is not None:
            self.esc_type_combo.blockSignals(True)
            self.esc_type_combo.setCurrentIndex(proto.ESC_TYPES.index(self.esc_type))
            self.esc_type_combo.blockSignals(False)
            QMessageBox.warning(self, 'ESC type', 'Disarm the ESC before changing the ESC type.')
            return
        self.esc_type = new
        self.ui_settings.setValue('esc_type', new)
        self.log(f'ESC type set to {proto.ESC_TYPE_NAMES[new]}.')
        self._apply_esc_type()
        self._refresh_connection_ui()

    def _apply_esc_type(self):
        """Names, help texts and which cards show, for the chosen ESC type."""
        apd = self.esc_type == proto.ESC_APD
        fw = proto.ESC_TYPE_FIRMWARE[self.esc_type]
        self.esc_type_help.setText(
            f'Needs Firmware\\{fw}. APD 120F3 only: the Mega drives the ESC with DShot300 and reads its '
            'telemetry (V, A, mAh, eRPM, temperature), so the Mauch and Hobbywing sensors are not used. V, A and '
            'ESC speed read -- until you arm: the ESC answers only DShot frames.' if apd else
            f'Needs Firmware\\{fw} (V18): PWM to any ESC, with the Mauch current / voltage sensor and the '
            'Hobbywing back-EMF RPM sensor.')
        self.mega_help.setText(
            ('One USB cable: the Mega drives the APD 120F3 with DShot300 and reads its telemetry, the load cell '
             'and the E18 optical sensor. ' if apd else
             'One USB cable: the Mega drives the ESC signal and reads the load cell, both RPM sensors and the '
             'Mauch sensor. ')
            + 'Opening the port restarts it, and it tares the load cell as it starts: keep the stand unloaded and '
              'the propeller still while connecting. It ignores motor commands unless this program sends a '
              'heartbeat, and stops the motor by itself if this PC goes silent for 1.5 s.')
        self.sensor_help.setText(
            'The motor can run only while the Mega reports the ESC state and the load cell sends fresh thrust '
            'samples. ' + ('The ESC telemetry and the optical sensor are logged and shown, but do not block the '
                           'motor.' if apd else
                           'The RPM sensors and the Mauch sensor are logged and shown, but do not block the motor.'))
        self.sensor_titles['bemf'].setText('Speed · ESC eRPM' if apd else 'Speed · Hobbywing back-EMF')
        self.sensor_titles['pwr'].setText('Power · ESC telemetry' if apd else 'Power · Mauch sensor')
        for w in (self.sensor_titles['tlm'], self.sensor_status['tlm']):
            w.setVisible(apd)
        self.wiring_notice.setText(self.WIRING_TEXT[self.esc_type])

        self.rpm2_card.title_lbl.setText('SPEED · ESC' if apd else 'SPEED · BACK-EMF')
        self.rpm2_card.note_lbl.setText('APD eRPM ÷ pole pairs' if apd else 'Hobbywing sensor')
        self.esc_tlm_card.setVisible(apd)
        self.limit_widgets['esc_temp'].setVisible(apd)
        self._refresh_limits_card()
        self.cell_card.setVisible(not apd)
        chip = self.channel_chips['esc_temp']
        chip.setVisible(apd)
        if apd and not self.ui_settings.value('esc_temp_chip_set', False, type=bool):
            self.ui_settings.setValue('esc_temp_chip_set', True)     # first time in APD mode: show it
            chip.setChecked(True)
        self._channels_changed()
        self.points_table.setColumnHidden([c[1] for c in self.POINT_COLUMNS].index('esc_temp'), not apd)
        speed2 = 'Speed ESC' if apd else 'Speed BEMF'
        self.channel_chips['rpm2'].setText(f'●  {speed2}')
        self.chart_names['rpm2'].setText(speed2)
        col = [c[1] for c in self.POINT_COLUMNS].index('rpm2')
        self.points_table.setHorizontalHeaderItem(col, QTableWidgetItem('RPM ESC' if apd else 'RPM BEMF'))

        self.esc_help.setText(
            'The Mega sends no DShot frames until you arm: the ESC beeps "no signal" until then. Arming sends '
            'DShot 0 (motor stopped) and the APD plays its DShot tones; after STOP it sends DShot 0 for 1 s, then '
            'the frames stop again. Throttle keeps the 1000-2000 µs scale: 1000 = stop, 1001-2000 = DShot '
            '48-2047. ESC ARM 10s holds zero throttle for 10 s so you can connect the ESC battery safely. '
            'REINITIALIZE restarts the DShot timer (disarmed only).' if apd else
            'The Mega sends no ESC pulses until you arm: the ESC beeps "no signal" until then. Arming starts '
            '1000 µs; after STOP it holds 1000 µs for 1 s, then the pulses stop again. ESC ARM 10s holds 1000 µs '
            'for 10 s so you can connect the ESC battery safely, then leaves the ESC armed at idle. REINITIALIZE '
            'restarts the PWM timer (disarmed only). No ESC throttle-range calibration; output is 1000-2000 µs '
            '(lower it with the throttle ceiling).')
        self.btn_reinit.setText('REINITIALIZE DSHOT' if apd else 'REINITIALIZE PWM')
        self.mega_info_captions['freq'].setText('ESC SIGNAL' if apd else 'PWM FREQUENCY')
        self.setup_heading.setText('ESC signal and sensors' if apd else 'PWM output and sensors')
        f_lbl, f_note, f_edit, f_btn, f_label, f_text = self.setup_rows['freq']
        f_edit.setEnabled(not apd)
        f_btn.setEnabled(not apd)
        f_note.setText('Not used with the APD build: DShot300 sends 1000 frames a second.' if apd else f_text)
        p_lbl, p_note, _e, _b, p_label, p_text = self.setup_rows['pp']
        p_lbl.setText('ESC telemetry: motor pole pairs' if apd else p_label)
        p_note.setText('ESC speed = eRPM ÷ pole pairs; pole pairs = magnets ÷ 2 (count the magnets in the bell, '
                       'or check the motor data sheet: "14P" means 7). Saved in the Mega.' if apd else p_text)

        self.cal_callout.setText(
            'Load cell: motor disarmed and propeller still. TARE with the stand unloaded, hang a known mass '
            'so it pulls in the thrust direction, then CAL THRUST with that mass in grams. The factor is saved '
            'in the Mega. Check it afterwards with a different known mass below.  '
            'Speed: set pulses per revolution and pole pairs on the Motor setup page.  '
            + ('Power: comes from the ESC telemetry. Correct its current with your watt meter below.' if apd else
               'Power: enter the Mauch sensor values below.'))
        self.power_frame.setVisible(not apd)
        self.amps_frame.setVisible(apd)
        self.points_table.setToolTip('Double-click a point to type the current your watt meter showed.' if apd else '')

    def _build_log_page(self):
        page = QWidget()
        lay = QVBoxLayout(page)
        lay.setContentsMargins(0, 2, 6, 12)
        lay.setSpacing(10)
        top = QHBoxLayout()
        top.addWidget(ui.help_text('Every message from the Mega (except the regular data lines), and every '
                                   'command this PC sent (the heartbeat is not listed).'), 1)
        btn_save = QPushButton('Save log…')
        btn_save.clicked.connect(self.save_event_log)
        btn_clear = QPushButton('Clear log')
        top.addWidget(btn_save)
        top.addWidget(btn_clear)
        lay.addLayout(top)
        self.log_txt = QTextEdit()
        self.log_txt.setReadOnly(True)
        self.log_txt.document().setMaximumBlockCount(5000)
        btn_clear.clicked.connect(self.log_txt.clear)
        lay.addWidget(self.log_txt, 1)
        return page

    def log(self, text):
        self.log_txt.append(f'[{stamp()}] {text}')

    def _later(self, ms, callback):
        """Run callback once after ms; the timer belongs to this window and dies with it."""
        timer = QTimer(self)
        timer.setSingleShot(True)
        timer.timeout.connect(callback)
        timer.timeout.connect(timer.deleteLater)
        timer.start(ms)

    # ========================================================== UI behaviour ==
    def _apply_theme(self, mode):
        theme.set_mode(mode)
        QApplication.instance().setStyleSheet(theme.stylesheet())
        self.ui_settings.setValue('theme', theme.mode)
        self.theme_seg.set_index(0 if theme.mode == 'light' else 1)
        for metric in self.metric_cards:
            metric.restyle()
        for key, curve in self.curves.items():
            curve.setPen(pg.mkPen(theme.c(key), width=2))
        for key, (_row, value, _rng, _unit) in self.chart_rows.items():
            value.setStyleSheet(f'color: {theme.c(key)};')
            self.channel_chips[key].setStyleSheet(
                f'QPushButton#chip {{ border: 1px solid {theme.c("line")}; }}'
                f'QPushButton#chip:checked {{ border-color: {theme.c(key)}; }}')
        for _key, (_plot, run, cmp_curve, fit, color) in self.curve_plots.items():
            run.setPen(pg.mkPen(theme.c(color), width=2))
            run.setSymbolBrush(theme.c(color))
            cmp_curve.setPen(pg.mkPen(theme.c('compare'), width=1.5, style=Qt.PenStyle.DashLine))
            cmp_curve.setSymbolBrush(theme.c('compare'))
            if fit is not None:
                fit.setPen(pg.mkPen(theme.c('accent'), width=1.5, style=Qt.PenStyle.DotLine))
        self._paint_icons()
        self.step_preview.update()

    def _paint_icons(self):
        def icon_pixmap(path, color, size, box=24, extra=''):
            svg = (f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {box} {box}">{extra}'
                   f'<path d="{path}" fill="none" stroke="{color}" stroke-width="1.8" '
                   'stroke-linecap="round" stroke-linejoin="round"/></svg>')
            pix = QPixmap(size * 2, size * 2)
            pix.fill(Qt.GlobalColor.transparent)
            if QSvgRenderer is None:
                return pix
            painter = QPainter(pix)
            QSvgRenderer(svg.encode()).render(painter)
            painter.end()
            pix.setDevicePixelRatio(2)
            return pix
        for b in self.nav_buttons:
            icon = QIcon()
            icon.addPixmap(icon_pixmap(self.NAV_ICONS[b.icon_key], theme.c('muted'), 18),
                           QIcon.Mode.Normal, QIcon.State.Off)
            icon.addPixmap(icon_pixmap(self.NAV_ICONS[b.icon_key], theme.c('accent'), 18),
                           QIcon.Mode.Normal, QIcon.State.On)
            b.setIcon(icon)
            b.setIconSize(QSize(18, 18))
        self.brand_logo.setPixmap(icon_pixmap(
            'M15 7v16M8 12h14M10 12l5-5 5 5', theme.c('accent'), 30, 30,
            f'<rect x="1" y="1" width="28" height="28" rx="8" fill="none" stroke="{theme.c("accent")}" stroke-width="2"/>'))

    def _channels_changed(self, *_):
        shown = [k for k, chip in self.channel_chips.items() if chip.isChecked()]
        apd = getattr(self, 'esc_type', proto.ESC_OTHER) == proto.ESC_APD
        for key, (row, _v, _r, _u) in self.chart_rows.items():
            row.setVisible(key in shown and (apd or key != 'esc_temp'))
        self.ui_settings.setValue('chart_channels', shown)

    def _window_changed(self, index):
        self.chart_window_s = (10, 30, 60)[index]
        self.ui_settings.setValue('chart_window', self.chart_window_s)
        self.chart_left_lbl.setText(f'−{self.chart_window_s} s')
        self._last_graph_refresh = 0.0

    def _refresh_ramp_options(self, *_):
        self.ramp_options.setVisible(self.mode_ramp.isChecked())
        self.ui_settings.setValue('throttle_mode', 1 if self.mode_ramp.isChecked() else 0)

    @property
    def safe_max_pwm(self):
        ceiling = int(self.limits.get('max_pwm', 0) or 0)
        top = self.mega_max_pwm
        return ceiling if 1000 < ceiling <= top else top

    def _apply_ceiling(self):
        top = self.safe_max_pwm
        self.pwm_slider.setRange(1000, top)
        self.pwm_validator.setTop(top)
        for i, lbl in enumerate(self.tick_labels):
            lbl.setText(str(round(1000 + (top - 1000) * i / 4)))
        self._refresh_target_labels()

    def _target_value(self):
        text = self.in_pwm.text().strip()
        return int(text) if text.isdigit() else None

    def _target_text_edited(self, text):
        value = int(text) if text.strip().isdigit() else None
        if value is not None and 1000 <= value <= self.safe_max_pwm:
            self.pwm_slider.blockSignals(True)
            self.pwm_slider.setValue(value)
            self.pwm_slider.blockSignals(False)
        self._refresh_target_labels()

    def _slider_moved(self, value):
        self.in_pwm.setText(str(value))
        self._refresh_target_labels()

    def nudge_target(self, delta):
        value = self._target_value() or 1000
        value = max(1000, min(self.safe_max_pwm, value + delta))
        self.in_pwm.setText(str(value))
        self.pwm_slider.setValue(value)
        self._refresh_target_labels()

    def _refresh_target_labels(self):
        if not hasattr(self, 'btn_apply'):
            return
        value = self._target_value()
        if value is None or not 1000 <= value <= self.safe_max_pwm:
            self.throttle_pct_lbl.setText('--')
            self.btn_apply.setText('Apply')
            return
        self.throttle_pct_lbl.setText(f'{throttle_pct(value):.0f}%')
        self.btn_apply.setText(f'Apply {value} µs')

    def keyPressEvent(self, event):
        if event.key() == Qt.Key.Key_Left:
            self.nudge_target(-10)
        elif event.key() == Qt.Key.Key_Right:
            self.nudge_target(10)
        else:
            super().keyPressEvent(event)

    def toggle_raw_diagnostics(self, visible):
        self.rx_view.setVisible(bool(visible))
        self.btn_show_diagnostics.setText('Hide received lines' if visible else 'Show last received lines')
        self._refresh_rx_view()

    def toggle_wiring(self, visible):
        self.wiring_notice.setVisible(bool(visible))
        self.btn_wiring.setText('Hide wiring reference  ▾' if visible else 'Wiring reference  ▸')

    def _refresh_rx_view(self):
        if not self.rx_view.isVisible():
            return
        parts = []
        for name in BOARDS:
            b = self.boards[name]
            parts.append(f'{name.upper()} ({b.port or "no port"}) · {b.rx_count} lines')
            parts.extend('  ' + line for line in b.last_lines)
        self.rx_view.setText('\n'.join(parts))

    def auto_zoom_graphs(self):
        for graph in self.graphs.values():
            graph.enableAutoRange(axis=pg.ViewBox.YAxis, enable=True)
        self.status_lbl.setText('STATUS: CHANNELS AUTO-SCALED')

    def update_clock(self):
        self.clock_lbl.setText(datetime.now().strftime('%H:%M:%S'))
        self._refresh_connection_ui()
        self._refresh_rx_view()
        self._refresh_nano_rate()
        ac = self.auto_capture
        if ac is not None and now_s() - ac['last_tick'] > 1.5 + self.sample_period_s:
            self.auto_capture_status.setText('Waiting for data')

    def change_refresh_rate(self, text):
        try:
            period = float(text)
        except ValueError:
            return
        self.sample_period_s = period
        self.log_timer.setInterval(int(period * 1000))
        self.status_lbl.setText(f'STATUS: LOG REFRESH SET {period:g}s')
        self.log(f'Log refresh set to {period:g} s')

    def change_thrust_smoothing(self, index):
        window = SMOOTHING_WINDOWS[index] if 0 <= index < len(SMOOTHING_WINDOWS) else 1
        self.thrust_filter.set_window(window)
        self.ui_settings.setValue('thrust_smoothing', index)
        if hasattr(self, 'log_txt'):
            self.log('Thrust smoothing: ' + ('off' if window == 1 else f'{window} fresh samples'))

    # ================================================== board connection ==
    def toggle_connection(self):
        if self.link is not None:
            self.disconnect_stand()
            return
        port = self.port_combo.currentText().strip()
        if not port:
            QMessageBox.warning(self, 'Arduino Mega', 'Choose a COM port first.')
            return
        self.ui_settings.setValue('stand_port', port)
        link = SerialLink('mega', port, int(self.baud_combo.currentText()))
        link.line_signal.connect(self.on_line)
        link.connection_signal.connect(lambda ok, err, l=link: self.on_link_connection(l, ok, err))
        self.link = link
        for name in BOARDS:
            b = self.boards[name]
            b.reset()
            b.port, b.link = port, link
        self.aux = None
        self.tlm = None
        link.start()
        self.conn_button.setText('DISCONNECT MEGA')
        self.conn_status.setText(f'MEGA: opening {port}…')
        self.port_combo.setEnabled(False)

    def disconnect_stand(self):
        mega = self.boards['mega']
        if mega.connected and mega.verified:
            mega.link.send('STOP')
        if self.auto is not None:
            self.abort_auto('Mega disconnected by the operator')
        if self.link is not None:
            self.link.stop()
        self._link_down('')

    def on_link_connection(self, link, connected, error):
        if self.link is not link:
            return
        if connected:
            for name in BOARDS:
                self.boards[name].opened_at = now_s()
            self.conn_button.setText('DISCONNECT MEGA')
            theme.set_role(self.conn_button, 'danger')
            self.log(f'Mega port {link.port} open; waiting for it to start (about 2 s).')
        else:
            if error:
                self.log(f'Mega link error: {error}')
            self._link_down(error)
        self._refresh_connection_ui()

    def _link_down(self, error):
        mega = self.boards['mega']
        was_verified = mega.verified
        self.link = None
        for name in BOARDS:
            b = self.boards[name]
            b.link = None
            b.verified = False
            b.opened_at = None
            b.error = error
        self.conn_button.setText('CONNECT MEGA')
        theme.set_role(self.conn_button, 'primary')
        self.port_combo.setEnabled(True)
        self.mega_state = 'DISARMED'
        self.applied_pwm = 1000
        self.requested_pwm = 1000
        self.manual_ramp = None
        self.nano_sample = None
        self.aux = None
        self.tlm = None
        self.tare_ok = False
        self._set_arm_ui()
        if was_verified and self.auto is not None:
            self.abort_auto('Mega disconnected - motor state unknown, check the hardware')
        elif was_verified:
            self.status_lbl.setText('STATUS: MEGA DISCONNECTED - IT STOPS THE MOTOR WITHIN 1.5 s')
        self._refresh_connection_ui()

    def connect_missing(self):
        if self.link is None and self.port_combo.currentText().strip():
            self.toggle_connection()

    def refresh_ports(self):
        if self.link is not None:
            return
        ports = [p.device for p in serial.tools.list_ports.comports()]
        current = self.port_combo.currentText()
        self.port_combo.clear()
        self.port_combo.addItems(ports)
        if current:
            self.port_combo.setCurrentText(current)

    def board_fresh(self, name, max_age=None):
        """'mega': ESC reports fresh. 'nano': thrust samples from the load cell fresh."""
        b = self.boards[name]
        if not (b.connected and b.verified and b.last_data is not None):
            return False
        if max_age is None:
            max_age = proto.MEGA_STALE_S if name == 'mega' else self.nano_stale_s()
        return now_s() - b.last_data <= max_age

    def nano_stale_s(self):
        return max(0.6, 2.5 / max(1, self.nano_rate_hz))

    def aux_fresh(self, max_age=None):
        if self.aux is None or not self.boards['mega'].verified:
            return False
        return now_s() - self.aux['t'] <= (max_age if max_age is not None else max(AUX_STALE_MIN_S,
                                                                                   self.nano_stale_s()))

    def _refresh_connection_ui(self):
        if not hasattr(self, 'conn_banner'):
            return
        t = now_s()
        mega, nano = self.boards['mega'], self.boards['nano']
        port = self.port_combo.currentText().strip()
        problem = ''
        # ESC channel = the board itself
        if not mega.connected:
            m_state, m_tone = 'Offline', 'bad'
            self.conn_status.setText('MEGA: DISCONNECTED' + (f' ({mega.error})' if mega.error else ''))
            problem = 'Arduino Mega not connected' + (f'; port {port}.' if port else '; choose its port.')
        elif mega.unsupported:
            m_state, m_tone = 'Wrong firmware', 'bad'
            self.conn_status.setText(f'MEGA: {mega.unsupported}')
            problem = f'{mega.port}: {mega.unsupported}'
        elif not mega.verified:
            m_state, m_tone = 'Checking', 'warn'
            self.conn_status.setText(f'MEGA: {mega.port} open, waiting for the stand firmware')
            if mega.opened_at and t - mega.opened_at > 6:
                last = mega.last_lines[-1] if mega.last_lines else 'nothing received'
                problem = (f'Connected to {mega.port}, but no reply from the stand firmware ({last}). Check the '
                           'port and that Static_Stand_Mega_Combined is uploaded.')
        elif not self.board_fresh('mega', 2.5):
            m_state, m_tone = 'No data', 'warn'
            self.conn_status.setText(f'MEGA: {mega.port} connected, but no reports for over 2.5 s')
            problem = f'The Mega on {mega.port} stopped sending data. Check the USB cable.'
        else:
            m_state, m_tone = mega.port, 'ok'
            self.conn_status.setText(f'MEGA: {mega.port} · {mega.firmware or "verified"} · receiving')
        self.board_status['mega'].setText({'ok': f'OK · {self.mega_state.replace("_", " ").lower()}'}.get(
            m_tone, m_state))
        # load-cell channel
        if m_tone != 'ok':
            n_state, n_tone = '--', 'bad' if m_tone == 'bad' else 'warn'
            n_text = '--'
        elif self.board_fresh('nano', 2.5):
            n_state, n_tone = ('OK' if self.nano_calibrated else 'Uncalibrated'), \
                ('ok' if self.nano_calibrated else 'warn')
            n_text = f'OK · {"calibrated" if self.nano_calibrated else "NOT calibrated"}'
        elif self.nano_state in ('TARING', 'CALIBRATING'):
            n_state, n_tone, n_text = self.nano_state.title(), 'warn', self.nano_state.lower()
        else:
            n_state, n_tone = 'No data', 'bad'
            pins = proto.hx711_pins(mega.firmware)
            n_text = f'no samples: check the HX711 ({pins}, 5 V, GND)'
            if not problem and nano.opened_at and t - nano.opened_at > 6:
                problem = (f'No load-cell samples from the Mega: check the HX711 wiring ({pins}, 5 V, GND). '
                           'The motor cannot run without thrust monitoring.')
        self.board_status['nano'].setText(n_text)
        if not problem and m_tone == 'ok':
            problem = proto.esc_type_problem(self.esc_type, mega.firmware)
        for name, state, tone in (('mega', m_state, m_tone), ('nano', n_state, n_tone)):
            self.nav_states[name].setText(state)
            theme.set_tone(self.nav_dots[name], tone)
            theme.set_tone(self.nav_states[name], 'muted' if tone == 'ok' else tone)
        theme.set_tone(self.conn_status, '' if m_tone == 'ok' else m_tone)
        theme.set_tone(self.board_status['nano'], '' if n_tone == 'ok' else n_tone)
        self._refresh_sensor_status()

        if problem:
            self.conn_banner_lbl.setText(problem)
            missing = not mega.connected and bool(port)
            self.btn_banner_connect.setVisible(missing)
            if missing:
                self.btn_banner_connect.setText(f'Connect {port}')
            self.conn_banner.show()
        else:
            self.conn_banner.hide()

        nano_ok, mega_ok = self.board_fresh('nano'), self.board_fresh('mega')
        if nano_ok and mega_ok:
            self.health_lbl.setText('LINK: DATA OK')
            theme.set_tone(self.health_lbl, 'ok')
        elif mega.connected:
            self.health_lbl.setText('LINK: ' + ('ESC OK' if mega_ok else 'ESC --') + ' · '
                                    + ('THRUST OK' if nano_ok else 'THRUST --'))
            theme.set_tone(self.health_lbl, 'warn')
        else:
            self.health_lbl.setText('LINK: DISCONNECTED')
            theme.set_tone(self.health_lbl, 'bad')

        parts = [f'Mega {mega.port if mega.connected else "offline"}']
        cal = ('calibrated' if self.nano_calibrated else
               ('NOT calibrated' if self.nano_calibrated is False else 'unknown'))
        parts.append(f'Load cell {cal}')
        if self.pwr_calibrated is False and not self.running_apd():
            parts.append('Power sensor NOT calibrated')
        if self.elapsed_start and self.time_h:
            secs = int(self.time_h[-1])
            parts.append(f'Session {secs // 3600:02d}:{secs % 3600 // 60:02d}:{secs % 60:02d}')
        self.session_lbl.setText('  ·  '.join(parts))
        self.footer_info.setText(f'Log every {self.sample_period_s:g} s · Data {self.nano_rate_hz} Hz · '
                                 f'ESC {self._esc_signal_text()} · ceiling {self.safe_max_pwm} µs')
        self._refresh_controls()

    def _esc_signal_text(self):
        return 'DShot300' if self.running_apd() else f'{self.esc_freq or "--"} Hz'

    def _refresh_sensor_status(self):
        st = self.sensor_status
        if not self.aux_fresh(2.5):
            for key in st:
                st[key].setText('--')
            return
        a = self.aux
        st['opt'].setText(f'{a["rpm"]:.0f} rpm · {self.nano_ppr or "?"} pulses/rev')
        pwr = f'{a["volts"]:.2f} V · ' + (f'{a["amps"]:.2f} A' if finite(a['amps']) else '-- A')
        if self.running_apd():
            fresh = self.tlm_fresh(2.5)
            st['bemf'].setText(f'{a["rpm2"]:.0f} rpm · {self.bemf_pp or "?"} pole pairs' if fresh else
                               'no ESC telemetry (arm to start)')
            st['pwr'].setText(pwr if fresh else 'no ESC telemetry (arm to start)')
            theme.set_tone(st['pwr'], '' if fresh or not self.is_armed else 'warn')
            return
        st['bemf'].setText(f'{a["rpm2"]:.0f} rpm · {self.bemf_pp or "?"} pole pairs')
        st['pwr'].setText(pwr + ('' if self.pwr_calibrated else ' (pin volts: not calibrated)'))
        theme.set_tone(st['pwr'], '' if self.pwr_calibrated else 'warn')

    def _refresh_controls(self):
        if not hasattr(self, 'btn_auto_test'):
            return
        mega_ok = self.board_fresh('mega')
        nano_ok = self.board_fresh('nano')
        armed = self.is_armed
        running = self.auto is not None
        can_move = mega_ok and armed and not running and not self.stop_pending
        for w in (self.btn_apply, self.pwm_slider, self.in_pwm):
            w.setEnabled(can_move)
        self.btn_idle.setEnabled(mega_ok and armed and not running)
        if not self.boards['mega'].connected:
            hint = 'Connect the Mega (ESC control) to begin.'
        elif not mega_ok:
            hint = 'Waiting for the Mega to report.'
        elif running:
            hint = 'An automated test is running. Press STOP (Space) to end it.'
        elif not armed:
            hint = 'Arm the ESC (switch at the top) to enable the throttle.'
        elif not nano_ok:
            hint = 'No load-cell samples: the motor runs only while thrust is monitored (check the HX711).'
        elif self.nano_calibrated is False:
            hint = 'Load cell not calibrated: speed is monitored, thrust limits cannot act.'
        else:
            hint = 'Set a target, then Apply. Idle returns to 1000 µs.'
        self.throttle_hint.setText(hint)

        target_mode = self.auto_mode.currentText() == 'Target Thrust'
        if running:
            self.btn_auto_test.setEnabled(self.auto['kind'] == 'target')
            self.btn_auto_test.setText('Update target' if self.auto['kind'] == 'target' else 'Running…')
            sweep_hint = ''
        else:
            self.btn_auto_test.setText('Run test')
            sweep_hint = self._auto_blocker(quiet=True) or ''
            self.btn_auto_test.setEnabled(not sweep_hint)
            if not sweep_hint and target_mode and not self.limits.get('thrust_g'):
                sweep_hint = 'Target Thrust needs a max-thrust safety limit (Edit limits).'
                self.btn_auto_test.setEnabled(False)
        self.sweep_hint.setText(sweep_hint)
        self.sweep_hint.setVisible(bool(sweep_hint))

    # ================================================================ lines ==
    def on_line(self, line, t):
        """Every line from the Mega, routed to the ESC, measurement or power handler."""
        mega = self.boards['mega']
        mega.last_rx = t
        mega.rx_count += 1
        mega.last_lines.append(line[:110])
        kind = proto.route(line)
        if kind == 'id':
            self.on_stand_id(line)
        elif kind == 'motor':
            self.on_mega_line(line, t)
        elif kind == 'measure':
            self.on_nano_line(line, t)
        elif kind == 'power':
            self.on_power_line(line)
        else:
            self.log(f'MEGA: {line}' if mega.verified else f'MEGA (not yet verified): {line}')

    def on_stand_id(self, line):
        mega, nano = self.boards['mega'], self.boards['nano']
        msg = proto.parse_mega(line)
        mega.firmware = nano.firmware = msg['id']
        self.mega_info['fw'].setText(msg['id'])
        if not msg['supported']:
            mega.unsupported = msg['problem']
            mega.verified = nano.verified = False
            self.log(f'MEGA: {line} - not supported: {msg["problem"]}.')
            self._refresh_connection_ui()
            return
        mega.unsupported = ''
        if not mega.verified:
            mega.verified = nano.verified = True
            self.log(f'Arduino Mega verified on {mega.port} ({msg["id"]}). Sending STOP so it starts disarmed.')
            self.mega_send('STOP')
        self._refresh_connection_ui()

    def on_stand_boot(self):
        """The firmware started (opening the port restarts the Mega): it tares itself now."""
        mega, nano = self.boards['mega'], self.boards['nano']
        restarted = mega.booted
        mega.booted = nano.booted = True
        nano.settings_requested = False
        nano.last_data = None
        self.tare_ok = False
        self.nano_sample = None
        self.aux = None
        self.tlm = None
        self.thrust_filter.reset()
        if self.auto is not None:
            self.abort_auto('the Mega restarted')
        self.log('Mega restarted: the ESC signal is off and it tares the load cell now.' if restarted else
                 'Mega started: it tares the load cell now (keep the stand unloaded).')
        self.cal_status_lbl.setText('Calibration status: Mega started; it tares itself now '
                                    '(keep the stand unloaded).')

    # --- measurement (thrust, speed) ------------------------------------------------
    def on_nano_line(self, line, t):
        b = self.boards['nano']
        msg = proto.parse_nano(line)
        kind = msg['kind']
        if kind == 'data':
            if b.verified:
                self.on_nano_sample(msg, t)
            return
        if kind == 'aux':
            if b.verified:
                self.on_aux(msg, t)
            return
        if kind == 'tlm':
            if b.verified:
                self.on_tlm(msg, t)
            return
        if kind == 'bad':
            self.log(f'Mega sent malformed data: {line[:80]}')
            if self.auto is not None:
                self.abort_auto('the Mega sent malformed data')
            return
        self.log(f'MEGA: {line}')
        if kind == 'pwrcal':
            self._set_pwrcal(msg)
        elif kind == 'state' and msg['state'] == 'PWR_UNCALIBRATED':
            self.pwr_calibrated = False
            self._refresh_connection_ui()
        elif kind == 'state':
            self.nano_state = msg['state']
            if msg['state'] in ('TARING', 'CALIBRATING'):
                self.nano_sample = None
                self.thrust_filter.reset()
                if msg['state'] == 'TARING':
                    self.tare_ok = False
            if msg['state'] == 'UNCALIBRATED':
                self.nano_calibrated = False
            if self.auto is not None:
                self.abort_auto(f'load-cell state changed: {msg["state"]}')
            elif msg['state'] in ('TARING', 'CALIBRATING') and self.motor_running():
                self.stop_motor('The load cell started taring/calibrating while the motor ran.')
            self.cal_status_lbl.setText(f'Calibration status: {msg["state"].replace("_", " ").lower()}…')
        elif kind == 'ack':
            what, value = msg['what'], msg['value']
            if what == 'TARE':
                self.tare_ok = True
                self.nano_state = 'READY'
                self.peak_thrust = (float('nan'), None)
                self.cal_status_lbl.setText('Calibration status: TARE complete. Apply the known mass, '
                                            'then press CAL THRUST.')
                theme.set_tone(self.cal_status_lbl, '')
                self.status_lbl.setText('STATUS: LOAD CELL TARED')
            elif what == 'FACTOR':
                self._set_factor(value)
                self.nano_state = 'READY'
                self.cal_status_lbl.setText(f'Calibration status: thrust factor {value} counts/kg entered and '
                                            'saved in the Mega. Check it once with a known mass.')
                theme.set_tone(self.cal_status_lbl, '')
                self.status_lbl.setText('STATUS: LOAD CELL FACTOR SET')
            elif what == 'CALG':
                self._set_factor(value)
                self.nano_state = 'READY'
                self.cal_status_lbl.setText(f'Calibration status: thrust factor {value} counts/kg saved in '
                                            'the Mega. Remove the mass; check with a different known mass.')
                theme.set_tone(self.cal_status_lbl, '')
                self.status_lbl.setText('STATUS: LOAD CELL CALIBRATED')
            elif what == 'PPR':
                self._set_ppr(value)
            elif what == 'PPR2':
                self._set_pole_pairs(value)
            elif what == 'RATE':
                self._set_rate(value)
        elif kind == 'cal':
            self._set_factor(msg['value'])
        elif kind == 'ppr':
            self._set_ppr(msg['value'])
        elif kind == 'ppr2':
            self._set_pole_pairs(msg['value'])
        elif kind == 'rate':
            self._set_rate(msg['value'])
        elif kind == 'err':
            reason = msg['reason']
            text = proto.NANO_ERRORS.get(reason, reason)
            self.cal_status_lbl.setText(f'Calibration status: load-cell error - {text}.')
            theme.set_tone(self.cal_status_lbl, 'warn')
            self.status_lbl.setText(f'STATUS: LOAD CELL {reason}')
            if reason.startswith('HX711'):
                self.nano_sample = None
            if self.auto is not None:
                self.abort_auto(f'load-cell error: {text}')

    def _set_factor(self, value):
        if value == 'UNCALIBRATED':
            self.nano_factor = None
            self.nano_calibrated = False
            self.cal_stored['factor'].setText('not calibrated')
            return
        try:
            self.nano_factor = float(value)
            self.nano_calibrated = True
            self.cal_stored['factor'].setText(f'{self.nano_factor:,.1f}')
        except ValueError:
            pass

    def _set_ppr(self, value):
        try:
            self.nano_ppr = int(value)
        except ValueError:
            return
        self.rpm_ppr_combo.setCurrentText(str(self.nano_ppr))
        self.cal_stored['ppr'].setText(str(self.nano_ppr))

    def _set_rate(self, value):
        try:
            self.nano_rate_hz = int(value)
        except ValueError:
            return
        self.rate_combo.setCurrentText(str(self.nano_rate_hz))
        self.cal_stored['rate'].setText(f'{self.nano_rate_hz} Hz')

    def _set_pole_pairs(self, value):
        try:
            self.bemf_pp = int(value)
        except ValueError:
            return
        self.pole_pairs_combo.setCurrentText(str(self.bemf_pp))
        self.cal_stored['pp'].setText(str(self.bemf_pp))

    def _set_pwrcal(self, msg):
        self.pwr_cal = (msg['vmult'], msg['ampv'], msg['aofs'])
        self.pwr_stored_lbl.setText(f'Stored: {msg["vmult"]:g} V/V · {msg["ampv"]:g} A/V · '
                                    f'zero {msg["aofs"]:.4f} V')
        for edit, key, value in ((self.in_vmult, 'pwr_vmult', msg['vmult']), (self.in_ampv, 'pwr_ampv', msg['ampv']),
                                 (self.in_aofs, 'pwr_aofs', msg['aofs'])):
            if not edit.hasFocus():
                edit.setText(f'{value:g}')
        # A scale of exactly 1 is the firmware default (plain pin volts); no real Mauch sensor uses it.
        self.pwr_calibrated = msg['vmult'] != 1.0 and msg['ampv'] != 1.0
        self._refresh_connection_ui()

    def on_aux(self, msg, t):
        """Both speeds and the Mauch sensor, every report tick (sent even when the HX711 is out)."""
        self.aux = dict(msg, t=t)
        rpm, rpm2, volts, amps, watts = msg['rpm'], msg['rpm2'], msg['volts'], msg['amps'], msg['watts']
        apd = self.running_apd()
        cal = self.power_ok
        limit_amps = amps
        if apd and cal:
            raw = amps
            spinning = self.applied_pwm > 1000
            usable = raw >= ESC_AMPS_MIN
            limit_amps = self.correct_amps(raw) if usable else float('nan')
            # The ESC sends single false spikes among its stuck near-zero values: show two in a row only.
            if spinning:
                amps = limit_amps if self._last_raw_amps >= ESC_AMPS_MIN else float('nan')
            elif usable:
                amps = limit_amps
            watts = volts * amps
            self._last_raw_amps = raw
            self.aux.update(amps=amps, watts=watts, amps_raw=raw)
            self.amps_live_lbl.setText(f'{raw:.2f} A' + ('' if usable or not spinning else ' (not usable)'))
        elif apd:
            self._last_raw_amps = 0.0
            self.amps_live_lbl.setText('--')
        self.rpm_card.val_lbl.setText(f'{rpm:.0f}rpm')
        self.rpm_card.note_lbl.setText(f'{rpm * 2 * math.pi / 60:.0f} rad/s · {self.nano_ppr or "?"} pulses/rev')
        diff = (f' · {rpm2 - rpm:+.0f} vs optical' if rpm > 100 and rpm2 > 100 else '')
        if apd and not cal:
            self.rpm2_card.val_lbl.setText('-- rpm')
            self.rpm2_card.note_lbl.setText('No ESC telemetry' + (': check the T wire' if self.is_armed else
                                                                  ' until armed'))
        else:
            self.rpm2_card.val_lbl.setText(f'{rpm2:.0f}rpm')
            self.rpm2_card.note_lbl.setText(f'{self.bemf_pp or "?"} pole pairs' + (' · ESC eRPM' if apd else '')
                                            + diff)
        if apd and cal and not finite(amps):
            self.power_card.val_lbl.setText('-- W')
            self.power_card.note_lbl.setText(f'{volts:.2f} V · ESC current too low to read')
        elif cal:
            self.power_card.val_lbl.setText(f'{watts:.0f}W' if abs(watts) >= 100 else f'{watts:.1f}W')
            mah = f' · {self.tlm["mah"]} mAh' if apd and self.tlm is not None else ''
            if apd and self.amps_fit:
                mah = ' · corrected'          # the ESC's own mAh count is not corrected
            self.power_card.note_lbl.setText(f'{volts:.2f} V · {amps:.2f} A' + mah)
            if finite(watts) and amps > 0 and (not finite(self.peak_watts[0]) or watts > self.peak_watts[0]):
                self.peak_watts = (watts, self.applied_pwm)
        elif apd:
            self.power_card.val_lbl.setText('-- W')
            self.power_card.note_lbl.setText('No ESC telemetry' + ('' if self.is_armed else ' until armed'))
        else:
            self.power_card.val_lbl.setText('-- W')
            self.power_card.note_lbl.setText(f'Not calibrated · pins {volts:.3f} V / {amps:.3f} V')
        thrust = self.nano_sample['thrust_g'] if self.board_fresh('nano') and self.nano_sample else float('nan')
        eff = efficiency(thrust, watts) if cal else float('nan')
        self.eff_card.val_lbl.setText(f'{eff:.2f}g/W' if finite(eff) else '-- g/W')
        self.eff_card.note_lbl.setText('Thrust per electrical watt' if finite(eff) else
                                       ('Needs ESC telemetry' if apd and not cal else
                                        'ESC current too low to read' if apd and not finite(amps) else
                                        'Calibrate the Mauch sensor' if not cal else 'Needs thrust and > 2 W'))
        self.pwr_live['volts'].setText(f'{volts:.3f} V' if cal else f'{volts:.4f} (pin V)')
        self.pwr_live['amps'].setText(f'{amps:.2f} A' if cal else f'{amps:.4f} (pin V)')
        self.pwr_live['watts'].setText(f'{watts:.1f} W' if cal else '--')
        self.pwr_live['state'].setText('Calibrated' if cal else 'Not calibrated')
        self.mega_info['vcc'].setText(f'{msg["vcc"]:.2f} V' if msg['vcc'] > 0 else '--')
        self._check_current_limit(limit_amps if cal else float('nan'))

    def on_tlm(self, msg, t):
        """APD build: ESC temperature, consumption, eRPM and link health, every report tick."""
        self.tlm = dict(msg, t=t)
        fresh = self.tlm_fresh()
        if msg['dshot'] is None:
            link = 'signal off (arm to start)'
        elif fresh:
            link = 'link OK'
        elif msg['age_ms'] is None:
            link = 'no telemetry yet'
        else:
            link = f'no telemetry for {msg["age_ms"] / 1000:.1f} s'
        have = msg['age_ms'] is not None
        temp = msg['temp_c']
        if fresh and (not finite(self.peak_esc_temp) or temp > self.peak_esc_temp):
            self.peak_esc_temp = temp
        self.esc_tlm_card.val_lbl.setText(f'{temp}°C' if fresh else '-- °C')
        peak = f'peak {self.peak_esc_temp:.0f} °C · ' if finite(self.peak_esc_temp) else ''
        self.esc_tlm_card.note_lbl.setText(peak + (f'{msg["mah"]} mAh · ' if have else '') + link)
        self._check_temp_limit(float(temp) if fresh else float('nan'))
        st = self.sensor_status['tlm']
        st.setText(f'{link} · ' + (f'{temp} °C · ' if fresh else '')
                   + f'{msg["ok"]} frames · {msg["crc_bad"]} bad CRC · {msg["missed"]} missed')
        theme.set_tone(st, 'warn' if msg['dshot'] is not None and not fresh else '')

    def _check_temp_limit(self, temp_c):
        """APD build: stop when the ESC temperature reaches the limit (two readings in a row)."""
        self._limit_values['esc_temp'] = temp_c
        lim = self.limits.get('esc_temp', 0) if self.esc_type == proto.ESC_APD else 0
        running = self.motor_running() and self.is_armed
        if not running or self.stop_pending:
            self._temp_breach_count = 0
            return
        # Two telemetry readings in a row (each one CRC-checked) so a single bad value does not stop the test.
        self._temp_breach_count = self._temp_breach_count + 1 if (lim and finite(temp_c) and temp_c >= lim) else 0
        if self._temp_breach_count >= 2 and not self._limit_tripped:
            self._limit_tripped = True
            self.stop_motor(f'Automatic stop: ESC temperature {temp_c:.0f} °C reached the {lim:g} °C limit. '
                            'Throttle cut to 1000 µs and the ESC disarmed.')

    def _check_current_limit(self, amps):
        self._limit_values['amps'] = amps
        lim = self.limits.get('amps', 0)
        running = self.motor_running() and self.is_armed
        if not running or self.stop_pending:
            self._amps_breach_count = 0
            return
        # Two readings in a row (one is a 1/rate average already) so a single spike does not stop the test.
        self._amps_breach_count = self._amps_breach_count + 1 if (lim and finite(amps) and amps >= lim) else 0
        if self._amps_breach_count >= 2 and not self._limit_tripped:
            self._limit_tripped = True
            self.stop_motor(f'Automatic stop: Current {amps:.1f} A reached the {lim:g} A limit. '
                            'Throttle cut to 1000 µs and the ESC disarmed.')

    # --- Mauch sensor settings ------------------------------------------------------
    def on_power_line(self, line):
        self.log(f'MEGA: {line}')
        msg = proto.parse_nano(line)
        if msg['kind'] == 'ack':
            if msg['what'] == 'IZERO':
                self.status_lbl.setText(f'STATUS: CURRENT ZERO SET ({msg["value"]} V)')
                theme.set_tone(self.status_lbl, 'ok')
            if self.link is not None:
                self.link.send('GETPWR')
        elif msg['kind'] == 'err':
            text = proto.POWER_ERRORS.get(msg['reason'], msg['reason'])
            self.status_lbl.setText(f'STATUS: MEGA REFUSED - {text.upper()}')
            theme.set_tone(self.status_lbl, 'warn')

    def send_power_value(self, command, edit):
        maker = {'VMULT': proto.cmd_vmult, 'AMPV': proto.cmd_ampv, 'AOFS': proto.cmd_aofs}[command]
        try:
            cmd = maker(edit.text().strip())
        except ValueError as exc:
            QMessageBox.warning(self, 'Mauch sensor', str(exc))
            return
        problem = self._settings_safe()
        if problem:
            QMessageBox.warning(self, 'Mauch sensor', problem)
            return
        self.nano_send(cmd)

    def zero_current(self):
        problem = self._settings_safe()
        if problem:
            QMessageBox.warning(self, 'Zero current', problem)
            return
        if self.mega_state != 'DISARMED':
            QMessageBox.warning(self, 'Zero current', 'Disarm the ESC first.')
            return
        if QMessageBox.question(self, 'Zero current',
                                'No current flowing through the Mauch sensor now (motor stopped)?\n\n'
                                'The Mega averages the current pin for 0.5 s and saves it as the 0 A offset.',
                                QMessageBox.StandardButton.Yes | QMessageBox.StandardButton.No
                                ) != QMessageBox.StandardButton.Yes:
            return
        self.nano_send('IZERO')

    def send_pole_pairs(self):
        try:
            cmd = proto.cmd_ppr2(int(float(self.pole_pairs_combo.currentText().strip())))
        except ValueError:
            self.status_lbl.setText('STATUS: POLE PAIRS MUST BE 1-1000')
            return
        problem = self._settings_safe()
        if problem:
            QMessageBox.warning(self, 'Back-EMF RPM sensor', problem)
            return
        self.nano_send(cmd)

    def on_nano_sample(self, msg, t):
        b = self.boards['nano']
        b.last_data = t
        self.nano_sample = dict(msg, t=t)
        self.nano_times.append(t)
        self.nano_calibrated = msg['calibrated']
        if msg['ppr'] is not None and msg['ppr'] != self.nano_ppr:
            self._set_ppr(str(msg['ppr']))
        if self.nano_state in ('', 'HX711_READY', 'UNCALIBRATED'):
            self.nano_state = 'READY' if msg['calibrated'] else 'UNCALIBRATED'
        thrust, rpm = msg['thrust_g'], msg['rpm']
        self.thrust_smooth = self.thrust_filter.push(thrust)
        self.nano_recent.append((t, thrust, msg['raw']))
        shown = self.thrust_smooth if finite(self.thrust_smooth) else thrust

        pwm = self.applied_pwm
        if finite(thrust) and (not finite(self.peak_thrust[0]) or thrust > self.peak_thrust[0]):
            self.peak_thrust = (thrust, pwm)
        if finite(rpm) and (not finite(self.peak_rpm[0]) or rpm > self.peak_rpm[0]):
            self.peak_rpm = (rpm, pwm)
        if finite(shown):
            self.thrust_card.val_lbl.setText(f'{shown:.0f}g' if abs(shown) >= 100 else f'{shown:.1f}g')
            self.thrust_card.note_lbl.setText(f'{shown * 0.00980665:.2f} N · {shown / 1000:.3f} kg')
        else:
            self.thrust_card.val_lbl.setText('-- g')
            self.thrust_card.note_lbl.setText('Load cell not calibrated (Calibration page)')
        self.rpm_card.val_lbl.setText(f'{rpm:.0f}rpm')
        self.rpm_card.note_lbl.setText(f'{rpm * 2 * math.pi / 60:.0f} rad/s · {self.nano_ppr or "?"} pulses/rev')
        pk, pk_pwm = self.peak_thrust
        self.peak_thrust_card.val_lbl.setText(f'{pk:.0f}g' if finite(pk) else '-- g')
        self.peak_thrust_card.note_lbl.setText(f'At {pk_pwm} µs · since Clear' if pk_pwm else 'Since Clear')
        pr, pr_pwm = self.peak_rpm
        self.peak_rpm_card.val_lbl.setText(f'{pr:.0f}rpm' if finite(pr) else '-- rpm')
        self.peak_rpm_card.note_lbl.setText(f'At {pr_pwm} µs · since Clear' if pr_pwm else 'Since Clear')
        self.cell_card.val_lbl.setText(str(msg['raw']))

        self.cal_live['thrust'].setText(f'{thrust:.1f} g' if finite(thrust) else 'uncalibrated')
        self.cal_live['raw'].setText(str(msg['raw']))
        self.cal_live['rpm'].setText(f'{rpm:.0f}')
        self.cal_live['state'].setText(self.nano_state.replace('_', ' ').title() or '--')
        self.cal_stored['tare'].setText('done' if self.tare_ok else 'not yet')

        self._check_limits(thrust, rpm)
        if self.auto is not None and self.auto['kind'] == 'target':
            self._target_controller_sample(msg, t)

    def _refresh_nano_rate(self):
        t = now_s()
        recent = [x for x in self.nano_times if t - x <= 3.0]
        if len(recent) >= 2 and self.board_fresh('nano'):
            hz = (len(recent) - 1) / max(1e-3, recent[-1] - recent[0])
            self.cell_card.note_lbl.setText(f'Raw HX711 counts · {hz:.1f} samples/s')
        elif not self.board_fresh('nano'):
            for card, text in ((self.thrust_card, '-- g'), (self.cell_card, '--')):
                card.val_lbl.setText(text)
            self.cell_card.note_lbl.setText('Mega offline' if not self.boards['nano'].connected
                                            else 'No fresh samples: check the HX711')
        if not self.aux_fresh():
            for card, text in ((self.rpm_card, '-- rpm'), (self.rpm2_card, '-- rpm'), (self.power_card, '-- W'),
                               (self.eff_card, '-- g/W')):
                card.val_lbl.setText(text)

    # --- Mega --------------------------------------------------------------------
    def on_mega_line(self, line, t):
        b = self.boards['mega']
        msg = proto.parse_mega(line)
        kind = msg['kind']
        if kind == 'status' and msg['text'] == proto.BOOT_STATUS:
            self.log(f'MEGA: {line}')
            self.on_stand_boot()
            return
        if kind == 'motor':
            if not b.verified:
                return       # wait for the ID before trusting reports
            self.on_mega_report(msg, t)
            return
        if not b.verified:
            self.log(f'MEGA (not yet verified): {line}')
            return
        self.log(f'MEGA: {line}')
        if kind == 'stopped':
            reason = msg['reason']
            self.manual_ramp = None
            self.requested_pwm = 1000
            if reason != 'USER':
                self.show_stop_banner(f'The Mega stopped the motor on its own ({reason.replace("_", " ").lower()}). '
                                      'Check the USB link and the stand, then re-arm.')
            if self.auto is not None:
                self.abort_auto(f'Mega stopped: {reason}')
        elif kind == 'err':
            reason = msg['reason']
            text = proto.MEGA_ERRORS.get(reason, reason)
            self.status_lbl.setText(f'STATUS: MEGA REFUSED - {text.upper()}')
            theme.set_tone(self.status_lbl, 'warn')
            if self.btn_arm.arm_state == 'arming' and self.mega_state == 'DISARMED':
                self._set_arm_ui()
            if self.auto is not None:
                self.abort_auto(f'Mega error: {text}')
        elif kind == 'status':
            text = msg['text']
            if text.startswith('ARM_LOW') or text.startswith('ARM_IDLE'):
                self.btn_arm.set_arm_state('arming')
            elif text.startswith('ARM_SIGNAL_COMPLETE'):
                self.status_lbl.setText('STATUS: ARM SIGNAL COMPLETE (the ESC itself does not confirm)')
                theme.set_tone(self.status_lbl, 'ok')
            elif text == 'ESC_SIGNAL_OFF':
                self.mega_info['state'].setToolTip('ESC signal off (no pulses) until the next ARM')
            elif text == 'TLM_LOST':
                self.status_lbl.setText('STATUS: ESC TELEMETRY LOST - V, A AND ESC SPEED NOT UPDATING')
                theme.set_tone(self.status_lbl, 'warn')
            elif text == 'TLM_OK':
                self.status_lbl.setText('STATUS: ESC TELEMETRY OK')
                theme.set_tone(self.status_lbl, 'ok')
        elif kind == 'bad':
            if self.auto is not None:
                self.abort_auto('Mega sent malformed data')

    def on_mega_report(self, msg, t):
        b = self.boards['mega']
        b.last_data = t
        prev = self.mega_state
        self.mega_state, self.applied_pwm, self.esc_freq = msg['state'], msg['pwm'], msg['freq']
        if self.mega_state == 'DISARMED':
            self.stop_pending = False
            self.requested_pwm = 1000
            self.manual_ramp = None
        if prev != self.mega_state:
            self._set_arm_ui()
            if self.mega_state in ('ARMED_IDLE', 'MANUAL') and prev in ('ARMING', 'DISARMED'):
                self.log('ESC armed (Mega at 1000 µs).')
            if self.mega_state == 'DISARMED' and prev != 'DISARMED':
                self.log('ESC disarmed.')
        if self.auto is not None and self.mega_state not in ('ARMED_IDLE', 'MANUAL'):
            self.abort_auto(f'Mega is no longer armed ({self.mega_state})')
        self.pwm_card.val_lbl.setText(f'{self.applied_pwm}µs')
        self.esc_card.val_lbl.setText(f'{self.applied_pwm}µs')
        self.esc_card.note_lbl.setText(f'{self.mega_state.replace("_", " ").title()} · {self._esc_signal_text()} · '
                                       f'{throttle_pct(self.applied_pwm):.0f}%')
        self.mega_info['state'].setText(self.mega_state)
        self.mega_info['pwm'].setText(f'{self.applied_pwm} µs')
        self.mega_info['freq'].setText('DShot300 · 1000 frames/s' if self.running_apd() else f'{self.esc_freq} Hz')

    def _set_arm_ui(self):
        if self.mega_state in ('ARMED_IDLE', 'MANUAL'):
            self.btn_arm.set_arm_state('armed')
        elif self.mega_state == 'ARMING':
            self.btn_arm.set_arm_state('arming')
        else:
            self.btn_arm.set_arm_state('disarmed')
        self._refresh_controls()

    @property
    def is_armed(self):
        return self.mega_state in ('ARMED_IDLE', 'MANUAL') and self.boards['mega'].verified

    def motor_running(self):
        return self.applied_pwm > 1000 or self.requested_pwm > 1000 or self.auto is not None

    def mega_send(self, text, quiet=False):
        b = self.boards['mega']
        if not (b.connected and b.verified):
            self.status_lbl.setText('STATUS: MEGA NOT CONNECTED')
            return False
        ok = b.link.send(text)
        if not quiet:
            self.log(f'TX MEGA: {text}' if ok else f'MEGA write failed: {text}')
        return ok

    def nano_send(self, text):
        """A measurement / settings command (same port as the ESC commands)."""
        b = self.boards['nano']
        if not (b.connected and b.verified):
            self.status_lbl.setText('STATUS: MEGA NOT CONNECTED')
            return False
        ok = b.link.send(text)
        self.log(f'TX MEGA: {text}' if ok else f'MEGA write failed: {text}')
        return ok

    # ============================================================ control loop ==
    def control_tick(self):
        """50 ms: heartbeat, board probing, staleness safety, PC-played throttle."""
        t = now_s()
        mega, nano = self.boards['mega'], self.boards['nano']

        # Probe an unverified Mega for its ID once its bootloader has finished.
        if mega.connected and not mega.verified and not mega.unsupported and mega.opened_at \
                and t - mega.opened_at >= 2.5 and t - mega.last_probe >= 1.0:
            mega.last_probe = t
            mega.link.send('ID')
        # Ask the verified Mega for its stored settings once it is running.
        if nano.connected and nano.verified and not nano.settings_requested and nano.opened_at \
                and (nano.booted or t - nano.opened_at >= 2.0):
            nano.settings_requested = True
            for cmd in proto.settings_queries(mega.firmware):
                nano.link.send(cmd)

        # Heartbeat: only while the Mega's own reports are fresh; otherwise insist on STOP.
        if mega.connected and mega.verified and t - self._last_heartbeat >= proto.MEGA_HEARTBEAT_S:
            self._last_heartbeat = t
            if not self.board_fresh('mega') or self.stop_pending:
                first = not self.stop_pending
                mega.link.send('STOP')
                if first and self.motor_running() and not self.board_fresh('mega'):
                    self.stop_motor('The Mega stopped reporting while the motor ran. STOP is being sent; '
                                    'the Mega also stops by itself after 1.5 s without heartbeat.')
            else:
                mega.link.send('HB')

        # Measurement lost while the motor runs.
        if self.motor_running() and self.is_armed and not self.board_fresh('nano') and not self.stop_pending:
            self.stop_motor('Thrust samples from the load cell stopped while the motor ran, so limits could not '
                            'be checked.')

        if self._disarm_at is not None and t >= self._disarm_at:
            self._disarm_at = None
            if self.auto is None and self.mega_state != 'DISARMED':
                self.mega_send('STOP')

        if self.auto is not None:
            self._auto_tick(t)
        elif self.manual_ramp is not None:
            start, end, t0, dur, smooth = self.manual_ramp
            frac = 1.0 if dur <= 0 else min(1.0, (t - t0) / dur)
            if smooth:
                frac = frac * frac * (3 - 2 * frac)
            value = round(start + (end - start) * frac)
            if value != self.requested_pwm:
                self._send_runpwm(value, quiet=True)
            if frac >= 1.0:
                self.manual_ramp = None
                self.log(f'Ramp reached {end} µs.')

    def _send_runpwm(self, value, quiet=False):
        value = max(1000, min(self.safe_max_pwm, int(value)))
        if self.mega_send(proto.cmd_runpwm(value), quiet=quiet):
            self.requested_pwm = value
            return True
        return False

    def _throttle_blocker(self, value):
        if not self.board_fresh('mega'):
            return 'MEGA NOT REPORTING'
        if self.stop_pending:
            return 'STOP IN PROGRESS'
        if not self.is_armed:
            return 'PRESS ARM FIRST'
        if value > 1000 and not self.board_fresh('nano'):
            return 'NO LOAD-CELL DATA (NO THRUST MONITORING): CHECK THE HX711'
        if not 1000 <= value <= self.safe_max_pwm:
            return f'PWM MUST BE 1000-{self.safe_max_pwm}'
        return None

    def send_pwm_value(self, pwm, ramp=None):
        problem = self._throttle_blocker(pwm)
        if problem:
            self.status_lbl.setText(f'STATUS: {problem}')
            self.log(f'PWM {pwm} not sent: {problem.lower()}.')
            return False
        if self.auto is not None:
            self.status_lbl.setText('STATUS: AUTOMATED TEST RUNNING')
            return False
        self.in_pwm.setText(str(pwm))
        ramp = self.mode_ramp.isChecked() if ramp is None else ramp
        if ramp and pwm != self.requested_pwm:
            dur = self.get_ramp_ms() / 1000.0
            smooth = self.ramp_shape.currentText() == 'Smooth S-Curve'
            self.manual_ramp = (self.requested_pwm, pwm, now_s(), dur, smooth)
            self.log(f'Ramp {self.requested_pwm} → {pwm} µs over {dur:g} s '
                     f'({"S-curve" if smooth else "linear"}).')
            return True
        self.manual_ramp = None
        return self._send_runpwm(pwm)

    def send_manual_pwm(self):
        val = self.in_pwm.text().strip()
        if val.isdigit() and 1000 <= int(val) <= self.safe_max_pwm:
            self.send_pwm_value(int(val))
        else:
            self.status_lbl.setText(f'STATUS: PWM MUST BE 1000-{self.safe_max_pwm}')

    def send_direct_pwm(self, pwm):
        return self.send_pwm_value(pwm, ramp=False)

    def go_idle(self):
        self.manual_ramp = None
        if self.board_fresh('mega') and self.is_armed:
            self._send_runpwm(1000)

    def get_ramp_ms(self):
        text = self.in_ramp_ms.text().strip()
        ramp_ms = int(text) if text.isdigit() else 5000
        ramp_ms = max(200, min(60000, ramp_ms))
        self.in_ramp_ms.setText(str(ramp_ms))
        self.ui_settings.setValue('ramp_ms', ramp_ms)
        return ramp_ms

    def test_motor_pulse(self):
        if self.send_direct_pwm(1200):
            self._quick_test_id += 1
            test_id = self._quick_test_id
            self._later(2000, lambda: self._end_quick_test(test_id))

    def _end_quick_test(self, test_id):
        if test_id == self._quick_test_id and self.is_armed and self.auto is None:
            self._send_runpwm(1000)

    # --- arm / stop ----------------------------------------------------------------
    def toggle_arm(self):
        if self.is_armed:
            if self.applied_pwm > 1000 or self.requested_pwm > 1000 or self.auto is not None:
                self.status_lbl.setText('STATUS: RETURN TO IDLE BEFORE DISARMING')
                self._set_arm_ui()
                return
            self.mega_send('DISARM')
            return
        if self.mega_state == 'ARMING':
            self.mega_send('DISARM')
            return
        self.request_arm('ARM')

    def request_arm(self, command='ARM'):
        mega = self.boards['mega']
        if not mega.connected:
            self.status_lbl.setText('STATUS: CONNECT THE MEGA FIRST')
            self._set_arm_ui()
            return
        if not self.board_fresh('mega'):
            self.status_lbl.setText('STATUS: WAITING FOR THE MEGA TO REPORT')
            self._set_arm_ui()
            return
        if self.mega_state != 'DISARMED':
            self.status_lbl.setText('STATUS: ESC ALREADY ARMED / ARMING')
            return
        mismatch = proto.esc_type_problem(self.esc_type, mega.firmware)
        if mismatch:
            self.status_lbl.setText('STATUS: ESC TYPE DOES NOT MATCH THE MEGA FIRMWARE')
            theme.set_tone(self.status_lbl, 'warn')
            self._set_arm_ui()
            QMessageBox.warning(self, 'ESC type', mismatch)
            return
        if command == 'ESCARM':
            if QMessageBox.question(
                    self, 'ESC ARM 10s',
                    'Propeller removed or secured, motor clamped, and a physical power cut-off within reach?\n\n'
                    'The Mega holds 1000 µs for 10 s: connect the ESC battery during that time.',
                    QMessageBox.StandardButton.Yes | QMessageBox.StandardButton.No) != QMessageBox.StandardButton.Yes:
                return
            self.log('Keep the propeller clear. Connect the ESC battery while the 1000 µs arm signal is active.')
        self.stop_pending = False
        mega.link.send('HB')            # the Mega refuses ARM without a recent heartbeat
        self._last_heartbeat = now_s()
        if self.mega_send(command):
            self.btn_arm.set_arm_state('arming')
            self._arm_request_id += 1
            request = self._arm_request_id
            self._later(14000 if command == 'ESCARM' else 9000, lambda: self._arm_reply_timeout(request))

    def _arm_reply_timeout(self, request):
        if request != self._arm_request_id or self.is_armed or self.mega_state == 'ARMING':
            return
        self._set_arm_ui()
        self.show_stop_banner('Arming failed: the Mega did not report ARMED. See the Event log for its reply.')

    def on_stop_pressed(self):
        if self.boards['mega'].connected and self.boards['mega'].verified:
            self.stop_motor('Stop sent: throttle cut to 1000 µs and the ESC disarmed. '
                            'Check the stand before re-arming.')
        else:
            self.manual_ramp = None
            if self.auto is not None:
                self.abort_auto('STOP pressed')
            self.show_stop_banner('The Mega is not connected, so no stop could be sent. '
                                  'If the motor is spinning, cut its power now.')

    def stop_motor(self, banner=None):
        """STOP: 1000 µs and disarm (firmware STOP). Ends any automated test."""
        self.manual_ramp = None
        self._quick_test_id += 1
        if self.auto is not None:
            self._end_auto('STOPPED', banner or 'STOP pressed', send_stop=False)
        self.stop_pending = True
        self.requested_pwm = 1000
        sent = self.mega_send('STOP')
        self._last_heartbeat = now_s()
        if banner:
            self.show_stop_banner(banner if sent else banner + ' (STOP could not be delivered: use the power cut-off.)')
        self.status_lbl.setText('STATUS: STOP SENT' if sent else 'STATUS: STOP NOT DELIVERED')
        theme.set_tone(self.status_lbl, 'warn')

    def show_stop_banner(self, text):
        self.stop_banner_lbl.setText(text)
        self.stop_banner.show()
        self.log(text)

    def reinit_pwm(self):
        if not self.board_fresh('mega') or self.mega_state != 'DISARMED':
            QMessageBox.warning(self, 'Reinitialize PWM', 'Connect the Mega and make sure it reports DISARMED.')
            return
        self.mega_send('REINIT')

    def reidentify_mega(self):
        mega = self.boards['mega']
        if not mega.connected:
            self.status_lbl.setText('STATUS: CONNECT THE MEGA FIRST')
            return
        if mega.verified:
            if self.motor_running():
                self.stop_motor('Motor stopped to identify the Mega again.')
            else:
                self.mega_send('STOP')
        mega.verified = False
        mega.last_probe = 0.0
        mega.link.send('ID')

    def send_pwm_freq(self):
        if self.running_apd():
            self.status_lbl.setText('STATUS: NO PWM FREQUENCY WITH THE APD BUILD (DSHOT300)')
            return
        try:
            cmd = proto.cmd_freq(int(self.in_freq.text().strip()))
        except ValueError:
            self.status_lbl.setText(f'STATUS: FREQ MUST BE {proto.FREQ_MIN}-{proto.FREQ_MAX} HZ')
            return
        if self.mega_state != 'DISARMED':
            self.status_lbl.setText('STATUS: DISARM BEFORE CHANGING THE PWM FREQUENCY')
            return
        self.mega_send(cmd)

    # --- measurement settings and calibration -----------------------------------------
    def _settings_safe(self):
        """Settings only while the motor cannot run."""
        if self.auto is not None or self.motor_running():
            return 'Stop the motor first.'
        if self.boards['mega'].connected and self.mega_state != 'DISARMED':
            return 'Disarm the ESC first (switch at the top).'
        return None

    def send_rpm_ppr(self):
        try:
            cmd = proto.cmd_ppr(int(float(self.rpm_ppr_combo.currentText().strip())))
        except ValueError:
            self.status_lbl.setText('STATUS: PULSES/REV MUST BE 1-1000')
            return
        problem = self._settings_safe()
        if problem:
            QMessageBox.warning(self, 'RPM sensor', problem)
            return
        self.nano_send(cmd)

    def send_nano_rate(self):
        problem = self._settings_safe()
        if problem:
            QMessageBox.warning(self, 'Report rate', problem)
            return
        self.nano_send(proto.cmd_rate(int(self.rate_combo.currentText())))

    def read_nano_settings(self):
        for cmd in proto.settings_queries(self.boards['mega'].firmware):
            self.nano_send(cmd)

    def tare_load_cell(self):
        problem = self._settings_safe()
        if problem:
            QMessageBox.warning(self, 'Tare', problem)
            return
        if not self.board_fresh('nano', 2.5):
            QMessageBox.warning(self, 'Tare', 'Connect the Mega and wait for live load-cell readings first.')
            return
        if QMessageBox.question(self, 'Tare load cell',
                                'Stand unloaded, propeller still and nothing touching the stand?',
                                QMessageBox.StandardButton.Yes | QMessageBox.StandardButton.No
                                ) != QMessageBox.StandardButton.Yes:
            return
        self.tare_ok = False
        self.zero_check = None
        self.nano_send('TARE')

    def calibrate_load_cell(self):
        problem = self._settings_safe()
        if problem:
            QMessageBox.warning(self, 'Calibrate thrust', problem)
            return
        if not self.board_fresh('nano', 2.5):
            QMessageBox.warning(self, 'Calibrate thrust', 'Connect the Mega and wait for live load-cell readings '
                                'first.')
            return
        if not self.tare_ok:
            QMessageBox.warning(self, 'Calibrate thrust', 'Press TARE with the stand unloaded first '
                                '(and wait for "TARE complete").')
            return
        grams, ok = QInputDialog.getDouble(
            self, 'Calibrate thrust',
            '1) TARE done with the stand unloaded.\n'
            '2) Apply a known mass so it pulls in the THRUST direction.\n'
            '3) Enter the known mass in grams:',
            float(self.ui_settings.value('cal_mass_g', 500)), 1.0, 1000000.0, 1)
        if not ok:
            return
        if QMessageBox.question(self, 'Confirm thrust calibration',
                                f'Is {grams:.1f} g applied now?\n\nKeep the stand still while the Mega averages.',
                                QMessageBox.StandardButton.Yes | QMessageBox.StandardButton.No
                                ) != QMessageBox.StandardButton.Yes:
            return
        self.ui_settings.setValue('cal_mass_g', grams)
        self.log(f'Load-cell calibration with {grams:.1f} g.')
        self.nano_send(proto.cmd_calibrate(grams))

    def set_load_cell_factor(self):
        problem = self._settings_safe()
        if problem:
            QMessageBox.warning(self, 'Scaling factor', problem)
            return
        if not self.board_fresh('nano', 2.5):
            QMessageBox.warning(self, 'Scaling factor', 'Connect the Mega and wait for live load-cell readings first.')
            return
        try:
            cmd = proto.cmd_factor(self.in_factor.text().strip())
        except ValueError as exc:
            QMessageBox.warning(self, 'Scaling factor', str(exc))
            return
        value = cmd.split(',', 1)[1]
        if QMessageBox.question(self, 'Set scaling factor',
                                f'Save {value} counts/kg in the Mega?\n\nThis replaces the stored calibration. '
                                'Use it only for the same load cell and HX711.',
                                QMessageBox.StandardButton.Yes | QMessageBox.StandardButton.No
                                ) != QMessageBox.StandardButton.Yes:
            return
        self.log(f'Load-cell scaling factor entered: {value} counts/kg.')
        self.nano_send(cmd)

    def _recent_thrust(self, window_s=2.0, min_samples=5):
        t = now_s()
        vals = [g for ts, g, _raw in self.nano_recent if t - ts <= window_s]
        m, sd, n = mean_std(vals)
        if n < min_samples:
            raise ValueError(f'Only {n} fresh thrust samples in the last {window_s:g} s; '
                             'need a live, calibrated load cell (5 samples/s or more).')
        return m, sd, n

    def check_zero(self):
        problem = self._settings_safe()
        if problem:
            QMessageBox.warning(self, 'Known-weight check', problem)
            return
        try:
            m, sd, n = self._recent_thrust()
        except ValueError as exc:
            QMessageBox.warning(self, 'Known-weight check', str(exc))
            return
        self.zero_check = (m, sd, n)
        tone = 'warn' if abs(m) > max(2.0, 3 * sd) else ''
        self.check_status.setText(f'Zero: {m:+.2f} g (± {sd:.2f} g, {n} samples). '
                                  + ('Not near 0: consider TARE. ' if tone else '')
                                  + 'Now apply the known mass and press 2.')
        theme.set_tone(self.check_status, tone)

    def verify_known_weight(self):
        problem = self._settings_safe()
        if problem:
            QMessageBox.warning(self, 'Known-weight check', problem)
            return
        if self.zero_check is None:
            QMessageBox.warning(self, 'Known-weight check', 'Run 1. CHECK ZERO with the stand unloaded first.')
            return
        try:
            m, sd, n = self._recent_thrust()
            expected = self.check_mass.value()
            if sd > max(2.0, 0.02 * expected):
                raise ValueError(f'Reading unsteady (± {sd:.2f} g). Let the mass settle and retry.')
            measured = m - self.zero_check[0]
            err_g, err_pc, ok = check_error(measured, expected, self.check_tol.value())
        except ValueError as exc:
            QMessageBox.warning(self, 'Known-weight check', str(exc))
            return
        self.ui_settings.setValue('check_mass_g', expected)
        self.check_expected.setText(f'Expected: {expected:.1f} g')
        self.check_measured.setText(f'Measured: {measured:.1f} g')
        self.check_error_lbl.setText(f'Error: {err_pc:+.2f} % ({err_g:+.1f} g)')
        outcome = 'WITHIN TOLERANCE' if ok else 'OUTSIDE TOLERANCE'
        self.check_status.setText(f'{outcome}: {n} samples, ± {sd:.2f} g. One-point check; nothing in the '
                                  'Mega was changed.' + ('' if ok else ' Recalibrate with CAL THRUST.'))
        theme.set_tone(self.check_status, 'ok' if ok else 'bad')
        record = {
            'timestamp': datetime.now().astimezone().isoformat(timespec='milliseconds'),
            'port': self.boards['mega'].port, 'factor_counts_per_kg': self.nano_factor or '',
            'known_mass_g': expected, 'zero_g': round(self.zero_check[0], 3),
            'measured_g': round(measured, 3), 'error_g': round(err_g, 3), 'error_percent': round(err_pc, 3),
            'tolerance_percent': self.check_tol.value(), 'result': outcome, 'samples': n,
            'stddev_g': round(sd, 3)}
        try:
            out_dir = APP_DIR / 'thrust_calibration_checks'
            out_dir.mkdir(exist_ok=True)
            path = out_dir / f'thrust_check_{datetime.now():%Y%m%d_%H%M%S}.csv'
            with path.open('w', newline='', encoding='utf-8') as f:
                writer = csv.DictWriter(f, fieldnames=list(record))
                writer.writeheader()
                writer.writerow(record)
            self.log(f'Known-weight check: {outcome}, error {err_pc:+.2f} %; saved {path}')
        except OSError as exc:
            QMessageBox.warning(self, 'Known-weight check', f'Check done but could not save the report: {exc}')

    # ========================================================== safety limits ==
    def _load_limits(self):
        limits = {}
        for key, _label, lo, _hi, _dec in ui.LimitsDialog.FIELDS:
            try:
                limits[key] = float(self.ui_settings.value(f'limit_{key}', lo) or lo)
            except (TypeError, ValueError):
                limits[key] = float(lo)
        if limits.get('max_pwm', 0) <= 1000:
            limits['max_pwm'] = 0.0
        return limits

    def edit_limits(self):
        shown = dict(self.limits)
        shown['max_pwm'] = shown.get('max_pwm') or 1000
        dialog = ui.LimitsDialog(self, shown, hidden=() if self.esc_type == proto.ESC_APD else ('esc_temp',))
        if dialog.exec():
            new = dialog.values()
            if new.get('max_pwm', 0) <= 1000:
                new['max_pwm'] = 0.0
            if self.auto is not None and new.get('thrust_g') != self.limits.get('thrust_g'):
                QMessageBox.warning(self, 'Safety limits', 'Stop the automated test before changing the thrust limit.')
                return
            self.limits = new
            for key, value in self.limits.items():
                self.ui_settings.setValue(f'limit_{key}', value)
            self.log(f'Safety limits set: thrust {new["thrust_g"]:g} g, speed {new["rpm"]:g} rpm, '
                     f'current {new.get("amps", 0):g} A, '
                     + (f'ESC temperature {new.get("esc_temp", 0):g} °C, ' if self.esc_type == proto.ESC_APD else '')
                     + f'ceiling {self.safe_max_pwm} µs (0 = off).')
            self._apply_ceiling()
            self._refresh_limits_card()
            self._refresh_connection_ui()

    def _check_limits(self, thrust, rpm):
        self._limit_values.update({'thrust_g': thrust, 'rpm': rpm, 'max_pwm': float(self.applied_pwm)})
        running = self.motor_running() and self.is_armed
        if running and not self._limit_tripped and not self.stop_pending:
            breach = None
            lim_t, lim_r = self.limits.get('thrust_g', 0), self.limits.get('rpm', 0)
            # Thrust: one sample is enough (structural limit). Speed: two in a row (sensor glitch).
            if lim_t and finite(thrust) and abs(thrust) >= lim_t:
                breach = ('Thrust', f'{thrust:.0f} g', f'{lim_t:g} g')
            self._rpm_breach_count = self._rpm_breach_count + 1 if (lim_r and finite(rpm) and rpm > lim_r) else 0
            if breach is None and self._rpm_breach_count >= 2:
                breach = ('Speed', f'{rpm:.0f} rpm', f'{lim_r:g} rpm')
            if breach:
                self._limit_tripped = True
                name, value, limit = breach
                self.stop_motor(f'Automatic stop: {name} {value} reached the {limit} limit. '
                                'Throttle cut to 1000 µs and the ESC disarmed.')
        if not running:
            self._limit_tripped = False
            self._rpm_breach_count = 0
        t = now_s()
        if t - self._last_limits_refresh >= 0.2:
            self._last_limits_refresh = t
            self._refresh_limits_card()

    def _refresh_limits_card(self):
        if not hasattr(self, 'limit_rows'):
            return
        units = {'thrust_g': 'g', 'rpm': 'rpm', 'amps': 'A', 'esc_temp': '°C', 'max_pwm': 'µs'}
        values = self._limit_values
        any_set, worst = False, ''
        apd = self.esc_type == proto.ESC_APD
        for key, (value_lbl, bar) in self.limit_rows.items():
            if key == 'esc_temp' and not apd:
                continue
            limit = self.limits.get(key, 0) if key != 'max_pwm' else (self.safe_max_pwm if self.limits.get(key) else 0)
            value = values.get(key, float('nan'))
            ok = finite(value)
            shown = (f'{value:.1f}' if key == 'amps' else f'{value:.0f}') if ok else '--'
            if key == 'max_pwm':
                value_lbl.setText(f'{shown} / {self.safe_max_pwm} µs' + ('' if limit else ' (Mega max)'))
                frac = 0.0 if not ok else max(0.0, min(1.0, (value - 1000) / max(1, self.safe_max_pwm - 1000)))
                tone = '' if frac < 0.95 else 'warn'
                bar.setValue(int(frac * 1000))
                theme.set_tone(bar, tone)
                continue
            value_lbl.setText(f'{shown} / {limit:g} {units[key]}' if limit else f'{shown} {units[key]} · no limit')
            frac = 0.0 if not (ok and limit) else max(0.0, min(1.0, abs(value) / limit))
            tone = 'off' if not limit else ('bad' if frac >= 1.0 else ('warn' if frac >= 0.8 else ''))
            any_set = any_set or bool(limit)
            if tone in ('bad', 'warn') and worst != 'bad':
                worst = tone
            bar.setValue(int(frac * 1000) if limit else 0)
            theme.set_tone(bar, tone)
        if not any_set:
            text, tone = 'No limits set', 'warn'
            self.limits_note.setText('Set a thrust limit (verified stand capacity), a current limit (ESC / '
                                     'battery) and a speed limit for your propeller to enable automatic stops.'
                                     + (' With the APD 120F3, also an ESC temperature limit.' if apd else ''))
        elif worst == 'bad':
            text, tone = 'Limit exceeded', 'bad'
            self.limits_note.setText('')
        elif worst == 'warn':
            text, tone = 'Near a limit', 'warn'
            self.limits_note.setText('')
        else:
            text, tone = 'All within limits', 'ok'
            self.limits_note.setText('')
        self.limits_state.setText(text)
        theme.set_tone(self.limits_state, tone)
        theme.set_tone(self.limits_dot, tone)
        self.limits_note.setVisible(bool(self.limits_note.text()))

    # ========================================================== automated test ==
    def _num(self, edit, cast=float):
        try:
            value = cast(edit.text().strip())
        except ValueError:
            return None
        return value if finite(value) else None

    def on_auto_mode_changed(self, mode):
        if self.auto is not None:
            return
        self.ui_settings.setValue('auto_mode', mode)
        while self.sweep_grid.count():
            item = self.sweep_grid.takeAt(0)
            if item.widget():
                item.widget().hide()
        for i, attr in enumerate(self.MODE_FIELDS[mode]):
            holder = self.sweep_fields[getattr(self, attr)]
            self.sweep_grid.addWidget(holder, i // 3, i % 3)
            holder.show()
        sweep = mode == 'Step Sweep'
        self.sweep_labels[self.in_auto_pwm].setText('To (µs)' if sweep else 'Target (µs)')
        self.sweep_labels[self.in_auto_ramp_up_s].setText('To start (s)' if sweep else 'Ramp up (s)')
        self.sweep_labels[self.in_auto_hold_s].setText(
            'Extra top (s)' if sweep else ('Hold (s), 0 = until STOP' if mode == 'Target Thrust' else 'Hold (s)'))
        self.sweep_labels[self.in_auto_ramp_down_s].setText('Return (s)' if sweep else 'Ramp down (s)')
        self.lbl_sweep_description.setText({
            'Step Sweep': 'Step Sweep: approach From → hold every step (From … To) → return to idle. '
                          'One point is captured per step.',
            'Linear Ramp': 'Linear Ramp: ramp to Target → hold → ramp back to idle. One point is captured '
                           'during the hold.',
            'Smooth Ramp': 'Smooth Ramp: S-curve to Target → hold → S-curve back to idle. One point is captured '
                           'during the hold.',
            'Target Thrust': 'Target Thrust: the PC raises or lowers PWM in small steps until the load cell reads '
                             'the target, then holds. Change the target while running with Update target.',
        }[mode])
        self._update_sweep_preview()

    def _build_plan(self, quiet=False):
        """TestPlan for the selected ramp/sweep mode, or (None, problem text)."""
        mode = self.auto_mode.currentText()
        up, hold, down = (self._num(e) for e in (self.in_auto_ramp_up_s, self.in_auto_hold_s, self.in_auto_ramp_down_s))
        top = self.safe_max_pwm
        if mode == 'Step Sweep':
            start, end = self._num(self.in_sweep_start_pwm, int), self._num(self.in_auto_pwm, int)
            step, each = self._num(self.in_sweep_step_pwm, int), self._num(self.in_sweep_step_hold_s)
            if None in (start, end, step, each, up, hold, down):
                return None, 'Fill in every field with a number.'
            if not 1000 <= start <= end <= top or end <= 1000:
                return None, f'From/To must satisfy 1000 ≤ From ≤ To ≤ {top} µs (throttle ceiling).'
            if not (1 <= step <= 250 and 0.5 <= each <= 600):
                return None, 'Step must be 1-250 µs and Hold/step 0.5-600 s.'
            if not (0.5 <= up <= 600 and 0.5 <= down <= 600 and 0 <= hold <= 3600):
                return None, 'To start and Return must be 0.5-600 s; Extra top 0-3600 s.'
            if len(sweep_levels(start, end, step)) > 200:
                return None, 'More than 200 steps: use a bigger step.'
            return TestPlan.sweep(start, end, step, each, up, hold, down), None
        target = self._num(self.in_auto_pwm, int)
        if None in (target, up, hold, down):
            return None, 'Fill in every field with a number.'
        if not 1000 < target <= top:
            return None, f'Target must be 1001-{top} µs (throttle ceiling).'
        if not (0.5 <= up <= 600 and 0.5 <= down <= 600 and 0 <= hold <= 3600):
            return None, 'Ramp times must be 0.5-600 s and Hold 0-3600 s.'
        return TestPlan.ramp(target, up, hold, down, smooth=(mode == 'Smooth Ramp')), None

    def _update_sweep_preview(self, *_):
        if not hasattr(self, 'step_preview'):
            return
        for e in self.sweep_fields:
            self.ui_settings.setValue(f'auto_{e.settings_key}', e.text())
        if self.auto_mode.currentText() == 'Target Thrust':
            target = self._num(self.in_target_g)
            limit = self.limits.get('thrust_g', 0)
            self.step_preview.set_levels([], f'Closed loop to {target:g} g' if target else 'Enter a target')
            self.sweep_summary.setText(f'limit {limit:g} g' if limit else 'needs thrust limit')
            return
        plan, problem = self._build_plan()
        if plan is None:
            self.step_preview.set_levels([])
            self.sweep_summary.setText('check values')
            self.step_preview.setToolTip(problem or '')
            return
        self.step_preview.setToolTip('')
        self.step_preview.set_levels(plan.levels_preview())
        holds = sum(1 for s in plan.segments if s[0] == 'hold')
        self.sweep_summary.setText((f'{holds} steps · ' if self.auto_mode.currentText() == 'Step Sweep' else '')
                                   + f'≈ {plan.total_s:.0f} s')

    def _auto_blocker(self, quiet=False):
        if self.auto is not None:
            return 'An automated test is already running.'
        if not self.boards['mega'].connected:
            return 'Connect the Mega first.'
        if not self.board_fresh('mega'):
            return 'Waiting for the Mega to report.'
        if not self.is_armed:
            return 'Arm the ESC to run a test.'
        if self.stop_pending:
            return 'STOP in progress.'
        if not self.board_fresh('nano'):
            return 'No load-cell samples: tests need live thrust (check the HX711).'
        if self.nano_calibrated is False:
            return 'Calibrate the load cell first (Calibration page).'
        if self.nano_rate_hz < 5:
            return 'Set the report rate to 5 samples/s or more (Motor setup page).'
        if self.applied_pwm != 1000 or self.manual_ramp is not None:
            return 'Return to idle (1000 µs) before starting.'
        return None

    def on_auto_button(self):
        if self.auto is not None:
            if self.auto['kind'] == 'target':
                self.update_target_live()
            return
        self.start_auto_test()

    def start_auto_test(self):
        problem = self._auto_blocker()
        if problem:
            self.status_lbl.setText('STATUS: ' + problem.upper())
            return
        mode = self.auto_mode.currentText()
        try:
            avg = max(0.2, float(self.in_capture_avg_s.text()))
        except ValueError:
            avg = 3.0
        if mode == 'Target Thrust':
            limit = self.limits.get('thrust_g', 0)
            if not limit:
                QMessageBox.warning(self, 'Target thrust', 'Set a max-thrust safety limit first (Edit limits): '
                                    'use the verified capacity of the stand.')
                return
            hold = self._num(self.in_auto_hold_s)
            try:
                ctl = ThrustController(self._num(self.in_target_g) or 0, self.safe_max_pwm,
                                       self._num(self.in_ctl_step, int) or 0,
                                       self._num(self.in_ctl_interval, int) or 0, limit)
                if hold is None or not 0 <= hold <= 3600:
                    raise ValueError('Hold must be 0-3600 s (0 = until STOP).')
            except ValueError as exc:
                QMessageBox.warning(self, 'Target thrust', str(exc))
                return
            g = self.nano_sample['thrust_g'] if self.nano_sample else float('nan')
            if not finite(g) or abs(g) > max(10.0, ctl.target * 0.05):
                QMessageBox.warning(self, 'Target thrust', 'Thrust must read near zero at idle: TARE first.')
                return
            if QMessageBox.question(
                    self, 'Target thrust (experimental)',
                    f'The PC will raise the throttle until the load cell reads {ctl.target:g} g '
                    f'(ceiling {ctl.max_pwm} µs, stop at {limit:g} g).\n\nLoad cell calibrated and pointing the '
                    'right way, motor secured, physical power cut-off within reach?',
                    QMessageBox.StandardButton.Yes | QMessageBox.StandardButton.No) != QMessageBox.StandardButton.Yes:
                return
            t = now_s()
            ctl.begin(t)
            self.auto = {'kind': 'target', 'ctl': ctl, 'mode': mode, 't0': t, 'hold_s': hold,
                         'reached_at': None, 'last_ms': None, 'last_sample_t': t, 'avg_s': avg}
            desc = f'Target thrust {ctl.target:g} g, step {ctl.step} µs every {ctl.interval * 1000:.0f} ms, ' \
                   f'hold {"until STOP" if not hold else f"{hold:g} s"}'
        else:
            plan, problem = self._build_plan()
            if plan is None:
                self.status_lbl.setText('STATUS: ' + problem.upper())
                QMessageBox.warning(self, 'Automated test', problem)
                return
            t = now_s()
            self.auto = {'kind': 'plan', 'plan': plan, 'mode': mode, 't0': t, 'seg': -1,
                         'seg_started_ts': None, 'avg_s': avg}
            desc = f'{plan.name}, {len(plan.segments)} segments, ≈ {plan.total_s:.0f} s'
        self.auto_run_id += 1
        self.auto['run_id'] = self.auto_run_id
        self.manual_ramp = None
        self.clear_data(keep_status=True)
        self.auto['start_row'] = 0
        self.auto['points_before'] = len(self.points)
        self._pwm_mismatch_since = None
        self.auto_step_status.setText('Auto step: starting')
        self.log(f'Automated test started: {desc}.')
        self.status_lbl.setText(f'STATUS: {mode.upper()} RUNNING')
        theme.set_tone(self.status_lbl, 'ok')
        self._refresh_controls()

    def update_target_live(self):
        target = self._num(self.in_target_g)
        try:
            self.auto['ctl'].set_target(target if target is not None else float('nan'))
        except ValueError as exc:
            QMessageBox.warning(self, 'Target thrust', str(exc))
            return
        self.auto['reached_at'] = None
        self.log(f'Target thrust changed to {target:g} g.')

    def _history_ts(self):
        return self.time_h[-1] if self.time_h else 0.0

    def _auto_tick(self, t):
        auto = self.auto
        # The Mega must keep confirming roughly what we ask for.
        if abs(self.applied_pwm - self.requested_pwm) > 40:
            if self._pwm_mismatch_since is None:
                self._pwm_mismatch_since = t
            elif t - self._pwm_mismatch_since > 1.0:
                self.abort_auto('the Mega did not confirm the requested PWM')
                return
        else:
            self._pwm_mismatch_since = None
        if not self.board_fresh('nano'):
            self.abort_auto('thrust samples from the load cell stopped')
            return
        if auto['kind'] == 'target':
            ctl = auto['ctl']
            g = self.nano_sample['thrust_g'] if self.nano_sample else float('nan')
            reason = ctl.safety(t, g, self.applied_pwm)
            if reason:
                self.abort_auto(reason)
                return
            if t - auto['last_sample_t'] > self.nano_stale_s():
                self.abort_auto('load-cell samples stopped arriving')
                return
            self.auto_step_status.setText(f'Auto: {auto.get("action", "starting")} · target {ctl.target:g} g · '
                                          f'{self.applied_pwm} µs · {t - auto["t0"]:.0f} s')
            hold = auto['hold_s']
            if hold and auto['reached_at'] is not None and t - auto['reached_at'] >= hold:
                self.capture_operating_point(since_ts=auto['reached_ts'])
                self._end_auto('DONE', 'Target thrust held for the set time')
            return
        plan = auto['plan']
        pwm, idx, seg = plan.at(t - auto['t0'])
        if idx != auto['seg']:
            prev = plan.segments[auto['seg']] if auto['seg'] >= 0 else None
            if prev is not None and prev[0] == 'hold' and auto['seg_started_ts'] is not None:
                self.capture_operating_point(since_ts=auto['seg_started_ts'], label=prev[2])
            auto['seg'] = idx if idx is not None else len(plan.segments)
            auto['seg_started_ts'] = self._history_ts()
            if idx is None:
                self._end_auto('DONE', 'Automated test completed')
                return
            n = sum(1 for s in plan.segments[:idx + 1] if s[0] == 'hold')
            total = sum(1 for s in plan.segments if s[0] == 'hold')
            self.auto_step_status.setText(f'Auto step: {seg[4]}' + (f' ({n}/{total})' if seg[0] == 'hold' else ''))
            self.log(f'Auto: {seg[4]}')
        if pwm != self.requested_pwm:
            if pwm > self.safe_max_pwm:
                self.abort_auto('plan exceeds the throttle ceiling')
                return
            if not self._send_runpwm(pwm, quiet=True):
                self.abort_auto('PWM command could not be sent')

    def _target_controller_sample(self, msg, t):
        auto = self.auto
        if msg['ms'] == auto['last_ms']:
            return
        if auto['last_ms'] is not None and msg['ms'] < auto['last_ms']:
            self.abort_auto('the Mega restarted')
            return
        auto['last_ms'] = msg['ms']
        auto['last_sample_t'] = t
        ctl = auto['ctl']
        reason = ctl.safety(t, msg['thrust_g'], self.applied_pwm)
        if reason:
            self.abort_auto(reason)
            return
        action, pwm = ctl.update(t, msg['thrust_g'], self.applied_pwm)
        auto['action'] = action
        if action.startswith('Target reached') and auto['reached_at'] is None:
            auto['reached_at'] = t
            auto['reached_ts'] = self._history_ts()
            self.log(f'Target {ctl.target:g} g reached at {self.applied_pwm} µs.')
        if pwm is not None and not self._send_runpwm(pwm, quiet=True):
            self.abort_auto('PWM command could not be sent')

    def abort_auto(self, reason):
        if self.auto is None:
            return
        self.show_stop_banner(f'Automated test stopped: {reason}. Throttle cut to 1000 µs and the ESC disarmed.')
        self._end_auto('ABORTED', reason)

    def _end_auto(self, outcome, reason, send_stop=True):
        """Finish the automated test: idle, disarm, save the CSV and the points."""
        auto = self.auto
        if auto is None:
            return
        self.auto = None
        self.manual_ramp = None
        if send_stop:
            if outcome == 'DONE':
                self._send_runpwm(1000)
                self._disarm_at = now_s() + 0.4
            else:
                self.stop_pending = True
                self.requested_pwm = 1000
                self.mega_send('STOP')
        self.auto_step_status.setText(f'Auto step: {outcome.lower()} - {reason}')
        self.log(f'Automated test {outcome}: {reason}')
        label = {'DONE': 'AUTO TEST', 'STOPPED': 'STOPPED AUTO TEST', 'ABORTED': 'ABORTED AUTO TEST'}[outcome]
        path = self.save_auto_test_csv(len(self.time_h), label)
        new_points = self.points[auto.get('points_before', 0):]
        if path and new_points:
            self._write_points_csv(path.with_name(path.stem + '_points.csv'), new_points)
        self.status_lbl.setText(f'STATUS: {label} ENDED' + (f' - SAVING {path.name}' if path else ' - NO DATA'))
        theme.set_tone(self.status_lbl, 'ok' if outcome == 'DONE' else 'warn')
        self._refresh_controls()

    # ======================================================= points & curves ==
    def _thrust_capture_toggled(self, on):
        self.ui_settings.setValue('thrust_click_capture', bool(on))
        self.thrust_card.set_clickable(on, 'Click to capture an operating point (same as + Capture now).')
        self.thrust_capture_switch.setToolTip(
            'On: clicking the thrust card captures an operating point.\n'
            'Off: clicking the card does nothing. The + Capture now button always works.')

    def capture_from_thrust_card(self):
        point = self.capture_operating_point(manual=True)
        if point is None:                       # the reason is in the status line
            self.thrust_card.flash('Not captured', ok=False)
            return
        n = len(self.points)
        self.thrust_card.flash(f'Point {n} ✓')
        self.status_lbl.setText(f'STATUS: POINT {n} CAPTURED')

    # --- auto capture
    AUTO_CAPTURE_RANGES = {'interval': (1, 3600, 'Interval'), 'thrust': (1, 100000, 'Thrust change'),
                           'rpm': (1, 100000, 'Speed change'), 'delay': (1, 60, 'Settle delay')}
    AUTO_CAPTURE_NOISY_S = 20         # settling for this much longer than the delay: say why

    def _refresh_auto_capture_fields(self, *_):
        self.auto_capture_watch.setVisible(self.auto_capture_mode.index() == 1)
        used = self._auto_capture_keys()
        for key, (_edit, holder) in self.auto_capture_fields.items():
            holder.setVisible(key in used)

    def _auto_capture_keys(self):
        if self.auto_capture_mode.index() == 0:
            return ('interval',)
        return (('thrust', 'delay'), ('rpm', 'delay'), ('thrust', 'rpm', 'delay'))[self.auto_capture_watch.index()]

    def _auto_capture_settings(self):
        out = {}
        for key in self._auto_capture_keys():
            lo, hi, name = self.AUTO_CAPTURE_RANGES[key]
            try:
                value = float(self.auto_capture_fields[key][0].text().strip())
            except ValueError:
                value = float('nan')
            if not (finite(value) and lo <= value <= hi):
                raise ValueError(f'{name} must be {lo}-{hi}.')
            out[key] = value
        return out

    def _auto_capture_toggled(self, on):
        if on:
            try:
                cfg = self._auto_capture_settings()
                detector = (None if 'interval' in cfg else
                            ChangeDetector({'thrust': cfg.get('thrust', 0), 'rpm': cfg.get('rpm', 0),
                                            'rpm2': cfg.get('rpm', 0)}, cfg['delay']))
            except ValueError as exc:
                self.auto_capture_switch.setChecked(False)
                self.auto_capture_status.setText(str(exc))
                self.status_lbl.setText(f'STATUS: AUTO CAPTURE NOT STARTED - {str(exc).upper()}')
                return
            t = now_s()
            self.auto_capture = {'cfg': cfg, 'detector': detector, 'since': t, 'last_tick': t}
            self.ui_settings.setValue('autocap_mode', self.auto_capture_mode.index())
            self.ui_settings.setValue('autocap_watch', self.auto_capture_watch.index())
            for key, value in cfg.items():
                self.ui_settings.setValue(f'autocap_{key}', f'{value:g}')
            how = (f'every {cfg["interval"]:g} s' if detector is None else
                   'on change ('
                   + (f'thrust {cfg["thrust"]:g} g, ' if 'thrust' in cfg else '')
                   + (f'speed {cfg["rpm"]:g} rpm, ' if 'rpm' in cfg else '') + f'settle {cfg["delay"]:g} s)')
            self.log(f'Auto capture on: {how}')
            self.auto_capture_status.setText('Waiting for data')
        else:
            if self.auto_capture is not None:
                self.log('Auto capture off')
            self.auto_capture = None
            self.auto_capture_status.setText('')
        self._refresh_auto_capture_button()
        self.auto_capture_mode.setEnabled(not on)
        self.auto_capture_watch.setEnabled(not on)
        for e, _holder in self.auto_capture_fields.values():
            e.setEnabled(not on)

    def _auto_capture_restart(self, t):
        self.auto_capture['since'] = t
        if self.auto_capture['detector'] is not None:
            self.auto_capture['detector'].reset()

    def _auto_capture_tick(self, t):
        """Called for every logged row, so it only ever runs on live data."""
        ac = self.auto_capture
        if ac is None:
            return
        gap = t - ac['last_tick'] > 1.5 + self.sample_period_s
        ac['last_tick'] = t
        if self.auto is not None:
            self._auto_capture_restart(t)
            self.auto_capture_status.setText('Paused: the automated test captures its own points')
            return
        thrust, rpm, rpm2 = self.thrust_h[-1], self.rpm_h[-1], self.rpm2_h[-1]
        live = finite(thrust) or finite(rpm)
        if gap or not live:
            self._auto_capture_restart(t)
            if not live:
                self.auto_capture_status.setText('Waiting for data')
                return
        detector = ac['detector']
        if detector is None:
            left = ac['cfg']['interval'] - (t - ac['since'])
            if left > 1e-6:
                self.auto_capture_status.setText(f'Next point in {math.ceil(left - 1e-6)} s')
                return
            since, ac['since'] = ac['since'], t
            self._auto_capture_point(since, 'Auto (timed)')
            return
        state = detector.update(t, {'thrust': thrust, 'rpm': rpm, 'rpm2': rpm2})
        if state == 'steady':
            self.auto_capture_status.setText('Watching for a change')
        elif state == 'settling':
            left = detector.delay - (t - detector.anchor_t)
            noisy = t - detector.changed_t > detector.delay + self.AUTO_CAPTURE_NOISY_S
            self.auto_capture_status.setText(
                'Readings keep changing: raise the change that counts, or watch only thrust or only speed' if noisy
                else f'Change seen, settling: {max(1, math.ceil(left))} s')
        else:
            # average only the later half of the settle delay, clear of the change itself
            self._auto_capture_point(detector.anchor_t + detector.delay / 2, 'Auto (on change)')

    def _auto_capture_point(self, since, label):
        # Disarmed = no signal from the Mega: whatever turns the motor, its throttle is not known here.
        external = self.mega_state == 'DISARMED'
        point = self.capture_operating_point(since_ts=since - self.elapsed_start, external=external,
                                             label=label + (' - ESC not driven by the Mega' if external else ''))
        if point is None:
            self.auto_capture_status.setText('Point skipped: no valid readings')
            return
        n = len(self.points)
        self.thrust_card.flash(f'Point {n} ✓')
        self.status_lbl.setText(f'STATUS: POINT {n} AUTO-CAPTURED')
        self.auto_capture_status.setText(f'Point {n} captured')

    def capture_operating_point(self, manual=False, since_ts=None, label=None, external=False):
        """external: the Mega is not driving the ESC, so the point has no PWM / throttle value."""
        window = self._capture_window_s()
        if not self.time_h:
            if manual:
                self.status_lbl.setText('STATUS: NO DATA TO CAPTURE - CONNECT AND RUN THE MOTOR')
            return None
        end_ts = self.time_h[-1]
        start_ts = end_ts - window
        if since_ts is not None:
            start_ts = max(start_ts, since_ts)
        start = bisect.bisect_left(self.time_h, start_ts)
        thrust, sd, rows = mean_std(self.thrust_h[start:])
        point = {'pwm': mean_std(self.pwm_h[start:])[0], 'rpm': mean_std(self.rpm_h[start:])[0],
                 'rpm2': mean_std(self.rpm2_h[start:])[0], 'thrust': thrust, 'thrust_sd': sd,
                 'volts': mean_std(self.volts_h[start:])[0], 'amps': mean_std(self.amps_h[start:])[0],
                 'watts': mean_std(self.watts_h[start:])[0], 'rows': len(self.time_h) - start,
                 'esc_temp': mean_std(self.esc_temp_h[start:])[0]}
        if self.running_apd():
            point['amps_raw'] = float('nan')
            if finite(point['pwm']) and point['pwm'] > 1000:
                point['amps_raw'] = self._usable_mean(self.amps_raw_h[start:])
                if not finite(point['amps_raw']):          # mostly the ESC's stuck near-zero value
                    point['amps'] = point['watts'] = float('nan')
        point['eff'] = efficiency(thrust, point['watts'])
        if not (finite(point['pwm']) and (finite(thrust) or finite(point['rpm']))):
            if manual:
                self.status_lbl.setText('STATUS: NO VALID SAMPLES IN THE AVERAGE WINDOW')
            return None
        if external:
            point['pwm'] = float('nan')
        point['pct'] = throttle_pct(point['pwm']) if finite(point['pwm']) else float('nan')
        point['thrust_n'] = thrust * 0.00980665 if finite(thrust) else float('nan')
        if label:
            point['label'] = label
        self.points.append(point)
        row = self.points_table.rowCount()
        self.points_table.insertRow(row)
        for col, (_title, key) in enumerate(self.POINT_COLUMNS):
            value = point.get(key) if key else None
            text = str(row + 1) if key is None else self._point_text(key, value)
            item = QTableWidgetItem(text)
            item.setTextAlignment(Qt.AlignmentFlag.AlignRight | Qt.AlignmentFlag.AlignVCenter)
            if key == 'thrust':
                item.setForeground(QColor(theme.c('accent')))
            self.points_table.setItem(row, col, item)
        self.points_table.scrollToBottom()
        self.points_empty.hide()
        self.log(f'Captured point {row + 1}: '
                 + (f'PWM {point["pwm"]:.0f} µs' if finite(point['pwm']) else 'throttle not known') + ', thrust '
                 + (f'{thrust:.1f} g' if finite(thrust) else '--')
                 + (f', {point["watts"]:.1f} W' if finite(point['watts']) else '')
                 + f', {point["rows"]} rows averaged')
        self.refresh_curves()
        return point

    POINT_FORMATS = {'pwm': '{:.0f}', 'pct': '{:.1f}', 'rpm': '{:.0f}', 'rpm2': '{:.0f}', 'thrust': '{:.1f}',
                     'thrust_n': '{:.3f}', 'thrust_sd': '{:.1f}', 'volts': '{:.2f}', 'amps': '{:.2f}',
                     'watts': '{:.1f}', 'eff': '{:.2f}', 'esc_temp': '{:.0f}'}

    def _point_text(self, key, value):
        return self.POINT_FORMATS[key].format(value) if finite(value) else '--'

    def clear_points(self):
        self.points = []
        self.points_table.setRowCount(0)
        self.points_empty.show()
        self.refresh_curves()

    POINT_CSV_HEADER = ['Point', 'PWM_us', 'Throttle_pct', 'RPM', 'RPM_BackEMF', 'Thrust_g', 'Thrust_N',
                        'Thrust_StdDev_g', 'Voltage_V', 'Current_A', 'Power_W', 'Efficiency_g_per_W',
                        'RowsAveraged', 'Label', 'ESC_Temp_C']

    def _write_points_csv(self, path, points):
        try:
            with open(path, 'w', newline='', encoding='utf-8') as f:
                w = csv.writer(f)
                apd = self.running_apd()
                w.writerow(self.csv_header(self.POINT_CSV_HEADER, proto.ESC_APD if apd else proto.ESC_OTHER)
                           + (['Current_ESC_Raw_A', 'Current_WattMeter_A'] if apd else []))
                for i, p in enumerate(points, 1):
                    w.writerow([i] + [self.csv_number(p.get(k)) for k in
                                      ('pwm', 'pct', 'rpm', 'rpm2', 'thrust', 'thrust_n', 'thrust_sd',
                                       'volts', 'amps', 'watts', 'eff')]
                               + [p.get('rows', ''), p.get('label', ''), self.csv_number(p.get('esc_temp'))]
                               + ([self.csv_number(p.get('amps_raw')), self.csv_number(p.get('amps_meter'))]
                                  if apd else []))
            return True
        except OSError as exc:
            self.log(f'Could not save points to {path}: {exc}')
            return False

    def export_points(self):
        if not self.points:
            self.status_lbl.setText('STATUS: NO CAPTURED POINTS TO EXPORT')
            return
        path, _ = QFileDialog.getSaveFileName(self, 'Export operating points', 'operating_points.csv',
                                              'CSV Files (*.csv)')
        if path and self._write_points_csv(path, self.points):
            self.status_lbl.setText(f'STATUS: POINTS SAVED TO {path}')

    def load_compare_points(self):
        path, _ = QFileDialog.getOpenFileName(self, 'Compare with saved points', str(APP_DIR / 'auto_logs'),
                                              'CSV Files (*.csv)')
        if not path:
            return
        pts = []
        try:
            with open(path, newline='', encoding='utf-8') as f:
                for row in csv.DictReader(f):
                    def val(key):
                        try:
                            return float(row.get(key, '') or 'nan')
                        except ValueError:
                            return float('nan')
                    pt = {'pwm': val('PWM_us'), 'rpm': val('RPM'), 'thrust': val('Thrust_g'),
                          'watts': val('Power_W')}
                    pt['eff'] = efficiency(pt['thrust'], pt['watts'])
                    pts.append(pt)
        except (OSError, csv.Error, UnicodeDecodeError) as exc:
            QMessageBox.warning(self, 'Compare', f'Could not read {path}:\n{exc}')
            return
        pts = [p for p in pts if finite(p['pwm']) or finite(p['thrust'])]
        if not pts:
            QMessageBox.warning(self, 'Compare', 'No operating points found. Choose a *_points.csv file '
                                '(or one saved with Export).')
            return
        self.compare_points = pts
        self.compare_name = Path(path).name
        self.refresh_curves()

    def clear_compare_points(self):
        self.compare_points = []
        self.refresh_curves()

    def refresh_curves(self):
        if not hasattr(self, 'curve_plots'):
            return

        def series(points, xk, yk):
            pairs = sorted((p[xk], p[yk]) for p in points if finite(p.get(xk)) and finite(p.get(yk)))
            return [a for a, _ in pairs], [b for _, b in pairs]
        keys = {'thrust_pwm': ('pwm', 'thrust'), 'rpm_pwm': ('pwm', 'rpm'), 'thrust_rpm': ('rpm', 'thrust'),
                'power_pwm': ('pwm', 'watts'), 'eff_thrust': ('thrust', 'eff')}
        for key, (_plot, run, cmp_curve, fit, _color) in self.curve_plots.items():
            run.setData(*series(self.points, *keys[key]))
            cmp_curve.setData(*series(self.compare_points, *keys[key]))
        k, r2, n = fit_kt([p.get('rpm') for p in self.points], [p.get('thrust') for p in self.points])
        fit = self.curve_plots['thrust_rpm'][3]
        rpms = [p['rpm'] for p in self.points if finite(p.get('rpm'))]
        if finite(k) and rpms:
            top = max(rpms) * 1.05
            xs = [top * i / 40 for i in range(41)]
            fit.setData(xs, [k * x * x for x in xs])
        else:
            fit.setData([], [])
        cards = self.curve_stat_cards
        cards['points'].val_lbl.setText(str(len(self.points)))
        cards['kt'].val_lbl.setText(f'{k * 1e6:.2f}' if finite(k) else '--')
        cards['kt'].note_lbl.setText(f'g per (1000 rpm)² · {n} points' if finite(k) else 'Needs 2+ points with speed')
        cards['r2'].val_lbl.setText(f'{r2:.3f}' if finite(r2) else '--')
        thrusts = [(p['thrust'], p['pwm']) for p in self.points if finite(p.get('thrust'))]
        if thrusts:
            tmax, at = max(thrusts)
            cards['max'].val_lbl.setText(f'{tmax:.0f}g')
            cards['max'].note_lbl.setText(f'At {at:.0f} µs' if finite(at) else 'Throttle not known')
        else:
            cards['max'].val_lbl.setText('-- g')
            cards['max'].note_lbl.setText('--')
        effs = [(p['eff'], p.get('thrust')) for p in self.points if finite(p.get('eff'))]
        if effs:
            emax, at = max(effs)
            cards['eff'].val_lbl.setText(f'{emax:.2f}g/W')
            cards['eff'].note_lbl.setText(f'At {at:.0f} g thrust')
        else:
            cards['eff'].val_lbl.setText('-- g/W')
            cards['eff'].note_lbl.setText('Needs points with thrust and power')
        if self.compare_points:
            ck, _r, _n = fit_kt([p['rpm'] for p in self.compare_points], [p['thrust'] for p in self.compare_points])
            cards['compare'].val_lbl.setText(f'{len(self.compare_points)} pts')
            cards['compare'].note_lbl.setText(f'{getattr(self, "compare_name", "")}'
                                              + (f' · kT {ck * 1e6:.2f}' if finite(ck) else ''))
        else:
            cards['compare'].val_lbl.setText('--')
            cards['compare'].note_lbl.setText('No saved run loaded')
        self.btn_clear_compare.setEnabled(bool(self.compare_points))

    # ================================================================ logging ==
    HISTORY_ATTRS = ('time_h', 'timestamp_h', 'pwm_h', 'req_pwm_h', 'state_h', 'freq_h', 'rpm_h',
                     'thrust_h', 'thrust_s_h', 'raw_h', 'nano_ms_h', 'nano_fresh_h', 'nano_age_h',
                     'mega_age_h', 'mode_h', 'target_h', 'refresh_h',
                     'rpm2_h', 'volts_h', 'amps_h', 'watts_h', 'aux_age_h', 'esc_temp_h', 'esc_mah_h',
                     'tlm_age_h', 'amps_raw_h')
    MAX_HISTORY_ROWS = 360_000   # 5 h at the fastest 50 ms log period

    def _reset_history(self):
        for name in self.HISTORY_ATTRS:
            setattr(self, name, [])

    def _trim_history(self):
        excess = len(self.time_h) - self.MAX_HISTORY_ROWS
        if excess <= 0:
            return
        drop = excess + self.MAX_HISTORY_ROWS // 10
        for name in self.HISTORY_ATTRS:
            del getattr(self, name)[:drop]
        if not self._history_trim_warned:
            self._history_trim_warned = True
            self.log(f'Log history over {self.MAX_HISTORY_ROWS} rows: oldest rows dropped. '
                     'Export CSV / Clear regularly on long sessions.')

    def log_latest_sample(self):
        t = now_s()
        nano_ok = self.board_fresh('nano', 1.5)
        mega_ok = self.board_fresh('mega', 1.5)
        aux_ok = self.aux_fresh(1.5)
        if not (nano_ok or mega_ok):
            return
        ts = t - self.elapsed_start
        s = self.nano_sample if nano_ok else None
        nano_ms = s['ms'] if s else None
        fresh = nano_ms is not None and nano_ms != self._last_logged_nano_ms
        self._last_logged_nano_ms = nano_ms
        self.time_h.append(ts)
        self.timestamp_h.append(datetime.now().astimezone().isoformat(timespec='milliseconds'))
        self.pwm_h.append(self.applied_pwm if mega_ok else float('nan'))
        self.req_pwm_h.append(self.requested_pwm)
        self.state_h.append(self.mega_state if mega_ok else '')
        self.freq_h.append(self.esc_freq if mega_ok else '')
        a = self.aux if aux_ok else None
        cal = self.power_ok
        apd = self.running_apd()
        self.rpm_h.append(a['rpm'] if a else (s['rpm'] if s else float('nan')))
        self.rpm2_h.append(a['rpm2'] if a and (cal or not apd) else float('nan'))
        tl = self.tlm if apd and self.tlm is not None and t - self.tlm['t'] <= 1.5 else None
        have_tlm = tl is not None and tl['age_ms'] is not None
        self.esc_temp_h.append(float(tl['temp_c']) if have_tlm and cal else float('nan'))
        self.esc_mah_h.append(tl['mah'] if have_tlm else '')
        self.tlm_age_h.append(tl['age_ms'] if have_tlm else '')
        self.volts_h.append(a['volts'] if a and cal else float('nan'))
        self.amps_h.append(a['amps'] if a and cal else float('nan'))
        self.watts_h.append(a['watts'] if a and cal else float('nan'))
        self.amps_raw_h.append(a.get('amps_raw', float('nan')) if a and cal and apd else float('nan'))
        self.aux_age_h.append(round((t - a['t']) * 1000, 1) if a else '')
        self.thrust_h.append(s['thrust_g'] if s else float('nan'))
        self.thrust_s_h.append(self.thrust_smooth if s else float('nan'))
        self.raw_h.append(s['raw'] if s else '')
        self.nano_ms_h.append(nano_ms if nano_ms is not None else '')
        self.nano_fresh_h.append(int(fresh) if s else '')
        b = self.boards
        self.nano_age_h.append(round((t - b['nano'].last_data) * 1000, 1) if b['nano'].last_data and nano_ok else '')
        self.mega_age_h.append(round((t - b['mega'].last_data) * 1000, 1) if b['mega'].last_data and mega_ok else '')
        auto = self.auto
        self.mode_h.append(auto['mode'] if auto else ('Manual ramp' if self.manual_ramp else 'Manual'))
        self.target_h.append(auto['ctl'].target if auto and auto['kind'] == 'target' else '')
        self.refresh_h.append(self.sample_period_s)
        self._auto_capture_tick(t)
        self._trim_history()

        if t - self._last_graph_refresh >= 0.10:
            self._last_graph_refresh = t
            window = self.chart_window_s
            start = bisect.bisect_left(self.time_h, ts - window)
            xs = self.time_h[start:]
            for key, series in self._chart_series().items():
                self.curves[key].setData(xs, series[start:])
            self._refresh_channel_labels(start, ts, window)

    def _chart_series(self):
        return {'pwm': self.pwm_h, 'rpm': self.rpm_h, 'thrust': self.thrust_s_h, 'rpm2': self.rpm2_h,
                'volts': self.volts_h, 'amps': self.amps_h, 'watts': self.watts_h, 'esc_temp': self.esc_temp_h}

    def _refresh_channel_labels(self, start, ts, window):
        series = self._chart_series()
        formats = {'pwm': '{:.0f}', 'rpm': '{:.0f}', 'thrust': '{:.0f}', 'rpm2': '{:.0f}',
                   'volts': '{:.2f}', 'amps': '{:.1f}', 'watts': '{:.0f}', 'esc_temp': '{:.0f}'}
        for key, (row, value_lbl, range_lbl, unit) in self.chart_rows.items():
            self.graphs[key].setXRange(ts - window, ts, padding=0)
            if not row.isVisible():
                continue
            vals = [v for v in series[key][start:] if finite(v)]
            fmt = formats[key]
            last = series[key][-1] if series[key] else float('nan')
            value_lbl.setText(f'{fmt.format(last)} {unit}' if finite(last) else f'-- {unit}')
            range_lbl.setText(f'{fmt.format(min(vals))} – {fmt.format(max(vals))}' if vals else '')

    @staticmethod
    def csv_number(value):
        return value if finite(value) else ''

    CSV_HEADER = ['Timestamp', 'Time(s)', 'PWM(us)', 'PWM_Requested(us)', 'ESC_State', 'ESC_Freq(Hz)', 'RPM',
                  'RPM_BackEMF', 'Thrust(g)', 'Thrust(N)', 'Thrust Smooth(g)', 'Voltage(V)', 'Current(A)',
                  'Power(W)', 'Efficiency(g/W)', 'LoadCell_Raw', 'Thrust_ms', 'Thrust_Fresh_This_Row',
                  'Thrust_Age_ms', 'Power_Age_ms', 'ESC_Age_ms', 'Control_Mode', 'Target_Thrust(g)',
                  'Refresh time', 'ESC_Temp(C)', 'ESC_Consumption(mAh)', 'ESC_Telemetry_Age_ms']

    @staticmethod
    def csv_header(header, esc_type):
        """The APD build's second speed comes from the ESC, not a back-EMF sensor."""
        if esc_type == proto.ESC_APD:
            return [h.replace('RPM_BackEMF', 'RPM_ESC') for h in header]
        return list(header)

    def _write_history_csv(self, path, end_index):
        with open(path, 'w', newline='', encoding='utf-8') as f:
            writer = csv.writer(f)
            esc_type = getattr(self, 'esc_type', proto.ESC_OTHER)
            apd = esc_type == proto.ESC_APD
            writer.writerow(StaticThrustStand.csv_header(StaticThrustStand.CSV_HEADER, esc_type)
                            + (['Current_ESC_Raw(A)'] if apd else []))
            num = StaticThrustStand.csv_number
            for i in range(end_index):
                thrust = self.thrust_h[i]
                eff = efficiency(thrust, self.watts_h[i])
                writer.writerow([
                    self.timestamp_h[i], f'{self.time_h[i]:.3f}', num(self.pwm_h[i]), self.req_pwm_h[i],
                    self.state_h[i], self.freq_h[i], num(self.rpm_h[i]), num(self.rpm2_h[i]), num(thrust),
                    num(thrust * 0.00980665) if finite(thrust) else '', num(self.thrust_s_h[i]),
                    num(self.volts_h[i]), num(self.amps_h[i]), num(self.watts_h[i]),
                    f'{eff:.4f}' if finite(eff) else '',
                    self.raw_h[i], self.nano_ms_h[i], self.nano_fresh_h[i], self.nano_age_h[i],
                    self.aux_age_h[i], self.mega_age_h[i], self.mode_h[i], self.target_h[i], self.refresh_h[i],
                    num(self.esc_temp_h[i]), self.esc_mah_h[i], self.tlm_age_h[i]]
                    + ([num(self.amps_raw_h[i])] if apd else []))

    def _history_snapshot(self, end_index):
        snap = types.SimpleNamespace(**{name: list(getattr(self, name)[:end_index])
                                        for name in self.HISTORY_ATTRS})
        snap.esc_type = proto.ESC_APD if self.running_apd() else proto.ESC_OTHER
        return snap

    def _export_history_async(self, path, end_index, on_done):
        end_index = min(end_index, len(self.time_h))
        worker = CsvExportThread(StaticThrustStand._write_history_csv,
                                 self._history_snapshot(end_index), path, end_index)

        def finished(saved_path, error):
            if worker in self._csv_threads:
                self._csv_threads.remove(worker)
            on_done(saved_path, error)
        worker.done_signal.connect(finished)
        self._csv_threads.append(worker)
        worker.start()

    def save_auto_test_csv(self, end_index, label='AUTO TEST'):
        if end_index <= 0:
            return None
        path = APP_DIR / 'auto_logs' / f"auto_test_{time.strftime('%Y%m%d_%H%M%S')}.csv"
        path.parent.mkdir(parents=True, exist_ok=True)

        def done(saved_path, error):
            if error:
                self.log(f'{label} CSV could NOT be saved: {error}')
                self.status_lbl.setText(f'STATUS: {label} CSV SAVE FAILED')
                QMessageBox.warning(self, 'Auto test CSV', f'Could not save {saved_path}:\n{error}')
            else:
                self.status_lbl.setText(f'STATUS: {label} SAVED {Path(saved_path).name}')
                self.log(f'{label} saved: {saved_path}')
        self._export_history_async(path, end_index, done)
        return path

    def save_csv(self):
        if not self.time_h:
            self.status_lbl.setText('STATUS: NO DATA TO SAVE')
            return
        path, _ = QFileDialog.getSaveFileName(self, 'Save data', '', 'CSV Files (*.csv)')
        if path:
            def done(saved_path, error):
                self.status_lbl.setText(f'STATUS: SAVE ERROR {error}' if error else f'STATUS: SAVED TO {saved_path}')
            self.status_lbl.setText(f'STATUS: SAVING {path} ...')
            self._export_history_async(path, len(self.time_h), done)

    def save_event_log(self):
        path, _ = QFileDialog.getSaveFileName(self, 'Save event log', f'events_{time.strftime("%Y%m%d_%H%M%S")}.txt',
                                              'Text files (*.txt)')
        if path:
            try:
                Path(path).write_text(self.log_txt.toPlainText(), encoding='utf-8')
                self.status_lbl.setText(f'STATUS: EVENT LOG SAVED TO {path}')
            except OSError as exc:
                QMessageBox.warning(self, 'Save log', str(exc))

    def confirm_clear_data(self):
        if self.auto is not None:
            self.status_lbl.setText('STATUS: CANNOT CLEAR DURING AN AUTOMATED TEST')
            return
        if self.time_h and QMessageBox.question(
                self, 'Clear', f'Clear {len(self.time_h)} logged rows, the charts and the peaks?\n'
                'Captured points are kept. Export CSV first if you need the rows.',
                QMessageBox.StandardButton.Yes | QMessageBox.StandardButton.No) != QMessageBox.StandardButton.Yes:
            return
        self.clear_data()

    def clear_data(self, keep_status=False):
        self.elapsed_start = now_s()
        self._last_logged_nano_ms = None
        self._reset_history()
        self._history_trim_warned = False
        self.peak_thrust = (float('nan'), None)
        self.peak_rpm = (float('nan'), None)
        self.peak_watts = (float('nan'), None)
        self.peak_esc_temp = float('nan')
        for c in self.curves.values():
            c.setData([], [])
        if not keep_status:
            self.status_lbl.setText('STATUS: DATA CLEARED')

    # ================================================================== close ==
    def closeEvent(self, event):
        mega = self.boards['mega']
        if mega.connected and mega.verified:
            mega.link.send('STOP')     # never leave the motor running when the GUI closes
        for worker in list(self._csv_threads):
            worker.wait()
        if self.link is not None:
            self.link.stop()
        event.accept()


def _report_unhandled_exception(exc_type, exc, tb):
    """Log unexpected errors and keep running so the operator can still press STOP."""
    import traceback
    text = ''.join(traceback.format_exception(exc_type, exc, tb))
    if sys.stderr is not None:
        sys.stderr.write(text)
    try:
        with open(APP_DIR / 'pushpak_static_errors.log', 'a', encoding='utf-8') as f:
            f.write(f"\n[{datetime.now().isoformat(timespec='seconds')}]\n{text}")
    except OSError:
        pass
    for widget in QApplication.topLevelWidgets():
        log = getattr(widget, 'log_txt', None)
        if log is not None:
            log.append(f'[{stamp()}] INTERNAL ERROR: {exc_type.__name__}: {exc}')
            status = getattr(widget, 'status_lbl', None)
            if status is not None:
                status.setText('STATUS: INTERNAL ERROR LOGGED - see Event log and pushpak_static_errors.log')


if __name__ == '__main__':
    sys.excepthook = _report_unhandled_exception
    app = QApplication(sys.argv)
    app.setStyle('Fusion')
    icon_path = Path(getattr(sys, '_MEIPASS', APP_DIR / 'packaging')) / 'pushpak.png'
    if icon_path.exists():
        app.setWindowIcon(QIcon(str(icon_path)))
    win = StaticThrustStand()
    win.show()
    sys.exit(app.exec())
