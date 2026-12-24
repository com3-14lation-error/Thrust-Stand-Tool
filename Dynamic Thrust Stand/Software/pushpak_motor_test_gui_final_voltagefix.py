import sys
import serial
import serial.tools.list_ports
import csv
import time
import math
import bisect
import functools
import types
from collections import deque
from pathlib import Path
from datetime import datetime
from PyQt6.QtWidgets import *
from PyQt6.QtCore import *
from PyQt6.QtGui import *
import pyqtgraph as pg
from daq_calibration_math import expected_torque_nm, calculate_error, average_recent_torque
from sixaxis_helpers import AXIS_NAMES, AXIS_UNITS, aligned_sixaxis, recent_rate_hz
from daq_zero_math import compute_zero_offsets, zero_corrected
from daq_display_filter import SixAxisMovingAverage, ALLOWED_FILTER_WINDOWS
from dynamic_capture import DynamicRecorder
import theme
import ui_widgets as ui
try:
    from PyQt6.QtSvg import QSvgRenderer
except ImportError:  # icons are optional
    QSvgRenderer = None


# Logs are written next to the program. When packaged as an .exe, __file__
# points into a temporary unpack folder that is deleted on exit, so use the
# folder that holds the .exe instead.
APP_DIR = (Path(sys.executable).resolve().parent if getattr(sys, 'frozen', False)
           else Path(__file__).resolve().parent)


class SerialThread(QThread):
    data_signal = pyqtSignal(str)
    calibration_signal = pyqtSignal(str)
    status_signal = pyqtSignal(str)
    connection_signal = pyqtSignal(bool)

    def __init__(self, port, baud=115200):
        super().__init__()
        self.port = port
        self.baud = baud
        self.running = True
        self.ser = None

    def run(self):
        try:
            self.ser = serial.Serial(self.port, self.baud, timeout=0.1)
            self.ser.reset_input_buffer()
            self.ser.reset_output_buffer()
            self.connection_signal.emit(True)

            pending = b""
            while self.running:
                if self.ser.in_waiting:
                    # readline() returns a partial line on timeout; keep the
                    # incomplete tail and parse only newline-terminated lines.
                    pending += self.ser.read(self.ser.in_waiting)
                    *complete, pending = pending.split(b"\n")
                    if len(pending) > 4096:
                        pending = b""
                    for raw_line in complete:
                        self._dispatch(raw_line.decode(errors="ignore").strip())
                self.msleep(2)
        except Exception as e:
            self.status_signal.emit(f"STATUS: ERROR {str(e)}")
        finally:
            if self.ser:
                self.ser.close()
            self.connection_signal.emit(False)

    def _dispatch(self, line):
        try:
            if line.startswith("DATA:"):
                self.data_signal.emit(line)
            elif line.startswith("CALDATA:"):
                self.calibration_signal.emit(line)
            elif line.startswith("STATUS:"):
                self.status_signal.emit(line)
                if "DLVR_MISSING" in line:
                    self.status_signal.emit("STATUS: WARNING - Airspeed Sensor Missing")
                elif "DLVR_DETECTED" in line:
                    self.status_signal.emit("STATUS: Airspeed Sensor OK")
        except Exception:
            pass

    def send(self, msg):
        if self.ser and self.ser.is_open:
            try:
                self.ser.write(f"{msg}\n".encode())
                self.ser.flush()
            except (serial.SerialException, OSError):
                pass  # unplugged: the reader loop reports the disconnect

    def stop(self):
        self.running = False
        self.wait()


class GSVDAQThread(QThread):
    """Process *new* GSV-8 frames; never poll ReadValue's cached last result.

    The manufacturer's ReadMultiple() drains a queue of newly received records.
    Each record carries a PC-side capture timestamp (millisecond precision), not
    an ADC timestamp. These host timestamps are used for approximate pairing.
    """
    frame_signal = pyqtSignal(object)  # one batch of (host_monotonic_s, 8 values)
    log_root = None  # folder for daq_logs; set to APP_DIR below (None: next to this file)
    status_signal = pyqtSignal(str)
    connection_signal = pyqtSignal(bool)

    def __init__(self, port, baud=115200, rate=100, filter_window=10):
        super().__init__()
        self.port, self.baud, self.rate = port, baud, rate
        self.running = True
        self.filter_window = int(filter_window)

    def set_filter_window(self, window):
        """Request a display-filter change without reconfiguring GSV-8DS."""
        window = int(window)
        if window not in ALLOWED_FILTER_WINDOWS:
            raise ValueError('Unsupported display-filter setting')
        self.filter_window = window

    def run(self):
        from gsv_frame_decoder import decode_gsv_buffer_frame
        device = None
        started = False
        raw_file = None
        try:
            from gsv86lib import gsv86
            device = gsv86(self.port, self.baud)
            device.writeDataRate(float(self.rate))
            device.StartTransmission()
            started = True
            raw_dir = Path(self.log_root or Path(__file__).resolve().parent) / 'daq_logs'
            raw_dir.mkdir(exist_ok=True)
            raw_path = raw_dir / f'gsv8_{datetime.now():%Y%m%d_%H%M%S_%f}.csv'
            raw_file = raw_path.open('w', newline='', encoding='utf-8')
            writer = csv.writer(raw_file)
            writer.writerow(['PC_Frame_ISO8601', 'PC_Monotonic_s', 'Requested_SPS',
                             'InputOverload', 'SixAxisError'] + [f'CH{i}' for i in range(1, 9)]
                            + ['Filter_Window_Fresh_Frames']
                            + [f'Filtered_{axis}' for axis in ('Fx', 'Fy', 'Fz', 'Mx', 'My', 'Mz')])
            filter_state = SixAxisMovingAverage(self.filter_window)
            active_filter_window = self.filter_window
            self.status_signal.emit(f'DAQ raw recording: {raw_path}')
            self.connection_signal.emit(True)
            last_valid = time.perf_counter()
            last_warning = 0.0
            valid_count = 0
            while self.running:
                # Manufacturer API: ReadValue() returns the SAME cached frame
                # until a new one arrives. Using it here would invent thousands
                # of extra measurements and flood Qt / CSV.
                serial_error = getattr(device, 'GetSerialError', lambda: None)()
                if serial_error is not None:
                    raise OSError(f'GSV serial interface stopped: {serial_error}')
                # Changing this only affects the PC-side rolling mean, NOT the DAQ.
                if active_filter_window != self.filter_window:
                    active_filter_window = self.filter_window
                    filter_state.set_window(active_filter_window)
                incoming = device.ReadMultiple(max_count=512)
                if not incoming:
                    if time.perf_counter() - last_valid > 3.0:
                        raise TimeoutError('No valid NEW DAQ frames for 3 s; check USB cable, float32 mode, '
                                           'COM port and device channel configuration')
                    self.msleep(10)
                    continue
                # Monotonic and wall-clock snapshots provide a common timebase
                # for the host timestamps produced by ME-Systeme's parser.
                host_monotonic = time.perf_counter()
                host_epoch = time.time()
                accepted = []
                discarded = 0
                for raw in incoming:
                    decoded = decode_gsv_buffer_frame(raw, host_monotonic, host_epoch)
                    if decoded is None:
                        discarded += 1
                        continue
                    ts, iso, vals, overload, axis_error = decoded
                    if overload or axis_error:
                        filtered = ('',) * 6  # Flagged frames cannot bias smoothing.
                    else:
                        try:
                            filtered = filter_state.push(vals)
                        except ValueError:
                            filtered = ('',) * 6
                            axis_error = True
                    writer.writerow([iso, f'{ts:.6f}', self.rate,
                                     int(overload), int(axis_error)] + list(vals)
                                    + [active_filter_window] + list(filtered))
                    if overload or axis_error:
                        discarded += 1
                        continue   # never present invalid frames as calibrated torque
                    accepted.append((ts, vals))
                if accepted:
                    last_valid = time.perf_counter()
                    valid_count += len(accepted)
                    self.frame_signal.emit(accepted)
                if discarded and host_monotonic - last_warning > 2.0:
                    self.status_signal.emit(f'DAQ WARNING: {discarded} invalid/overrange frame(s) '
                                            'in most recent batch; excluded from live display')
                    last_warning = host_monotonic
                if time.perf_counter() - last_valid > 3.0:
                    raise TimeoutError('No valid NEW DAQ frames for 3 s; verify sensor and channel settings')
                self.msleep(10)  # 100 calls/s maximum, not 3000 cached reads/s
            self.status_signal.emit(f'DAQ collected {valid_count} real buffered frames in session')
        except Exception as exc:
            self.status_signal.emit(f'DAQ ERROR: {exc}')
        finally:
            if device is not None and started:
                try:
                    device.StopTransmission()
                except Exception:
                    pass
            if device is not None:
                close_method = getattr(device, 'close', None)
                if callable(close_method):
                    try:
                        close_method()
                    except Exception:
                        pass
            if raw_file is not None:
                raw_file.close()
            self.connection_signal.emit(False)

    def stop(self):
        self.running = False
        return self.wait(2500)


GSVDAQThread.log_root = APP_DIR


class SpaceStopFilter(QObject):
    """Space triggers STOP on every page, even while a button or field has focus.

    Swallowing the key also stops Space from 'clicking' a focused button such as
    Apply, which would otherwise start the motor instead of stopping it.
    """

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
    """Writes a history snapshot to CSV off the GUI thread, so a long export
    never stalls the Arduino heartbeat (the firmware stops the motor after 3 s)."""
    done_signal = pyqtSignal(str, str)  # path, error ('' on success)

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


class ScientificTachRig(QMainWindow):
    def __init__(self):
        super().__init__()
        self.setWindowTitle("Pushpak Motor Test Rig - Arduino Thrust / GSV-8DS Torque")
        self.resize(1500, 940)
        self.setMinimumSize(1200, 720)
        self.ui_settings = QSettings('Pushpak', 'ThrustStand')
        theme.set_mode(self.ui_settings.value('theme', 'dark'))
        QApplication.instance().setStyleSheet(theme.stylesheet())
        self.limits = self._load_limits()
        self._limit_tripped = False
        self._limit_breach_count = 0
        self._last_limits_refresh = 0.0
        self._limit_values = {}
        self.points = []
        self._capture_step_since = None
        self._connected_since = None
        self._data_since_connect = False   # any DATA: line since the port opened
        self._arm_request_id = 0
        self._zero_low_since = None      # when idle raw current first fell below the zero
        self._zero_warning_logged = False
        self._display_torque_nm = float('nan')
        self._display_thrust_g = float('nan')


        self.thread = None
        self.daq_thread = None
        self.daq_connected = False
        self.daq_last_error = ''
        self._csv_threads = []  # keep running export threads referenced
        self.daq_frames = deque(maxlen=6500)  # original GSV outputs
        self.daq_filtered_frames = deque(maxlen=6500)  # PC-side average; separate
        self.daq_filter_window = 10
        self.daq_filter_state = SixAxisMovingAverage(self.daq_filter_window)
        self.last_thrust_sequence = None
        self.last_thrust_sample_monotonic = None
        self.arduino_torque_bypass_confirmed = False
        # GUI-only tare: not written into K6D40 calibration matrix or GSV-8DS.
        self.daq_tare_offset_nm = 0.0
        self.daq_tare_active = False
        self.daq_tare_channel = None
        self.daq_tare_sign = None
        self.daq_sixaxis_zero = [0.0] * 6  # PC software offsets; NOT saved into GSV device
        self.daq_sixaxis_zero_active = [False] * 6
        self.last_daq_verification = None
        self.elapsed_start = time.perf_counter()
        self.start_time = time.time()
        self.last_data_time = time.time()
        self.is_armed = False
        self.last_pwm = 1000
        self.safe_max_pwm = 2000
        self.display_volt = None
        self.display_curr = None
        self.power_display_alpha = 0.20
        self.sample_period_s = 0.02
        self.smooth_alpha = 0.25
        self.log_index = 0
        self.latest_sample = None
        self.auto_test_running = False
        self.auto_test_started_by_arduino = False
        self.auto_test_run_id = 0
        self.auto_test_ramp_down_ms = 5000
        self.external_fc_mode = False
        self.airspeed_bus_enabled = False
        self.airspeed_tare_pending = False
        self.current_zero_pending = False
        # High-resolution capture uses separate, independently timed hardware streams.
        # Recording is event-driven, NOT the 20-ms main logging timer.
        self.dynamic_recorder = None
        self.dynamic_auto_owned = False
        self.dynamic_thrust_plot = deque(maxlen=16000)
        self.dynamic_torque_plot = deque(maxlen=16000)
        self.dynamic_pwm_plot = deque(maxlen=16000)
        self.dynamic_rpm_plot = deque(maxlen=16000)

        # sixaxis_aligned_h: original device output, no GUI zero;
        # sixaxis_filtered_h: rolling mean before software zero;
        # sixaxis_gui_zero_h: saved software offsets, one set per log row.
        self._reset_history()
        self._history_trim_warned = False
        self.last_logged_thrust_sequence = None
        self.smooth_sample = None
        self._last_motor_graph_refresh = 0.0  # plot 10 Hz; log at selected rate

        pg.setConfigOptions(antialias=True)
        self.init_ui()
        self.on_torque_source_changed(self.torque_source_combo.currentIndex())
        self.on_thrust_source_changed(self.thrust_source_combo.currentIndex())
        self._space_filter = SpaceStopFilter(self.on_stop_pressed)
        QApplication.instance().installEventFilter(self._space_filter)

        self.watchdog = QTimer()
        self.watchdog.timeout.connect(self.check_watchdog)
        self.watchdog.start(1000)

        self.log_timer = QTimer()
        self.log_timer.timeout.connect(self.log_latest_sample)
        self.log_timer.start(int(self.sample_period_s * 1000))

        self.clock_timer = QTimer()
        self.clock_timer.timeout.connect(self.update_clock)
        self.clock_timer.start(1000)

        # Firmware stops the motor if these heartbeats stop for 3 s.
        self.heartbeat_timer = QTimer(self)
        self.heartbeat_timer.timeout.connect(self.send_heartbeat)
        self.heartbeat_timer.start(500)

        self.sixaxis_timer = QTimer(self)
        self.sixaxis_timer.timeout.connect(self.refresh_sixaxis_tab)
        self.sixaxis_timer.start(100)  # UI refresh 10 Hz; DAQ acquisition remains independent
        self.dynamic_graph_timer = QTimer(self)
        self.dynamic_graph_timer.timeout.connect(self.refresh_dynamic_graphs)
        self.dynamic_graph_timer.start(120)  # UI only; sensors keep own acquisition rates

    # ------------------------------------------------------------------ UI --
    NAV_ICONS = {
        'live': 'M3 12h4l3-8 4 16 3-8h4',
        'daq': 'M12 3v18M3 12h18M6 6l12 12',
        'dyn': 'M3 17l4-6 4 3 4-8 6 9',
        'hw': 'M9 3v3M15 3v3M9 18v3M15 18v3M3 9h3M3 15h3M18 9h3M18 15h3M6 6h12v12H6z',
        'motor': 'M12 9a3 3 0 1 0 0 6a3 3 0 1 0 0-6M12 2v4M12 18v4M2 12h4M18 12h4M5 5l3 3M16 16l3 3M5 19l3-3M16 8l3-3',
        'cal': 'M12 3v4M12 17v4M3 12h4M17 12h4M12 7a5 5 0 1 0 0 10a5 5 0 1 0 0-10',
        'log': 'M6 3h9l4 4v14H6zM9 12h7M9 16h7M9 8h3',
    }
    CHANNELS = (  # key, name, unit, default visible
        ('thrust', 'Thrust', 'g', True), ('current', 'Current', 'A', True),
        ('rpm', 'Speed', 'rpm', True), ('torque', 'Torque', 'N·m', False),
        ('voltage', 'Voltage', 'V', False), ('pwm', 'PWM', 'µs', False),
        ('airspeed', 'Airspeed', 'm/s', False))

    def init_ui(self):
        root = QWidget()
        self.setCentralWidget(root)
        root_lay = QHBoxLayout(root)
        root_lay.setContentsMargins(0, 0, 0, 0)
        root_lay.setSpacing(0)

        # Live readings. Telemetry code writes "value+unit" strings into each
        # card's val_lbl; the card shows the unit smaller next to the number.
        self.thrust_card = ui.MetricCard('Thrust', '0g', 'thrust', 'Load cell')
        self.rpm_card = ui.MetricCard('Speed', '0rpm', 'rpm', '0 rad/s')
        self.curr_card = ui.MetricCard('Current', '0.00A', 'current', 'Motor supply')
        self.torque_card = ui.MetricCard('Torque', '0.0000Nm', 'torque', 'Source: Arduino load cells')
        self.volt_card = ui.MetricCard('Voltage', '0.0V', 'voltage', 'Battery pack')
        self.power_card = ui.MetricCard('Elec. power', '--W', None, 'Shaft -- W · η --')
        self.eff_card = ui.MetricCard('Efficiency', '--g/W', None, 'Thrust ÷ electrical power', accent=True)
        self.airspeed_card = ui.MetricCard('Airspeed', '-- m/s', 'airspeed', 'Pitot · enable on Hardware')
        self.metric_cards = [self.thrust_card, self.rpm_card, self.curr_card, self.torque_card,
                             self.volt_card, self.power_card, self.eff_card, self.airspeed_card]
        # Actual Arduino-reported PWM, shown inside the throttle card.
        self.pwm_card = QWidget()
        self.pwm_card.val_lbl = ui.ValueLabel('1000µs', size=18)

        # Raw ADC counts: troubleshooting only, collapsed on the Hardware page.
        self.raw_curr_card = ui.MetricCard('Raw I (A0)', '0', None, 'ADC counts')
        self.raw_volt_card = ui.MetricCard('Raw V (A1)', '0', None, 'ADC counts')
        self.raw_diagnostics_strip = QFrame()
        self.raw_diagnostics_strip.setObjectName('inset')
        diag_lay = QHBoxLayout(self.raw_diagnostics_strip)
        diag_lay.setContentsMargins(12, 12, 12, 12)
        diag_lay.setSpacing(12)
        for raw_card in (self.raw_curr_card, self.raw_volt_card):
            raw_card.setMaximumWidth(220)
            diag_lay.addWidget(raw_card)
        self.adc_diagnostics_note = ui.help_text(
            'Raw ADC counts are for troubleshooting only; they are not amps or volts.')
        diag_lay.addWidget(self.adc_diagnostics_note, 1)
        self.raw_diagnostics_strip.hide()

        # Live page row 1: throttle card + reading cards.
        ctrl_row = QHBoxLayout()
        ctrl_row.setSpacing(16)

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

        self.graphs = {}
        self.curves = {}
        self.chart_rows = {}
        self.live_page = self._build_live_page(ctrl_row)
        self.tabs.addTab(self.live_page, 'LIVE TEST')
        self.tabs.addTab(self._build_daq_page(), 'SIX-AXIS DAQ')
        self.tabs.addTab(self._build_dynamic_page(), 'DYNAMIC CAPTURE')
        self.tabs.addTab(self._build_hardware_page(), 'HARDWARE')
        self.motor_advanced_panel = self._build_motor_setup_page()
        self.tabs.addTab(self.motor_advanced_panel, 'MOTOR SETUP')
        self.tabs.addTab(self._build_calibration_page(), 'CALIBRATION')
        self.log_page = self._build_log_page()
        self.tabs.addTab(self.log_page, 'EVENT LOG')
        self.tabs.currentChanged.connect(self._on_page_changed)
        self._go_page(0)
        self._on_page_changed(0)

        main_lay.addWidget(self._build_footer())
        self.on_auto_mode_changed(self.auto_mode.currentText())
        self._update_sweep_preview()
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
        names.addWidget(ui.help_text('Thrust stand'))
        brand.addLayout(names)
        brand.addStretch(1)
        lay.addLayout(brand)

        self.nav_buttons = []
        nav_list = QVBoxLayout()
        nav_list.setSpacing(2)
        for key, label in (('live', 'Live test'), ('daq', 'Six-axis DAQ'), ('dyn', 'Dynamic capture'),
                           ('hw', 'Hardware'), ('motor', 'Motor setup'), ('cal', 'Calibration'),
                           ('log', 'Event log')):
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
        self.conn_led = ui.dot('bad')
        self.nav_ard_state = QLabel('Offline')
        self.nav_daq_dot = ui.dot('')
        self.nav_daq_state = QLabel('Offline')
        for led, title, state in ((self.conn_led, 'Arduino', self.nav_ard_state),
                                  (self.nav_daq_dot, 'Six-axis DAQ', self.nav_daq_state)):
            row = QHBoxLayout()
            row.setSpacing(8)
            row.addWidget(led)
            row.addWidget(QLabel(title))
            row.addStretch(1)
            state.setObjectName('mono')
            state.setStyleSheet('font-size: 11px;')
            row.addWidget(state)
            hw_lay.addLayout(row)
        manage = QPushButton('Manage connections ›')
        manage.setProperty('role', 'link')
        manage.clicked.connect(lambda: self._go_page(3))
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
        btn_stop.setToolTip('Ramp the motor to idle and disarm. Shortcut: Space (works on every page).')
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
        self.btn_banner_connect = QPushButton('Connect')
        theme.set_role(self.btn_banner_connect, 'primary')
        self.btn_banner_connect.clicked.connect(self.toggle_serial)
        choose = QPushButton('Choose port')
        choose.clicked.connect(lambda: self._go_page(3))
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
        self.health_lbl = QLabel('LINK: DISCONNECTED')
        theme.set_tone(self.health_lbl, 'bad')
        self.footer_info = QLabel('')
        self.clock_lbl = QLabel(datetime.now().strftime('%H:%M:%S'))
        self.clock_lbl.setMinimumWidth(64)
        self.status_lbl.setSizePolicy(QSizePolicy.Policy.Ignored, QSizePolicy.Policy.Preferred)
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

    # --- live page -----------------------------------------------------------
    def _build_live_page(self, ctrl_row):
        content, lay = self._page()
        ctrl_row.addWidget(self._build_throttle_card(), 0)
        grid = QGridLayout()
        grid.setSpacing(12)
        for i, metric in enumerate(self.metric_cards):
            grid.addWidget(metric, i // 4, i % 4)
        ctrl_row.addLayout(grid, 1)
        lay.addLayout(ctrl_row)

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
        self.throttle_mode = ui.Segmented(['Step', 'Ramp'], 1)
        self.mode_direct, self.mode_ramp = self.throttle_mode.buttons
        self.mode_direct.setToolTip('Jump straight to the target PWM.')
        self.mode_ramp.setToolTip('Move smoothly to the target over the ramp time.')
        self.throttle_mode.changed.connect(lambda _i: self._refresh_ramp_options())
        top.addWidget(self.throttle_mode)
        lay.addLayout(top)

        target_row = QHBoxLayout()
        left = QVBoxLayout()
        left.setSpacing(0)
        left.addWidget(ui.caption('Target'))
        target_line = QHBoxLayout()
        target_line.setSpacing(6)
        self.in_pwm = QLineEdit("1400")
        self.in_pwm.setObjectName('bigTarget')
        self.in_pwm.setFixedWidth(128)
        self.in_pwm.setValidator(QIntValidator(1000, 2000, self))
        self.in_pwm.setToolTip('Type a PWM value (1000–2000 µs) and press Enter or Apply.')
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
        self.throttle_pct_lbl = QLabel('40%')
        self.throttle_pct_lbl.setObjectName('readout')
        self.throttle_pct_lbl.setStyleSheet('font-size: 22px;')
        theme.set_tone(self.throttle_pct_lbl, 'accent')
        right.addWidget(self.throttle_pct_lbl, 0, Qt.AlignmentFlag.AlignRight)
        right.addWidget(ui.caption('Output now'), 0, Qt.AlignmentFlag.AlignRight)
        right.addWidget(self.pwm_card.val_lbl, 0, Qt.AlignmentFlag.AlignRight)
        target_row.addLayout(right)
        lay.addLayout(target_row)

        self.pwm_slider = QSlider(Qt.Orientation.Horizontal)
        self.pwm_slider.setRange(1000, self.safe_max_pwm)
        self.pwm_slider.setSingleStep(10)
        self.pwm_slider.setPageStep(50)
        self.pwm_slider.setValue(1400)
        self.pwm_slider.setMinimumHeight(26)
        self.pwm_slider.valueChanged.connect(self._slider_moved)
        lay.addWidget(self.pwm_slider)
        ticks = QHBoxLayout()
        for t in ('1000', '1250', '1500', '1750', '2000'):
            lbl = QLabel(t)
            lbl.setObjectName('mono')
            theme.set_tone(lbl, 'muted')
            lbl.setStyleSheet('font-size: 11px;')
            ticks.addWidget(lbl)
            if t != '2000':
                ticks.addStretch(1)
        lay.addLayout(ticks)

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
        self.in_ramp_ms = QLineEdit("10000")
        self.ramp_shape = QComboBox()
        self.ramp_shape.addItems(["Linear PWM", "Smooth S-Curve"])
        ramp_lay.addLayout(self._field('Ramp time (ms)', self.in_ramp_ms), 1)
        ramp_lay.addLayout(self._field('Profile', self.ramp_shape), 1)
        lay.addWidget(self.ramp_options)

        self.throttle_hint = ui.help_text('')
        lay.addWidget(self.throttle_hint)
        buttons = QHBoxLayout()
        buttons.setSpacing(8)
        self.btn_idle = QPushButton('Idle')
        self.btn_idle.setToolTip('Return to 1000 µs (the ESC disarms once idle is reached).')
        self.btn_idle.clicked.connect(lambda: self.send_pwm_value(1000))
        self.btn_apply = QPushButton('Apply 1400 µs')
        self.btn_apply.setMinimumHeight(44)
        theme.set_role(self.btn_apply, 'primary')
        self.btn_apply.clicked.connect(self.send_manual_pwm)
        buttons.addWidget(self.btn_idle, 1)
        buttons.addWidget(self.btn_apply, 2)
        lay.addLayout(buttons)
        self._target_text_edited(self.in_pwm.text())
        self._refresh_ramp_options()
        return frame

    def _field(self, label, widget, label_widget=None):
        box = QVBoxLayout()
        box.setContentsMargins(0, 0, 0, 0)
        box.setSpacing(6)
        lbl = label_widget or QLabel(label)
        lbl.setObjectName('help')
        box.addWidget(lbl)
        box.addWidget(widget)
        return box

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
        saved_window = int(self.ui_settings.value('chart_window', 30))
        self.chart_window_s = saved_window if saved_window in (10, 30, 60) else 30
        self.window_seg.set_index((10, 30, 60).index(self.chart_window_s))
        self.window_seg.changed.connect(self._window_changed)
        top.addWidget(self.window_seg)
        btn_scale = QPushButton('Auto-scale')
        btn_scale.setToolTip('Fit every channel\'s vertical range to its data.')
        btn_scale.clicked.connect(self.auto_zoom_graphs)
        top.addWidget(btn_scale)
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
        info.addWidget(ui.help_text(name))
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
        g.setFixedHeight(84)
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
        for key, name in (('current_a', 'Current'), ('power_w', 'Power'), ('rpm', 'Speed'),
                          ('min_voltage_v', 'Pack voltage')):
            box = QVBoxLayout()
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
            lay.addLayout(box)
            self.limit_rows[key] = (value, bar)
        self.limits_note = ui.help_text('')
        lay.addWidget(self.limits_note)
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
        self.auto_mode.addItems(["Linear Ramp", "Smooth Ramp", "Step Sweep"])
        self.auto_mode.setCurrentText("Step Sweep")
        self.auto_mode.currentTextChanged.connect(self.on_auto_mode_changed)
        lay.addLayout(self._field('Test type', self.auto_mode))

        self.in_sweep_start_pwm = QLineEdit("1200")
        self.in_auto_pwm = QLineEdit("1250")
        self.in_sweep_step_pwm = QLineEdit("50")
        self.in_sweep_step_hold_s = QLineEdit("10")
        self.in_auto_ramp_up_s = QLineEdit("20")
        self.in_auto_hold_s = QLineEdit("0")
        self.in_auto_ramp_down_s = QLineEdit("20")
        self.in_capture_avg_s = QLineEdit(str(self.ui_settings.value('capture_avg_s', '3')))
        self.in_capture_avg_s.setToolTip('Captured points average the last N seconds of each hold.')
        self.lbl_sweep_start = QLabel('From (µs)')
        self.lbl_auto_pwm = QLabel('To (µs)')
        self.lbl_step_size = QLabel('Step (µs)')
        self.lbl_step_hold = QLabel('Hold/step (s)')
        self.lbl_auto_up = QLabel('To start (s)')
        self.lbl_auto_hold = QLabel('Extra top (s)')
        self.lbl_return = QLabel('Return (s)')
        self.lbl_capture_avg = QLabel('Average (s)')
        grid = QGridLayout()
        grid.setHorizontalSpacing(10)
        grid.setVerticalSpacing(10)
        self.sweep_fields = {}
        for i, (lbl, edit) in enumerate((
                (self.lbl_sweep_start, self.in_sweep_start_pwm), (self.lbl_auto_pwm, self.in_auto_pwm),
                (self.lbl_step_size, self.in_sweep_step_pwm), (self.lbl_step_hold, self.in_sweep_step_hold_s),
                (self.lbl_auto_up, self.in_auto_ramp_up_s), (self.lbl_auto_hold, self.in_auto_hold_s),
                (self.lbl_return, self.in_auto_ramp_down_s), (self.lbl_capture_avg, self.in_capture_avg_s))):
            holder = QWidget()
            holder.setLayout(self._field('', edit, lbl))
            grid.addWidget(holder, i // 3, i % 3)
            self.sweep_fields[edit] = holder
            edit.textChanged.connect(self._update_sweep_preview)
        lay.addLayout(grid)

        self.lbl_sweep_description = ui.help_text('Step Sweep: approach Start → hold each step → return to idle')
        lay.addWidget(self.lbl_sweep_description)
        self.step_preview = ui.StepPreview()
        lay.addWidget(self.step_preview)
        self.dynamic_auto_chk = QCheckBox('Also record dynamic data (needs the six-axis DAQ)')
        self.dynamic_auto_chk.setChecked(True)
        self.dynamic_auto_chk.setToolTip('Untick to run the test with the Arduino only.')
        lay.addWidget(self.dynamic_auto_chk)
        self.auto_step_status = ui.help_text('Auto step: idle (shown PWM is the actual Arduino-reported PWM)')
        lay.addWidget(self.auto_step_status)
        self.sweep_hint = QLabel('')
        self.sweep_hint.setWordWrap(True)
        theme.set_tone(self.sweep_hint, 'warn')
        lay.addWidget(self.sweep_hint)
        self.btn_auto_test = QPushButton("Run test")
        self.btn_auto_test.setMinimumHeight(44)
        theme.set_role(self.btn_auto_test, 'primary')
        self.btn_auto_test.clicked.connect(self.start_auto_test)
        lay.addWidget(self.btn_auto_test)
        return frame

    def _build_points_card(self):
        frame, lay = ui.card(spacing=12)
        top = QHBoxLayout()
        top.addWidget(ui.heading('Captured operating points'))
        top.addStretch(1)
        btn_capture = QPushButton('+ Capture now')
        btn_capture.setToolTip('Average the last few seconds (Average field) into one row.')
        btn_capture.clicked.connect(lambda: self.capture_operating_point(manual=True))
        btn_export = QPushButton('Export')
        btn_export.clicked.connect(self.export_points)
        btn_clear = QPushButton('Clear')
        btn_clear.clicked.connect(self.clear_points)
        for b in (btn_capture, btn_export, btn_clear):
            top.addWidget(b)
        lay.addLayout(top)
        self.points_table = QTableWidget(0, len(self.POINT_COLUMNS))
        self.points_table.setHorizontalHeaderLabels([c[0] for c in self.POINT_COLUMNS])
        self.points_table.verticalHeader().hide()
        self.points_table.setAlternatingRowColors(True)
        self.points_table.setEditTriggers(QAbstractItemView.EditTrigger.NoEditTriggers)
        self.points_table.setSelectionBehavior(QAbstractItemView.SelectionBehavior.SelectRows)
        self.points_table.horizontalHeader().setSectionResizeMode(QHeaderView.ResizeMode.Stretch)
        self.points_table.setMinimumHeight(220)
        lay.addWidget(self.points_table, 1)
        self.points_empty = ui.help_text('Points from a step sweep land here automatically, one row per step. '
                                         'Use + Capture now at any steady throttle.')
        self.points_empty.setAlignment(Qt.AlignmentFlag.AlignCenter)
        lay.addWidget(self.points_empty)
        return frame

    # --- other pages ---------------------------------------------------------
    def _build_hardware_page(self):
        content, lay = self._page()
        lay.addWidget(self._build_sources_card())
        cols = QHBoxLayout()
        cols.setSpacing(16)
        lay.addLayout(cols)

        frame, card = ui.card()
        card.addWidget(ui.heading('Arduino motor controller'))
        card.addWidget(ui.help_text('Connect the Arduino Mega first. Close the Arduino IDE Serial Monitor, '
                                    'it would block the port.'))
        self.port_combo = QComboBox()
        self.port_combo.setEditable(True)
        self.port_combo.addItems([p.device for p in serial.tools.list_ports.comports()])
        self.baud_combo = QComboBox()
        self.baud_combo.addItems(["1000000", "921600", "500000", "250000", "230400", "115200", "57600", "38400", "19200", "9600"])
        self.baud_combo.setCurrentText("115200")
        self.refresh_combo = QComboBox()
        self.refresh_combo.addItems(["0.02", "0.05", "0.10"])
        self.refresh_combo.setCurrentText(f"{self.sample_period_s:g}")
        self.refresh_combo.currentTextChanged.connect(self.change_refresh_rate)
        btn_refresh = QPushButton("Refresh ports")
        btn_refresh.clicked.connect(self.refresh_ports)
        port_row = QHBoxLayout()
        port_row.addLayout(self._field('Port', self.port_combo), 1)
        refresh_box = QVBoxLayout()
        refresh_box.addStretch(1)
        refresh_box.addWidget(btn_refresh)
        port_row.addLayout(refresh_box)
        card.addLayout(port_row)
        two = QHBoxLayout()
        two.addLayout(self._field('Baud rate', self.baud_combo), 1)
        two.addLayout(self._field('Log a row every (s)', self.refresh_combo), 1)
        card.addLayout(two)
        self.btn_conn = QPushButton("CONNECT")
        self.btn_conn.setMinimumHeight(44)
        theme.set_role(self.btn_conn, 'primary')
        self.btn_conn.clicked.connect(self.toggle_serial)
        card.addWidget(self.btn_conn)
        card.addStretch(1)
        cols.addWidget(frame, 1)

        frame, card = ui.card()
        card.addWidget(ui.heading('Six-axis DAQ (GSV-8DS)'))
        card.addWidget(ui.help_text('Primary source for thrust and torque, and needed for dynamic capture. '
                                    'Close GSVmulti first; use a different port from the Arduino.'))
        self.daq_port_combo = QComboBox()
        self.daq_port_combo.setEditable(True)
        self.daq_port_combo.addItems([p.device for p in serial.tools.list_ports.comports()])
        self.daq_rate_combo = QComboBox()
        self.daq_rate_combo.addItems(['10', '20', '50', '100', '200'])
        self.daq_rate_combo.setCurrentText('100')
        self.daq_baud_combo = QComboBox()
        self.daq_baud_combo.addItems(['115200', '230400'])
        three = QHBoxLayout()
        three.addLayout(self._field('Port', self.daq_port_combo), 2)
        three.addLayout(self._field('Samples/s', self.daq_rate_combo), 1)
        three.addLayout(self._field('Baud rate', self.daq_baud_combo), 1)
        card.addLayout(three)
        self.btn_daq_conn = QPushButton('CONNECT DAQ')
        self.btn_daq_conn.setMinimumHeight(44)
        self.btn_daq_conn.clicked.connect(self.toggle_daq)
        card.addWidget(self.btn_daq_conn)
        self.daq_status_lbl = QLabel('DAQ: DISCONNECTED')
        self.daq_status_lbl.setWordWrap(True)
        card.addWidget(self.daq_status_lbl)
        self.btn_daq_help = QPushButton('DAQ calibration && wiring notes  ▸')
        self.btn_daq_help.setProperty('role', 'link')
        self.btn_daq_help.setCheckable(True)
        self.btn_daq_help.toggled.connect(self.toggle_daq_help)
        card.addWidget(self.btn_daq_help, 0, Qt.AlignmentFlag.AlignLeft)
        notice = ui.help_text('Using GSV-8DS DEVICE calibration configured in GSVmulti (sensor S/N 22400666, matrix enabled per screenshots). No matrix is applied by Python. This program cannot interrogate/guarantee the active calibration or CH1–CH6 mapping: check once against GSVmulti/known load after any DAQ or sensor changes. Untick to disable use as motor torque if unsure. DAQ and HX711 sampling are independent.')
        self.daq_help_notice = notice
        self.daq_help_notice.hide()
        card.addWidget(notice)
        card.addStretch(1)
        cols.insertWidget(0, frame, 1)  # the primary data source comes first

        row = QHBoxLayout()
        row.setSpacing(16)
        frame, card = ui.card()
        card.addWidget(ui.heading('Airspeed sensor'))
        self.btn_airspeed_i2c = QPushButton("ENABLE AIRSPEED I2C (MOTOR DISARMED)")
        self.btn_airspeed_i2c.clicked.connect(self.toggle_airspeed_i2c)
        card.addWidget(self.btn_airspeed_i2c)
        self.btn_airspeed_tare = QPushButton('Tare airspeed (no airflow)')
        self.btn_airspeed_tare.setToolTip('Set the current airspeed pressure as zero. Fan / tunnel OFF, motor idle.')
        self.btn_airspeed_tare.clicked.connect(self.tare_airspeed)
        card.addWidget(self.btn_airspeed_tare)
        self.airspeed_tare_lbl = ui.help_text('Airspeed zero: not tared since connecting.')
        card.addWidget(self.airspeed_tare_lbl)
        self.airspeed_bus_help = ui.help_text(
            "OFF by default to protect ADS1115 readings. Enable only with motor DISARMED; "
            "power OFF before connecting/disconnecting sensor wires. "
            "If current RAW I changes, disable airspeed and investigate shared bus/power.")
        card.addWidget(self.airspeed_bus_help)
        card.addStretch(1)
        row.addWidget(frame, 1)
        frame, card = ui.card()
        card.addWidget(ui.heading('Diagnostics'))
        self.btn_show_diagnostics = QPushButton('Show raw ADC counts')
        self.btn_show_diagnostics.setCheckable(True)
        self.btn_show_diagnostics.toggled.connect(self.toggle_raw_diagnostics)
        card.addWidget(self.btn_show_diagnostics, 0, Qt.AlignmentFlag.AlignLeft)
        card.addWidget(self.raw_diagnostics_strip)
        card.addStretch(1)
        row.addWidget(frame, 1)
        lay.addLayout(row)
        lay.addStretch(1)
        return self._scroll_page(content)

    def _build_sources_card(self):
        """Where thrust and torque come from. The six-axis DAQ is the primary source."""
        frame, card = ui.card()
        card.addWidget(ui.heading('Measurement sources'))
        card.addWidget(ui.help_text(
            'Thrust and torque come from the GSV-8DS six-axis sensor by default. Choose Arduino to use '
            "the stand's own load cells instead. With a GSV-8DS source and the DAQ offline, the reading "
            'shows "--" rather than falling back silently.'))
        grid = QGridLayout()
        grid.setHorizontalSpacing(12)
        grid.setVerticalSpacing(10)

        self.thrust_source_combo = QComboBox()
        self.thrust_source_combo.addItems(['Arduino thrust load cell', 'GSV-8DS force (six-axis)'])
        self.daq_thrust_channel_combo = QComboBox()
        self.daq_thrust_channel_combo.addItems(['CH1 · Fx', 'CH2 · Fy', 'CH3 · Fz'])
        self.daq_thrust_sign_combo = QComboBox()
        self.daq_thrust_sign_combo.addItems(['+1', '-1'])

        self.torque_source_combo = QComboBox()
        self.torque_source_combo.addItems(['Arduino torque', 'GSV-8DS torque (bypass Arduino)'])
        self.daq_channel_combo = QComboBox()
        self.daq_channel_combo.addItems([f'CH{i}' for i in range(1, 9)])
        self.daq_sign_combo = QComboBox()
        self.daq_sign_combo.addItems(['+1', '-1'])

        # Remembered choices; GSV-8DS is the primary source when nothing is saved.
        def saved(key, default, count):
            try:
                value = int(self.ui_settings.value(key, default))
            except (TypeError, ValueError):
                value = default
            return value if 0 <= value < count else default
        self.thrust_source_combo.setCurrentIndex(saved('thrust_source', 1, 2))
        self.daq_thrust_channel_combo.setCurrentIndex(saved('thrust_channel', 2, 3))  # Fz
        self.daq_thrust_sign_combo.setCurrentIndex(saved('thrust_sign', 0, 2))
        self.torque_source_combo.setCurrentIndex(saved('torque_source', 1, 2))
        self.daq_channel_combo.setCurrentIndex(saved('torque_channel', 5, 8))  # CH6 = Mz; confirm mapping
        self.daq_sign_combo.setCurrentIndex(saved('torque_sign', 0, 2))

        for row, (label, source, channel, sign) in enumerate((
                ('Thrust', self.thrust_source_combo, self.daq_thrust_channel_combo, self.daq_thrust_sign_combo),
                ('Torque', self.torque_source_combo, self.daq_channel_combo, self.daq_sign_combo))):
            grid.addLayout(self._field(f'{label} source', source), row, 0)
            grid.addLayout(self._field(f'{label} channel', channel), row, 1)
            grid.addLayout(self._field('Sign', sign), row, 2)
        grid.setColumnStretch(0, 3)
        grid.setColumnStretch(1, 2)
        grid.setColumnStretch(2, 1)
        card.addLayout(grid)

        self.thrust_source_combo.currentIndexChanged.connect(self.on_thrust_source_changed)
        self.torque_source_combo.currentIndexChanged.connect(self.on_torque_source_changed)
        self.daq_sign_combo.currentIndexChanged.connect(self.reset_daq_tare)
        self.daq_channel_combo.currentIndexChanged.connect(self.reset_daq_tare)
        for key, combo in (('thrust_channel', self.daq_thrust_channel_combo),
                           ('thrust_sign', self.daq_thrust_sign_combo),
                           ('torque_channel', self.daq_channel_combo), ('torque_sign', self.daq_sign_combo)):
            combo.currentIndexChanged.connect(lambda i, k=key: self.ui_settings.setValue(k, i))
            combo.currentIndexChanged.connect(lambda _i: self.update_torque_display())

        self.daq_calibrated_chk = QCheckBox('Use the K6D40 device-calibrated output (operator verified the matrix)')
        self.daq_calibrated_chk.setToolTip('The GSV-8DS device matrix is assumed, not automatically checked. Verify against GSVmulti and a known load.')
        # The user's GSVmulti screenshots show a stored, enabled 6-axis matrix.
        # Reuse that configuration by default; do NOT apply the matrix a second time.
        # Turning this off prevents unverified values being used as thrust or torque.
        self.daq_calibrated_chk.setChecked(True)
        self.daq_calibrated_chk.toggled.connect(self.update_torque_display)
        self.daq_calibrated_chk.toggled.connect(self.update_daq_verification_live)
        self.daq_calibrated_chk.toggled.connect(self.on_daq_units_confirmation_changed)
        card.addWidget(self.daq_calibrated_chk)
        return frame

    def _build_motor_setup_page(self):
        content, lay = self._page()
        row = QHBoxLayout()
        row.setSpacing(16)
        lay.addLayout(row)

        frame, card = ui.card()
        card.addWidget(ui.heading('ESC'))
        card.addWidget(ui.help_text('ESC ARM 10s holds 1000 µs so you can connect the ESC battery safely. '
                                    'ESC CAL teaches the ESC its throttle range; remove the propeller first.'))
        btn_esc_arm = QPushButton("ESC ARM 10s")
        btn_esc_arm.clicked.connect(self.esc_arm_signal)
        btn_cal_esc = QPushButton("ESC CAL")
        theme.set_role(btn_cal_esc, 'warn')
        btn_cal_esc.clicked.connect(self.calibrate_esc)
        two = QHBoxLayout()
        two.addWidget(btn_esc_arm)
        two.addWidget(btn_cal_esc)
        card.addLayout(two)
        card.addWidget(ui.help_text('Quick checks (ESC must be armed):'))
        btn_test = QPushButton("TEST 1200 2s")
        btn_test.clicked.connect(self.test_motor_pulse)
        btn_direct = QPushButton("DIRECT 1200")
        theme.set_role(btn_direct, 'warn')
        btn_direct.clicked.connect(lambda: self.send_direct_pwm(1200))
        two = QHBoxLayout()
        two.addWidget(btn_test)
        two.addWidget(btn_direct)
        card.addLayout(two)
        card.addStretch(1)
        row.addWidget(frame, 1)

        frame, card = ui.card()
        card.addWidget(ui.heading('Current sensor zero'))
        card.addWidget(ui.help_text('Run with the ESC disarmed and NO current through the Mauch sensor. '
                                    'Takes up to 20 s; the Arduino saves the zero only if two windows agree.'))
        btn_zero_curr = QPushButton("ZERO CURRENT (ON DEMAND)")
        theme.set_role(btn_zero_curr, 'primary')
        btn_zero_curr.clicked.connect(self.zero_current)
        card.addWidget(btn_zero_curr)
        self.zero_current_state_lbl = ui.help_text('ZERO CURRENT: Press only with verified zero current')
        card.addWidget(self.zero_current_state_lbl)
        card.addStretch(1)
        row.addWidget(frame, 1)

        row2 = QHBoxLayout()
        row2.setSpacing(16)
        lay.addLayout(row2)
        frame, card = ui.card()
        card.addWidget(ui.heading('PWM output and sensors'))
        self.in_freq = QLineEdit("50")
        btn_set_freq = QPushButton("Set")
        btn_set_freq.clicked.connect(self.send_pwm_freq)
        self.rpm_ppr_combo = QComboBox()
        self.rpm_ppr_combo.setEditable(True)
        self.rpm_ppr_combo.addItems(["7.0", "1.0", "2.0", "3.0", "6.0", "10.0", "12.0", "14.0"])
        self.rpm_ppr_combo.setCurrentText("7.0")
        btn_set_rpm_ppr = QPushButton("Set")
        btn_set_rpm_ppr.clicked.connect(self.send_rpm_ppr)
        self.in_arm = QLineEdit("10.0")
        btn_set_arm = QPushButton("Set")
        btn_set_arm.clicked.connect(self.send_arm_len)
        for label, edit, btn, note in (
                ('ESC PWM frequency (Hz)', self.in_freq, btn_set_freq, '50–490 Hz. Changing it disarms the ESC.'),
                ('RPM pulses per revolution', self.rpm_ppr_combo, btn_set_rpm_ppr, 'Motor pole pairs (14 poles → 7).'),
                ('Torque arm length (cm)', self.in_arm, btn_set_arm, 'Distance from shaft to load cell.')):
            line = QHBoxLayout()
            line.addLayout(self._field(label, edit), 1)
            b = QVBoxLayout()
            b.addStretch(1)
            b.addWidget(btn)
            line.addLayout(b)
            card.addLayout(line)
            card.addWidget(ui.help_text(note))
        card.addStretch(1)
        row2.addWidget(frame, 1)

        frame, card = ui.card()
        card.addWidget(ui.heading('External flight controller'))
        card.addWidget(ui.help_text('Log telemetry while a flight controller drives the ESC. '
                                    'The Arduino stops the motor and blocks every motor command from this PC.'))
        self.btn_external_fc = QPushButton("FC LOG OFF")
        self.btn_external_fc.clicked.connect(self.toggle_external_fc_logging)
        card.addWidget(self.btn_external_fc)
        card.addStretch(1)
        row2.addWidget(frame, 1)
        lay.addStretch(1)
        return self._scroll_page(content)

    def _build_daq_page(self):
        content, lay = self._page()
        frame, card = ui.card()
        top = QHBoxLayout()
        self.sixaxis_live_lbl = QLabel('DAQ: DISCONNECTED')
        self.sixaxis_live_lbl.setStyleSheet('font-weight: 600;')
        theme.set_tone(self.sixaxis_live_lbl, 'warn')
        top.addWidget(self.sixaxis_live_lbl, 1)
        self.sixaxis_sensor_lbl = ui.help_text('K6D40 S/N 22400666 · stored device-side matrix (per GSVmulti; not checked by Python)')
        top.addWidget(self.sixaxis_sensor_lbl)
        card.addLayout(top)
        channel_grid = QGridLayout()
        channel_grid.setSpacing(12)
        self.sixaxis_value_labels = {}
        for i, name in enumerate(AXIS_NAMES):
            metric = ui.MetricCard(f'{name} · CH{i+1}', '--', None, AXIS_UNITS[i])
            self.sixaxis_value_labels[name] = metric.val_lbl
            channel_grid.addWidget(metric, i // 3, i % 3)
        card.addLayout(channel_grid)

        # A one-click software zero, equivalent to routine GSVmulti Set Zero,
        # without altering the factory six-axis calibration or DAQ memory.
        self.daq_filter_combo = QComboBox()
        self.daq_filter_combo.addItems(['OFF (raw)', '5 samples', '10 samples', '20 samples'])
        self.daq_filter_combo.setCurrentIndex(2)  # 100 SPS -> 100 ms trailing average
        self.daq_filter_combo.currentIndexChanged.connect(self.change_daq_display_filter)
        self.daq_filter_label = ui.help_text('Display: 10-sample average; raw DAQ data preserved')
        self.daq_sixaxis_axis_combo = QComboBox()
        self.daq_sixaxis_axis_combo.addItems(['ALL SIX AXES'] + list(AXIS_NAMES))
        self.btn_daq_zero_six = QPushButton('Zero selected (unloaded)')
        self.btn_daq_zero_six.clicked.connect(self.zero_selected_daq_axes)
        self.btn_daq_clear_six = QPushButton('Clear all six-axis zero')
        self.btn_daq_clear_six.clicked.connect(self.clear_daq_sixaxis_zero)
        self.sixaxis_zero_label = ui.help_text('Software zero: OFF (device matrix unchanged)')
        controls = QHBoxLayout()
        controls.setSpacing(10)
        controls.addLayout(self._field('Smoothing', self.daq_filter_combo))
        controls.addLayout(self._field('Zero target', self.daq_sixaxis_axis_combo))
        for b in (self.btn_daq_zero_six, self.btn_daq_clear_six):
            box = QVBoxLayout()
            box.addStretch(1)
            box.addWidget(b)
            controls.addLayout(box)
        controls.addStretch(1)
        card.addLayout(controls)
        card.addWidget(self.daq_filter_label)
        card.addWidget(self.sixaxis_zero_label)
        lay.addWidget(frame)

        self.sixaxis_plot_forces = pg.PlotWidget(title='Forces (N) · Fx, Fy, Fz')
        self.sixaxis_plot_torques = pg.PlotWidget(title='Moments (N·m) · Mx, My, Mz')
        self.sixaxis_plots = [self.sixaxis_plot_forces, self.sixaxis_plot_torques]
        self.sixaxis_curves = []
        for i, name in enumerate(AXIS_NAMES):
            plot = self.sixaxis_plot_forces if i < 3 else self.sixaxis_plot_torques
            if i in (0, 3):
                plot.addLegend(offset=(15, 15))
            theme.style_plot(plot)
            plot.setLabel('bottom', 'PC receipt time', units='s')
            curve = plot.plot([], [], pen=pg.mkPen(theme.c(theme.SIX_AXIS_KEYS[i]), width=2), name=name)
            self.sixaxis_curves.append(curve)
        frame, card = ui.card()
        plots_row = QHBoxLayout()
        plots_row.addWidget(self.sixaxis_plot_forces)
        plots_row.addWidget(self.sixaxis_plot_torques)
        for p in self.sixaxis_plots:
            p.setMinimumHeight(300)
        card.addLayout(plots_row)
        card.addWidget(ui.help_text(
            'Six-axis cards/graphs and live motor-torque display use the selected PC moving average; '
            'software zero is subtracted afterward. DAQ CSV in daq_logs includes original '
            'device outputs AND separately labelled filtered columns; '
            'combined CSV preserves raw values AND zero offsets. '
            'No second matrix is applied. Motor/ESC must be OFF and propeller removed before tare. '
            'A 100 SPS DAQ does NOT synchronize the 10 SPS HX711 thrust sensor.'))
        lay.addWidget(frame)
        lay.addStretch(1)
        return self._scroll_page(content)

    def _build_dynamic_page(self):
        content, lay = self._page()
        frame, card = ui.card()
        top = QHBoxLayout()
        self.dynamic_manual_btn = QPushButton('START MANUAL DYNAMIC RECORDING')
        theme.set_role(self.dynamic_manual_btn, 'primary')
        self.dynamic_manual_btn.clicked.connect(self.toggle_manual_dynamic_capture)
        top.addWidget(self.dynamic_manual_btn)
        self.dynamic_status_lbl = QLabel('DYNAMIC: Ready | DAQ 100 SPS / HX711 nominal 10 SPS, NOT hardware-synchronized')
        self.dynamic_status_lbl.setWordWrap(True)
        top.addWidget(self.dynamic_status_lbl, 1)
        card.addLayout(top)
        card.addWidget(ui.help_text(
            'Records Arduino telemetry and every GSV-8DS frame with its own timestamps. Automated tests '
            'record automatically while "Also record dynamic data" is ticked on the Live test page. '
            'Plots use individually timestamped fresh samples: thrust = NEW HX711 sequence only; '
            'Mz = each new GSV-8DS frame; PWM/RPM = Arduino packet arrival. No true acquisition-clock synchronization.'))
        lay.addWidget(frame)
        frame, card = ui.card()
        dyn_grid = QGridLayout()
        dyn_grid.setSpacing(12)
        self.dynamic_curves = {}
        for ix, (key, title, unit) in enumerate((
                ('thrust', 'Fresh Arduino thrust', 'g'),
                ('torque', 'Raw GSV Mz (software-zero corrected)', 'Nm'),
                ('pwm', 'Arduino PWM', 'us'),
                ('rpm', 'Arduino RPM', 'RPM'))):
            graph = pg.PlotWidget(title=title)
            theme.style_plot(graph)
            graph.setMinimumHeight(240)
            graph.setLabel('bottom', 'Time since dynamic record start', units='s')
            graph.setLabel('left', unit)
            curve = graph.plot([], [], pen=pg.mkPen(theme.c(key), width=2))
            self.dynamic_curves[key] = curve
            dyn_grid.addWidget(graph, ix // 2, ix % 2)
        card.addLayout(dyn_grid)
        lay.addWidget(frame)
        lay.addStretch(1)
        return self._scroll_page(content)

    def _build_calibration_page(self):
        content, lay = self._page()
        lay.addWidget(QLabel(
            "Load cells: TARE unloaded, apply a known mass to ONE cell, then calibrate that cell.  "
            "Voltage: keep motor stopped, read a trusted multimeter, and enter THAT EXACT meter value.  "
            "ZERO CURRENT: no meter value; first confirm the current through the Mauch sensor is truly 0 A.  "
            "CAL CURRENT: apply a known load and enter a trusted reference current.  "
            "Torque: AUTO handles the common cases; otherwise pick R+L, R-L, L-R or -(R+L)."))
        lay.itemAt(lay.count() - 1).widget().setObjectName('callout')
        lay.itemAt(lay.count() - 1).widget().setWordWrap(True)

        frame, card = ui.card()
        card.addWidget(ui.heading('Live calibration readings'))
        live_lay = QGridLayout()
        live_lay.setSpacing(12)
        self.cal_thrust_live = QLabel("0.0 g")
        self.cal_torque_l_live = QLabel("0.0 g")
        self.cal_torque_r_live = QLabel("0.0 g")
        self.cal_torque_live = QLabel("0.0000 Nm")
        self.cal_voltage_live = QLabel("0.00 V")
        self.cal_current_live = QLabel("0.00 A")
        for ix, (name, value) in enumerate(zip(
                ["Thrust (g)", "Torque left (g)", "Torque right (g)", "Combined torque (N·m)", "Voltage (V)", "Current (A)"],
                [self.cal_thrust_live, self.cal_torque_l_live, self.cal_torque_r_live,
                 self.cal_torque_live, self.cal_voltage_live, self.cal_current_live])):
            box = QFrame()
            box.setObjectName('inset')
            b = QVBoxLayout(box)
            b.setContentsMargins(14, 12, 14, 12)
            b.addWidget(ui.caption(name))
            value.setObjectName('bigValue')
            value.setStyleSheet('font-size: 22px;')
            b.addWidget(value)
            live_lay.addWidget(box, ix // 3, ix % 3)
        card.addLayout(live_lay)
        lay.addWidget(frame)

        frame, card = ui.card()
        card.addWidget(ui.heading('Stored calibration'))
        factor_lay = QGridLayout()
        factor_lay.setSpacing(12)
        self.cal_factor_thrust = QLabel("--")
        self.cal_factor_torque_l = QLabel("--")
        self.cal_factor_torque_r = QLabel("--")
        self.cal_factor_voltage = QLabel("--")
        self.cal_factor_current = QLabel("--")
        self.cal_current_zero = QLabel("--")
        self.cal_torque_mode = QLabel("--")
        for ix, (name, value) in enumerate(zip(
                ["Thrust factor", "Torque-L factor", "Torque-R factor", "Volt scale",
                 "Current A/V", "Current zero raw", "Torque mode"],
                [self.cal_factor_thrust, self.cal_factor_torque_l, self.cal_factor_torque_r,
                 self.cal_factor_voltage, self.cal_factor_current, self.cal_current_zero, self.cal_torque_mode])):
            b = QVBoxLayout()
            b.setSpacing(2)
            b.addWidget(ui.caption(name))
            value.setObjectName('readout')
            b.addWidget(value)
            factor_lay.addLayout(b, ix // 4, ix % 4)
        card.addLayout(factor_lay)
        lay.addWidget(frame)

        steps = QHBoxLayout()
        steps.setSpacing(16)
        power_box, power_lay = ui.card()
        power_lay.addWidget(ui.heading('Voltage and current'))
        btn_zero_current_cal = QPushButton("1. ZERO CURRENT")
        btn_zero_current_cal.clicked.connect(self.zero_current)
        btn_cal_voltage = QPushButton("2. CAL VOLTAGE")
        btn_cal_voltage.clicked.connect(self.calibrate_voltage)
        btn_cal_current = QPushButton("2. CAL CURRENT")
        btn_cal_current.clicked.connect(self.calibrate_current)
        for b in (btn_zero_current_cal, btn_cal_voltage, btn_cal_current):
            power_lay.addWidget(b)
        power_lay.addWidget(ui.help_text('ZERO CURRENT is offset/tare only (no reference number). Disconnect or isolate all monitored load current, keep the Mauch electronics powered, and confirm no current flows through its sensed conductor. A stopped ESC may still draw current.'))
        power_lay.addStretch(1)
        steps.addWidget(power_box, 1)

        load_box, load_lay = ui.card()
        load_lay.addWidget(ui.heading('Load cells'))
        btn_cal_tare = QPushButton("1. TARE LOAD CELLS")
        btn_cal_tare.clicked.connect(lambda: self.send_cmd("t"))
        btn_cal_thrust = QPushButton("2. CAL THRUST")
        btn_cal_thrust.clicked.connect(lambda: self.calibrate_load_cell("T", "Thrust"))
        btn_cal_torque_l = QPushButton("2. CAL TORQUE LEFT")
        btn_cal_torque_l.clicked.connect(lambda: self.calibrate_load_cell("L", "Torque Left"))
        self.btn_cal_torque_l = btn_cal_torque_l
        btn_cal_torque_r = QPushButton("2. CAL TORQUE RIGHT")
        btn_cal_torque_r.clicked.connect(lambda: self.calibrate_load_cell("R", "Torque Right"))
        self.btn_cal_torque_r = btn_cal_torque_r
        for b in (btn_cal_tare, btn_cal_thrust, btn_cal_torque_l, btn_cal_torque_r):
            load_lay.addWidget(b)
        load_lay.addStretch(1)
        steps.addWidget(load_box, 1)

        mode_box, mode_lay = ui.card()
        mode_lay.addWidget(ui.heading('Torque combination'))
        self.torque_mode_combo = QComboBox()
        self.torque_mode_combo.addItems(["AUTO (factor-sign based)", "R - L", "L - R", "R + L", "-(R + L)"])
        mode_lay.addWidget(self.torque_mode_combo)
        btn_apply_torque_mode = QPushButton("APPLY / SAVE TORQUE MODE")
        btn_apply_torque_mode.clicked.connect(self.apply_torque_mode)
        self.btn_apply_torque_mode = btn_apply_torque_mode
        mode_lay.addWidget(btn_apply_torque_mode)
        mode_lay.addWidget(ui.help_text(
            "Recommended: use AUTO first. Same factor signs -> R-L, opposite signs -> R+L. "
            "Use a manual mode only if the live Torque-L / Torque-R test shows AUTO is not appropriate."))
        btn_show_loadcal = QPushButton("SHOW / REFRESH ALL")
        btn_show_loadcal.clicked.connect(lambda: self.send_cmd("z"))
        mode_lay.addWidget(btn_show_loadcal)
        mode_lay.addStretch(1)
        steps.addWidget(mode_box, 1)
        lay.addLayout(steps)

        # Method B: verification of ALREADY CALIBRATED GSV-8DS torque (no factory rewrite).
        check_box, check_card = ui.card()
        check_card.addWidget(ui.heading('GSV-8DS torque check (zero + known weight)'))
        check_lay = QGridLayout()
        check_lay.setHorizontalSpacing(12)
        check_lay.setVerticalSpacing(9)
        check_intro = ui.help_text(
            'Select DAQ torque and connect the device-configured GSV-8DS. Motor OFF and propeller REMOVED. '
            'Fix the sensor rigidly, apply torque with a fixture and a perpendicular lever arm. Software tare '
            'affects the displayed/logged DAQ torque only; it never changes the K6D40 factory matrix or GSV configuration.')
        check_lay.addWidget(check_intro, 0, 0, 1, 6)
        self.daq_check_raw = QLabel('-- (unverified channel value)')
        self.daq_check_live = QLabel('-- Nm')
        self.daq_check_offset = QLabel('0.00000 Nm (no software tare)')
        for c, (label, widget) in enumerate([
            ('Selected DAQ channel (raw output)', self.daq_check_raw),
            ('Tare-corrected torque', self.daq_check_live),
            ('Software tare offset', self.daq_check_offset)
        ]):
            check_lay.addWidget(ui.caption(label), 1, c*2, 1, 2)
            widget.setObjectName('readout')
            check_lay.addWidget(widget, 2, c*2, 1, 2)
        self.btn_daq_zero = QPushButton('1. ZERO / TARE DAQ (average recent samples)')
        self.btn_daq_zero.clicked.connect(self.tare_daq_torque)
        self.btn_daq_clear_tare = QPushButton('CLEAR SOFTWARE TARE')
        self.btn_daq_clear_tare.clicked.connect(self.reset_daq_tare)
        check_lay.addWidget(self.btn_daq_zero, 3, 0, 1, 3)
        check_lay.addWidget(self.btn_daq_clear_tare, 3, 3, 1, 3)
        self.daq_mass = QDoubleSpinBox()
        self.daq_mass.setDecimals(3)
        self.daq_mass.setRange(0.001, 4.000)
        self.daq_mass.setSingleStep(0.1)
        self.daq_mass.setValue(0.5)
        self.daq_arm_mm = QDoubleSpinBox()
        self.daq_arm_mm.setDecimals(1)
        self.daq_arm_mm.setRange(1, 1000)
        self.daq_arm_mm.setValue(100)
        self.daq_direction = QComboBox()
        self.daq_direction.addItems(['Positive torque (+)', 'Negative torque (-)'])
        self.daq_tolerance = QDoubleSpinBox()
        self.daq_tolerance.setRange(0.1, 25)
        self.daq_tolerance.setDecimals(1)
        self.daq_tolerance.setValue(2.0)
        for col, (label, widget) in enumerate((('Known mass (kg)', self.daq_mass),
                                               ('Perpendicular arm (mm)', self.daq_arm_mm),
                                               ('Applied direction', self.daq_direction),
                                               ('Allowed error (%)', self.daq_tolerance))):
            check_lay.addWidget(ui.help_text(label), 4, col)
            check_lay.addWidget(widget, 5, col)
        self.btn_daq_verify = QPushButton('2. CAPTURE WEIGHT / VERIFY / SAVE CSV')
        theme.set_role(self.btn_daq_verify, 'primary')
        self.btn_daq_verify.clicked.connect(self.verify_daq_torque)
        check_lay.addWidget(self.btn_daq_verify, 5, 4, 1, 2)
        self.daq_expected_lbl = QLabel('Expected: -- Nm')
        self.daq_measured_lbl = QLabel('Measured: -- Nm')
        self.daq_error_lbl = QLabel('Error: -- %')
        for n, lab in enumerate([self.daq_expected_lbl, self.daq_measured_lbl, self.daq_error_lbl]):
            lab.setObjectName('mono')
            check_lay.addWidget(lab, 6, n*2, 1, 2)
        self.daq_verification_status = ui.help_text('OPTIONAL CHECK — Connect DAQ, unload for software tare, apply known torque, then capture.')
        check_lay.addWidget(self.daq_verification_status, 7, 0, 1, 6)
        check_card.addLayout(check_lay)
        lay.addWidget(check_box)
        self.daq_verification_box = check_box

        self.cal_status_lbl = QLabel("Calibration status: connect Arduino, then press SHOW / REFRESH ALL.")
        self.cal_status_lbl.setObjectName('console')
        self.cal_status_lbl.setWordWrap(True)
        lay.addWidget(self.cal_status_lbl)
        lay.addStretch(1)
        return self._scroll_page(content)

    def _build_log_page(self):
        page = QWidget()
        lay = QVBoxLayout(page)
        lay.setContentsMargins(0, 2, 6, 12)
        lay.setSpacing(10)
        top = QHBoxLayout()
        top.addWidget(ui.help_text('Every status message from the Arduino and DAQ, and every command this PC sent.'), 1)
        btn_clear = QPushButton('Clear log')
        top.addWidget(btn_clear)
        lay.addLayout(top)
        self.log_txt = QTextEdit()
        self.log_txt.setReadOnly(True)
        self.log_txt.document().setMaximumBlockCount(5000)
        btn_clear.clicked.connect(self.log_txt.clear)
        lay.addWidget(self.log_txt, 1)
        return page

    # --- UI behaviour --------------------------------------------------------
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
        for i, curve in enumerate(self.sixaxis_curves):
            curve.setPen(pg.mkPen(theme.c(theme.SIX_AXIS_KEYS[i]), width=2))
        for key, curve in self.dynamic_curves.items():
            curve.setPen(pg.mkPen(theme.c(key), width=2))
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
        for key, (row, _v, _r, _u) in self.chart_rows.items():
            row.setVisible(key in shown)
        self.ui_settings.setValue('chart_channels', shown)

    def _window_changed(self, index):
        self.chart_window_s = (10, 30, 60)[index]
        self.ui_settings.setValue('chart_window', self.chart_window_s)
        self.chart_left_lbl.setText(f'−{self.chart_window_s} s')
        self._last_motor_graph_refresh = 0.0

    def _refresh_ramp_options(self):
        self.ramp_options.setVisible(self.mode_ramp.isChecked())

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
        value = self._target_value()
        if value is None or not 1000 <= value <= self.safe_max_pwm:
            self.throttle_pct_lbl.setText('--')
            self.btn_apply.setText('Apply')
            return
        self.throttle_pct_lbl.setText(f'{round((value - 1000) / 10)}%')
        self.btn_apply.setText(f'Apply {value} µs')

    def keyPressEvent(self, event):
        # Only reaches the window when no text field or slider used the key.
        if event.key() == Qt.Key.Key_Left:
            self.nudge_target(-10)
        elif event.key() == Qt.Key.Key_Right:
            self.nudge_target(10)
        else:
            super().keyPressEvent(event)

    def toggle_arm(self):
        if not (self.thread and self.thread.isRunning()):
            self.status_lbl.setText("STATUS: CONNECT THE ARDUINO FIRST")
            self.btn_arm.set_arm_state('disarmed')
            return
        if self.is_armed and self.last_pwm > 1000.5:
            self.status_lbl.setText("STATUS: RETURN TO IDLE BEFORE DISARMING")
            self.btn_arm.set_arm_state('armed')
            return
        self.send_cmd("s")
        if not self.is_armed:
            self.btn_arm.set_arm_state('arming')
            self._arm_request_id += 1
            request = self._arm_request_id
            QTimer.singleShot(8000, lambda: self._arm_reply_timeout(request))

    def _arm_reply_timeout(self, request):
        if request != self._arm_request_id or self.is_armed or self.btn_arm.arm_state != 'arming':
            return
        self.btn_arm.set_arm_state('disarmed')
        if not self._data_since_connect:
            reason = ('The Arduino has not sent any data since connecting, so it is not running the '
                      'Pushpak firmware or this is the wrong port.')
        else:
            reason = 'The Arduino did not confirm arming within 8 s. See the Event log for its reply.'
        self.show_stop_banner('Arming failed. ' + reason)
        self.log_txt.append(f"[{time.strftime('%H:%M:%S')}] Arm request not confirmed by the Arduino.")

    def on_stop_pressed(self):
        connected = bool(self.thread and self.thread.isRunning())
        self.stop_pwm_or_auto_test()
        if connected:
            self.show_stop_banner('Stop sent: throttle is ramping to 1000 µs, then the ESC disarms. '
                                  'Check the stand before re-arming.')
        else:
            self.show_stop_banner('The Arduino is not connected, so no stop could be sent. '
                                  'If the motor is spinning, cut its power now.')

    def show_stop_banner(self, text):
        self.stop_banner_lbl.setText(text)
        self.stop_banner.show()

    def _refresh_connection_ui(self):
        connected = bool(self.thread and self.thread.isRunning())
        port = self.port_combo.currentText().strip()
        self.nav_ard_state.setText(port if connected else 'Offline')
        theme.set_tone(self.nav_ard_state, 'muted' if connected else 'bad')
        daq_on = bool(self.daq_connected)
        theme.set_tone(self.nav_daq_dot, 'ok' if daq_on else '')
        self.nav_daq_state.setText(self.daq_port_combo.currentText().strip() if daq_on else 'Offline')
        theme.set_tone(self.nav_daq_state, 'muted' if daq_on else 'warn')
        silent_for = (time.time() - self._connected_since) if (connected and self._connected_since) else 0
        if connected and not self._data_since_connect and silent_for > 8:
            # The port opened, but no telemetry arrived: wrong port or other firmware.
            self.conn_banner_lbl.setText(
                f'Connected to {port}, but the Arduino is not sending data. Check that {port} is the '
                'Arduino (not the six-axis DAQ) and that the Pushpak firmware is uploaded to it.')
            self.btn_banner_connect.hide()
            self.conn_banner.show()
        elif connected and self._data_since_connect and time.time() - self.last_data_time > 3:
            self.conn_banner_lbl.setText(f'The Arduino on {port} stopped sending data. Check the USB cable.')
            self.btn_banner_connect.hide()
            self.conn_banner.show()
        elif connected:
            self.conn_banner.hide()
        else:
            self.btn_banner_connect.show()
            ports = [p.device for p in serial.tools.list_ports.comports()]
            if port:
                self.conn_banner_lbl.setText(f'Arduino not connected. Connect on {port}, or choose another port.')
                self.btn_banner_connect.setText(f'Connect {port}')
                self.btn_banner_connect.setEnabled(True)
            else:
                self.conn_banner_lbl.setText('Arduino not connected and no serial port found. '
                                             'Plug in the USB cable, then choose its port.')
                self.btn_banner_connect.setText('Connect')
                self.btn_banner_connect.setEnabled(bool(ports))
            self.conn_banner.show()
        session = ''
        if connected and self._connected_since is not None:
            secs = int(time.time() - self._connected_since)
            session = f'Session {secs // 3600:02d}:{secs % 3600 // 60:02d}:{secs % 60:02d}'
        parts = [f'Arduino {port if connected else "offline"}',
                 f'Six-axis {"live" if daq_on else "offline"}',
                 f'Thrust from {"GSV-8DS" if self.is_daq_thrust() else "Arduino"}',
                 f'Torque from {"GSV-8DS" if self.is_daq_torque() else "Arduino"}']
        if session:
            parts.append(session)
        self.session_lbl.setText('  ·  '.join(parts))
        self.footer_info.setText(f'Log every {self.sample_period_s:g} s · '
                                 f'Thrust: {"GSV-8DS" if self.is_daq_thrust() else "Arduino"} · '
                                 f'Torque: {"GSV-8DS" if self.is_daq_torque() else "Arduino"}')
        if self.is_daq_torque() and not self.daq_connected:
            self.torque_card.note_lbl.setText('GSV-8DS offline: connect it, or choose Arduino (Hardware page)')
        else:
            self.torque_card.note_lbl.setText('Source: GSV-8DS DAQ' if self.is_daq_torque()
                                              else 'Source: Arduino load cells')
        self._refresh_controls()

    def _refresh_controls(self):
        if not hasattr(self, 'btn_apply'):
            return
        connected = bool(self.thread and self.thread.isRunning())
        armed = bool(self.is_armed)
        running = bool(self.auto_test_running)
        can_move = connected and armed and not running and not self.external_fc_mode
        for w in (self.btn_apply, self.pwm_slider, self.in_pwm):
            w.setEnabled(can_move)
        self.btn_idle.setEnabled(connected)
        if not connected:
            hint = 'Connect the Arduino to begin.'
        elif self.external_fc_mode:
            hint = 'External flight-controller logging is on (Motor setup page); throttle is locked.'
        elif running:
            hint = 'An automated test is running. Press STOP (Space) to end it.'
        elif not armed:
            hint = 'Arm the ESC (switch at the top) to enable the throttle.'
        else:
            hint = 'Set a target, then Apply. Idle returns to 1000 µs.'
        self.throttle_hint.setText(hint)
        self.btn_auto_test.setEnabled(connected and armed and not running)
        if running:
            sweep_hint = ''
        elif not connected:
            sweep_hint = 'Connect the Arduino first.'
        elif not armed:
            sweep_hint = 'Arm the ESC to run a test.'
        elif (self.is_daq_thrust() or self.is_daq_torque()) and not self.daq_connected:
            sweep_hint = ('Thrust or torque comes from the GSV-8DS, which is offline: connect it, '
                          'or choose Arduino under Measurement sources (Hardware page).')
        elif self.dynamic_auto_chk.isChecked() and not self.daq_connected:
            sweep_hint = 'The six-axis DAQ is offline: untick "Also record dynamic data" or connect it.'
        else:
            sweep_hint = ''
        self.sweep_hint.setText(sweep_hint)
        self.sweep_hint.setVisible(bool(sweep_hint))

    @property
    def is_armed(self):
        return getattr(self, '_is_armed', False)

    @is_armed.setter
    def is_armed(self, value):
        self._is_armed = bool(value)
        if hasattr(self, 'btn_arm'):
            self.btn_arm.set_arm_state('armed' if self._is_armed else 'disarmed')
            self._refresh_controls()

    @property
    def auto_test_running(self):
        return getattr(self, '_auto_test_running', False)

    @auto_test_running.setter
    def auto_test_running(self, value):
        self._auto_test_running = bool(value)
        self._refresh_controls()

    # --- derived readings and safety limits -----------------------------------
    def _update_derived(self, sample):
        volt, curr = sample.get('volt'), sample.get('curr')
        thrust, rpm = sample.get('thrust'), sample.get('rpm')
        torque = getattr(self, '_display_torque_nm', float('nan'))
        finite = lambda v: isinstance(v, (int, float)) and math.isfinite(v)
        power = volt * curr if finite(volt) and finite(curr) else float('nan')
        omega = rpm * 2 * math.pi / 60.0 if finite(rpm) else float('nan')
        shaft = abs(torque) * omega if finite(torque) and finite(omega) else float('nan')
        source = ('GSV-8DS ' + self.daq_thrust_channel_combo.currentText().split(' ')[-1]
                  if self.is_daq_thrust() else 'Load cell')
        if self.is_daq_thrust() and not self.daq_connected:
            self.thrust_card.note_lbl.setText('GSV-8DS offline: connect it, or choose Arduino (Hardware page)')
        else:
            self.thrust_card.note_lbl.setText(f'{source} · {thrust * 0.00980665:.2f} N' if finite(thrust) else source)
        self.rpm_card.note_lbl.setText(f'{omega:.0f} rad/s' if finite(omega) else '-- rad/s')
        self.power_card.val_lbl.setText(f'{power:.0f}W' if finite(power) else '--W')
        if finite(power) and power > 1.0:
            eta = f' · η {100 * shaft / power:.1f} %' if finite(shaft) else ''
            self.power_card.note_lbl.setText(f'Shaft {shaft:.0f} W{eta}' if finite(shaft) else 'Shaft -- W')
            self.eff_card.val_lbl.setText(f'{thrust / power:.2f}g/W' if finite(thrust) else '--g/W')
        else:
            self.power_card.note_lbl.setText('Shaft -- W · η --')
            self.eff_card.val_lbl.setText('--g/W')
        self._check_limits(curr, power, rpm, volt, sample.get('pwm', 1000))

    def _load_limits(self):
        limits = {}
        for key, _label, _lo, _hi, _dec in ui.LimitsDialog.FIELDS:
            try:
                limits[key] = float(self.ui_settings.value(f'limit_{key}', 0) or 0)
            except (TypeError, ValueError):
                limits[key] = 0.0
        return limits

    def edit_limits(self):
        dialog = ui.LimitsDialog(self, self.limits)
        if dialog.exec():
            self.limits = dialog.values()
            for key, value in self.limits.items():
                self.ui_settings.setValue(f'limit_{key}', value)
            self.log_txt.append(f"[{time.strftime('%H:%M:%S')}] Safety limits set: {self.limits}")
            self._refresh_limits_card()

    def _check_limits(self, curr, power, rpm, volt, pwm):
        self._limit_values = {'current_a': curr, 'power_w': power, 'rpm': rpm, 'min_voltage_v': volt}
        running = pwm > 1000.5 or self.auto_test_running
        breach = None
        if running and not self._limit_tripped:
            for key, value in self._limit_values.items():
                limit = self.limits.get(key, 0)
                if not limit or not (isinstance(value, (int, float)) and math.isfinite(value)):
                    continue
                if (key == 'min_voltage_v' and value < limit) or (key != 'min_voltage_v' and value > limit):
                    breach = (key, value, limit)
                    break
        self._limit_breach_count = self._limit_breach_count + 1 if breach else 0
        # Five consecutive samples (~0.1 s at 50 Hz) so one noisy packet cannot stop a test.
        if breach and self._limit_breach_count >= 5:
            key, value, limit = breach
            self._limit_tripped = True
            names = {'current_a': ('Current', 'A'), 'power_w': ('Power', 'W'), 'rpm': ('Speed', 'rpm'),
                     'min_voltage_v': ('Pack voltage', 'V')}
            name, unit = names[key]
            relation = 'fell below' if key == 'min_voltage_v' else 'exceeded'
            self.stop_pwm_or_auto_test()
            msg = f'Automatic stop: {name} {value:.1f} {unit} {relation} the {limit:g} {unit} limit.'
            self.show_stop_banner(msg + ' Throttle is ramping to idle and the ESC will disarm.')
            self.log_txt.append(f"[{time.strftime('%H:%M:%S')}] {msg}")
        if not running:
            self._limit_tripped = False
        now = time.perf_counter()
        if now - self._last_limits_refresh >= 0.2:
            self._last_limits_refresh = now
            self._refresh_limits_card()

    def _refresh_limits_card(self):
        if not hasattr(self, 'limit_rows'):
            return
        units = {'current_a': 'A', 'power_w': 'W', 'rpm': 'rpm', 'min_voltage_v': 'V'}
        values = getattr(self, '_limit_values', {})
        any_set, worst = False, ''
        for key, (value_lbl, bar) in self.limit_rows.items():
            limit = self.limits.get(key, 0)
            value = values.get(key, float('nan'))
            ok = isinstance(value, (int, float)) and math.isfinite(value)
            shown = f'{value:.1f}' if ok and key != 'rpm' else (f'{value:.0f}' if ok else '--')
            if key == 'min_voltage_v':
                value_lbl.setText(f'{shown} V · cut-off {limit:g} V' if limit else f'{shown} V · no cut-off')
                frac = 0.0 if not (ok and limit) else max(0.0, min(1.0, (value - limit) / max(limit * 0.25, 0.1)))
                tone = 'off' if not limit else ('bad' if ok and value < limit else ('warn' if frac < 0.4 else ''))
            else:
                value_lbl.setText(f'{shown} / {limit:g} {units[key]}' if limit else f'{shown} {units[key]} · no limit')
                frac = 0.0 if not (ok and limit) else max(0.0, min(1.0, value / limit))
                tone = 'off' if not limit else ('bad' if frac >= 1.0 else ('warn' if frac >= 0.8 else ''))
            any_set = any_set or bool(limit)
            if tone in ('bad', 'warn') and worst != 'bad':
                worst = tone
            bar.setValue(int(frac * 1000) if limit else 0)
            theme.set_tone(bar, tone)
        if not any_set:
            text, tone = 'No limits set', 'warn'
            self.limits_note.setText('Set limits for your motor and battery to enable automatic stops.')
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

    # --- automated test preview and captured points -------------------------
    POINT_COLUMNS = (('#', None), ('PWM µs', 'pwm'), ('RPM', 'rpm'), ('Thrust g', 'thrust'),
                     ('Torque N·m', 'torque'), ('Current A', 'curr'), ('Power W', 'power'), ('g/W', 'gpw'))

    def _update_sweep_preview(self, *_):
        if not hasattr(self, 'step_preview'):
            return
        def num(edit, cast=float):
            try:
                return cast(edit.text().strip())
            except ValueError:
                return None
        mode = self.auto_mode.currentText()
        up, down = num(self.in_auto_ramp_up_s), num(self.in_auto_ramp_down_s)
        hold = num(self.in_auto_hold_s)
        if mode == 'Step Sweep':
            start, end = num(self.in_sweep_start_pwm, int), num(self.in_auto_pwm, int)
            step, each = num(self.in_sweep_step_pwm, int), num(self.in_sweep_step_hold_s)
            if None in (start, end, step, each, up, down, hold) or step <= 0 or end < start:
                self.step_preview.set_levels([])
                self.sweep_summary.setText('check values')
                return
            levels = list(range(start, end, step)) + [end]
            total = up + len(levels) * each + hold + down
            self.step_preview.set_levels(levels)
            self.sweep_summary.setText(f'{len(levels)} steps · ≈ {total:.0f} s')
        else:
            target = num(self.in_auto_pwm, int)
            if None in (target, up, down, hold):
                self.step_preview.set_levels([])
                self.sweep_summary.setText('check values')
                return
            n = 12
            levels = [round(1000 + (target - 1000) * (i + 1) / n) for i in range(n)]
            self.step_preview.set_levels(levels + [target] * max(1, int(n * hold / max(up, 0.5)))
                                         + levels[::-1])
            self.sweep_summary.setText(f'≈ {up + hold + down:.0f} s')
        self.ui_settings.setValue('capture_avg_s', self.in_capture_avg_s.text())

    def capture_operating_point(self, manual=False, since_ts=None, label=None):
        """Average the last 'Average (s)' seconds of logged rows into one table row."""
        try:
            window = max(0.2, float(self.in_capture_avg_s.text()))
        except ValueError:
            window = 3.0
        if not self.time_h:
            if manual:
                self.status_lbl.setText('STATUS: NO DATA TO CAPTURE — CONNECT AND RUN THE MOTOR')
            return None
        end_ts = self.time_h[-1]
        start_ts = end_ts - window
        if since_ts is not None:
            start_ts = max(start_ts, since_ts)
        start = bisect.bisect_left(self.time_h, start_ts)
        def mean(seq):
            vals = [v for v in seq[start:] if isinstance(v, (int, float)) and math.isfinite(v)]
            return sum(vals) / len(vals) if vals else float('nan')
        power_vals = [v * i for v, i in zip(self.volt_h[start:], self.curr_h[start:])
                      if isinstance(v, (int, float)) and isinstance(i, (int, float))
                      and math.isfinite(v) and math.isfinite(i)]
        point = {'pwm': mean(self.pwm_h), 'rpm': mean(self.rpm_h), 'thrust': mean(self.thrust_h),
                 'torque': mean(self.torque_s_h), 'curr': mean(self.curr_h),
                 'power': sum(power_vals) / len(power_vals) if power_vals else float('nan'),
                 'rows': len(self.time_h) - start}
        point['gpw'] = (point['thrust'] / point['power']
                        if math.isfinite(point['power']) and point['power'] > 1.0 else float('nan'))
        if label is not None:
            point['pwm_label'] = label
        self.points.append(point)
        row = self.points_table.rowCount()
        self.points_table.insertRow(row)
        formats = {'pwm': '{:.0f}', 'rpm': '{:.0f}', 'thrust': '{:.0f}', 'torque': '{:.3f}',
                   'curr': '{:.2f}', 'power': '{:.0f}', 'gpw': '{:.2f}'}
        for col, (_title, key) in enumerate(self.POINT_COLUMNS):
            if key is None:
                text = str(row + 1)
            else:
                value = point[key]
                text = formats[key].format(value) if math.isfinite(value) else '--'
            item = QTableWidgetItem(text)
            item.setTextAlignment(Qt.AlignmentFlag.AlignRight | Qt.AlignmentFlag.AlignVCenter)
            if key == 'gpw':
                item.setForeground(QColor(theme.c('accent')))
            self.points_table.setItem(row, col, item)
        self.points_table.scrollToBottom()
        self.points_empty.hide()
        self.log_txt.append(f"[{time.strftime('%H:%M:%S')}] Captured point {row + 1}: "
                            f"PWM {point['pwm']:.0f}, thrust {point['thrust']:.0f} g, "
                            f"{point['rows']} rows averaged")
        return point

    def clear_points(self):
        self.points = []
        self.points_table.setRowCount(0)
        self.points_empty.show()

    def export_points(self):
        if not self.points:
            self.status_lbl.setText('STATUS: NO CAPTURED POINTS TO EXPORT')
            return
        path, _ = QFileDialog.getSaveFileName(self, 'Export operating points', 'operating_points.csv',
                                              'CSV Files (*.csv)')
        if not path:
            return
        try:
            with open(path, 'w', newline='', encoding='utf-8') as f:
                writer = csv.writer(f)
                writer.writerow(['Point', 'PWM_us', 'RPM', 'Thrust_g', 'Torque_Nm', 'Current_A',
                                 'ElectricalPower_W', 'Efficiency_g_per_W', 'RowsAveraged'])
                for i, p in enumerate(self.points, 1):
                    writer.writerow([i] + [self.csv_number(p[k]) for k in
                                           ('pwm', 'rpm', 'thrust', 'torque', 'curr', 'power', 'gpw')]
                                    + [p['rows']])
            self.status_lbl.setText(f'STATUS: POINTS SAVED TO {path}')
        except OSError as exc:
            QMessageBox.warning(self, 'Export points', f'Could not save {path}:\n{exc}')

    def _sweep_capture_hook(self, msg):
        """One captured point per completed hold of an automated test."""
        if not self.auto_test_running and 'AUTO_TEST_DONE' not in msg:
            self._capture_step_since = None
            return
        now_ts = self.time_h[-1] if self.time_h else None
        if 'STATUS:SWEEP_STEP_PWM_' in msg or 'AUTO_TEST_HOLD_STARTED' in msg:
            if self._capture_step_since is not None:
                self.capture_operating_point(since_ts=self._capture_step_since)
            self._capture_step_since = now_ts
        elif ('SWEEP_TOP_HOLD_STARTED' in msg or 'AUTO_TEST_RAMP_DOWN_STARTED' in msg):
            if self._capture_step_since is not None:
                self.capture_operating_point(since_ts=self._capture_step_since)
            self._capture_step_since = None

    def toggle_raw_diagnostics(self, visible):
        if hasattr(self, 'raw_diagnostics_strip'):
            self.raw_diagnostics_strip.setVisible(bool(visible))
        self.btn_show_diagnostics.setText('Hide raw ADC counts' if visible else 'Show raw ADC counts')

    def open_motor_setup_tab(self):
        # Navigates instead of expanding a tall overlay in a small group.
        if hasattr(self, 'tabs') and hasattr(self, 'motor_advanced_panel'):
            self.tabs.setCurrentWidget(self.motor_advanced_panel)

    def toggle_motor_advanced(self, visible):
        # Backward-compatible helper for existing callers.
        if visible:
            self.open_motor_setup_tab()

    def toggle_daq_help(self, visible):
        if hasattr(self, 'daq_help_notice'):
            self.daq_help_notice.setVisible(bool(visible))
        self.btn_daq_help.setText('Hide DAQ notes  ▾' if visible else 'DAQ calibration && wiring notes  ▸')

    def auto_zoom_graphs(self):
        for graph in self.graphs.values():
            graph.enableAutoRange(axis=pg.ViewBox.YAxis, enable=True)
        self.status_lbl.setText("STATUS: CHANNELS AUTO-SCALED")

    def update_clock(self):
        self.clock_lbl.setText(datetime.now().strftime('%H:%M:%S'))
        self._refresh_connection_ui()

    def toggle_daq(self):
        if self.daq_thread and self.daq_thread.isRunning():
            if not self.daq_thread.stop():
                self.daq_status_lbl.setText('DAQ: Still stopping; wait before reconnecting')
                return
            self.daq_thread = None
            self.on_daq_connection(False)
            return
        port = self.daq_port_combo.currentText().strip()
        if not port:
            QMessageBox.warning(self, 'DAQ', 'Select GSV-8DS COM port first.')
            return
        if self.thread and self.thread.isRunning() and port == self.port_combo.currentText().strip():
            QMessageBox.warning(self, 'DAQ', 'Arduino and DAQ must use different COM ports.')
            return
        rate = float(self.daq_rate_combo.currentText())
        baud = int(self.daq_baud_combo.currentText())
        self.daq_connected = False
        self.daq_last_error = ''
        theme.set_tone(self.daq_status_lbl, '')
        self.daq_frames.clear()
        self.daq_filtered_frames.clear()
        self.daq_filter_state.set_window(self.daq_filter_window)
        self.clear_daq_sixaxis_zero(silent=True)  # never reuse old offsets across sessions
        self.daq_thread = GSVDAQThread(port, baud, rate, filter_window=self.daq_filter_window)
        self.daq_thread.frame_signal.connect(self.on_daq_frame)
        self.daq_thread.status_signal.connect(self.on_daq_status)
        self.daq_thread.connection_signal.connect(self.on_daq_connection)
        self.daq_thread.start()
        self.btn_daq_conn.setText('DISCONNECT DAQ')
        self.daq_port_combo.setEnabled(False)
        self.daq_rate_combo.setEnabled(False)
        self.daq_baud_combo.setEnabled(False)
        self.daq_status_lbl.setText(f'DAQ: connecting ({rate:g} SPS requested)')

    def on_daq_status(self, msg):
        self.log_txt.append(f'[{time.strftime("%H:%M:%S")}] {msg}')
        if msg.startswith('DAQ ERROR:'):
            self.daq_last_error = msg
            self.daq_status_lbl.setText(msg)
            theme.set_tone(self.daq_status_lbl, 'bad')

    def on_daq_connection(self, connected):
        QTimer.singleShot(0, self._refresh_connection_ui)
        self.daq_connected = bool(connected)
        self.daq_port_combo.setEnabled(not connected)
        self.daq_rate_combo.setEnabled(not connected)
        self.daq_baud_combo.setEnabled(not connected)
        self.btn_daq_conn.setText('DISCONNECT DAQ' if connected else 'CONNECT DAQ')
        if connected:
            theme.set_tone(self.daq_status_lbl, '')
            self.daq_status_lbl.setText(f'DAQ: receiving, {self.daq_rate_combo.currentText()} SPS requested')
        else:
            # Keep the reason visible; the disconnect signal follows the error.
            self.daq_status_lbl.setText(self.daq_last_error or 'DAQ: DISCONNECTED')
        if not connected:
            self.daq_frames.clear()
            self.daq_filtered_frames.clear()
            self.daq_filter_state.set_window(self.daq_filter_window)
            self.clear_daq_sixaxis_zero(silent=True)
            self.abort_auto_test_on_daq_fault('DAQ disconnected')
            if self.dynamic_recorder is not None:
                self.finish_dynamic_capture('DAQ disconnected')
        self.update_torque_display()

    def on_daq_frame(self, frames):
        # A batch contains only new, independently received GSV measurement frames.
        # Update the widgets once per batch instead of sending thousands of Qt events.
        self.daq_frames.extend(frames)
        # One filtered result per ACTUAL new frame, no invented 100-SPS readings.
        for ts, values in frames:
            try:
                avg = self.daq_filter_state.push(values)
            except ValueError:
                continue
            self.daq_filtered_frames.append((ts, avg))
            rec = self.dynamic_recorder
            if rec is not None:
                # The factory 6x6 matrix is in the DAQ; NO matrix is applied here.
                sign = 1 if self.daq_sign_combo.currentIndex() == 0 else -1
                # Signed torque offset includes any separate Mz tare in addition to six-axis zero.
                signed_offset = self.current_daq_torque_offset_nm()
                rec.add_daq(ts, values, avg, self.daq_sixaxis_zero,
                            self.daq_calibrated_chk.isChecked(), sign,
                            torque_signed_offset=signed_offset,
                            filter_samples=self.daq_filter_window)
                if self.daq_calibrated_chk.isChecked():
                    # Display the actual new *raw* DAQ Mz (zero-corrected), not a delayed average.
                    # User may compare with smoothed Mz on the six-axis display tab.
                    channel = self.daq_channel_combo.currentIndex()
                    self.dynamic_torque_plot.append((ts-rec.start_mono,
                                                     sign*values[channel]-signed_offset))
        self.update_daq_verification_live()
        if self.is_daq_torque() or self.is_daq_thrust():
            self.update_torque_display()

    def change_daq_display_filter(self, index):
        """Reset trailing-window history when changing only PC display smoothing."""
        sizes = ALLOWED_FILTER_WINDOWS
        if not 0 <= index < len(sizes):
            return
        self.daq_filter_window = sizes[index]
        self.daq_filter_state.set_window(self.daq_filter_window)
        self.daq_filtered_frames.clear()  # do not mix old vs new filter windows
        if self.daq_thread and self.daq_thread.isRunning():
            self.daq_thread.set_filter_window(self.daq_filter_window)
        hz = self.daq_rate_combo.currentText()
        desc = 'OFF — raw values' if self.daq_filter_window == 1 else f'{self.daq_filter_window} fresh-frame average'
        self.daq_filter_label.setText(f'Display: {desc}; DAQ acquisition {hz} SPS unchanged')
        if hasattr(self, 'log_txt'):
            self.log_txt.append(f'DAQ display filter: {desc}; DAQ device calibration unchanged.')
        self.update_torque_display()

    def filtered_daq_frame(self, raw_frame):
        """Find smoothing result for the same timestamp; never substitute stale data."""
        if raw_frame is None:
            return None
        for frame in reversed(self.daq_filtered_frames):
            if frame[0] == raw_frame[0]:
                return frame
            if frame[0] < raw_frame[0]:
                break
        return None

    def refresh_sixaxis_tab(self):
        """Render from independent DAQ frames at 10 Hz; does not duplicate physical samples."""
        if not hasattr(self, 'sixaxis_live_lbl'):
            return
        now = time.perf_counter()
        if not self.daq_connected or not self.daq_frames:
            self.sixaxis_live_lbl.setText('DAQ: DISCONNECTED / NO DATA')
            for lab in self.sixaxis_value_labels.values():
                lab.setText('--')
            for curve in self.sixaxis_curves:
                curve.setData([], [])
            return
        age = now-self.daq_frames[-1][0]
        if age > max(.5, 3.0/float(self.daq_rate_combo.currentText())):
            self.sixaxis_live_lbl.setText(f'DAQ: STALE DATA ({age:.2f} s old)')
            for lab in self.sixaxis_value_labels.values():
                lab.setText('STALE')
            return
        live = (self.daq_filtered_frames[-1][1] if self.daq_filtered_frames else self.daq_frames[-1][1])
        device_mode = self.daq_calibrated_chk.isChecked()
        hz = recent_rate_hz(self.daq_frames, now, window_s=2.0)
        flag = ('DEVICE MATRIX ASSUMED (per GSVmulti; not auto-verified)' if device_mode
                else 'DEVICE UNITS UNVERIFIED / TORQUE BLOCKED')
        self.sixaxis_live_lbl.setText(
            f'DAQ: LIVE | {hz:.1f} new frames/s (PC timestamped) | '
            f'FILTER {self.daq_filter_window} | {flag}')
        for i, name in enumerate(AXIS_NAMES):
            value = live[i] - self.daq_sixaxis_zero[i]
            self.sixaxis_value_labels[name].setText(f'{value:+.5f}' if math.isfinite(value) else '--')
        # Keep 30 seconds, plotting <= 600 points even at 200 SPS.
        plot_frames = [f for f in self.daq_filtered_frames if now-f[0] <= 30.0]
        if not plot_frames:
            return
        stride = max(1, (len(plot_frames)+599)//600)
        sampled = plot_frames[::stride]
        origin = sampled[0][0]
        ts = [f[0]-origin for f in sampled]
        for i, curve in enumerate(self.sixaxis_curves):
            curve.setData(ts, [f[1][i] - self.daq_sixaxis_zero[i] for f in sampled])

    def abort_auto_test_on_daq_fault(self, reason):
        # Convenience fail-stop; NOT a substitute for hardware ESC cut-off/E-stop.
        if not (self.is_daq_torque() or self.is_daq_thrust()) or not self.auto_test_running:
            return
        self.send_cmd('x')
        self.auto_test_running = False
        self.auto_test_run_id += 1  # invalidate scheduled auto-test completion callbacks
        self.btn_auto_test.setEnabled(True)
        self.btn_auto_test.setText('Run test')
        self.status_lbl.setText(f'STATUS: AUTO TEST STOP REQUESTED - {reason}')
        self.log_txt.append(f'Auto test stopped because {reason}; check DAQ connection and torque calibration.')
        if self.dynamic_auto_owned:
            self.finish_dynamic_capture(f'FAULT: {reason}')

    def is_daq_torque(self):
        return self.torque_source_combo.currentIndex() == 1

    def daq_torque_from_frame(self, frame):
        if not frame or not self.daq_calibrated_chk.isChecked():
            return float('nan')
        value = frame[1][self.daq_channel_combo.currentIndex()]
        if not math.isfinite(value):
            return float('nan')
        signed = value if self.daq_sign_combo.currentIndex() == 0 else -value
        return signed - self.current_daq_torque_offset_nm()

    GRAMS_PER_NEWTON = 1000.0 / 9.80665

    def is_daq_thrust(self):
        return self.thrust_source_combo.currentIndex() == 1

    def daq_thrust_from_frame(self, frame):
        """Thrust in grams from the selected GSV force axis, after the six-axis software zero."""
        if not frame or not self.daq_calibrated_chk.isChecked():
            return float('nan')
        ch = self.daq_thrust_channel_combo.currentIndex()   # 0..2 = Fx, Fy, Fz
        value = frame[1][ch]
        if not math.isfinite(value):
            return float('nan')
        sign = 1 if self.daq_thrust_sign_combo.currentIndex() == 0 else -1
        return sign * (value - self.daq_sixaxis_zero[ch]) * self.GRAMS_PER_NEWTON

    def current_daq_torque_offset_nm(self):
        '''Total software tare in *signed* Nm; never changes DAQ calibration.'''
        ch = self.daq_channel_combo.currentIndex()
        sign = 1 if self.daq_sign_combo.currentIndex() == 0 else -1
        all_axis_offset = sign * self.daq_sixaxis_zero[ch] if ch < 6 else 0.0
        return all_axis_offset + (self.daq_tare_offset_nm if self.daq_tare_active else 0.0)

    def zero_selected_daq_axes(self):
        '''Zero all six (or one) using stable, recent calibrated DAQ output.'''
        if not self.daq_connected or not self.daq_frames:
            QMessageBox.warning(self, 'DAQ zero', 'Connect GSV-8DS and receive fresh data first.')
            return
        if not self.daq_calibrated_chk.isChecked():
            QMessageBox.warning(self, 'DAQ zero', 'Device-calculated output is disabled. Confirm DAQ configuration before zeroing.')
            return
        if self.auto_test_running or (self.latest_sample is not None and self.latest_sample.get('pwm', 1000) > 1050):
            QMessageBox.warning(self, 'DAQ zero', 'Stop automatic testing, set PWM to idle and disconnect motor power.')
            return
        if QMessageBox.question(self, 'Unloaded zero',
            'Is the motor power physically disconnected, propeller removed and sensor at its reference unloaded condition?\n'
            'Zero is GUI-only; it does not alter the K6D40 calibration matrix or the DAQ.',
            QMessageBox.StandardButton.Yes | QMessageBox.StandardButton.No
            ) != QMessageBox.StandardButton.Yes:
            return
        selection = self.daq_sixaxis_axis_combo.currentIndex()
        indices = tuple(range(6)) if selection == 0 else (selection - 1,)
        try:
            means, stds, count = compute_zero_offsets(self.daq_frames, time.perf_counter(), indices=indices)
            # Generic stability thresholds; user may need to lower them for precision work.
            for i in indices:
                threshold = 0.5 if i < 3 else 0.03
                if stds[i] > threshold:
                    raise ValueError(f'{AXIS_NAMES[i]} too noisy to zero ({stds[i]:.5f} {AXIS_UNITS[i]} std dev).')
        except ValueError as e:
            QMessageBox.warning(self, 'DAQ zero', str(e))
            return
        for i in indices:
            self.daq_sixaxis_zero[i] = means[i]
            self.daq_sixaxis_zero_active[i] = True
        # Previous single-torque tare was referenced to a different baseline.
        self.reset_daq_tare()
        self._update_sixaxis_zero_label()
        self.log_txt.append(f'DAQ GUI zero: {", ".join(AXIS_NAMES[i] for i in indices)} using {count} fresh frames; no device rewrite.')
        self.update_torque_display()

    def _update_sixaxis_zero_label(self):
        active = [f'{AXIS_NAMES[i]}={self.daq_sixaxis_zero[i]:+.4f}'
                  for i, value in enumerate(self.daq_sixaxis_zero_active) if value]
        self.sixaxis_zero_label.setText('GUI zero: ' + (', '.join(active) if active else 'OFF (device matrix unchanged)'))

    def clear_daq_sixaxis_zero(self, silent=False):
        self.daq_sixaxis_zero = [0.0] * 6
        self.daq_sixaxis_zero_active = [False] * 6
        self.reset_daq_tare()
        if hasattr(self, 'sixaxis_zero_label'):
            self._update_sixaxis_zero_label()
        if not silent and hasattr(self, 'log_txt'):
            self.log_txt.append('All GUI software zeros cleared; device calibration left unchanged.')
        if hasattr(self, 'torque_card'):
            self.update_torque_display()

    def reset_daq_tare(self, _=None):
        self.daq_tare_offset_nm = 0.0
        self.daq_tare_active = False
        self.daq_tare_channel = None
        self.daq_tare_sign = None
        self.last_daq_verification = None
        if hasattr(self, 'daq_check_offset'):
            self.daq_check_offset.setText('0.00000 Nm (no software tare)')
            self.daq_verification_status.setText('Software tare cleared. Re-zero unloaded before measuring.')
            self.update_daq_verification_live()
        if hasattr(self, 'torque_card'):
            self.update_torque_display()

    def on_daq_units_confirmation_changed(self, checked):
        if not checked and self.daq_tare_active:
            self.reset_daq_tare()
        self.update_daq_verification_live()

    def daq_check_ready(self):
        if not self.is_daq_torque():
            return 'Select GSV-8DS as torque source.'
        if not self.daq_connected or not self.daq_frames:
            return 'DAQ is disconnected or has no measurements.'
        if not self.daq_calibrated_chk.isChecked():
            return 'Device-calculated GSV output is disabled: confirm GSV calibration before verification.'
        if self.auto_test_running:
            return 'Stop the automatic test before verifying calibration.'
        if self.latest_sample is not None and self.latest_sample.get('pwm', 1000) > 1050:
            return 'Return PWM to 1000 us and disconnect ESC power before applying a weight.'
        return None

    def average_daq_for_check(self, offset=None):
        return average_recent_torque(
            self.daq_frames, self.daq_channel_combo.currentIndex(),
            1 if self.daq_sign_combo.currentIndex() == 0 else -1,
            self.current_daq_torque_offset_nm() if offset is None else offset,
            time.perf_counter(), window_s=1.5, min_samples=5,
            max_last_age_s=max(0.5, 3.0/float(self.daq_rate_combo.currentText()))
        )

    def update_daq_verification_live(self):
        if not hasattr(self, 'daq_check_raw'):
            return
        if not self.daq_connected or not self.daq_frames:
            self.daq_check_raw.setText('-- (no DAQ)')
            self.daq_check_live.setText('-- Nm')
            return
        _, values = self.daq_frames[-1]
        value = values[self.daq_channel_combo.currentIndex()]
        self.daq_check_raw.setText(f'{value:.6f} (DAQ device output)' if math.isfinite(value) else '--')
        if self.daq_calibrated_chk.isChecked() and math.isfinite(value):
            signed = value if self.daq_sign_combo.currentIndex() == 0 else -value
            corrected = signed-self.current_daq_torque_offset_nm()
            self.daq_check_live.setText(f'{corrected:.5f} Nm')
        else:
            self.daq_check_live.setText('-- Nm (unverified)')

    def tare_daq_torque(self):
        problem = self.daq_check_ready()
        if problem:
            QMessageBox.warning(self, 'GSV torque tare', problem)
            return
        if QMessageBox.question(self, 'Set software tare',
                                'Motor power disconnected, propeller removed, and sensor completely unloaded?\n'
                                'This saves only a Python software offset; it does not change GSV calibration.',
                                QMessageBox.StandardButton.Yes | QMessageBox.StandardButton.No
                                ) != QMessageBox.StandardButton.Yes:
            return
        try:
            mean, count, _, _, stddev = self.average_daq_for_check(offset=0.0)
            if stddev > 0.03:
                raise ValueError(f'Unloaded zero is unstable (std dev {stddev:.4f} Nm). Check fixture/noise.')
        except ValueError as exc:
            QMessageBox.warning(self, 'DAQ tare', str(exc))
            return
        # Mean is absolute, signed DAQ output before any software zero.
        ch = self.daq_channel_combo.currentIndex()
        sign = 1 if self.daq_sign_combo.currentIndex() == 0 else -1
        already_zeroed = sign*self.daq_sixaxis_zero[ch] if ch < 6 else 0.0
        self.daq_tare_offset_nm = mean - already_zeroed
        self.daq_tare_active = True
        self.daq_tare_channel = self.daq_channel_combo.currentIndex()
        self.daq_tare_sign = self.daq_sign_combo.currentIndex()
        self.last_daq_verification = None
        self.daq_check_offset.setText(f'{self.current_daq_torque_offset_nm():.5f} Nm (total GUI tare)')
        self.daq_verification_status.setText(f'SOFTWARE TARE SET from {count} recent samples; now apply weight.')
        self.log_txt.append(f'GSV software tare set: {mean:.6f} Nm using {count} samples (no device rewrite).')
        self.update_daq_verification_live()
        self.update_torque_display()

    def verify_daq_torque(self):
        problem = self.daq_check_ready()
        if problem:
            QMessageBox.warning(self, 'GSV torque verification', problem)
            return
        if not self.daq_tare_active:
            QMessageBox.warning(self, 'GSV torque verification', 'Set software tare while unloaded first.')
            return
        try:
            expected = expected_torque_nm(
                self.daq_mass.value(), self.daq_arm_mm.value(),
                1 if self.daq_direction.currentIndex() == 0 else -1)
            measured, count, first_ts, last_ts, stddev = self.average_daq_for_check()
            if stddev > max(0.015, 0.03*abs(expected)):
                raise ValueError(f'Loaded torque is unstable (std dev {stddev:.4f} Nm). '
                                 'Hold weight motionless for at least 2 seconds and retry.')
            error_nm, error_pc, within_user_limit = calculate_error(
                measured, expected, self.daq_tolerance.value())
        except ValueError as exc:
            QMessageBox.warning(self, 'GSV torque verification', str(exc))
            return
        self.daq_expected_lbl.setText(f'Expected: {expected:+.5f} Nm')
        self.daq_measured_lbl.setText(f'Measured: {measured:+.5f} Nm')
        self.daq_error_lbl.setText(f'Error: {error_pc:+.2f}%  ({error_nm:+.5f} Nm)')
        outcome = 'WITHIN USER LIMIT' if within_user_limit else 'OUTSIDE USER LIMIT'
        self.daq_verification_status.setText(f'{outcome}: {count} samples, std dev {stddev:.4f} Nm; one-point check, NOT full recalibration.')
        record = {
            'timestamp': datetime.now().astimezone().isoformat(timespec='milliseconds'),
            'daq_port': self.daq_port_combo.currentText(),
            'requested_sps': self.daq_rate_combo.currentText(),
            'channel': self.daq_channel_combo.currentText(),
            'sign': self.daq_sign_combo.currentText(),
            'mass_kg': self.daq_mass.value(),
            'lever_arm_mm': self.daq_arm_mm.value(),
            'applied_direction': self.daq_direction.currentText(),
            'expected_nm': expected,
            'measured_tare_corrected_nm': measured,
            'software_tare_offset_nm': self.daq_tare_offset_nm,
            'error_nm': error_nm,
            'error_percent': error_pc,
            'user_tolerance_percent': self.daq_tolerance.value(),
            'result': outcome,
            'daq_samples_averaged': count,
            'daq_sample_stddev_nm': stddev,
            'pc_receipt_window_s': round(last_ts-first_ts, 4),
            'status': 'One-point calibration verification; no matrix modification; PC receipt timestamps'
        }
        try:
            out_dir = APP_DIR / 'daq_calibration_checks'
            out_dir.mkdir(exist_ok=True)
            path = out_dir / f'torque_check_{datetime.now():%Y%m%d_%H%M%S_%f}.csv'
            with path.open('w', newline='', encoding='utf-8') as f:
                writer = csv.DictWriter(f, fieldnames=list(record.keys()))
                writer.writeheader()
                writer.writerow(record)
            self.last_daq_verification = record
            self.log_txt.append(f'GSV torque check: {outcome}; error {error_pc:+.2f}%; saved {path}')
        except OSError as exc:
            QMessageBox.warning(self, 'Saving verification', f'Check completed but report could not be saved: {exc}')

    def fresh_daq_sample(self, reference_time=None):
        if not self.daq_connected or not self.daq_frames:
            return None, float('nan'), float('nan')
        reference_time = time.perf_counter() if reference_time is None else reference_time
        rate = float(self.daq_rate_combo.currentText())
        # Tolerance means ALLOWABLE software pairing gap, not precise synchronization.
        tolerance = max(0.06, 2.5 / rate)
        frame = min(self.daq_frames, key=lambda x: abs(x[0] - reference_time))
        delta_ms = (frame[0] - reference_time) * 1000
        age_ms = (time.perf_counter() - self.daq_frames[-1][0]) * 1000
        if abs(delta_ms) > 1000*tolerance or age_ms > max(500, 3000/rate):
            return None, float('nan'), float('nan')
        return frame, delta_ms, age_ms

    def update_torque_display(self, _=None):
        """Refresh the DAQ-sourced thrust and torque cards (Arduino values come with each packet)."""
        if not hasattr(self, 'torque_card'):
            return
        filtered_frame = None
        if self.is_daq_torque() or self.is_daq_thrust():
            frame, _, _ = self.fresh_daq_sample()
            filtered_frame = self.filtered_daq_frame(frame)
        if self.is_daq_thrust():
            thrust = self.daq_thrust_from_frame(filtered_frame)
            self._display_thrust_g = thrust
            self.thrust_card.val_lbl.setText(f'{thrust:.0f}g' if math.isfinite(thrust) else '-- g')
        elif self.latest_sample:
            self._display_thrust_g = self.latest_sample.get('arduino_thrust', self.latest_sample['thrust'])
            self.thrust_card.val_lbl.setText(f'{self._display_thrust_g:.0f}g')
        if self.is_daq_torque():
            torque = self.daq_torque_from_frame(filtered_frame)
            self._display_torque_nm = torque
            self.torque_card.val_lbl.setText(f'{torque:.4f}Nm' if math.isfinite(torque) else '-- Nm')
            if hasattr(self, 'cal_torque_live'):
                self.cal_torque_live.setText(f'{torque:.4f} Nm (DAQ)' if math.isfinite(torque) else '-- Nm (DAQ unverified/offline)')
        elif self.latest_sample:
            value = self.latest_sample['arduino_torque']
            self._display_torque_nm = value
            self.torque_card.val_lbl.setText(f'{value:.4f}Nm')
            if hasattr(self, 'cal_torque_live'):
                self.cal_torque_live.setText(f'{value:.4f} Nm (Arduino)')

    def send_arduino_torque_bypass(self):
        if self.thread and self.thread.isRunning() and self._data_since_connect:
            self.arduino_torque_bypass_confirmed = False
            self.thread.send('h1' if self.is_daq_torque() else 'h0')

    def on_torque_source_changed(self, index):
        if self.auto_test_running:
            self.torque_source_combo.blockSignals(True)
            self.torque_source_combo.setCurrentIndex(0 if index == 1 else 1)
            self.torque_source_combo.blockSignals(False)
            QMessageBox.warning(self, 'Torque Source', 'Stop current automatic test before switching.')
            return
        daq_mode = (index == 1)
        self.ui_settings.setValue('torque_source', index)
        QTimer.singleShot(0, self._refresh_connection_ui)
        self.daq_channel_combo.setEnabled(daq_mode)
        if hasattr(self, 'btn_daq_zero'):
            self.btn_daq_zero.setEnabled(daq_mode)
            self.btn_daq_verify.setEnabled(daq_mode)
            self.btn_daq_clear_tare.setEnabled(daq_mode)
        self.daq_sign_combo.setEnabled(daq_mode)
        self.daq_calibrated_chk.setEnabled(daq_mode or self.is_daq_thrust())
        self.btn_cal_torque_l.setEnabled(not daq_mode)
        self.btn_cal_torque_r.setEnabled(not daq_mode)
        self.btn_apply_torque_mode.setEnabled(not daq_mode)
        self.send_arduino_torque_bypass()
        if daq_mode:
            self.log_txt.append('GSV-8DS selected. Arduino torque readings will NOT be used as a fallback.')
        self.update_torque_display()

    def on_thrust_source_changed(self, index):
        if self.auto_test_running:
            self.thrust_source_combo.blockSignals(True)
            self.thrust_source_combo.setCurrentIndex(0 if index == 1 else 1)
            self.thrust_source_combo.blockSignals(False)
            QMessageBox.warning(self, 'Thrust Source', 'Stop current automatic test before switching.')
            return
        daq_mode = index == 1
        self.ui_settings.setValue('thrust_source', index)
        self.daq_thrust_channel_combo.setEnabled(daq_mode)
        self.daq_thrust_sign_combo.setEnabled(daq_mode)
        self.daq_calibrated_chk.setEnabled(daq_mode or self.is_daq_torque())
        if daq_mode:
            self.log_txt.append('GSV-8DS selected for thrust. The Arduino load cell is NOT used as a fallback.')
        QTimer.singleShot(0, self._refresh_connection_ui)
        self.update_torque_display()

    def toggle_serial(self):
        if self.thread and self.thread.isRunning():
            self.thread.stop()
            self.thread = None
            self.on_connection_change(False)
        else:
            port = self.port_combo.currentText().strip()
            if not port:
                return
            if (self.daq_thread and self.daq_thread.isRunning()
                    and port == self.daq_port_combo.currentText().strip()):
                QMessageBox.warning(self, 'Arduino', 'Arduino and DAQ must use different COM ports.')
                return
            baud = int(self.baud_combo.currentText())
            self.thread = SerialThread(port, baud)
            self.thread.data_signal.connect(self.update_gui)
            self.thread.calibration_signal.connect(self.update_calibration_live)
            self.thread.status_signal.connect(self.handle_status)
            self.thread.connection_signal.connect(self.on_connection_change)
            self.thread.start()
            self.btn_conn.setText("DISCONNECT")

    def on_connection_change(self, connected):
        QTimer.singleShot(0, self._refresh_connection_ui)
        if connected:
            theme.set_tone(self.conn_led, 'ok')
            self.status_lbl.setText("STATUS: CONNECTED")
            self._connected_since = time.time()
            self._data_since_connect = False
            self.btn_conn.setText("DISCONNECT")
            theme.set_role(self.btn_conn, "danger")
            self.health_lbl.setText("LINK: CONNECTED")
            theme.set_tone(self.health_lbl, 'ok')
            self.log_txt.append(f"[{time.strftime('%H:%M:%S')}] Port open; waiting for the Arduino to start (about 5 s).")
        else:
            theme.set_tone(self.conn_led, 'bad')
            self.status_lbl.setText("STATUS: DISCONNECTED")
            self._connected_since = None
            self.btn_conn.setText("CONNECT")
            theme.set_role(self.btn_conn, "primary")
            self.health_lbl.setText("LINK: DISCONNECTED")
            theme.set_tone(self.health_lbl, 'bad')
            self.is_armed = False
            self.arduino_torque_bypass_confirmed = False
            self.airspeed_bus_enabled = False
            self.current_zero_pending = False
            self.airspeed_tare_pending = False
            if hasattr(self, 'airspeed_tare_lbl'):
                # The offset is held in Arduino RAM, so a restart loses it.
                self.airspeed_tare_lbl.setText('Airspeed zero: not tared since connecting.')
            if hasattr(self, 'zero_current_state_lbl'):
                self.zero_current_state_lbl.setText("ZERO CURRENT: reconnect Arduino; no calibration in progress")
            if hasattr(self, 'btn_airspeed_i2c'):
                self.btn_airspeed_i2c.setText("ENABLE AIRSPEED I2C (MOTOR DISARMED)")
            self.airspeed_card.val_lbl.setText("-- m/s")
            if self.dynamic_recorder is not None:
                self.finish_dynamic_capture('Arduino disconnected')
            if self.auto_test_running:
                self.auto_test_running = False
                self.btn_auto_test.setEnabled(True)
                self.btn_auto_test.setText('Run test')
                self.status_lbl.setText('STATUS: ARDUINO DISCONNECTED — MOTOR STATE UNKNOWN; CHECK HARDWARE')

    def check_watchdog(self):
        if self.thread and self.thread.isRunning() and time.time() - self.last_data_time > 3:
            self.health_lbl.setText("LINK: NO DATA")
            theme.set_tone(self.health_lbl, 'warn')
        if self.auto_test_running and (self.is_daq_torque() or self.is_daq_thrust()):
            frame, _, _ = self.fresh_daq_sample()
            if frame is None:
                self.abort_auto_test_on_daq_fault('DAQ data stale or missing')
        if self.dynamic_recorder is not None and time.time() - self.last_data_time > 3.0:
            self.finish_dynamic_capture('Arduino data stale for over 3 seconds')
            if self.auto_test_running:
                self.stop_pwm_or_auto_test()

    def handle_status(self, msg):
        if msg.startswith('STATUS:'):
            self._firmware_alive(msg)
        if 'STATUS:AIRSPEED_I2C_ON_' in msg:
            self.airspeed_bus_enabled = True
        elif ('STATUS:AIRSPEED_I2C_OFF' in msg or
              'STATUS:AIRSPEED_DISABLED_ADC_FAULT' in msg or
              'STATUS:AIRSPEED_DISABLED_CURRENT_RAW_STEP' in msg or
              'STATUS:AIRSPEED_SENSOR_MISSING_I2C_OFF' in msg or
              'STATUS:AIRSPEED_I2C_FAILED_DISABLED' in msg or
              'STATUS:AIRSPEED_SENSOR_STATUS_INVALID_DISABLED' in msg):
            self.airspeed_bus_enabled = False
        if hasattr(self, 'btn_airspeed_i2c'):
            self.btn_airspeed_i2c.setText(
                'DISABLE AIRSPEED I2C' if self.airspeed_bus_enabled
                else 'ENABLE AIRSPEED I2C (MOTOR DISARMED)')
        self._airspeed_tare_status(msg)
        if 'STATUS:ARDUINO_TORQUE_DISABLED' in msg:
            self.arduino_torque_bypass_confirmed = self.is_daq_torque()
        elif 'STATUS:ARDUINO_TORQUE_ENABLED' in msg:
            self.arduino_torque_bypass_confirmed = not self.is_daq_torque()
        self.status_lbl.setText(msg)
        self.log_txt.append(f"[{time.strftime('%H:%M:%S')}] {msg}")
        self._status_ui_hooks(msg)
        # Only the Arduino EEPROM report is authoritative for zero success.
        if hasattr(self, "zero_current_state_lbl"):
            if "STATUS:CURR_ZERO_MEASURING_FRESH_ADC" in msg:
                self.current_zero_pending = True
                self.zero_current_state_lbl.setText("ZERO CURRENT: measuring fresh A0 samples...")
            elif "STATUS:CURR_ZERO_RETRY" in msg or "STATUS:CURR_ZERO_WAITING_FOR_STABLE_A0" in msg:
                self.current_zero_pending = True
                self.zero_current_state_lbl.setText("ZERO CURRENT: retrying fresh ADC readings — please wait")
            elif "STATUS:CURR_ZERO_FIRST_WINDOW_RAW_" in msg:
                self.current_zero_pending = True
                self.zero_current_state_lbl.setText("ZERO CURRENT: first stable window OK; verifying again")
            elif ("STATUS:REJECTED_CURR_ZERO" in msg or
                  (self.current_zero_pending and "STATUS:BUSY_TIMED_ACTION_RUNNING" in msg)):
                self.current_zero_pending = False
                self.zero_current_state_lbl.setText("ZERO CURRENT: NO VALID ZERO — old calibration preserved")
            elif "STATUS:POWERCAL_CURRENT_ZERO_CONFIRMED" in msg and self.current_zero_pending:
                self.current_zero_pending = False
                self.zero_current_state_lbl.setText("ZERO CURRENT: SUCCESS — saved in Arduino EEPROM")
            elif "STATUS:CURR_ZERO_AIRSPEED_POLLING_PAUSED" in msg:
                self.zero_current_state_lbl.setText("Airspeed polling OFF for current zero")
        if "STATUS:PWM_FREQ_RESTORED_" in msg and hasattr(self, "in_freq"):
            hz = msg.split("STATUS:PWM_FREQ_RESTORED_", 1)[1].strip()
            if hz.isdigit():
                self.in_freq.setText(hz)
        elif "STATUS:PWM_FREQ_SET_" in msg and hasattr(self, "in_freq"):
            hz = msg.split("STATUS:PWM_FREQ_SET_", 1)[1].split("_", 1)[0].strip()
            if hz.isdigit():
                self.in_freq.setText(hz)
        if hasattr(self, 'auto_step_status'):
            if 'STATUS:SWEEP_STEP_PWM_' in msg:
                pwm_step = msg.split('STATUS:SWEEP_STEP_PWM_', 1)[1].strip()
                self.auto_step_status.setText(f'Auto step: holding PWM {pwm_step} (Arduino confirmed)')
            elif 'STATUS:AP_RAMP_START_' in msg:
                self.auto_step_status.setText('Auto step: approaching target PWM (Arduino ramp in progress)')
            elif 'STATUS:AUTO_TEST_RAMP_DOWN_STARTED' in msg:
                self.auto_step_status.setText('Auto step: returning to 1000 PWM')
            elif 'STATUS:AUTO_TEST_DONE_STOPPED' in msg:
                self.auto_step_status.setText('Auto step: completed at idle')

        if "STATUS: ERROR" in msg:
            self.on_connection_change(False)
        elif ("AUTO_TEST_ARDUINO_START" in msg or
              (self.auto_test_running and "STATUS:SWEEP_STEP_PWM_" in msg)):
            self.auto_test_started_by_arduino = True
            theme.set_tone(self.status_lbl, 'ok')
        elif "AUTO_TEST_DONE_STOPPED" in msg:
            self.is_armed = False
            if self.auto_test_running:
                self.finish_auto_test(self.auto_test_run_id)
        elif "ARMING_LOW_1000" in msg or "ESC_ARM_LOW_1000_START" in msg:
            self.btn_arm.set_arm_state('arming')
        elif "ARMED_READY" in msg:
            self.is_armed = True
        elif "ESC_ARM_SIGNAL_1000_DONE" in msg:
            self.is_armed = True
        elif "SYSTEM_READY_DISARMED" in msg or "DISARMED" in msg or "STOPPED" in msg or "REJECTED_ARM_FIRST" in msg:
            self.is_armed = False
        elif "ESC_CAL_START_HIGH" in msg:
            theme.set_tone(self.status_lbl, 'warn')
        elif "ESC_CAL_DONE" in msg or "ARM_SET" in msg or "SENSORS_TARED" in msg:
            theme.set_tone(self.status_lbl, 'ok')
            if "SENSORS_TARED" in msg and hasattr(self, "cal_status_lbl"):
                self.cal_status_lbl.setText("Calibration status: TARE complete. Apply the known weight, then press the matching CAL button.")
        elif "LOADCAL_" in msg:
            is_error = "REJECTED" in msg or "NOT_READY" in msg or "TOO_SMALL" in msg or "INVALID" in msg
            if is_error:
                theme.set_tone(self.status_lbl, 'warn')
            else:
                theme.set_tone(self.status_lbl, 'ok')

            if hasattr(self, "cal_status_lbl"):
                self.cal_status_lbl.setText(msg.replace("STATUS:", "Calibration status: "))
                theme.set_tone(self.cal_status_lbl, 'warn' if is_error else '')

            try:
                if "LOADCAL_THRUST_FACTOR_" in msg and hasattr(self, "cal_factor_thrust"):
                    self.cal_factor_thrust.setText(msg.split("LOADCAL_THRUST_FACTOR_", 1)[1].strip())
                elif "LOADCAL_TORQUE_L_FACTOR_" in msg and hasattr(self, "cal_factor_torque_l"):
                    self.cal_factor_torque_l.setText(msg.split("LOADCAL_TORQUE_L_FACTOR_", 1)[1].strip())
                elif "LOADCAL_TORQUE_R_FACTOR_" in msg and hasattr(self, "cal_factor_torque_r"):
                    self.cal_factor_torque_r.setText(msg.split("LOADCAL_TORQUE_R_FACTOR_", 1)[1].strip())
            except Exception:
                pass
        elif "POWERCAL_" in msg:
            is_error = "REJECTED" in msg or "TOO_SMALL" in msg or "INVALID" in msg
            theme.set_tone(self.status_lbl, 'warn' if is_error else 'ok')
            if hasattr(self, "cal_status_lbl"):
                self.cal_status_lbl.setText(msg.replace("STATUS:", "Calibration status: "))
            try:
                if "POWERCAL_VOLT_SCALE_" in msg and hasattr(self, "cal_factor_voltage"):
                    self.cal_factor_voltage.setText(msg.split("POWERCAL_VOLT_SCALE_", 1)[1].strip())
                elif "POWERCAL_CURRENT_A_PER_V_" in msg and hasattr(self, "cal_factor_current"):
                    self.cal_factor_current.setText(msg.split("POWERCAL_CURRENT_A_PER_V_", 1)[1].strip())
                elif "POWERCAL_CURRENT_ZERO_RAW_" in msg and hasattr(self, "cal_current_zero"):
                    self.cal_current_zero.setText(msg.split("POWERCAL_CURRENT_ZERO_RAW_", 1)[1].strip())
            except Exception:
                pass
        elif "TORQUE_MODE_" in msg:
            torque_mode_error = "REJECTED" in msg
            theme.set_tone(self.status_lbl, 'warn' if torque_mode_error else 'ok')
            if torque_mode_error:
                if hasattr(self, "cal_status_lbl"):
                    self.cal_status_lbl.setText(msg.replace("STATUS:", "Calibration status: "))
                return
            try:
                if "TORQUE_MODE_RESOLVED_" in msg:
                    resolved = int(msg.rsplit("_", 1)[-1])
                    names = {1: "R-L", 2: "L-R", 3: "R+L", 4: "-(R+L)"}
                    if hasattr(self, "cal_torque_mode"):
                        base = self.cal_torque_mode.text().split(" -> ", 1)[0]
                        self.cal_torque_mode.setText(f"{base} -> {names.get(resolved, str(resolved))}")
                else:
                    mode = int(msg.rsplit("_", 1)[-1])
                    names = {0: "AUTO", 1: "R-L", 2: "L-R", 3: "R+L", 4: "-(R+L)"}
                    if hasattr(self, "cal_torque_mode"):
                        self.cal_torque_mode.setText(names.get(mode, str(mode)))
                    if hasattr(self, "torque_mode_combo") and 0 <= mode <= 4:
                        self.torque_mode_combo.setCurrentIndex(mode)
            except Exception:
                pass
        elif "REJECTED_CURR_ZERO" in msg:
            QMessageBox.warning(self, "Current zero NOT saved",
                                msg.replace("STATUS:", "") +
                                "\n\nCalibration NOT stored. Airspeed I2C must be OFF, "
                                "and the sensor must have a verified zero-current path. "
                                "Persistent ADC failures require bus/power inspection.")
            if hasattr(self, "cal_status_lbl"):
                self.cal_status_lbl.setText("Current zero FAILED: " + msg)
        elif "CURR_ZEROED" in msg:
            self.display_curr = 0.0
            self.curr_card.val_lbl.setText("0.00A")
            theme.set_tone(self.status_lbl, 'ok')
        elif "REJECTED_EXTERNAL_FC_LOGGING_ON" in msg:
            theme.set_tone(self.status_lbl, 'warn')
        elif "EXTERNAL_FC_LOGGING_ON" in msg:
            self.external_fc_mode = True
            self.is_armed = False
            self.btn_external_fc.setText("FC LOG ON")
            theme.set_role(self.btn_external_fc, "ok")
            theme.set_tone(self.status_lbl, 'ok')
        elif "EXTERNAL_FC_LOGGING_OFF" in msg:
            self.external_fc_mode = False
            self.btn_external_fc.setText("FC LOG OFF")
            theme.set_role(self.btn_external_fc, "ghost")
            theme.set_tone(self.status_lbl, 'ok')
        elif "RAMP_TIME_MS_" in msg:
            ms = msg.rsplit("_", 1)[-1]
            self.log_txt.append(f"[{time.strftime('%H:%M:%S')}] Active ramp time: {ms} ms")
        elif "RAMP_SELECTED_MS_" in msg:
            ms = msg.rsplit("_", 1)[-1]
            self.log_txt.append(f"[{time.strftime('%H:%M:%S')}] Ramp selected: {ms} ms")
        elif "RPM_PPR_SET_" in msg or "HOBBYWING_RPM_PPR_" in msg:
            ppr = msg.rsplit("_", 1)[-1]
            self.rpm_ppr_combo.setCurrentText(ppr)
            self.log_txt.append(f"[{time.strftime('%H:%M:%S')}] RPM pulses/rev: {ppr}")

    def _status_ui_hooks(self, msg):
        self._sweep_capture_hook(msg)
        if 'HOST_LINK_LOST' in msg:
            self.show_stop_banner('The Arduino lost contact with this PC and stopped the motor on its own. '
                                  'Check the USB cable, then reconnect and re-arm.')

    def refresh_ports(self):
        current = self.port_combo.currentText()
        self.port_combo.clear()
        self.port_combo.addItems([p.device for p in serial.tools.list_ports.comports()])
        if current:
            self.port_combo.setCurrentText(current)
        if not self.daq_connected:
            daq_port = self.daq_port_combo.currentText()
            self.daq_port_combo.clear()
            self.daq_port_combo.addItems([p.device for p in serial.tools.list_ports.comports()])
            self.daq_port_combo.setCurrentText(daq_port)

    def change_refresh_rate(self, text):
        try:
            period = float(text)
        except ValueError:
            return
        if period not in (0.02, 0.05, 0.10):
            return
        self.sample_period_s = period
        if hasattr(self, "log_timer"):
            self.log_timer.setInterval(int(self.sample_period_s * 1000))
        self.status_lbl.setText(f"STATUS: LOG REFRESH SET {self.sample_period_s:g}s")
        self.log_txt.append(f"[{time.strftime('%H:%M:%S')}] Log refresh set to {self.sample_period_s:g}s")

    def update_calibration_live(self, data):
        """Update individual load-cell readings shown only on the CALIBRATION tab."""
        try:
            parts = data.replace("\r", "").replace("\x00", "").replace("CALDATA:", "").split(",")
            if len(parts) < 3:
                return
            thrust_cell_g = float(parts[0])
            torque_left_g = float(parts[1])
            torque_right_g = float(parts[2])

            if hasattr(self, "cal_thrust_live"):
                self.cal_thrust_live.setText(f"{thrust_cell_g:.1f} g")
            if hasattr(self, "cal_torque_l_live"):
                self.cal_torque_l_live.setText(f"{torque_left_g:.1f} g")
            if hasattr(self, "cal_torque_r_live"):
                self.cal_torque_r_live.setText(f"{torque_right_g:.1f} g")
        except Exception:
            return

    def update_gui(self, data):
        try:
            self.last_data_time = time.time()
            self._firmware_alive(data)
            parts = data.replace("\r", "").replace("\x00", "").replace("DATA:", "").split(",")
            if len(parts) < 9:
                return
            if any(part.strip() == "" for part in parts[:9]):
                return

            pwm = float(parts[0])
            rpm = int(float(parts[1]))
            volt = float(parts[2])
            curr = float(parts[3])
            thrust = float(parts[4])
            torque = float(parts[5])
            recv_mono = time.perf_counter()
            thrust_age_ms = float(parts[9]) if len(parts) > 10 else float('nan')
            thrust_sequence = int(parts[10]) if len(parts) > 10 else None
            if thrust_sequence is not None and thrust_sequence > 0 and math.isfinite(thrust_age_ms):
                if thrust_sequence != self.last_thrust_sequence:
                    self.last_thrust_sample_monotonic = recv_mono - max(0, thrust_age_ms)/1000.0
                self.last_thrust_sequence = thrust_sequence
            else:
                self.last_thrust_sample_monotonic = recv_mono
            airspeed = float(parts[6])
            raw_v = int(float(parts[7]))
            raw_c = int(float(parts[8]))
            # New Arduino firmware appends health flags: bit0=current, bit1=voltage.
            # No flag means an older firmware: preserve its historical behavior.
            adc_flags = int(float(parts[11])) if len(parts) > 11 and parts[11].strip() else 3
            current_ok = bool(adc_flags & 1)
            voltage_ok = bool(adc_flags & 2)
            # Firmware v4: bit2 denotes a fresh, valid airspeed frame.
            # Older firmware without flags keeps its legacy behavior.
            airspeed_ok = bool(adc_flags & 4) if len(parts) > 11 else True
            if not airspeed_ok:
                airspeed = float('nan')
            self.last_pwm = pwm
            self.health_lbl.setText("LINK: DATA OK")
            theme.set_tone(self.health_lbl, 'ok')

            if self.display_volt is None:
                self.display_volt = volt
            else:
                self.display_volt = (self.power_display_alpha * volt) + ((1.0 - self.power_display_alpha) * self.display_volt)
            if abs(self.display_volt) < 1e-4:
                self.display_volt = 0.0

            if self.display_curr is None:
                self.display_curr = curr
            else:
                self.display_curr = (self.power_display_alpha * curr) + ((1.0 - self.power_display_alpha) * self.display_curr)
            # The running average only approaches 0 A; snap it to 0 so the value never
            # sinks to ~1e-300, which crashes the chart's axis-tick calculation.
            if abs(self.display_curr) < 1e-4:
                self.display_curr = 0.0

            self.pwm_card.val_lbl.setText(f"{pwm:.0f}µs")
            self.rpm_card.val_lbl.setText(f"{rpm:.0f}rpm")
            self.volt_card.val_lbl.setText(f"{self.display_volt:.1f}V" if voltage_ok else "-- V")
            self.curr_card.val_lbl.setText(f"{self.display_curr:.2f}A" if current_ok else "-- A")
            if not self.is_daq_thrust():
                self._display_thrust_g = thrust
                self.thrust_card.val_lbl.setText(f"{thrust:.0f}g")
            if not self.is_daq_torque():
                self._display_torque_nm = torque
                self.torque_card.val_lbl.setText(f"{torque:.4f}Nm")
            if hasattr(self, "cal_thrust_live"):
                self.cal_thrust_live.setText(f"{thrust:.0f} g")
            if hasattr(self, "cal_torque_live") and not self.is_daq_torque():
                self.cal_torque_live.setText(f"{torque:.4f} Nm")
            if hasattr(self, "cal_voltage_live"):
                self.cal_voltage_live.setText(f"{self.display_volt:.2f} V" if voltage_ok else "ADC INVALID")
            if hasattr(self, "cal_current_live"):
                self.cal_current_live.setText(f"{self.display_curr:.2f} A" if current_ok else "ADC INVALID")
            self.airspeed_card.val_lbl.setText(f"{airspeed:.1f}m/s" if airspeed_ok else "-- m/s")
            self.raw_curr_card.val_lbl.setText(str(raw_c))
            # Current is (raw - zero) x scale, clamped at 0 A by the firmware: showing both
            # numbers makes a stale zero point (raw at or below it) visible at a glance.
            self._check_current_zero(raw_c, pwm)
            self.raw_volt_card.val_lbl.setText(str(raw_v))

            self.latest_sample = {
                "pwm": pwm,
                "rpm": rpm,
                "volt": self.display_volt if voltage_ok else float("nan"),
                "curr": self.display_curr if current_ok else float("nan"),
                "adc_valid": adc_flags,
                # Thrust from the selected source; the HX711 value is kept separately.
                "thrust": self._display_thrust_g if self.is_daq_thrust() else thrust,
                "arduino_thrust": thrust,
                "torque": torque,
                "arduino_torque": torque,
                "arduino_recv_monotonic": recv_mono,
                "thrust_sample_monotonic": self.last_thrust_sample_monotonic,
                "thrust_sequence": thrust_sequence,
                "airspeed": airspeed,
                "raw_v": raw_v,
                "raw_c": raw_c,
            }
            self._update_derived(self.latest_sample)
            rec = self.dynamic_recorder
            if rec is not None:
                # Dynamic files describe the Arduino's own HX711 samples.
                fresh = rec.add_arduino(dict(self.latest_sample, thrust=thrust), recv_mono)
                t_packet = recv_mono - rec.start_mono
                self.dynamic_pwm_plot.append((t_packet, pwm))
                self.dynamic_rpm_plot.append((t_packet, rpm))
                if fresh and self.last_thrust_sample_monotonic is not None:
                    self.dynamic_thrust_plot.append((self.last_thrust_sample_monotonic-rec.start_mono, thrust))
        except Exception as e:
            return

    # A one-direction sensor cannot read below its zero at 0 A. Idle raw counts
    # clearly under the stored zero mean the zero is out of date: every small
    # current then shows as 0 A (seen on the bench: 1.23 A displayed as 0 A).
    STALE_ZERO_MARGIN_COUNTS = 15     # ~0.15 A at 77 A/V; well above ADC noise
    STALE_ZERO_HOLD_S = 2.0

    def _check_current_zero(self, raw_c, pwm):
        zero_text = self.cal_current_zero.text() if hasattr(self, 'cal_current_zero') else '--'
        try:
            zero = float(zero_text)
        except ValueError:
            zero = None
        idle = (not self.is_armed) and pwm <= 1000.5
        low = idle and zero is not None and raw_c < zero - self.STALE_ZERO_MARGIN_COUNTS
        now = time.time()
        if not low:
            self._zero_low_since = None
        elif self._zero_low_since is None:
            self._zero_low_since = now
        stale = low and now - self._zero_low_since >= self.STALE_ZERO_HOLD_S
        note = self.curr_card.note_lbl
        if stale:
            note.setText(f'Zero looks out of date (raw {raw_c} < zero {zero_text}). '
                         'Run ZERO CURRENT on the Motor setup page.')
            note.setStyleSheet(f'color: {theme.c("warn")}; font-weight: 600;')
            if not self._zero_warning_logged:
                self._zero_warning_logged = True
                self.log_txt.append(f"[{time.strftime('%H:%M:%S')}] Current zero looks out of date: idle raw "
                                    f"{raw_c} is below the stored zero {zero_text}. Small currents will read 0 A "
                                    "until ZERO CURRENT is run (ESC disarmed, no current flowing).")
        else:
            note.setText(f'Sensor raw {raw_c} · zero {zero_text}')
            note.setStyleSheet('')
            if not low:
                self._zero_warning_logged = False

    def log_latest_sample(self):
        if self.latest_sample is None:
            return
        if time.time() - self.last_data_time > 0.5:
            return

        now = time.perf_counter()
        ts = now - self.elapsed_start
        timestamp = datetime.now().astimezone().isoformat(timespec='milliseconds')
        self.log_index += 1
        sample = self.latest_sample
        thrust_ref = sample.get('thrust_sample_monotonic') or sample['arduino_recv_monotonic']
        thrust_age_ms = (now - thrust_ref)*1000
        seq = sample.get('thrust_sequence')
        fresh_thrust = seq is not None and seq > 0 and seq != self.last_logged_thrust_sequence
        self.last_logged_thrust_sequence = seq
        if self.is_daq_torque():
            daq_frame, daq_delta, daq_age = self.fresh_daq_sample(thrust_ref)
            torque = self.daq_torque_from_frame(daq_frame)  # RAW in Torque(Nm) CSV
            filtered_frame = self.filtered_daq_frame(daq_frame) if hasattr(self, 'filtered_daq_frame') else None
            filtered_torque = self.daq_torque_from_frame(filtered_frame) if filtered_frame else float('nan')
            source = 'GSV-8DS'
        else:
            torque = sample['arduino_torque']
            filtered_torque = torque  # Arduino channel unchanged
            daq_delta, daq_age = float('nan'), float('nan')
            source = 'Arduino'
        if self.is_daq_thrust():
            # GSV force is sampled at the log instant; HX711 timing does not apply.
            thrust_frame, _, _ = self.fresh_daq_sample(now)
            thrust = self.daq_thrust_from_frame(thrust_frame)
            thrust_filtered_frame = self.filtered_daq_frame(thrust_frame)
            filtered_thrust = (self.daq_thrust_from_frame(thrust_filtered_frame)
                               if thrust_filtered_frame else float('nan'))
            thrust_source = 'GSV-8DS ' + self.daq_thrust_channel_combo.currentText()
        else:
            thrust = filtered_thrust = sample.get('arduino_thrust', sample["thrust"])
            thrust_source = 'Arduino'
        self.time_h.append(ts)
        self.timestamp_h.append(timestamp)
        self.pwm_h.append(sample["pwm"])
        self.rpm_h.append(sample["rpm"])
        self.volt_h.append(sample["volt"])
        self.curr_h.append(sample["curr"])
        self.thrust_h.append(thrust)
        self.thrust_source_h.append(thrust_source)
        self.torque_h.append(torque)
        self.thrust_seq_h.append(seq if seq is not None else '')
        self.thrust_fresh_h.append(int(fresh_thrust) if seq is not None else '')
        self.thrust_age_h.append(round(thrust_age_ms, 2))
        self.torque_source_h.append(source)
        self.daq_channel_h.append(self.daq_channel_combo.currentText() if self.is_daq_torque() else '')
        self.daq_rate_h.append(self.daq_rate_combo.currentText() if self.is_daq_torque() else '')
        self.daq_tare_h.append(self.current_daq_torque_offset_nm() if self.is_daq_torque() else '')
        self.daq_tare_active_h.append(int(self.is_daq_torque() and (self.daq_tare_active or any(self.daq_sixaxis_zero_active))))
        self.daq_delta_h.append(round(daq_delta, 2) if math.isfinite(daq_delta) else '')
        self.daq_age_h.append(round(daq_age, 2) if math.isfinite(daq_age) else '')
        # Also include six DAQ values in the combined file even in Arduino torque mode.
        # Pick the DAQ frame closest to the (estimated) thrust sampling instant.
        sixaxis_frame = aligned_sixaxis(self.daq_frames, thrust_ref,
                                       max_delta_s=max(.06, 2.5 / float(self.daq_rate_combo.currentText())),
                                       max_age_s=max(.5, 3.0/float(self.daq_rate_combo.currentText())),
                                       now=now) if self.daq_connected else None
        self.sixaxis_aligned_h.append(sixaxis_frame or ('',)*6)
        filtered_frames = getattr(self, 'daq_filtered_frames', ())
        filtered_sixaxis_frame = aligned_sixaxis(
            filtered_frames, thrust_ref,
            max_delta_s=max(.06, 2.5 / float(self.daq_rate_combo.currentText())),
            max_age_s=max(.5, 3.0/float(self.daq_rate_combo.currentText())),
            now=now) if self.daq_connected and filtered_frames else None
        self.sixaxis_filtered_h.append(filtered_sixaxis_frame or ('',)*6)
        self.sixaxis_filter_window_h.append(getattr(self, 'daq_filter_window', 10))
        self.sixaxis_gui_zero_h.append(tuple(self.daq_sixaxis_zero))
        self.airspeed_h.append(sample["airspeed"])
        self.adc_v_h.append(sample["raw_v"])
        self.adc_i_h.append(sample["raw_c"])
        self.refresh_h.append(self.sample_period_s)
        self.pwm_s_h.append(sample["pwm"])
        self.rpm_s_h.append(sample["rpm"])
        self.volt_s_h.append(sample["volt"])
        self.curr_s_h.append(sample["curr"])
        self.thrust_s_h.append(filtered_thrust)
        self.torque_s_h.append(filtered_torque)
        self.airspeed_s_h.append(sample["airspeed"])
        self._trim_history()

        # Keeping every CSV/log sample is important for dynamic analysis, but
        # redrawing all seven plots at 50 Hz starves Qt serial status updates.
        # The waveform graph is only a visualization; 10 Hz is sufficient.
        if now - getattr(self, "_last_motor_graph_refresh", 0.0) >= 0.10:
            self._last_motor_graph_refresh = now
            window = getattr(self, 'chart_window_s', 30)
            start = bisect.bisect_left(self.time_h, ts - window)
            xs = self.time_h[start:]
            self.curves["pwm"].setData(xs, self.pwm_h[start:])
            self.curves["rpm"].setData(xs, self.rpm_h[start:])
            self.curves["voltage"].setData(xs, self.volt_h[start:])
            self.curves["current"].setData(xs, self.curr_h[start:])
            self.curves["thrust"].setData(xs, self.thrust_h[start:])
            self.curves["torque"].setData(xs, self.torque_s_h[start:])
            self.curves["airspeed"].setData(xs, self.airspeed_h[start:])
            self._refresh_channel_labels(start, ts, window)

    def _refresh_channel_labels(self, start, ts, window):
        series = {'pwm': self.pwm_h, 'rpm': self.rpm_h, 'voltage': self.volt_h, 'current': self.curr_h,
                  'thrust': self.thrust_h, 'torque': self.torque_s_h, 'airspeed': self.airspeed_h}
        formats = {'pwm': '{:.0f}', 'rpm': '{:.0f}', 'voltage': '{:.2f}', 'current': '{:.2f}',
                   'thrust': '{:.0f}', 'torque': '{:.3f}', 'airspeed': '{:.1f}'}
        for key, (row, value_lbl, range_lbl, unit) in self.chart_rows.items():
            self.graphs[key].setXRange(ts - window, ts, padding=0)
            if not row.isVisible():
                continue
            vals = [v for v in series[key][start:] if isinstance(v, (int, float)) and math.isfinite(v)]
            fmt = formats[key]
            last = series[key][-1] if series[key] else float('nan')
            last_ok = isinstance(last, (int, float)) and math.isfinite(last)
            value_lbl.setText(f'{fmt.format(last)} {unit}' if last_ok else f'-- {unit}')
            range_lbl.setText(f'{fmt.format(min(vals))} – {fmt.format(max(vals))}' if vals else '')

    def start_dynamic_capture(self, mode='Manual dynamic capture', automatic=False):
        if self.dynamic_recorder is not None:
            return False
        if not (self.thread and self.thread.isRunning() and self.daq_connected and self.daq_frames
                and time.time() - self.last_data_time < 1.0):
            self.log_txt.append('Dynamic recording requires BOTH Arduino telemetry and live GSV-8DS data.')
            self.dynamic_status_lbl.setText('DYNAMIC: Connect Arduino + fresh GSV-8DS and retry')
            return False
        if not (self.is_daq_torque() and self.daq_channel_combo.currentIndex() == 5
                and self.daq_calibrated_chk.isChecked()):
            self.log_txt.append('Dynamic recording requires GSV torque, CH6/Mz and calibrated-unit confirmation.')
            self.dynamic_status_lbl.setText('DYNAMIC: Select DAQ torque CH6/Mz and confirm calibrated Nm')
            return False
        if self.fresh_daq_sample()[0] is None:
            self.dynamic_status_lbl.setText('DYNAMIC: DAQ frames stale; reconnect before testing')
            return False
        # Keep capture independent of the main GUI timer and existing auto test CSV.
        try:
            base = APP_DIR / 'dynamic_logs'
            rec = DynamicRecorder(base, mode, float(self.daq_rate_combo.currentText()),
                                  self.daq_filter_window)
        except OSError as exc:
            QMessageBox.warning(self, 'Dynamic logging', f'Cannot start dynamic capture: {exc}')
            return False
        self.dynamic_recorder = rec
        self.dynamic_auto_owned = bool(automatic)
        # The recorder's Mz columns assume CH6 and this sign for the whole run.
        self.daq_channel_combo.setEnabled(False)
        self.daq_sign_combo.setEnabled(False)
        self.dynamic_thrust_plot.clear()
        self.dynamic_torque_plot.clear()
        self.dynamic_pwm_plot.clear()
        self.dynamic_rpm_plot.clear()
        self.dynamic_manual_btn.setText('AUTO RECORDING' if automatic else 'STOP & SAVE DYNAMIC RECORDING')
        self.dynamic_manual_btn.setEnabled(not automatic)
        self.dynamic_status_lbl.setText(f'DYNAMIC: RECORDING {mode} | {rec.folder.name}')
        self.log_txt.append(f'Dynamic capture STARTED: {rec.folder} — two independent device clocks')
        return True

    def finish_dynamic_capture(self, reason='Finished'):
        rec = self.dynamic_recorder
        if rec is None:
            return None
        self.dynamic_recorder = None
        self.dynamic_auto_owned = False
        self.daq_channel_combo.setEnabled(self.is_daq_torque())
        self.daq_sign_combo.setEnabled(self.is_daq_torque())
        self.dynamic_manual_btn.setEnabled(True)
        self.dynamic_manual_btn.setText('START MANUAL DYNAMIC RECORDING')
        try:
            folder = rec.close()
            self.dynamic_status_lbl.setText(
                f'DYNAMIC: {reason} | DAQ {rec.daq_count}, thrust {rec.fresh_thrust_count}, '
                f'Arduino {rec.arduino_count} | {folder}')
            self.log_txt.append(f'Dynamic capture {reason}: {folder} (DAQ {rec.daq_count}, '
                                f'new thrust {rec.fresh_thrust_count}, packets {rec.arduino_count})')
            return folder
        except Exception as exc:
            self.log_txt.append(f'Dynamic capture file finalization ERROR: {exc}')
            self.dynamic_status_lbl.setText(f'DYNAMIC: FILE ERROR — {exc}')
            return None

    def toggle_manual_dynamic_capture(self):
        if self.dynamic_recorder is not None:
            if self.dynamic_auto_owned:
                QMessageBox.information(self, 'Automatic capture', 'Wait for the auto test to end or use STOP.')
            else:
                self.finish_dynamic_capture('Manual recording ended')
            return
        if self.auto_test_running:
            QMessageBox.information(self, 'Automatic test', 'Use auto-record on the next automatic run.')
            return
        self.start_dynamic_capture('Manual throttle/ramp recording', automatic=False)

    def refresh_dynamic_graphs(self):
        rec = self.dynamic_recorder
        for name, series in (
                ('thrust', self.dynamic_thrust_plot), ('torque', self.dynamic_torque_plot),
                ('pwm', self.dynamic_pwm_plot), ('rpm', self.dynamic_rpm_plot)):
            if not series:
                continue
            # Last 60 seconds, decimate only the plotted points (all original CSV retained).
            last_x = series[-1][0]
            entries = [(x, y) for x, y in series if x >= last_x-60]
            step = max(1, (len(entries)+799)//800)
            reduced = entries[::step]
            self.dynamic_curves[name].setData([a for a,b in reduced], [b for a,b in reduced])
        if rec is not None:
            self.dynamic_status_lbl.setText(
                f'DYNAMIC: Recording {rec.mode} | DAQ {rec.daq_count} frames; '
                f'thrust {rec.fresh_thrust_count} FRESH; Arduino {rec.arduino_count} packets '
                f'| NO hardware synchronization')

    def send_cmd(self, char):
        if self.external_fc_mode and char and char[0] in ("s", "v", "j", "o", "w", "W", "m"):
            self.status_lbl.setText("STATUS: FC LOGGING ON - ARDUINO MOTOR COMMAND BLOCKED")
            self.log_txt.append(f"[{time.strftime('%H:%M:%S')}] TX blocked in FC logging mode: {char}")
            return
        if self.thread and self.thread.isRunning():
            if self.dynamic_recorder is not None:
                self.dynamic_recorder.add_command(char, 'Arduino command sent by GUI')
            self.thread.send(char)
            self.log_txt.append(f"[{time.strftime('%H:%M:%S')}] TX: {char}")
        else:
            self.status_lbl.setText("STATUS: NOT CONNECTED")

    def send_heartbeat(self):
        # Sent directly: not logged, not recorded, never blocked by FC mode.
        # Never during the bootloader window after the port opens (see _firmware_alive).
        if self.thread and self.thread.isRunning() and self._data_since_connect:
            self.thread.send("n")

    def _firmware_alive(self, msg=''):
        """The firmware (not the bootloader) is running: it is safe to talk to it now.

        Opening the port restarts the Mega. Bytes the board sent just before that
        restart can still arrive in the first moments, so a line only counts once
        2.5 s have passed since the port opened, or when it is the firmware's own
        start-up message.
        """
        if self._data_since_connect:
            return
        since_open = time.time() - (self._connected_since or time.time())
        if 'CONTROLLER_BOOT_COMPLETE' not in msg and since_open < 2.5:
            return
        self._data_since_connect = True
        self.send_arduino_torque_bypass()

    def toggle_airspeed_i2c(self):
        if not (self.thread and self.thread.isRunning()):
            self.status_lbl.setText('STATUS: CONNECT ARDUINO FIRST')
            return
        if not self.airspeed_bus_enabled and (self.is_armed or self.last_pwm > 1000):
            self.status_lbl.setText('STATUS: DISARM MOTOR BEFORE ENABLING AIRSPEED I2C')
            return
        self.send_cmd('i0' if self.airspeed_bus_enabled else 'i1')
        # Reflect only Arduino's acknowledgement in handle_status(), not a guess.

    AIRSPEED_TARE_REPLIES = {
        'MOTOR_MUST_BE_IDLE': 'return the throttle to idle first',
        'ENABLE_AIRSPEED_FIRST': 'enable the airspeed sensor and wait for a reading',
        'INVALID_FRAMES': 'the sensor did not return enough valid frames',
        'UNSTABLE_CHECK_AIRFLOW': 'the reading is unsteady - stop all airflow',
        'OFFSET_OUT_OF_RANGE': 'the reading is far from zero - airflow or sensor fault',
    }

    def tare_airspeed(self):
        """Ask the Arduino to take the present pressure as zero airspeed."""
        if not (self.thread and self.thread.isRunning()):
            self.airspeed_tare_lbl.setText('Airspeed tare: connect the Arduino first.')
            return
        if not self.airspeed_bus_enabled:
            self.airspeed_tare_lbl.setText('Airspeed tare: enable the airspeed sensor first (button above).')
            return
        if self.auto_test_running or self.last_pwm > 1000.5:
            self.airspeed_tare_lbl.setText('Airspeed tare: return the throttle to idle first.')
            return
        if QMessageBox.question(
                self, 'Tare airspeed',
                'Is there NO airflow over the pitot tube (fan / wind tunnel off, propeller not turning)?\n\n'
                'The present pressure will be taken as zero airspeed.',
                QMessageBox.StandardButton.Yes | QMessageBox.StandardButton.No
        ) != QMessageBox.StandardButton.Yes:
            return
        self.airspeed_tare_pending = True
        self.airspeed_tare_lbl.setText('Airspeed tare: sampling...')
        self.send_cmd('d')
        QTimer.singleShot(4000, self._airspeed_tare_timeout)

    def _airspeed_tare_timeout(self):
        if self.airspeed_tare_pending:
            self.airspeed_tare_pending = False
            self.airspeed_tare_lbl.setText('Airspeed tare: no reply. Upload the current firmware to the Arduino.')

    def _airspeed_tare_status(self, msg):
        if not hasattr(self, 'airspeed_tare_lbl'):
            return
        if 'STATUS:AIRSPEED_TARED_OFFSET_' in msg:
            self.airspeed_tare_pending = False
            offset = msg.rsplit('_', 1)[-1].strip()
            self.airspeed_tare_lbl.setText(
                f"Airspeed zero: set at {time.strftime('%H:%M:%S')} (sensor offset {offset} counts).")
        elif 'STATUS:REJECTED_AIRSPEED_TARE_' in msg:
            self.airspeed_tare_pending = False
            code = msg.split('STATUS:REJECTED_AIRSPEED_TARE_', 1)[1].strip()
            reason = self.AIRSPEED_TARE_REPLIES.get(code, code)
            self.airspeed_tare_lbl.setText(f'Airspeed tare NOT done: {reason}. Previous zero kept.')

    def send_ramp_shape(self, smooth):
        self.send_cmd("r1" if smooth else "r0")

    def send_cmd_later(self, delay_ms, char):
        QTimer.singleShot(delay_ms, lambda: self.send_cmd(char))

    def toggle_external_fc_logging(self):
        if self.external_fc_mode:
            self.send_cmd("e0")
        else:
            if self.auto_test_running:
                self.status_lbl.setText("STATUS: STOP AUTO TEST BEFORE FC LOGGING")
                return
            self.send_cmd("x")
            self.send_cmd_later(120, "e1")

    def calibrate_load_cell(self, sensor_code, sensor_name):
        if not (self.thread and self.thread.isRunning()):
            self.status_lbl.setText("STATUS: CONNECT FIRST")
            return
        if self.last_pwm > 1000.5:
            self.status_lbl.setText("STATUS: STOP MOTOR BEFORE LOAD CELL CALIBRATION")
            return

        known_g, ok = QInputDialog.getDouble(
            self,
            f"Calibrate {sensor_name}",
            "1) Remove calibration weight and press TARE first.\n"
            "2) Apply a known weight/force in the normal measurement direction.\n"
            "3) Enter the known mass in grams:",
            1000.0, 1.0, 100000.0, 1
        )
        if not ok:
            return

        reply = QMessageBox.question(
            self,
            f"Confirm {sensor_name} Calibration",
            f"Is {known_g:.1f} g applied to {sensor_name} now?\n\n"
            "Keep the stand still, motor stopped, and do not touch it while averaging.",
            QMessageBox.StandardButton.Yes | QMessageBox.StandardButton.No
        )
        if reply != QMessageBox.StandardButton.Yes:
            return

        self.status_lbl.setText(f"STATUS: CALIBRATING {sensor_name.upper()} WITH {known_g:.1f} g")
        self.log_txt.append(
            f"[{time.strftime('%H:%M:%S')}] Load-cell calibration: {sensor_name}, known mass {known_g:.1f} g."
        )
        self.send_cmd(f"y{sensor_code};{known_g:.1f}")

    def calibrate_voltage(self):
        if not (self.thread and self.thread.isRunning()):
            self.status_lbl.setText("STATUS: CONNECT FIRST")
            return
        if self.last_pwm > 1000.5:
            self.status_lbl.setText("STATUS: STOP MOTOR BEFORE VOLTAGE CALIBRATION")
            return

        known_v, ok = QInputDialog.getDouble(
            self,
            "Calibrate Voltage",
            "Measure the same DC voltage with a trusted multimeter.\nEnter the multimeter/reference voltage (V):",
            12.0, 0.1, 100.0, 3
        )
        if not ok:
            return
        reply = QMessageBox.question(
            self,
            "Confirm Voltage Calibration",
            f"Reference voltage = {known_v:.3f} V?\n\nEnter the EXACT multimeter value. Keep the meter connected and voltage stable; Arduino will wait for A1 to settle before saving.",
            QMessageBox.StandardButton.Yes | QMessageBox.StandardButton.No
        )
        if reply == QMessageBox.StandardButton.Yes:
            self.send_cmd(f"bV;{known_v:.3f}")

    def calibrate_current(self):
        if not (self.thread and self.thread.isRunning()):
            self.status_lbl.setText("STATUS: CONNECT FIRST")
            return

        known_a, ok = QInputDialog.getDouble(
            self,
            "Calibrate Current",
            "FIRST: ZERO CURRENT with an actual 0 A through the Mauch sensor.\n"
            "PWM 1000 alone is NOT a zero-current condition.\n\n"
            "SECOND: Ensure ALL measured supply current passes through the Mauch board.\n"
            "Use a STABLE reference meter/supply current at the SAME instant.\n"
            "For a 200 A sensor, a higher safe calibration current gives a better signal.\n\n"
            "Reference current flowing THROUGH sensor (A):",
            5.0, 0.05, 500.0, 3
        )
        if not ok:
            return
        reply = QMessageBox.warning(
            self,
            "Confirm Current Calibration",
            f"Reference current = {known_a:.3f} A.\n\n"
            "Hold the same current through the MAUCH sensor during the next 1-2 seconds.\n"
            "The Arduino will reject unstable/too-small current signals.\n\n"
            "STOP if the power-supply current includes a parallel branch that bypasses the sensor. "
            "Do not calibrate during a ramp or auto test.",
            QMessageBox.StandardButton.Yes | QMessageBox.StandardButton.No
        )
        if reply == QMessageBox.StandardButton.Yes:
            self.send_cmd(f"bI;{known_a:.3f}")

    def apply_torque_mode(self):
        if not (self.thread and self.thread.isRunning()):
            self.status_lbl.setText("STATUS: CONNECT FIRST")
            return
        mode = self.torque_mode_combo.currentIndex()
        self.send_cmd(f"g{mode}")

    def zero_current(self):
        if not (self.thread and self.thread.isRunning()):
            self.status_lbl.setText("STATUS: CONNECT ARDUINO FIRST")
            return
        if (self.last_pwm > 1000.5 or self.is_armed or self.auto_test_running or
                self.external_fc_mode):
            self.status_lbl.setText("STATUS: DISARM / STOP TEST BEFORE ZERO CURRENT")
            self.log_txt.append(f"[{time.strftime('%H:%M:%S')}] On-demand zero is available only after DISARM and a verified true 0 A current path.")
            return
        if self.current_zero_pending:
            self.status_lbl.setText("STATUS: CURRENT ZERO ALREADY IN PROGRESS")
            return
        reply = QMessageBox.warning(
            self,
            "Confirm zero current (tare only)",
            "No clamp-meter number is needed for ZERO CURRENT.\n\n"
            "Mauch current sensor must be POWERED and physically measuring 0 A.\n"
            "Keep the electronics powered, but isolate/disconnect the measured load "
            "so NO current flows through its sensing path.\n"
            "PWM 1000 / RPM 0 alone is NOT proof: the ESC can draw standby current.\n\n"
            "Confirm the monitored current path is truly at 0 A before saving a new offset.",
            QMessageBox.StandardButton.Yes | QMessageBox.StandardButton.No
        )
        if reply != QMessageBox.StandardButton.Yes:
            return
        # Never pretend calibration succeeded before Arduino confirms it.
        self.current_zero_pending = True
        self.status_lbl.setText("STATUS: ZERO CURRENT IN PROGRESS - WAIT FOR CONFIRMATION")
        if hasattr(self, "zero_current_state_lbl"):
            self.zero_current_state_lbl.setText("ZERO CURRENT: request sent — waiting for Arduino")
        self.log_txt.append("ZERO CURRENT (offset only): Arduino pauses airspeed polling, retries isolated ADC errors and requires two agreeing stable A0 windows before saving EEPROM. No meter number was entered.")
        self.send_cmd("c")

    def send_manual_pwm(self):
        val = self.in_pwm.text().strip()
        if val.isdigit() and 1000 <= int(val) <= self.safe_max_pwm:
            self.send_pwm_value(int(val))
        else:
            self.status_lbl.setText(f"STATUS: PWM MUST BE 1000-{self.safe_max_pwm}")

    def get_ramp_ms(self):
        text = self.in_ramp_ms.text().strip()
        if not text.isdigit():
            self.in_ramp_ms.setText("2000")
            return 2000
        ramp_ms = int(text)
        if ramp_ms < 500:
            ramp_ms = 500
        elif ramp_ms > 30000:
            ramp_ms = 30000
        self.in_ramp_ms.setText(str(ramp_ms))
        return ramp_ms

    def send_pwm_value(self, pwm):
        if self.external_fc_mode:
            self.status_lbl.setText("STATUS: FC LOGGING ON - ARDUINO PWM BLOCKED")
            self.log_txt.append(f"[{time.strftime('%H:%M:%S')}] PWM command blocked because External FC Logging is ON.")
            return
        if pwm < 1000 or pwm > self.safe_max_pwm:
            self.status_lbl.setText(f"STATUS: PWM MUST BE 1000-{self.safe_max_pwm}")
            self.log_txt.append(f"[{time.strftime('%H:%M:%S')}] PWM {pwm} blocked by GUI safety limit.")
            return
        if pwm > 1000 and not self.is_armed:
            self.status_lbl.setText("STATUS: PRESS ARM FIRST")
            self.log_txt.append(f"[{time.strftime('%H:%M:%S')}] PWM {pwm} blocked by GUI because ESC is not armed.")
            return
        self.in_pwm.setText(str(pwm))
        if self.mode_direct.isChecked():
            self.send_cmd(f"j{pwm}")
        else:
            self.send_ramp_shape(self.ramp_shape.currentText() == "Smooth S-Curve")
            self.send_cmd(f"u{self.get_ramp_ms()}")
            self.send_cmd(f"v{pwm}")

    def send_direct_pwm(self, pwm):
        if self.external_fc_mode:
            self.status_lbl.setText("STATUS: FC LOGGING ON - ARDUINO PWM BLOCKED")
            self.log_txt.append(f"[{time.strftime('%H:%M:%S')}] Direct PWM blocked because External FC Logging is ON.")
            return
        if pwm < 1000 or pwm > self.safe_max_pwm:
            self.status_lbl.setText(f"STATUS: PWM MUST BE 1000-{self.safe_max_pwm}")
            self.log_txt.append(f"[{time.strftime('%H:%M:%S')}] Direct PWM {pwm} blocked by GUI safety limit.")
            return
        if pwm > 1000 and not self.is_armed:
            self.status_lbl.setText("STATUS: PRESS ARM FIRST")
            self.log_txt.append(f"[{time.strftime('%H:%M:%S')}] Direct PWM {pwm} blocked because ESC is not armed.")
            return
        self.in_pwm.setText(str(pwm))
        self.send_cmd(f"j{pwm}")

    def test_motor_pulse(self):
        if self.external_fc_mode:
            self.status_lbl.setText("STATUS: FC LOGGING ON - TEST PWM BLOCKED")
            return
        if not self.is_armed:
            self.status_lbl.setText("STATUS: PRESS ARM FIRST")
            self.log_txt.append(f"[{time.strftime('%H:%M:%S')}] Test pulse blocked because ESC is not armed.")
            return
        # Direct steps: a ramp (default 10 s) would never reach 1200 in 2 s.
        self.send_direct_pwm(1200)
        QTimer.singleShot(2000, lambda: self.send_direct_pwm(1000))

    def on_auto_mode_changed(self, mode):
        is_sweep = mode == "Step Sweep"
        self.in_auto_ramp_up_s.setEnabled(True)  # approach-time for Step Sweep
        for edit in (self.in_sweep_start_pwm, self.in_sweep_step_pwm, self.in_sweep_step_hold_s):
            edit.setEnabled(is_sweep)
            self.sweep_fields[edit].setVisible(is_sweep)
        self.lbl_sweep_start.setVisible(is_sweep)
        self.lbl_step_size.setVisible(is_sweep)
        self.lbl_step_hold.setVisible(is_sweep)
        self.lbl_sweep_description.setText(
            'Step Sweep: approach From → hold every step (From … To) → return to idle. '
            'One point is captured per step.' if is_sweep else
            f'{mode}: ramp to Target → hold → ramp back to idle. One point is captured during the hold.')
        self.lbl_auto_pwm.setText('To (µs)' if is_sweep else 'Target (µs)')
        self.lbl_auto_up.setText('To start (s)' if is_sweep else 'Ramp up (s)')
        self.lbl_auto_hold.setText('Extra top (s)' if is_sweep else 'Hold (s)')
        self._update_sweep_preview()

    def get_auto_test_settings(self):
        try:
            target_pwm = int(self.in_auto_pwm.text().strip())
            ramp_up_s = float(self.in_auto_ramp_up_s.text().strip())
            hold_s = float(self.in_auto_hold_s.text().strip())
            ramp_down_s = float(self.in_auto_ramp_down_s.text().strip())
        except ValueError:
            self.status_lbl.setText("STATUS: INVALID AUTO TEST SETTINGS")
            return None

        if target_pwm <= 1000 or target_pwm > self.safe_max_pwm:
            self.status_lbl.setText(f"STATUS: AUTO PWM MUST BE 1001-{self.safe_max_pwm}")
            return None

        ramp_up_s = max(0.5, min(ramp_up_s, 30.0))
        hold_s = max(0.0, min(hold_s, 3600.0))
        ramp_down_s = max(0.5, min(ramp_down_s, 30.0))

        self.in_auto_pwm.setText(str(target_pwm))
        self.in_auto_ramp_up_s.setText(f"{ramp_up_s:g}")
        self.in_auto_hold_s.setText(f"{hold_s:g}")
        self.in_auto_ramp_down_s.setText(f"{ramp_down_s:g}")

        return target_pwm, int(ramp_up_s * 1000), int(hold_s * 1000), int(ramp_down_s * 1000)

    def get_sweep_test_settings(self):
        try:
            start_pwm = int(self.in_sweep_start_pwm.text().strip())
            target_pwm = int(self.in_auto_pwm.text().strip())
            step_pwm = int(self.in_sweep_step_pwm.text().strip())
            step_hold_s = float(self.in_sweep_step_hold_s.text().strip())
            extra_top_s = float(self.in_auto_hold_s.text().strip())
            down_s = float(self.in_auto_ramp_down_s.text().strip())
            approach_s = float(self.in_auto_ramp_up_s.text().strip())
        except ValueError:
            self.status_lbl.setText('STATUS: INVALID SWEEP TEST SETTINGS')
            return None

        if not (1000 <= start_pwm <= target_pwm <= self.safe_max_pwm and target_pwm > 1000):
            self.status_lbl.setText('STATUS: START PWM MUST BE 1000 TO END PWM')
            return None
        if not (1 <= step_pwm <= 250 and 0.1 <= step_hold_s <= 60.0):
            self.status_lbl.setText('STATUS: STEP 1-250 AND HOLD 0.1-60 s REQUIRED')
            return None
        if not (0.5 <= approach_s <= 30 and 0.5 <= down_s <= 30 and 0 <= extra_top_s <= 3600):
            self.status_lbl.setText('STATUS: APPROACH/DOWN MUST BE 0.5-30s (MEGA FIRMWARE LIMIT)')
            return None

        self.in_sweep_start_pwm.setText(str(start_pwm))
        self.in_auto_pwm.setText(str(target_pwm))
        self.in_sweep_step_pwm.setText(str(step_pwm))
        self.in_sweep_step_hold_s.setText(f'{step_hold_s:g}')
        self.in_auto_hold_s.setText(f'{extra_top_s:g}')
        self.in_auto_ramp_down_s.setText(f'{down_s:g}')
        self.in_auto_ramp_up_s.setText(f'{approach_s:g}')

        # Hold the start point and every increment, INCLUDING the end point.
        step_count = ((target_pwm - start_pwm + step_pwm - 1) // step_pwm) + 1
        total_ms = (int(approach_s * 1000) + step_count * int(step_hold_s * 1000)
                    + int(extra_top_s * 1000) + int(down_s * 1000))
        return (start_pwm, target_pwm, step_pwm, int(step_hold_s * 1000),
                int(extra_top_s * 1000), int(down_s * 1000),
                int(approach_s * 1000), total_ms)

    def start_auto_test(self):
        if self.external_fc_mode:
            self.status_lbl.setText("STATUS: FC LOGGING ON - AUTO TEST BLOCKED")
            self.log_txt.append(f"[{time.strftime('%H:%M:%S')}] Auto test blocked because External FC Logging is ON.")
            return
        if self.dynamic_recorder is not None and not self.dynamic_auto_owned:
            self.status_lbl.setText('STATUS: STOP MANUAL DYNAMIC RECORDING BEFORE AUTO TEST')
            return
        if self.auto_test_running:
            self.status_lbl.setText("STATUS: AUTO TEST ALREADY RUNNING")
            return
        if not (self.thread and self.thread.isRunning()):
            self.status_lbl.setText("STATUS: NOT CONNECTED")
            return
        if not self.is_armed:
            self.status_lbl.setText("STATUS: PRESS ARM FIRST")
            self.log_txt.append(f"[{time.strftime('%H:%M:%S')}] Auto test blocked because ESC is not armed.")
            return
        if self.latest_sample is None or self.latest_sample.get("adc_valid", 3) != 3:
            self.status_lbl.setText("STATUS: AUTO TEST BLOCKED - VOLTAGE/CURRENT ADC INVALID")
            QMessageBox.warning(self, "ADC invalid", "Arduino voltage/current samples are invalid. "
                                "Fix ADC acquisition and verify calibration before a motor ramp.")
            return

        if self.is_daq_torque():
            if not self.arduino_torque_bypass_confirmed:
                self.status_lbl.setText('STATUS: ARDUINO TORQUE BYPASS NOT CONFIRMED')
                return
            daq_frame, _, _ = self.fresh_daq_sample()
            if not math.isfinite(self.daq_torque_from_frame(daq_frame)):
                self.status_lbl.setText('STATUS: GSV-8DS TORQUE OFFLINE / NOT CALIBRATED')
                return
        if self.is_daq_thrust():
            daq_frame, _, _ = self.fresh_daq_sample()
            if not math.isfinite(self.daq_thrust_from_frame(daq_frame)):
                self.status_lbl.setText('STATUS: GSV-8DS THRUST OFFLINE / NOT CALIBRATED')
                return
        mode = self.auto_mode.currentText()
        sweep_mode = mode == "Step Sweep"
        if sweep_mode:
            settings = self.get_sweep_test_settings()
            if settings is None:
                return
            (start_pwm, target_pwm, step_pwm, step_hold_ms, hold_ms,
             ramp_down_ms, approach_ms, total_ms) = settings
            start_message = (
                f"[{time.strftime('%H:%M:%S')}] Sweep test: from {start_pwm} to {target_pwm} PWM, "
                f"step {step_pwm}, {step_hold_ms / 1000:g}s EACH including start/end, "
                f"approach {approach_ms / 1000:g}s, extra top {hold_ms / 1000:g}s, "
                f"down {ramp_down_ms / 1000:g}s."
            )
            command = (f"W{start_pwm};{target_pwm};{step_pwm};{step_hold_ms};"
                       f"{hold_ms};{ramp_down_ms};{approach_ms}")
        else:
            settings = self.get_auto_test_settings()
            if settings is None:
                return
            target_pwm, ramp_up_ms, hold_ms, ramp_down_ms = settings
            total_ms = ramp_up_ms + hold_ms + ramp_down_ms
            start_message = (
                f"[{time.strftime('%H:%M:%S')}] Auto test start: PWM {target_pwm}, "
                f"up {ramp_up_ms / 1000:g}s, hold {hold_ms / 1000:g}s, down {ramp_down_ms / 1000:g}s."
            )
            command = f"o{target_pwm};{ramp_up_ms};{hold_ms};{ramp_down_ms}"

        self.auto_test_running = True
        self.auto_test_started_by_arduino = False
        self.auto_test_run_id += 1
        run_id = self.auto_test_run_id
        self.auto_test_ramp_down_ms = ramp_down_ms
        self.btn_auto_test.setEnabled(False)
        self.btn_auto_test.setText("Running…")
        if hasattr(self, 'auto_step_status'):
            self.auto_step_status.setText('Auto step: command sent; waiting for Arduino ACK')
        self.log_txt.append(start_message)
        if self.dynamic_auto_chk.isChecked() and self.dynamic_recorder is None:
            if not self.start_dynamic_capture(mode=f'Auto {mode}', automatic=True):
                # Do not start the automatic motor test when requested dynamic data cannot be recorded.
                self.auto_test_running = False
                self.btn_auto_test.setEnabled(True)
                self.btn_auto_test.setText('Run test')
                self.status_lbl.setText('STATUS: DYNAMIC RECORDER NOT READY — MOTOR NOT STARTED')
                return
        # Clear only once the run is really going to start.
        self.clear_data()
        if not sweep_mode:
            self.send_ramp_shape(mode == "Smooth Ramp")
        self.send_cmd(command)
        # ADC/DAQ activity may delay Qt's receipt of the first Arduino status.
        QTimer.singleShot(5000, lambda: self.check_auto_test_started(run_id))
        QTimer.singleShot(total_ms + 15000, lambda: self.finish_auto_test(run_id))

    def check_auto_test_started(self, run_id):
        if not self.auto_test_running or run_id != self.auto_test_run_id:
            return
        if self.auto_test_started_by_arduino:
            return
        self.auto_test_running = False
        self.btn_auto_test.setEnabled(True)
        self.btn_auto_test.setText("Run test")
        self.status_lbl.setText("STATUS: AUTO TEST START NOT CONFIRMED")
        self.log_txt.append(f"[{time.strftime('%H:%M:%S')}] Arduino did not confirm AUTO_TEST_ARDUINO_START. Check upload/code/serial.")
        self.send_cmd("x")
        if self.dynamic_auto_owned:
            self.finish_dynamic_capture('Automatic start not confirmed')

    def start_auto_test_ramp_down(self, ramp_down_ms, run_id):
        if not self.auto_test_running or run_id != self.auto_test_run_id:
            return
        self.log_txt.append(f"[{time.strftime('%H:%M:%S')}] Auto test ramp down started.")
        self.send_cmd(f"u{ramp_down_ms}")
        self.send_cmd_later(80, "v1000")
        QTimer.singleShot(ramp_down_ms + 1000, lambda: self.finish_auto_test(run_id))

    def finish_auto_test(self, run_id):
        if not self.auto_test_running or run_id != self.auto_test_run_id:
            return
        self.send_cmd("v1000")
        self.send_cmd_later(150, "x")
        self.auto_test_running = False
        self.btn_auto_test.setEnabled(True)
        self.btn_auto_test.setText("Run test")
        path = self.save_auto_test_csv(len(self.time_h), 'AUTO TEST')
        if self.dynamic_auto_owned:
            self.finish_dynamic_capture('Automatic test completed')
        if path:
            self.status_lbl.setText(f"STATUS: AUTO TEST ENDED - SAVING {path.name}")
        else:
            self.status_lbl.setText("STATUS: AUTO TEST ENDED - NO DATA")
            self.log_txt.append(f"[{time.strftime('%H:%M:%S')}] Auto test ended but no data was logged.")

    def stop_pwm_or_auto_test(self):
        if not self.auto_test_running:
            self.send_cmd("x")
            return

        run_id = self.auto_test_run_id
        ramp_down_ms = self.auto_test_ramp_down_ms
        self.auto_test_running = False
        self.btn_auto_test.setText("Stopping…")
        self.log_txt.append(f"[{time.strftime('%H:%M:%S')}] Auto test stop requested. Ramping down to idle.")
        # 'x' first turns the ramp toward idle; the new ramp time then only
        # changes the speed of that ramp-down (firmware re-bases the ramp).
        self.send_cmd("x")
        self.send_cmd(f"u{ramp_down_ms}")
        QTimer.singleShot(ramp_down_ms + 1000, lambda: self.finish_stopped_auto_test(run_id))

    def finish_stopped_auto_test(self, run_id):
        if run_id != self.auto_test_run_id:
            return
        self.send_cmd("v1000")
        self.send_cmd_later(150, "x")
        self.btn_auto_test.setEnabled(True)
        self.btn_auto_test.setText("Run test")
        path = self.save_auto_test_csv(len(self.time_h), 'STOPPED AUTO TEST')
        if self.dynamic_auto_owned:
            self.finish_dynamic_capture('Automatic test stopped')
        if path:
            self.status_lbl.setText(f"STATUS: AUTO TEST STOPPED - SAVING {path.name}")
        else:
            self.status_lbl.setText("STATUS: AUTO TEST STOPPED - NO DATA")
            self.log_txt.append(f"[{time.strftime('%H:%M:%S')}] Auto test stopped but no data was logged.")

    @staticmethod
    def csv_number(value):
        return value if isinstance(value, (float, int)) and math.isfinite(value) else ''

    def extra_csv_header(self):
        return ['Thrust_Source', 'Torque_Source', 'DAQ_Channel', 'DAQ_Requested_SPS', 'DAQ_Receipt_Delta_ms_Estimated',
                'DAQ_Last_Receive_Age_ms', 'Thrust_Sequence', 'Thrust_Fresh_This_Log_Row',
                'Thrust_Sample_Age_ms_Estimated', 'DAQ_GUI_Software_Tare_Active', 'DAQ_GUI_Tare_Offset_Nm'] + \
               [f'GSV_{a}_DeviceOutput_{u}' for a,u in zip(AXIS_NAMES, AXIS_UNITS)] + \
               ['GSV_DisplayFilter_FreshFrames'] + \
               [f'GSV_{a}_Filtered_DeviceOutput_{u}' for a,u in zip(AXIS_NAMES, AXIS_UNITS)] + \
               [f'GSV_{a}_GUIZeroOffset_{u}' for a,u in zip(AXIS_NAMES, AXIS_UNITS)]

    def extra_csv_row(self, index):
        return [self.thrust_source_h[index], self.torque_source_h[index], self.daq_channel_h[index], self.daq_rate_h[index],
                self.daq_delta_h[index], self.daq_age_h[index], self.thrust_seq_h[index],
                self.thrust_fresh_h[index], self.thrust_age_h[index],
                self.daq_tare_active_h[index], self.daq_tare_h[index]] + \
               [self.csv_number(v) for v in self.sixaxis_aligned_h[index]] + \
               [self.sixaxis_filter_window_h[index]] + \
               [self.csv_number(v) for v in self.sixaxis_filtered_h[index]] + \
               list(self.sixaxis_gui_zero_h[index])

    def save_auto_test_csv(self, end_index, label='AUTO TEST'):
        """Start writing the auto-test CSV in the background; returns its path."""
        if end_index <= 0:
            return None
        log_dir = APP_DIR / "auto_logs"
        path = log_dir / f"auto_test_{time.strftime('%Y%m%d_%H%M%S')}.csv"

        def done(saved_path, error):
            name = Path(saved_path).name
            if error:
                self.log_txt.append(f"[{time.strftime('%H:%M:%S')}] {label} CSV could NOT be saved: {error}")
                self.status_lbl.setText(f"STATUS: {label} CSV SAVE FAILED")
                QMessageBox.warning(self, "Auto test CSV", f"Could not save {saved_path}:\n{error}")
            else:
                self.status_lbl.setText(f"STATUS: {label} SAVED {name}")
                self.log_txt.append(f"[{time.strftime('%H:%M:%S')}] {label} saved: {saved_path}")
        self._export_history_async(path, end_index, done)
        return path

    def _history_snapshot(self, end_index):
        """Shallow copy of every history list, so logging can continue (and
        even trim) while a background thread writes the CSV."""
        snap = types.SimpleNamespace(**{name: list(getattr(self, name)[:end_index])
                                        for name in self.HISTORY_ATTRS})
        snap.csv_number = ScientificTachRig.csv_number
        snap.extra_csv_header = self.extra_csv_header
        snap.extra_csv_row = functools.partial(ScientificTachRig.extra_csv_row, snap)
        return snap

    def _export_history_async(self, path, end_index, on_done):
        end_index = min(end_index, len(self.time_h))
        worker = CsvExportThread(ScientificTachRig._write_history_csv,
                                 self._history_snapshot(end_index), path, end_index)

        def finished(saved_path, error):
            if worker in self._csv_threads:
                self._csv_threads.remove(worker)
            on_done(saved_path, error)
        worker.done_signal.connect(finished)
        self._csv_threads.append(worker)
        worker.start()

    def _write_history_csv(self, path, end_index):
        with open(path, "w", newline="", encoding="utf-8") as f:
            writer = csv.writer(f)
            writer.writerow([
                "Timestamp", "Time(s)", "PWM", "RPM", "Voltage(V)", "Current(A)", "Thrust(g)",
                "Torque(Nm)", "Airspeed(m/s)", "RawVolt", "RawCurr", "Refresh time",
                "PWM Smooth", "RPM Smooth", "Voltage Smooth(V)", "Current Smooth(A)",
                "Thrust Smooth(g)", "Torque Smooth(Nm)", "Airspeed Smooth(m/s)"
            ] + self.extra_csv_header())
            for i in range(end_index):
                writer.writerow([
                    self.timestamp_h[i], self.time_h[i], self.pwm_h[i], self.rpm_h[i],
                    self.volt_h[i], self.curr_h[i], self.csv_number(self.thrust_h[i]),
                    self.csv_number(self.torque_h[i]), self.airspeed_h[i],
                    self.adc_v_h[i], self.adc_i_h[i], self.refresh_h[i],
                    self.pwm_s_h[i], self.rpm_s_h[i], self.volt_s_h[i],
                    self.curr_s_h[i], self.csv_number(self.thrust_s_h[i]), self.csv_number(self.torque_s_h[i]),
                    self.airspeed_s_h[i]
                ] + self.extra_csv_row(i))

    def esc_arm_signal(self):
        self.log_txt.append(f"[{time.strftime('%H:%M:%S')}] Keep propeller removed. Connect ESC battery while 1000 us arm signal is active.")
        self.send_cmd("m")

    def calibrate_esc(self):
        msg = QMessageBox()
        msg.setWindowTitle("ESC Calibration")
        msg.setText(
            "Remove propeller before continuing.\n\n"
            "Before pressing Yes:\n"
            "1. Keep ESC battery disconnected.\n"
            "2. Keep USB/Arduino connected.\n"
            "3. After Yes, Arduino outputs 2000 us for 5 seconds.\n"
            "4. Connect ESC battery during that 2000 us phase.\n"
            "5. Arduino then switches to 1000 us for 8 seconds.\n\n"
            "Continue ESC calibration?"
        )
        msg.setIcon(QMessageBox.Icon.Warning)
        msg.setStandardButtons(QMessageBox.StandardButton.Yes | QMessageBox.StandardButton.No)
        if msg.exec() == QMessageBox.StandardButton.Yes:
            self.log_txt.append(f"[{time.strftime('%H:%M:%S')}] ESC calibration requested. Propeller must be removed.")
            self.send_cmd("k")

    def send_arm_len(self):
        val = self.in_arm.text().strip()
        try:
            fval = float(val)
            if fval > 0:
                self.send_cmd(f"a{fval}")
        except ValueError:
            self.status_lbl.setText("STATUS: INVALID ARM LENGTH")

    def send_pwm_freq(self):
        val = self.in_freq.text().strip()
        try:
            freq = int(val)
        except ValueError:
            self.status_lbl.setText("STATUS: FREQ MUST BE 50-490HZ")
            return
        if 50 <= freq <= 490:
            self.send_cmd(f"f{freq}")
        else:
            self.status_lbl.setText("STATUS: FREQ MUST BE 50-490HZ")

    def send_rpm_ppr(self):
        val = self.rpm_ppr_combo.currentText().strip()
        try:
            ppr = float(val)
        except ValueError:
            self.status_lbl.setText("STATUS: RPM PPR MUST BE 1-60")
            return
        if 1.0 <= ppr <= 60.0:
            self.send_cmd(f"q{ppr:.2f}")
        else:
            self.status_lbl.setText("STATUS: RPM PPR MUST BE 1-60")

    # One entry per log row in every list; trimmed together.
    HISTORY_ATTRS = (
        'time_h', 'timestamp_h', 'pwm_h', 'rpm_h', 'volt_h', 'curr_h',
        'thrust_h', 'torque_h', 'airspeed_h', 'pwm_s_h', 'rpm_s_h', 'volt_s_h',
        'curr_s_h', 'thrust_s_h', 'torque_s_h', 'airspeed_s_h', 'adc_v_h', 'adc_i_h',
        'refresh_h', 'thrust_seq_h', 'thrust_fresh_h', 'thrust_age_h', 'thrust_source_h',
        'torque_source_h', 'daq_age_h', 'daq_delta_h', 'daq_channel_h', 'daq_rate_h',
        'daq_tare_h', 'daq_tare_active_h', 'sixaxis_aligned_h', 'sixaxis_filtered_h',
        'sixaxis_filter_window_h', 'sixaxis_gui_zero_h')
    MAX_HISTORY_ROWS = 360_000  # 2 h at the fastest 20 ms log period

    def _reset_history(self):
        for name in self.HISTORY_ATTRS:
            setattr(self, name, [])

    def _trim_history(self):
        excess = len(self.time_h) - self.MAX_HISTORY_ROWS
        if excess <= 0:
            return
        drop = excess + self.MAX_HISTORY_ROWS // 10  # trim in chunks, not every row
        for name in self.HISTORY_ATTRS:
            del getattr(self, name)[:drop]
        if not self._history_trim_warned:
            self._history_trim_warned = True
            self.log_txt.append(f"[{time.strftime('%H:%M:%S')}] Log history over "
                                f"{self.MAX_HISTORY_ROWS} rows: oldest rows dropped. "
                                "Export CSV / CLEAR regularly on long sessions.")

    def clear_data(self):
        self.start_time = time.time()
        self.elapsed_start = time.perf_counter()
        self.last_logged_thrust_sequence = None
        self.log_index = 0
        self.latest_sample = None
        self.smooth_sample = None
        self._reset_history()
        self._history_trim_warned = False
        self.display_volt = None
        self.display_curr = None
        for c in self.curves.values():
            c.setData([], [])
        self.status_lbl.setText("STATUS: DATA CLEARED")

    def save_csv(self):
        if not self.time_h:
            self.status_lbl.setText("STATUS: NO DATA TO SAVE")
            return

        path, _ = QFileDialog.getSaveFileName(self, "Save Data", "", "CSV Files (*.csv)")
        if path:
            def done(saved_path, error):
                if error:
                    self.status_lbl.setText(f"STATUS: SAVE ERROR {error}")
                else:
                    self.status_lbl.setText(f"STATUS: SAVED TO {saved_path}")
            self.status_lbl.setText(f"STATUS: SAVING {path} ...")
            self._export_history_async(path, len(self.time_h), done)

    def closeEvent(self, event):
        for worker in list(self._csv_threads):
            worker.wait()  # never cut off a CSV that is still being written
        if self.dynamic_recorder is not None:
            self.finish_dynamic_capture('GUI closed')
        if self.daq_thread and self.daq_thread.isRunning() and not self.daq_thread.stop():
            QMessageBox.warning(self, 'DAQ busy', 'Wait for DAQ reading to return before closing.')
            event.ignore()
            return
        if self.thread and self.thread.isRunning():
            # Never leave the motor running at its last PWM when the GUI closes.
            self.thread.send("x")
            self.thread.stop()
        event.accept()


def _report_unhandled_exception(exc_type, exc, tb):
    """PyQt6 aborts the process on an unhandled slot exception by default.
    Log it and keep running so the operator can still press STOP."""
    import traceback
    text = ''.join(traceback.format_exception(exc_type, exc, tb))
    if sys.stderr is not None:  # None in the windowed .exe
        sys.stderr.write(text)
    try:
        with open(APP_DIR / 'pushpak_errors.log', 'a', encoding='utf-8') as f:
            f.write(f"\n[{datetime.now().isoformat(timespec='seconds')}]\n{text}")
    except OSError:
        pass
    for widget in QApplication.topLevelWidgets():
        log = getattr(widget, 'log_txt', None)
        if log is not None:
            log.append(f"[{time.strftime('%H:%M:%S')}] INTERNAL ERROR: {exc_type.__name__}: {exc}")
            # Never switch pages mid-test: note it on the status line instead.
            status = getattr(widget, 'status_lbl', None)
            if status is not None:
                status.setText('STATUS: INTERNAL ERROR LOGGED - see Event log and pushpak_errors.log')


if __name__ == "__main__":
    sys.excepthook = _report_unhandled_exception
    app = QApplication(sys.argv)
    app.setStyle("Fusion")
    icon_path = Path(getattr(sys, '_MEIPASS', APP_DIR / 'packaging')) / 'pushpak.png'
    if icon_path.exists():
        app.setWindowIcon(QIcon(str(icon_path)))
    win = ScientificTachRig()
    win.show()
    sys.exit(app.exec())
