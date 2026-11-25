"""DAQ-only K6D40/GSV-8DS diagnostic GUI. Does NOT control Arduino or ESC.

Requires K6D40 device-side 6x6 matrix already activated in GSV-8DS.
All displayed channel names assume CH1..6 = Fx,Fy,Fz,Mx,My,Mz.
This tool does NOT change the factory calibration or make a safety assessment.
"""
import math
import sys
import time
from collections import deque

from PyQt6.QtCore import Qt, QTimer
from PyQt6.QtWidgets import (
    QApplication, QComboBox, QFormLayout, QGridLayout, QGroupBox,
    QHBoxLayout, QLabel, QMainWindow, QMessageBox, QPushButton,
    QVBoxLayout, QWidget, QCheckBox
)
import pyqtgraph as pg
import serial.tools.list_ports

from pushpak_motor_test_gui_final_voltagefix import GSVDAQThread
from sixaxis_helpers import AXIS_NAMES, AXIS_UNITS, recent_rate_hz
from daq_zero_math import compute_zero_offsets
from daq_display_filter import SixAxisMovingAverage, ALLOWED_FILTER_WINDOWS


class SixAxisTestWindow(QMainWindow):
    def __init__(self):
        super().__init__()
        self.setWindowTitle('Pushpak | GSV-8DS Six-Axis Sensor Test (DAQ only)')
        self.resize(1180, 760)
        self.worker = None
        self.connected = False
        self.frames = deque(maxlen=6000)  # original device frames
        self.filtered_frames = deque(maxlen=6000)
        self.filter_window = 10
        self.filter_state = SixAxisMovingAverage(10)
        self.last_error = ''
        self.software_zero = [0.0] * 6
        self.setStyleSheet('''
            QWidget { background: #141A21; color: #E7F0F6; font: 12px Segoe UI; }
            QGroupBox { border: 1px solid #34424F; border-radius: 7px; margin-top: 10px;
                        padding-top: 14px; font-weight: 700; }
            QPushButton { background: #216C87; padding: 8px; border-radius: 5px; font-weight: 600; }
            QPushButton:hover { background: #2D86A4; }
            QComboBox { background: #253441; border: 1px solid #506477; padding: 6px; }
        ''')
        main = QWidget()
        self.setCentralWidget(main)
        layout = QVBoxLayout(main)

        title = QLabel('K6D40 • SIX-AXIS DAQ TEST')
        title.setStyleSheet('font-size: 21px; font-weight: 800; color: #66DAF6;')
        layout.addWidget(title)
        subtitle = QLabel('GSV-8DS, expected sensor S/N 22400666. No Arduino / motor connection required.')
        layout.addWidget(subtitle)

        ctrl = QHBoxLayout()
        self.ports = QComboBox()
        self.ports.setEditable(True)
        self.reload_ports()
        self.baud = QComboBox()
        self.baud.addItems(['115200', '230400'])
        self.rate = QComboBox()
        self.rate.addItems(['10', '20', '50', '100', '200'])
        self.rate.setCurrentText('100')
        refresh = QPushButton('Refresh ports')
        refresh.clicked.connect(self.reload_ports)
        self.connect_btn = QPushButton('CONNECT GSV-8DS')
        self.connect_btn.clicked.connect(self.toggle_connection)
        for widget in [QLabel('COM:'), self.ports, refresh, QLabel('Baud:'), self.baud,
                       QLabel('DAQ SPS:'), self.rate, self.connect_btn]:
            ctrl.addWidget(widget)
        layout.addLayout(ctrl)
        filter_ctrl = QHBoxLayout()
        self.filter_combo = QComboBox()
        self.filter_combo.addItems(['OFF (raw)', '5 samples', '10 samples', '20 samples'])
        self.filter_combo.setCurrentIndex(2)
        self.filter_combo.currentIndexChanged.connect(self.change_filter)
        self.filter_desc = QLabel('Averages fresh frames: 10 samples at 100 SPS = 100 ms. Raw CSV unchanged.')
        filter_ctrl.addWidget(QLabel('Six-axis display smoothing:'))
        filter_ctrl.addWidget(self.filter_combo)
        filter_ctrl.addWidget(self.filter_desc, 1)
        layout.addLayout(filter_ctrl)

        self.status = QLabel('Disconnected: close GSVmulti before connecting here.')
        self.status.setStyleSheet('color: #F4C26D; font-weight: 700; padding: 6px;')
        layout.addWidget(self.status)
        self.ack = QCheckBox('Use GSV-8DS device-calculated six-axis output (stored matrix; configuration based on GSVmulti screenshot)')
        self.ack.setChecked(True)
        layout.addWidget(self.ack)
        warning = QLabel('Matrix is stored and enabled per GSVmulti, but Python cannot prove the active matrix or unit scaling. Confirm after changes; no second matrix is applied.')
        warning.setWordWrap(True)
        layout.addWidget(warning)
        zero_controls = QHBoxLayout()
        self.zero_target = QComboBox()
        self.zero_target.addItems(['ALL SIX'] + list(AXIS_NAMES))
        self.zero_button = QPushButton('SOFTWARE ZERO — SELECTED')
        self.zero_button.clicked.connect(self.tare_all)
        self.clear_zero_button = QPushButton('CLEAR SOFTWARE ZERO')
        self.clear_zero_button.clicked.connect(self.clear_zero)
        self.zero_label = QLabel('Software zero: OFF (does not change device calibration)')
        for w in (self.zero_target, self.zero_button, self.clear_zero_button, self.zero_label):
            zero_controls.addWidget(w)
        layout.addLayout(zero_controls)

        grid = QGridLayout()
        self.labels = []
        for i, name in enumerate(AXIS_NAMES):
            group = QGroupBox(f'{name} / Channel {i+1} / {AXIS_UNITS[i]}')
            inside = QVBoxLayout(group)
            value_label = QLabel('—')
            value_label.setAlignment(Qt.AlignmentFlag.AlignCenter)
            value_label.setStyleSheet('font-family: Consolas; font-size: 27px; font-weight: 700; color: #4DFFBB;')
            inside.addWidget(value_label)
            self.labels.append(value_label)
            grid.addWidget(group, i // 3, i % 3)
        layout.addLayout(grid)

        graphs = QHBoxLayout()
        self.force_plot = pg.PlotWidget(title='Forces Fx, Fy, Fz (N)')
        self.torque_plot = pg.PlotWidget(title='Moments Mx, My, Mz (Nm)')
        self.curves = []
        palette = ('#40CBFF', '#FFC354', '#70ECA1', '#C9A1FF', '#FF78AE', '#FFEE65')
        for p in (self.force_plot, self.torque_plot):
            p.setBackground('#10161D')
            p.addLegend()
            p.showGrid(x=True, y=True, alpha=.25)
            p.setLabel('bottom', 'PC receipt time', units='s')
            graphs.addWidget(p)
        for i, key in enumerate(AXIS_NAMES):
            graph = self.force_plot if i < 3 else self.torque_plot
            self.curves.append(graph.plot([], [], name=key, pen=pg.mkPen(palette[i], width=2)))
        layout.addLayout(graphs, 1)

        note = QLabel('The DAQ automatically records every received CH1–CH8 frame to daq_logs/*.csv, '
                      'with additional filtered Fx, Fy, Fz, Mx, My, Mz columns. '
                      'Original columns are never modified by display filtering or software zero. '
                      'No matrix is applied a second time. '
                      'Timestamp = PC receive time; neither the DAQ nor Arduino is hardware-synchronized by this app. '
                      'No motor/ESC control is provided in this test window.')
        note.setWordWrap(True)
        layout.addWidget(note)

        self.timer = QTimer(self)
        self.timer.timeout.connect(self.render)
        self.timer.start(100)

    def reload_ports(self):
        port = self.ports.currentText() if hasattr(self, 'ports') else ''
        if not hasattr(self, 'ports'):
            return
        self.ports.clear()
        self.ports.addItems([p.device for p in serial.tools.list_ports.comports()])
        if port:
            self.ports.setCurrentText(port)
        elif self.ports.findText('COM4') >= 0:
            self.ports.setCurrentText('COM4')

    def toggle_connection(self):
        if self.worker and self.worker.isRunning():
            if not self.worker.stop():
                self.status.setText('DAQ thread still busy; wait before reconnecting.')
                return
            self.worker = None
            self.on_connected(False)
            return
        port = self.ports.currentText().strip()
        if not port:
            QMessageBox.warning(self, 'GSV-8DS', 'Select the GSV-8DS COM port (previously COM4).')
            return
        self.frames.clear()
        self.filtered_frames.clear()
        self.filter_state.set_window(self.filter_window)
        self.last_error = ''
        self.clear_zero()  # never reuse an offset from a previous DAQ session
        self.worker = GSVDAQThread(port, int(self.baud.currentText()), float(self.rate.currentText()),
                                   filter_window=self.filter_window)
        self.worker.frame_signal.connect(self.on_frame)
        self.worker.status_signal.connect(self.on_status)
        self.worker.connection_signal.connect(self.on_connected)
        self.worker.start()
        self.connect_btn.setText('DISCONNECT')
        self.ports.setEnabled(False)
        self.baud.setEnabled(False)
        self.rate.setEnabled(False)
        self.status.setText('Connecting...')

    def on_status(self, message):
        if message.startswith('DAQ ERROR:'):
            self.last_error = message
            self.status.setText(message)
        elif 'raw recording' in message:
            self.status.setText(message)

    def on_connected(self, value):
        self.connected = bool(value)
        self.ports.setEnabled(not value)
        self.baud.setEnabled(not value)
        self.rate.setEnabled(not value)
        self.connect_btn.setText('DISCONNECT' if value else 'CONNECT GSV-8DS')
        if not value:
            self.status.setText(self.last_error or 'DAQ DISCONNECTED')

    def on_frame(self, frames):
        self.frames.extend(frames)
        for ts, values in frames:
            try:
                filtered = self.filter_state.push(values)
            except ValueError:
                continue
            self.filtered_frames.append((ts, filtered))

    def change_filter(self, index):
        if not 0 <= index < len(ALLOWED_FILTER_WINDOWS):
            return
        self.filter_window = ALLOWED_FILTER_WINDOWS[index]
        self.filter_state.set_window(self.filter_window)
        self.filtered_frames.clear()
        if self.worker and self.worker.isRunning():
            self.worker.set_filter_window(self.filter_window)
        self.filter_desc.setText(f'Display average: {self.filter_window} new frames; '
                                 'DAQ sampling unchanged; CSV retains original and filtered columns.')

    def tare_all(self):
        """Average last 1.5 s of the received, finite device outputs for GUI-only zero."""
        now = time.perf_counter()
        # Same window and minimum as compute_zero_offsets() below.
        samples = [values for ts, values in self.frames
                   if 0 <= now-ts <= 1.5 and all(math.isfinite(v) for v in values[:6])]
        if not self.connected or not self.frames or now-self.frames[-1][0] > 0.5 or len(samples) < 5:
            QMessageBox.warning(self, 'Software zero',
                'Need at least five recent valid DAQ frames; remove loads and check the connection.')
            return
        if not self.ack.isChecked():
            QMessageBox.warning(self, 'Software zero', 'Device-calculated output is disabled.')
            return
        if QMessageBox.question(self, 'Unloaded reference',
                'Motor disconnected, propeller removed, sensor at reference unloaded condition?\n'
                'This only affects the Python display.',
                QMessageBox.StandardButton.Yes | QMessageBox.StandardButton.No
                ) != QMessageBox.StandardButton.Yes:
            return
        indices = tuple(range(6)) if self.zero_target.currentIndex() == 0 else (self.zero_target.currentIndex()-1,)
        try:
            mean, stds, n = compute_zero_offsets(self.frames, now, indices=indices)
            for i in indices:
                if stds[i] > (0.5 if i < 3 else 0.03):
                    raise ValueError(f'{AXIS_NAMES[i]} reading unstable for tare')
        except ValueError as exc:
            QMessageBox.warning(self, 'Software zero', str(exc))
            return
        for i in indices:
            self.software_zero[i] = mean[i]
        self.zero_label.setText(f'GUI-only zero ACTIVE ({", ".join(AXIS_NAMES[i] for i in indices)}, {n} frames)')

    def clear_zero(self):
        self.software_zero = [0.0]*6
        self.zero_label.setText('Software zero: OFF (does not change device calibration)')

    def render(self):
        if not self.connected or not self.frames:
            if not self.connected:
                for lbl in self.labels:
                    lbl.setText('—')
                for curve in self.curves:
                    curve.setData([], [])
            return
        now = time.perf_counter()
        age = now-self.frames[-1][0]
        if age > max(.5, 3/float(self.rate.currentText())):
            self.status.setText(f'STALE: last DAQ measurement received {age:.2f} s ago')
            for lbl in self.labels:
                lbl.setText('STALE')
            return
        rate = recent_rate_hz(self.frames, now)
        confirmed = 'DEVICE MATRIX ASSUMED (not software verified)' if self.ack.isChecked() else 'UNVERIFIED UNITS'
        self.status.setText(f'LIVE • {rate:.1f} new frames/s received • requested {self.rate.currentText()} SPS • {confirmed}')
        display = self.filtered_frames[-1][1] if self.filtered_frames else self.frames[-1][1]
        for i, lbl in enumerate(self.labels):
            value = display[i] - self.software_zero[i]
            lbl.setText(f'{value:+.5f}' if math.isfinite(value) else '—')
        recent = [fr for fr in self.filtered_frames if now-fr[0] <= 30]
        if not recent:
            return
        stride = max(1, (len(recent)+599)//600)
        sampled = recent[::stride]
        times = [fr[0]-sampled[0][0] for fr in sampled]
        for i, curve in enumerate(self.curves):
            curve.setData(times, [fr[1][i] - self.software_zero[i] for fr in sampled])

    def closeEvent(self, event):
        if self.worker and self.worker.isRunning() and not self.worker.stop():
            QMessageBox.warning(self, 'DAQ busy', 'Wait for the DAQ read operation before closing.')
            event.ignore()
            return
        event.accept()


def main():
    app = QApplication(sys.argv)
    window = SixAxisTestWindow()
    window.show()
    sys.exit(app.exec())


if __name__ == '__main__':
    main()
