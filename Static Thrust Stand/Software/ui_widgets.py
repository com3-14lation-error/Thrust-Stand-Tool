"""Reusable, purely presentational widgets for the Pushpak GUI."""
import re

from PyQt6.QtCore import Qt, pyqtSignal, QRectF, QSize, QTimer
from PyQt6.QtGui import QColor, QFont, QFontMetrics, QPainter
from PyQt6.QtWidgets import (QAbstractButton, QButtonGroup, QDialog, QDialogButtonBox, QDoubleSpinBox, QFormLayout,
                             QFrame, QHBoxLayout, QLabel, QPushButton, QSizePolicy, QVBoxLayout,
                             QWidget)

import theme

_VALUE_RE = re.compile(r'^\s*([-+]?[\d.,]+|--)\s*(.*)$')


def caption(text):
    """Small uppercase section caption (Qt stylesheets cannot transform case)."""
    lbl = QLabel(text.upper())
    lbl.setObjectName('cap')
    font = lbl.font()
    font.setLetterSpacing(QFont.SpacingType.PercentageSpacing, 108)
    lbl.setFont(font)
    return lbl


def heading(text, level='h2'):
    lbl = QLabel(text)
    lbl.setObjectName(level)
    return lbl


def help_text(text):
    lbl = QLabel(text)
    lbl.setObjectName('help')
    lbl.setWordWrap(True)
    return lbl


def card(margins=18, spacing=14):
    """A rounded panel; returns (frame, its vertical layout)."""
    frame = QFrame()
    frame.setObjectName('card')
    lay = QVBoxLayout(frame)
    lay.setContentsMargins(margins, margins, margins, margins)
    lay.setSpacing(spacing)
    return frame, lay


def dot(tone=''):
    d = QFrame()
    d.setObjectName('dot')
    d.setFixedSize(8, 8)
    theme.set_tone(d, tone)
    return d


class ValueLabel(QWidget):
    """Big number with a smaller unit. setText('1260g') shows '1260' + 'g'.

    Telemetry code keeps formatting values as single strings; this splits the
    trailing unit off so the number reads at a glance.
    """

    def __init__(self, text='--', size=32):
        super().__init__()
        lay = QHBoxLayout(self)
        lay.setContentsMargins(0, 0, 0, 0)
        lay.setSpacing(5)
        self.num = QLabel()
        self.num.setObjectName('bigValue')
        if size != 32:
            self.num.setStyleSheet(f'font-size: {size}px;')
        self.unit = QLabel()
        self.unit.setObjectName('unit')
        lay.addWidget(self.num, 0, Qt.AlignmentFlag.AlignBaseline)
        lay.addWidget(self.unit, 0, Qt.AlignmentFlag.AlignBaseline)
        lay.addStretch(1)
        self._text = ''
        self.setText(text)

    def setText(self, text):
        self._text = str(text)
        m = _VALUE_RE.match(self._text)
        if m:
            self.num.setText(m.group(1))
            self.unit.setText((m.group(2) or '').strip())
        else:
            self.num.setText(self._text)
            self.unit.setText('')

    def text(self):
        return self._text


class Switch(QAbstractButton):
    """Small on/off switch with a caption; the caption is part of the click area.

    Never takes keyboard focus: Space stays STOP and Left/Right stay the throttle nudge.
    """

    TRACK_W, TRACK_H, GAP = 25, 14, 5

    def __init__(self, text, checked=False):
        super().__init__()
        self.setText(text.upper())
        self.setCheckable(True)
        self.setChecked(checked)
        self.setFocusPolicy(Qt.FocusPolicy.NoFocus)
        self.setCursor(Qt.CursorShape.PointingHandCursor)
        self.setSizePolicy(QSizePolicy.Policy.Fixed, QSizePolicy.Policy.Fixed)
        self._font = QFont('Segoe UI')      # painted here: the app stylesheet would override setFont()
        self._font.setPixelSize(10)
        self._font.setWeight(QFont.Weight.DemiBold)

    def sizeHint(self):
        text_w = QFontMetrics(self._font).horizontalAdvance(self.text())
        return QSize(text_w + self.GAP + self.TRACK_W + 4, self.TRACK_H + 1)

    def paintEvent(self, _event):
        p = QPainter(self)
        p.setRenderHint(QPainter.RenderHint.Antialiasing)
        p.setFont(self._font)
        on = self.isChecked()
        p.setPen(QColor(theme.c('accent' if on else 'muted')))
        x = self.width() - self.TRACK_W - 1
        p.drawText(QRectF(0, 0, x - self.GAP, self.height()),
                   Qt.AlignmentFlag.AlignRight | Qt.AlignmentFlag.AlignVCenter, self.text())
        y = (self.height() - self.TRACK_H) / 2
        p.setPen(Qt.PenStyle.NoPen)
        p.setBrush(QColor(theme.c('accent' if on else 'muted')))
        p.drawRoundedRect(QRectF(x, y, self.TRACK_W, self.TRACK_H), self.TRACK_H / 2, self.TRACK_H / 2)
        d = self.TRACK_H - 4
        p.setBrush(QColor(theme.c('panel')))
        p.drawEllipse(QRectF(x + (self.TRACK_W - d - 2 if on else 2), y + 2, d, d))


class MetricCard(QFrame):
    """Live reading: caption, big value with unit, one-line context."""
    clicked = pyqtSignal()        # only while set_clickable(True)

    def __init__(self, title, value, color_key=None, note='', accent=False):
        super().__init__()
        self.setObjectName('metric')
        self.setProperty('accent', 'true' if accent else 'false')
        self.setMinimumHeight(108)
        lay = QVBoxLayout(self)
        lay.setContentsMargins(16, 14, 16, 14)
        lay.setSpacing(8)
        top = QHBoxLayout()
        top.setSpacing(6)
        self.title_lbl = caption(title)
        if accent:
            theme.set_tone(self.title_lbl, 'accent')
        top.addWidget(self.title_lbl)
        top.addStretch(1)
        self.color_key = color_key
        if color_key:
            self.swatch = QFrame()
            self.swatch.setObjectName('swatch')
            self.swatch.setFixedSize(14, 3)
            top.addWidget(self.swatch)
        lay.addLayout(top)
        self.val_lbl = ValueLabel(value)
        lay.addWidget(self.val_lbl)
        self.note_lbl = QLabel(note)
        self.note_lbl.setObjectName('help')
        self.note_lbl.setWordWrap(True)
        self.setMinimumWidth(150)
        self.setSizePolicy(QSizePolicy.Policy.Ignored, QSizePolicy.Policy.Preferred)
        lay.addWidget(self.note_lbl)
        lay.addStretch(1)
        self.top_row = top
        self.clickable = self._pressed = False
        self._title = self.title_lbl.text()
        self._flash_timer = QTimer(self)
        self._flash_timer.setSingleShot(True)
        self._flash_timer.timeout.connect(self._end_flash)
        self.restyle()

    def add_switch(self, switch):
        """Put a switch in the top row, left of the colour swatch."""
        self.top_row.insertWidget(2, switch)

    def set_clickable(self, on, tip=''):
        self.clickable, self._pressed = bool(on), False
        self.setAttribute(Qt.WidgetAttribute.WA_Hover, self.clickable)
        self.setCursor(Qt.CursorShape.PointingHandCursor if on else Qt.CursorShape.ArrowCursor)
        self.setToolTip(tip if on else '')
        self.setProperty('clickable', 'true' if on else 'false')
        theme._repolish(self)

    def flash(self, text, ok=True, ms=1200):
        """Show a short confirmation in place of the title."""
        self.title_lbl.setText(text.upper())
        theme.set_tone(self.title_lbl, 'ok' if ok else 'warn')
        self.setProperty('flash', 'ok' if ok else 'warn')
        theme._repolish(self)
        self._flash_timer.start(ms)

    def _end_flash(self):
        self.title_lbl.setText(self._title)
        theme.set_tone(self.title_lbl, '')
        self.setProperty('flash', '')
        theme._repolish(self)

    def mousePressEvent(self, event):
        if self.clickable and event.button() == Qt.MouseButton.LeftButton:
            self._pressed = True
        else:
            super().mousePressEvent(event)

    def mouseDoubleClickEvent(self, event):
        event.accept()            # a double-click counts once, not twice

    def mouseReleaseEvent(self, event):
        if self._pressed and event.button() == Qt.MouseButton.LeftButton:
            self._pressed = False
            if self.rect().contains(event.position().toPoint()):
                self.clicked.emit()
        else:
            super().mouseReleaseEvent(event)

    def restyle(self):
        if self.color_key:
            self.swatch.setStyleSheet(f'background: {theme.c(self.color_key)}; border-radius: 1px;')


class Segmented(QFrame):
    """Pill-shaped exclusive button group; returns the buttons in order."""
    changed = pyqtSignal(int)

    def __init__(self, labels, current=0):
        super().__init__()
        self.setObjectName('segGroup')
        lay = QHBoxLayout(self)
        lay.setContentsMargins(3, 3, 3, 3)
        lay.setSpacing(2)
        self.group = QButtonGroup(self)
        self.group.setExclusive(True)
        self.buttons = []
        for i, text in enumerate(labels):
            b = QPushButton(text)
            b.setObjectName('seg')
            b.setCheckable(True)
            b.setCursor(Qt.CursorShape.PointingHandCursor)
            self.group.addButton(b, i)
            lay.addWidget(b)
            self.buttons.append(b)
        self.buttons[current].setChecked(True)
        self.group.idClicked.connect(self.changed.emit)

    def index(self):
        return self.group.checkedId()

    def set_index(self, i):
        self.buttons[i].setChecked(True)


class ArmToggle(QPushButton):
    """ESC arm switch: a track with a thumb, plus 'ESC / Disarmed|Arming…|Armed'."""

    LABELS = {'disarmed': 'Disarmed', 'arming': 'Arming…', 'armed': 'Armed'}

    def __init__(self):
        super().__init__()
        self.setObjectName('armToggle')
        self.setCursor(Qt.CursorShape.PointingHandCursor)
        self.setMinimumWidth(150)
        lay = QHBoxLayout(self)
        lay.setContentsMargins(10, 0, 16, 0)
        lay.setSpacing(10)
        self.knob = QFrame()
        self.knob.setObjectName('armKnob')
        self.knob.setFixedSize(36, 20)
        self.thumb = QFrame(self.knob)
        self.thumb.setObjectName('armThumb')
        self.thumb.setFixedSize(16, 16)
        lay.addWidget(self.knob, 0, Qt.AlignmentFlag.AlignVCenter)
        col = QVBoxLayout()
        col.setSpacing(0)
        self.cap = QLabel('ESC')
        self.cap.setStyleSheet('font-size: 10px; font-weight: 600;')
        self.state_lbl = QLabel()
        self.state_lbl.setStyleSheet('font-size: 14px; font-weight: 700;')
        col.addWidget(self.cap)
        col.addWidget(self.state_lbl)
        lay.addLayout(col)
        for w in (self.cap, self.state_lbl, self.knob):
            w.setAttribute(Qt.WidgetAttribute.WA_TransparentForMouseEvents)
        self.set_arm_state('disarmed')

    def set_arm_state(self, state):
        self.arm_state = state
        theme.set_state(self, state)
        theme.set_state(self.knob, state)
        tone = {'armed': 'ok', 'arming': 'warn'}.get(state, 'muted')
        theme.set_tone(self.cap, tone)
        theme.set_tone(self.state_lbl, tone)
        self.state_lbl.setText(self.LABELS[state])
        self.thumb.move(18 if state == 'armed' else (10 if state == 'arming' else 2), 2)
        self.setToolTip({'armed': 'ESC armed. Click to disarm (only at idle).',
                         'arming': 'Mega arming sequence running (about 5 s).',
                         'disarmed': 'Click to arm the ESC through the Mega (about 5 s at 1000 µs).'}[state])


class StepPreview(QWidget):
    """Bars showing the planned PWM steps of a sweep (one bar per hold)."""

    def __init__(self):
        super().__init__()
        self.setMinimumHeight(48)
        self.levels = []
        self.message = 'Check the values above'
        self.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Fixed)

    def set_levels(self, levels, message='Check the values above'):
        self.levels = list(levels)[:200]
        self.message = message
        self.update()

    def paintEvent(self, _event):
        p = QPainter(self)
        p.setRenderHint(QPainter.RenderHint.Antialiasing)
        r = QRectF(self.rect()).adjusted(0.5, 0.5, -0.5, -0.5)
        p.setPen(QColor(theme.c('line')))
        p.setBrush(QColor(theme.c('panel2')))
        p.drawRoundedRect(r, 8, 8)
        if not self.levels:
            p.setPen(QColor(theme.c('muted')))
            p.drawText(r, Qt.AlignmentFlag.AlignCenter, self.message)
            return
        inner = r.adjusted(6, 6, -6, -6)
        n = len(self.levels)
        gap = 3 if n < 60 else 1
        w = max(1.0, (inner.width() - gap * (n - 1)) / n)
        lo, hi = 1000, max(self.levels + [1001])
        color = QColor(theme.c('accent'))
        p.setPen(Qt.PenStyle.NoPen)
        for i, lvl in enumerate(self.levels):
            frac = 0.15 + 0.85 * (lvl - lo) / max(1, hi - lo)
            color.setAlphaF(0.35 + 0.65 * i / max(1, n - 1))
            p.setBrush(color)
            h = inner.height() * frac
            p.drawRoundedRect(QRectF(inner.left() + i * (w + gap), inner.bottom() - h, w, h), 2, 2)


class LimitsDialog(QDialog):
    """Edit the GUI safety limits; 0 switches a limit off."""

    # key, label, minimum, maximum, decimals. The minimum shows 'Off'.
    FIELDS = (('thrust_g', 'Max thrust (g)', 0, 200000, 0),
              ('rpm', 'Max speed (rpm)', 0, 100000, 0),
              ('amps', 'Max current (A)', 0, 1000, 1),
              ('esc_temp', 'Max ESC temperature (°C)', 0, 150, 0),
              ('max_pwm', 'Throttle ceiling (µs)', 1000, 2000, 0))

    def __init__(self, parent, limits, hidden=()):
        super().__init__(parent)
        self.setWindowTitle('Safety limits')
        lay = QVBoxLayout(self)
        lay.setContentsMargins(20, 20, 20, 16)
        lay.setSpacing(14)
        lay.addWidget(help_text(
            'While the motor runs, crossing the thrust, speed or current limit sends STOP (1000 µs and disarm). '
            'Speed uses the optical sensor; current needs the Mauch sensor calibrated (Calibration page) or, '
            'with the APD 120F3, the ESC telemetry. ESC temperature (APD 120F3 only) comes from the ESC '
            'telemetry. '
            'The throttle ceiling caps every command this program sends (the Mega itself stops at 2000 µs). '
            'Set a value to its lowest to switch it off. Use the max-thrust limit for the verified capacity '
            'of the stand; it is required for the target-thrust test. These checks run on this PC: '
            'they do not replace a physical power cut-off.'))
        form = QFormLayout()
        form.setSpacing(10)
        self.boxes = {}
        self.kept = {}                  # limits not shown for this setup keep their saved value
        for key, label, lo, hi, dec in self.FIELDS:
            if key in hidden:
                self.kept[key] = float(limits.get(key, 0) or 0)
                continue
            box = QDoubleSpinBox()
            box.setRange(lo, hi)
            box.setDecimals(dec)
            box.setSpecialValueText('Off')
            box.setValue(float(limits.get(key, 0) or 0))
            form.addRow(label, box)
            self.boxes[key] = box
        lay.addLayout(form)
        buttons = QDialogButtonBox(QDialogButtonBox.StandardButton.Save | QDialogButtonBox.StandardButton.Cancel)
        buttons.accepted.connect(self.accept)
        buttons.rejected.connect(self.reject)
        lay.addWidget(buttons)

    def values(self):
        return dict(self.kept, **{k: b.value() for k, b in self.boxes.items()})
