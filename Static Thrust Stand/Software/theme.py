"""Visual theme for the Pushpak static thrust stand GUI (shared look with the dynamic stand).

Purely presentational: two palettes (dark / light), one application-wide Qt
stylesheet built from the active palette, and small helpers that switch a
widget between named looks. Nothing here touches acquisition, control or
logging logic.
"""
import pyqtgraph as pg
from PyQt6.QtGui import QColor

PALETTES = {
    'dark': {
        'bg': '#0A0C0F', 'panel': '#12161B', 'panel2': '#191E24', 'line': '#262D35',
        'grid': '#232A32', 'text': '#E8ECF0', 'muted': '#9AA5B1',
        'accent': '#5AA6FF', 'accentInk': '#061220', 'accentSoft': '#0F1E30', 'accentLine': '#1D3A5C',
        'ok': '#3CCB83', 'warn': '#F2A93B', 'danger': '#FF6B70', 'dangerSoft': '#2A1214',
        'dangerRing': '#4A1A1E',
        # live channels
        'thrust': '#5AA6FF', 'current': '#F2A93B', 'rpm': '#B79BFF', 'torque': '#2BC7B4',
        'voltage': '#F078A8', 'pwm': '#C7CED6', 'airspeed': '#A6D45A', 'compare': '#7D8894',
        # static-stand channel names
        'rpm2': '#2BC7B4', 'volts': '#F078A8', 'amps': '#F2A93B', 'watts': '#A6D45A',
        'esc_temp': '#FF8A5B',
    },
    'light': {
        'bg': '#EDEFF1', 'panel': '#FFFFFF', 'panel2': '#F5F6F8', 'line': '#D8DDE2',
        'grid': '#E3E7EB', 'text': '#12161B', 'muted': '#56626E',
        'accent': '#0B63CE', 'accentInk': '#FFFFFF', 'accentSoft': '#EAF2FC', 'accentLine': '#B9D3F3',
        'ok': '#167A47', 'warn': '#A35A00', 'danger': '#C4262E', 'dangerSoft': '#FCEBEC',
        'dangerRing': '#F6C9CB',
        'thrust': '#0B63CE', 'current': '#C25E00', 'rpm': '#7A3FE0', 'torque': '#0E7C72',
        'voltage': '#B02A62', 'pwm': '#3D4651', 'airspeed': '#4F7A12', 'compare': '#8A96A3',
        'rpm2': '#0E7C72', 'volts': '#B02A62', 'amps': '#C25E00', 'watts': '#4F7A12',
        'esc_temp': '#C2410C',
    },
}
STOP_RED = '#C4262E'   # the STOP button keeps one colour in both themes
SIX_AXIS_KEYS = ('thrust', 'current', 'rpm', 'torque', 'voltage', 'airspeed')  # Fx..Mz colours

SANS = "'Segoe UI Variable Text', 'Segoe UI', 'Inter', sans-serif"
MONO = "'Cascadia Mono', 'JetBrains Mono', Consolas, monospace"

# pyqtgraph can divide by zero while choosing axis ticks for a degenerate data
# range (seen on the bench as repeated ZeroDivisionError in AxisItem.tickValues).
# Drawing an axis without ticks for that frame is harmless; an error is not.
_pg_tick_values = pg.AxisItem.tickValues


def _safe_tick_values(self, minVal, maxVal, size):
    try:
        return _pg_tick_values(self, minVal, maxVal, size)
    except ZeroDivisionError:
        return []


pg.AxisItem.tickValues = _safe_tick_values

mode = 'dark'
P = dict(PALETTES[mode])
_plots = []   # (PlotWidget, kind) restyled on every theme change


def set_mode(new_mode):
    global mode
    mode = new_mode if new_mode in PALETTES else 'dark'
    P.clear()
    P.update(PALETTES[mode])
    for plot, kind in list(_plots):
        try:
            _apply_plot(plot, kind)
        except RuntimeError:          # widget already deleted
            _plots.remove((plot, kind))


def c(key):
    return P[key]


def _repolish(widget):
    st = widget.style()
    st.unpolish(widget)
    st.polish(widget)


def set_role(widget, role):
    """Button variant from the stylesheet: primary, danger, ghost, stop…"""
    widget.setProperty('role', role)
    _repolish(widget)


def set_tone(widget, tone):
    """Text colour of a label: ok, warn, bad, muted, accent or '' (normal)."""
    widget.setProperty('tone', tone)
    _repolish(widget)


def set_state(widget, state):
    widget.setProperty('state', state)
    _repolish(widget)


def style_plot(plot, kind='chart'):
    """Register a pyqtgraph PlotWidget so it follows the theme.

    kind 'spark': borderless live-channel strip without axes;
    kind 'chart': full plot with axes for the analysis pages.
    """
    _plots.append((plot, kind))
    _apply_plot(plot, kind)


def _apply_plot(plot, kind):
    plot.setBackground(P['panel2'])
    item = plot.getPlotItem()
    for side in ('left', 'bottom'):
        axis = plot.getAxis(side)
        axis.setPen(pg.mkPen(P['line']))
        axis.setTextPen(pg.mkPen(P['muted']))
        if kind == 'spark':
            axis.setStyle(showValues=False, tickLength=0)
            axis.setPen(pg.mkPen(QColor(0, 0, 0, 0)))
    if kind == 'spark':
        plot.getAxis('left').setWidth(1)
        plot.getAxis('bottom').setHeight(1)
        item.setContentsMargins(0, 4, 0, 4)
    plot.showGrid(x=kind != 'spark', y=True, alpha=0.35 if mode == 'dark' else 0.25)
    if kind == 'spark':
        plot.getAxis('left').setTickSpacing()  # automatic, few lines
        plot.getAxis('left').setStyle(maxTickLevel=0)
    title = item.titleLabel.text if item.titleLabel is not None else ''
    if title:
        plot.setTitle(title, color=P['muted'], size='10pt')
    legend = item.legend
    if legend is not None:
        legend.setLabelTextColor(P['text'])


def stylesheet():
    p = P
    return f"""
* {{ outline: 0; }}
QWidget {{ background: transparent; color: {p['text']}; font-family: {SANS}; font-size: 13px; }}
QMainWindow, QDialog, QMessageBox, QInputDialog, QFileDialog {{ background: {p['bg']}; }}
QLabel {{ background: transparent; }}
QToolTip {{ background: {p['panel2']}; color: {p['text']}; border: 1px solid {p['line']}; padding: 5px 8px; }}

QLabel[tone="ok"] {{ color: {p['ok']}; }}
QLabel[tone="warn"] {{ color: {p['warn']}; }}
QLabel[tone="bad"] {{ color: {p['danger']}; }}
QLabel[tone="muted"] {{ color: {p['muted']}; }}
QLabel[tone="accent"] {{ color: {p['accent']}; }}
QLabel#cap {{ color: {p['muted']}; font-size: 11px; font-weight: 600; }}
QLabel#help {{ color: {p['muted']}; font-size: 12px; }}
QLabel#h1 {{ font-size: 24px; font-weight: 700; }}
QLabel#h2 {{ font-size: 15px; font-weight: 600; }}
QLabel#sub {{ color: {p['muted']}; font-size: 13px; }}
QLabel#mono, QLabel#readout {{ font-family: {MONO}; }}
QLabel#readout {{ font-size: 17px; font-weight: 600; }}
QLabel#bigValue {{ font-family: {MONO}; font-size: 32px; font-weight: 600; }}
QLabel#unit {{ font-family: {MONO}; font-size: 14px; color: {p['muted']}; }}
QLabel#console {{ background: {p['panel2']}; border: 1px solid {p['line']}; border-radius: 8px;
    padding: 10px; font-family: {MONO}; color: {p['ok']}; }}
QLabel#console[tone="warn"] {{ color: {p['warn']}; }}
QLabel#callout {{ background: {p['panel2']}; border: 1px solid {p['line']}; border-radius: 10px;
    padding: 12px; color: {p['muted']}; font-size: 13px; }}

/* structure */
QFrame#navRail {{ background: {p['panel']}; border-right: 1px solid {p['line']}; }}
QFrame#card, QFrame#metric {{ background: {p['panel']}; border: 1px solid {p['line']}; border-radius: 12px; }}
QFrame#metric[accent="true"] {{ background: {p['accentSoft']}; border-color: {p['accentLine']}; }}
QFrame#metric[clickable="true"]:hover {{ border-color: {p['accent']}; }}
QFrame#metric[flash="ok"] {{ border-color: {p['ok']}; }}
QFrame#metric[flash="warn"] {{ border-color: {p['warn']}; }}
QFrame#inset {{ background: {p['panel2']}; border: 1px solid {p['line']}; border-radius: 10px; }}
QFrame#banner {{ border-radius: 10px; border: 1px solid {p['line']}; background: {p['panel']}; }}
QFrame#banner[tone="bad"] {{ background: {p['dangerSoft']}; border-color: {p['danger']}; }}
QFrame#banner[tone="warn"] {{ border-color: {p['warn']}; }}
QFrame#footer {{ border-top: 1px solid {p['line']}; }}
QFrame#footer QLabel {{ color: {p['muted']}; font-family: {MONO}; font-size: 11px; }}
QFrame#footer QLabel[tone="ok"] {{ color: {p['ok']}; }}
QFrame#footer QLabel[tone="warn"] {{ color: {p['warn']}; }}
QFrame#footer QLabel[tone="bad"] {{ color: {p['danger']}; }}
QFrame#dot {{ border-radius: 4px; background: {p['line']}; }}
QFrame#dot[tone="ok"] {{ background: {p['ok']}; }}
QFrame#dot[tone="warn"] {{ background: {p['warn']}; }}
QFrame#dot[tone="bad"] {{ background: {p['danger']}; }}
QFrame#swatch {{ border-radius: 1px; }}

/* inputs */
QLineEdit, QComboBox, QSpinBox, QDoubleSpinBox {{
    background: {p['panel2']}; color: {p['text']}; border: 1px solid {p['line']}; border-radius: 8px;
    padding: 0 10px; min-height: 36px; font-family: {MONO}; font-size: 13px;
    selection-background-color: {p['accent']}; selection-color: {p['accentInk']};
}}
QLineEdit:focus, QComboBox:focus, QSpinBox:focus, QDoubleSpinBox:focus {{ border: 2px solid {p['accent']}; }}
QLineEdit:disabled, QComboBox:disabled, QSpinBox:disabled, QDoubleSpinBox:disabled {{ color: {p['muted']}; }}
QLineEdit#bigTarget {{ font-size: 44px; font-weight: 600; min-height: 56px; padding: 0 4px;
    background: transparent; border: 1px solid transparent; }}
QLineEdit#bigTarget:hover {{ border-color: {p['line']}; }}
QLineEdit#bigTarget:focus {{ border: 2px solid {p['accent']}; }}
QComboBox::drop-down {{ border: 0; width: 24px; }}
QComboBox::down-arrow {{ image: none; border-left: 4px solid transparent; border-right: 4px solid transparent;
    border-top: 5px solid {p['muted']}; margin-right: 10px; }}
QComboBox QAbstractItemView {{ background: {p['panel']}; color: {p['text']}; border: 1px solid {p['line']};
    selection-background-color: {p['accentSoft']}; selection-color: {p['text']}; outline: 0; }}
QSpinBox::up-button, QSpinBox::down-button, QDoubleSpinBox::up-button, QDoubleSpinBox::down-button {{
    width: 18px; border: 0; background: transparent; }}

QSlider::groove:horizontal {{ height: 6px; border-radius: 3px; background: {p['line']}; }}
QSlider::sub-page:horizontal {{ height: 6px; border-radius: 3px; background: {p['accent']}; }}
QSlider::handle:horizontal {{ width: 20px; height: 20px; margin: -8px 0; border-radius: 10px;
    background: {p['panel']}; border: 2px solid {p['accent']}; }}
QSlider::handle:horizontal:disabled {{ border-color: {p['muted']}; }}
QSlider::sub-page:horizontal:disabled {{ background: {p['muted']}; }}

QCheckBox, QRadioButton {{ spacing: 8px; background: transparent; }}
QCheckBox::indicator, QRadioButton::indicator {{ width: 16px; height: 16px; border: 1px solid {p['muted']};
    background: {p['panel2']}; border-radius: 4px; }}
QRadioButton::indicator {{ border-radius: 8px; }}
QCheckBox::indicator:checked {{ background: {p['accent']}; border-color: {p['accent']}; }}
QRadioButton::indicator:checked {{ border: 5px solid {p['accent']}; }}

/* buttons */
QPushButton {{ background: {p['panel2']}; color: {p['text']}; border: 1px solid {p['line']}; border-radius: 8px;
    padding: 0 14px; min-height: 36px; font-weight: 600; font-size: 13px; }}
QPushButton:hover {{ border-color: {p['muted']}; }}
QPushButton:pressed {{ background: {p['line']}; }}
QPushButton:disabled {{ color: {p['muted']}; background: {p['panel']}; border-color: {p['line']}; }}
QPushButton:focus {{ border: 2px solid {p['accent']}; }}
QPushButton[role="primary"] {{ background: {p['accent']}; border-color: {p['accent']}; color: {p['accentInk']}; }}
QPushButton[role="primary"]:disabled {{ background: {p['panel2']}; border-color: {p['line']}; color: {p['muted']}; }}
QPushButton[role="danger"] {{ background: transparent; border-color: {p['danger']}; color: {p['danger']}; }}
QPushButton[role="warn"] {{ background: transparent; border-color: {p['warn']}; color: {p['warn']}; }}
QPushButton[role="ok"] {{ background: transparent; border-color: {p['ok']}; color: {p['ok']}; }}
QPushButton[role="ghost"] {{ background: transparent; }}
QPushButton[role="link"] {{ background: transparent; border: 0; color: {p['accent']}; padding: 0 4px; min-height: 24px; }}
QPushButton#stop {{ background: {STOP_RED}; color: #FFFFFF; border: 3px solid {p['dangerRing']}; border-radius: 10px;
    min-height: 42px; padding: 0 22px; font-size: 15px; font-weight: 800; }}
QPushButton#stop:hover {{ background: #D7313A; }}
QPushButton#stop:pressed {{ background: #9E1C23; }}
QPushButton#nav {{ background: transparent; border: 0; border-radius: 8px; color: {p['muted']}; text-align: left;
    padding: 0 12px; min-height: 42px; font-weight: 500; font-size: 14px; }}
QPushButton#nav:hover {{ color: {p['text']}; background: {p['panel2']}; }}
QPushButton#nav:checked {{ background: {p['accentSoft']}; color: {p['accent']}; font-weight: 600; }}
QPushButton#seg {{ background: transparent; border: 0; border-radius: 6px; color: {p['muted']};
    min-height: 30px; padding: 0 12px; font-size: 12px; }}
QPushButton#seg:checked {{ background: {p['panel']}; color: {p['text']}; border: 1px solid {p['line']}; }}
QFrame#segGroup {{ background: {p['panel2']}; border: 1px solid {p['line']}; border-radius: 8px; }}
QPushButton#chip {{ border-radius: 15px; min-height: 30px; padding: 0 12px; font-size: 12px; color: {p['muted']};
    background: transparent; }}
QPushButton#chip:checked {{ background: {p['panel2']}; color: {p['text']}; }}
QPushButton#armToggle {{ background: {p['panel']}; border: 1px solid {p['line']}; border-radius: 10px;
    min-height: 46px; padding: 0 16px 0 10px; color: {p['muted']}; }}
QPushButton#armToggle[state="armed"] {{ border-color: {p['ok']}; color: {p['ok']}; }}
QPushButton#armToggle[state="arming"] {{ border-color: {p['warn']}; color: {p['warn']}; }}
QFrame#armKnob {{ background: {p['line']}; border-radius: 10px; }}
QFrame#armKnob[state="armed"] {{ background: {p['ok']}; }}
QFrame#armKnob[state="arming"] {{ background: {p['warn']}; }}
QFrame#armThumb {{ background: #FFFFFF; border-radius: 8px; }}

/* data */
QProgressBar {{ background: {p['panel2']}; border: 1px solid {p['line']}; border-radius: 4px; max-height: 8px; }}
QProgressBar::chunk {{ border-radius: 3px; background: {p['ok']}; }}
QProgressBar[tone="warn"]::chunk {{ background: {p['warn']}; }}
QProgressBar[tone="bad"]::chunk {{ background: {p['danger']}; }}
QProgressBar[tone="off"]::chunk {{ background: {p['line']}; }}
QTableWidget {{ background: {p['panel']}; alternate-background-color: {p['panel2']}; border: 1px solid {p['line']};
    border-radius: 10px; gridline-color: {p['line']}; font-family: {MONO}; font-size: 13px;
    selection-background-color: {p['accentSoft']}; selection-color: {p['text']}; }}
QHeaderView::section {{ background: {p['panel2']}; color: {p['muted']}; border: 0; border-bottom: 1px solid {p['line']};
    padding: 8px 10px; font-size: 11px; font-weight: 600; }}
QTableCornerButton::section {{ background: {p['panel2']}; border: 0; }}
QTextEdit {{ background: {p['panel']}; color: {p['text']}; border: 1px solid {p['line']}; border-radius: 10px;
    font-family: {MONO}; font-size: 12px; padding: 6px; }}
QGroupBox {{ background: {p['panel']}; border: 1px solid {p['line']}; border-radius: 12px; margin-top: 12px;
    padding: 18px 12px 12px 12px; font-weight: 600; }}
QGroupBox::title {{ subcontrol-origin: margin; left: 14px; padding: 0 6px; color: {p['text']}; background: {p['bg']}; }}
QTabWidget::pane {{ border: 0; }}
QScrollArea {{ border: 0; background: transparent; }}
QScrollBar:vertical {{ background: transparent; width: 10px; margin: 2px; }}
QScrollBar:horizontal {{ background: transparent; height: 10px; margin: 2px; }}
QScrollBar::handle:vertical, QScrollBar::handle:horizontal {{ background: {p['line']}; border-radius: 4px;
    min-height: 28px; min-width: 28px; }}
QScrollBar::handle:hover {{ background: {p['muted']}; }}
QScrollBar::add-line, QScrollBar::sub-line {{ width: 0; height: 0; }}
QScrollBar::add-page, QScrollBar::sub-page {{ background: transparent; }}
"""
