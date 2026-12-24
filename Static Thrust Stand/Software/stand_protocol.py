r"""Serial protocol of the static thrust stand: one Arduino Mega 2560, 115200 baud, text lines.

Everything the GUI knows about the firmware lives here, so a firmware change
means editing this file only. Matches ..\Firmware\Static_Stand_Mega_Combined (V18).
The earlier two-board firmware (Static_Stand_Nano + Static_Stand_Mega V16) needs the
backup program in ..\Backup\Two-Board App V16.

The Mega does everything: ESC signal on D11 (Timer1), HX711 load cell on D24/D22,
E18-D80NK optical RPM sensor on D20, Hobbywing back-EMF RPM sensor on D2, Mauch
current / voltage sensor on A0 / A1.

  sends   DATA,<ms>,<raw>,<kg>,<N>,<rpm_opt>,<ppr>    calibrated thrust sample (fresh HX711 reading)
          RAW,<ms>,<raw>,<rpm_opt>                     load cell not calibrated yet
          AUX,<ms>,<rpm_opt>,<rpm_bemf>,<V>,<A>,<W>,<vcc>   every report tick
          MOTOR,<ms>,<DISARMED|ARMING|ARMED_IDLE|MANUAL>,<pwm_us>,<freq_hz>   every 100 ms
          INFO,STATIC_STAND_MEGA_V18                   start-up and reply to ID
          STATUS,BOOT_ESC_SIGNAL_OFF_UNTIL_ARM         start-up (the board tares itself now)
          STATE,TARING|CALIBRATING|UNCALIBRATED|HX711_READY|PWR_UNCALIBRATED
          STATUS,<text>   STOPPED,<reason>   ERR,<reason>
          ACK,TARE  ACK,CALG,<f>  ACK,PPR,<n>  ACK,PPR2,<n>  ACK,RATE,<hz>
          ACK,VMULT,<x>  ACK,AMPV,<x>  ACK,AOFS,<V>  ACK,IZERO,<V>
          CAL,<f>|UNCALIBRATED  PPR,<n>  PPR2,<n>  RATE,<hz>  PWRCAL,<vmult>,<ampv>,<aofs>
  accepts HB (needed every < 750 ms while armed)  ARM (5 s)  ESCARM (10 s)  STOP / DISARM
          RUNPWM,<1000-2000>  FREQ,<50-400> (disarmed)  REINIT  ID  GETMOTOR
          TARE  CALG,<grams>  FACTOR,<counts/kg>  GETCAL  PPR,<n>  GETPPR  PPR2,<n>  GETPPR2  RATE,<1|2|5|10|20>  GETRATE
          VMULT,<x>  AMPV,<x>  AOFS,<V>  IZERO (disarmed)  GETPWR

APD 120F3 build (..\Firmware\Static_Stand_Mega_APD_Telemetry, INFO,STATIC_STAND_MEGA_APD_V1): the Mega drives
the ESC with DShot300 and reads the ESC's own telemetry, so there is no Mauch or Hobbywing sensor. It sends
the same lines as V18, with these differences:
  AUX     rpm_bemf is the ESC's eRPM / PPR2, and V / A / W come from the ESC (0 while no fresh telemetry)
  TLM,<ms>,<temp_C>,<mAh>,<eRPM>,<age_ms|-1>,<frames_ok>,<crc_bad>,<missed>,<dshot|OFF>   every report tick
  STATUS,TLM_OK / STATUS,TLM_LOST   telemetry started / stopped while the ESC signal is on
  MOTOR   freq_hz is only the last FREQ value (DShot sends 1000 frames/s whatever it is)
  VMULT / AMPV / AOFS / IZERO / GETPWR -> ERR,NOT_USED_APD_BUILD; no PWRCAL, no STATE,PWR_UNCALIBRATED
The GUI's "ESC type" setting says which of the two builds the stand should be running.
"""
import math

BAUD = 115200

# ESC limits (firmware constants ESC_MIN_US / ESC_MAX_US / FREQ_MIN / FREQ_MAX)
PWM_MIN = 1000
PWM_MAX = 2000
FREQ_MIN, FREQ_MAX = 50, 400
MEGA_STATES = ('DISARMED', 'ARMING', 'ARMED_IDLE', 'MANUAL')
MEGA_HEARTBEAT_S = 0.25       # firmware needs one within 750 ms of RUNPWM / ARM
MEGA_STALE_S = 0.75           # MOTOR reports come every 100 ms
NANO_RATES = (1, 2, 5, 10, 20)   # thrust / AUX report rates (lines per second)
PPR_MIN, PPR_MAX = 1, 1000
VMULT_MIN, VMULT_MAX = 0.001, 1000.0
AMPV_MIN, AMPV_MAX = 0.001, 10000.0
AOFS_MIN, AOFS_MAX = 0.0, 5.0

STAND_ID_PREFIX = 'INFO,STATIC_STAND_MEGA'
APD_ID_PREFIX = 'INFO,STATIC_STAND_MEGA_APD'    # APD 120F3 DShot + telemetry build
BOOT_STATUS = 'BOOT_ESC_SIGNAL_OFF_UNTIL_ARM'
OLD_MEGA_ID_PREFIX = 'INFO,MEGA_ESC'           # two-board Mega firmware (V15 / V16)
OLD_NANO_ID_PREFIX = 'INFO,NANO_THRUST_RPM'    # two-board Nano firmware
GRAMS_PER_NEWTON = 1000.0 / 9.80665

SETTINGS_QUERIES = ('GETCAL', 'GETPPR', 'GETPPR2', 'GETRATE', 'GETPWR')
APD_SETTINGS_QUERIES = ('GETCAL', 'GETPPR', 'GETPPR2', 'GETRATE')

# ESC type: which stand build the GUI expects.
ESC_OTHER, ESC_APD = 'other', 'apd'
ESC_TYPES = (ESC_OTHER, ESC_APD)
ESC_TYPE_NAMES = {ESC_OTHER: 'Other ESC · PWM, Mauch + Hobbywing sensors',
                  ESC_APD: 'APD 120F3 · DShot300 + ESC telemetry'}
ESC_TYPE_FIRMWARE = {ESC_OTHER: 'Static_Stand_Mega_Combined', ESC_APD: 'Static_Stand_Mega_APD_Telemetry'}
TLM_STALE_MS = 500           # firmware TLM_STALE_MS: older telemetry reads as 0

# Which handler a line belongs to.
MEASURE_HEADS = ('DATA', 'RAW', 'AUX', 'TLM', 'STATE', 'CAL', 'PPR', 'PPR2', 'RATE', 'PWRCAL')
MOTOR_HEADS = ('MOTOR', 'STOPPED', 'STATUS')
POWER_ACKS = ('VMULT', 'AMPV', 'AOFS', 'IZERO')


def _num(text, cast=float):
    value = cast(text)
    if isinstance(value, float) and not math.isfinite(value):
        raise ValueError('non-finite')
    return value


def parse_nano(line):
    """One measurement line (thrust, RPM, power, settings) -> dict with 'kind'. Never raises;
    malformed data -> kind 'bad'. (Named after the old Nano, which sent the same thrust lines.)"""
    line = (line or '').strip()
    p = line.split(',')
    head = p[0]
    try:
        if head == 'DATA':
            if len(p) != 7:
                return {'kind': 'bad', 'line': line}
            kg = _num(p[3])
            return {'kind': 'data', 'ms': _num(p[1], int), 'raw': _num(p[2], int), 'kg': kg,
                    'thrust_g': kg * 1000.0, 'thrust_n': _num(p[4]), 'rpm': _num(p[5]),
                    'ppr': _num(p[6], int), 'calibrated': True}
        if head == 'RAW':
            if len(p) != 4:
                return {'kind': 'bad', 'line': line}
            return {'kind': 'data', 'ms': _num(p[1], int), 'raw': _num(p[2], int), 'kg': float('nan'),
                    'thrust_g': float('nan'), 'thrust_n': float('nan'), 'rpm': _num(p[3]),
                    'ppr': None, 'calibrated': False}
        if head == 'AUX':
            if len(p) != 8:
                return {'kind': 'bad', 'line': line}
            return {'kind': 'aux', 'ms': _num(p[1], int), 'rpm': _num(p[2]), 'rpm2': _num(p[3]),
                    'volts': _num(p[4]), 'amps': _num(p[5]), 'watts': _num(p[6]), 'vcc': _num(p[7])}
        if head == 'TLM':
            if len(p) != 10:
                return {'kind': 'bad', 'line': line}
            age = _num(p[5], int)
            dshot = None if p[9] == 'OFF' else _num(p[9], int)
            return {'kind': 'tlm', 'ms': _num(p[1], int), 'temp_c': _num(p[2], int), 'mah': _num(p[3], int),
                    'erpm': _num(p[4], int), 'age_ms': age if age >= 0 else None, 'ok': _num(p[6], int),
                    'crc_bad': _num(p[7], int), 'missed': _num(p[8], int), 'dshot': dshot}
        if head == 'PWRCAL':
            if len(p) != 4:
                return {'kind': 'bad', 'line': line}
            return {'kind': 'pwrcal', 'vmult': _num(p[1]), 'ampv': _num(p[2]), 'aofs': _num(p[3])}
    except (ValueError, IndexError):
        return {'kind': 'bad', 'line': line}
    if head == 'INFO':
        return {'kind': 'info', 'id': line[5:], 'is_nano': line.startswith(OLD_NANO_ID_PREFIX)}
    if head == 'STATE' and len(p) > 1:
        return {'kind': 'state', 'state': p[1]}
    if head == 'ACK' and len(p) > 1:
        return {'kind': 'ack', 'what': p[1], 'value': p[2] if len(p) > 2 else ''}
    if head in ('CAL', 'PPR', 'PPR2', 'RATE') and len(p) > 1:
        return {'kind': head.lower(), 'value': p[1]}
    if head == 'ERR':
        return {'kind': 'err', 'reason': ','.join(p[1:])}
    return {'kind': 'other', 'line': line}


def parse_mega(line):
    """One ESC line -> dict with 'kind'. Never raises."""
    line = (line or '').strip()
    p = line.split(',')
    head = p[0]
    if head == 'MOTOR':
        try:
            if len(p) != 5:
                raise ValueError
            state, pwm, freq = p[2], _num(p[3], int), _num(p[4], int)
            if state not in MEGA_STATES or not PWM_MIN <= pwm <= PWM_MAX or not FREQ_MIN <= freq <= FREQ_MAX:
                raise ValueError
            return {'kind': 'motor', 'ms': _num(p[1], int), 'state': state, 'pwm': pwm, 'freq': freq}
        except (ValueError, IndexError):
            return {'kind': 'bad', 'line': line}
    if head == 'INFO':
        return {'kind': 'info', 'id': line[5:], 'is_mega': line.startswith(STAND_ID_PREFIX),
                'supported': line.startswith(STAND_ID_PREFIX), 'problem': firmware_problem(line)}
    if head == 'STATUS':
        return {'kind': 'status', 'text': ','.join(p[1:])}
    if head == 'STOPPED':
        return {'kind': 'stopped', 'reason': ','.join(p[1:])}
    if head == 'ERR':
        return {'kind': 'err', 'reason': ','.join(p[1:])}
    return {'kind': 'other', 'line': line}


def firmware_problem(info_line):
    """Why an INFO line is not the supported stand firmware ('' when it is)."""
    line = (info_line or '').strip()
    if line.startswith(STAND_ID_PREFIX):
        return ''
    if line.startswith(OLD_MEGA_ID_PREFIX):
        return ('two-board Mega firmware: upload Firmware\\Static_Stand_Mega_Combined '
                '(or use the two-board backup program)')
    if line.startswith(OLD_NANO_ID_PREFIX):
        return 'this port is the old Arduino Nano: connect the Mega with Static_Stand_Mega_Combined'
    return f'unknown firmware ({line[5:] or line}): upload Firmware\\Static_Stand_Mega_Combined'


def firmware_esc_type(firmware_id):
    """'apd' for the APD telemetry build, 'other' for the PWM build. firmware_id with or without 'INFO,'."""
    text = (firmware_id or '').strip()
    if not text.startswith('INFO,'):
        text = 'INFO,' + text
    return ESC_APD if text.startswith(APD_ID_PREFIX) else ESC_OTHER


def hx711_pins(firmware_id):
    """HX711 pins the running firmware reads. V17 used D4 / D5; V18 and the APD build share D24 / D22."""
    if (firmware_id or '').strip().endswith('STATIC_STAND_MEGA_V17'):
        return 'DT D4, SCK D5'
    return 'DT D24, SCK D22'


def esc_type_problem(esc_type, firmware_id):
    """Why the running firmware does not suit the chosen ESC type ('' when it does)."""
    if not firmware_id:
        return ''
    running = firmware_esc_type(firmware_id)
    if running == esc_type:
        return ''
    if esc_type == ESC_APD:
        return ('ESC type is APD 120F3, but the Mega runs the PWM firmware (no DShot, no ESC telemetry). '
                f'Upload Firmware\\{ESC_TYPE_FIRMWARE[ESC_APD]}, or set ESC type to Other ESC on the '
                'Hardware page.')
    return ('ESC type is Other ESC, but the Mega runs the APD 120F3 DShot firmware. '
            f'Upload Firmware\\{ESC_TYPE_FIRMWARE[ESC_OTHER]}, or set ESC type to APD 120F3 on the '
            'Hardware page.')


def settings_queries(firmware_id):
    """The settings to ask the running firmware for."""
    return APD_SETTINGS_QUERIES if firmware_esc_type(firmware_id) == ESC_APD else SETTINGS_QUERIES


def route(line):
    """Which part of the GUI handles a line: 'id', 'motor', 'measure', 'power' or 'other'."""
    line = (line or '').strip()
    p = line.split(',')
    head = p[0]
    if head == 'INFO':
        return 'id'
    if head in MOTOR_HEADS:
        return 'motor'
    if head in MEASURE_HEADS:
        return 'measure'
    if head == 'ACK':
        return 'power' if len(p) > 1 and p[1] in POWER_ACKS else 'measure'
    if head == 'ERR':
        reason = ','.join(p[1:])
        if reason in MEGA_ERRORS:
            return 'motor'
        if reason in POWER_ERRORS or reason in APD_ERRORS:
            return 'power'
        if reason in NANO_ERRORS:
            return 'measure'
    return 'other'


def mega_max_pwm(firmware_id):
    """Highest RUNPWM the firmware accepts."""
    return PWM_MAX


# --- commands -----------------------------------------------------------------
def cmd_runpwm(us):
    us = int(round(us))
    if not PWM_MIN <= us <= PWM_MAX:
        raise ValueError(f'PWM must be {PWM_MIN}-{PWM_MAX} us')
    return f'RUNPWM,{us}'


def cmd_freq(hz):
    hz = int(hz)
    if not FREQ_MIN <= hz <= FREQ_MAX:
        raise ValueError(f'Frequency must be {FREQ_MIN}-{FREQ_MAX} Hz')
    return f'FREQ,{hz}'


def cmd_calibrate(grams):
    grams = float(grams)
    if not (math.isfinite(grams) and 0 < grams <= 1_000_000):
        raise ValueError('Known mass must be above 0 g')
    return f'CALG,{grams:g}'


def cmd_factor(counts_per_kg):
    f = float(counts_per_kg)
    if not (math.isfinite(f) and 1.0 <= abs(f) <= 1e9):
        raise ValueError('Factor must be a number between 1 and 1e9 counts/kg (negative allowed)')
    return f'FACTOR,{f:.6g}'


def cmd_ppr(n):
    n = int(n)
    if not PPR_MIN <= n <= PPR_MAX:
        raise ValueError(f'Pulses per revolution must be {PPR_MIN}-{PPR_MAX}')
    return f'PPR,{n}'


def cmd_ppr2(n):
    n = int(n)
    if not PPR_MIN <= n <= PPR_MAX:
        raise ValueError(f'Pole pairs must be {PPR_MIN}-{PPR_MAX}')
    return f'PPR2,{n}'


def cmd_rate(hz):
    hz = int(hz)
    if hz not in NANO_RATES:
        raise ValueError('Report rate must be 1, 2, 5, 10 or 20 Hz')
    return f'RATE,{hz}'


def _cmd_float(name, value, lo, hi, what):
    value = float(value)
    if not (math.isfinite(value) and lo <= value <= hi):
        raise ValueError(f'{what} must be {lo:g}-{hi:g}')
    return f'{name},{value:.6g}'


def cmd_vmult(value):
    return _cmd_float('VMULT', value, VMULT_MIN, VMULT_MAX, 'Voltage scale (V per pin volt)')


def cmd_ampv(value):
    return _cmd_float('AMPV', value, AMPV_MIN, AMPV_MAX, 'Current scale (A per pin volt)')


def cmd_aofs(value):
    return _cmd_float('AOFS', value, AOFS_MIN, AOFS_MAX, 'Current offset (pin volts at 0 A)')


NANO_ERRORS = {
    'HX711_NOT_READY': 'the HX711 is not sending samples (check its DT / SCK wiring and 5 V)',
    'HX711_TIMEOUT_DURING_TARE_OR_CAL': 'the HX711 stopped during tare/calibration',
    'CALIBRATION_SIGNAL_TOO_SMALL': 'the weight made too small a change (use a heavier mass, check wiring)',
    'INVALID_MASS_GRAMS': 'the mass was not valid',
    'INVALID_FACTOR': 'the factor was not valid (1 to 1e9 counts/kg, negative allowed)',
    'BUSY': 'still taring, calibrating or zeroing',
    'INVALID_PPR': 'pulses per revolution must be 1-1000',
    'INVALID_RATE': 'rate must be 1, 2, 5, 10 or 20 Hz',
}
MEGA_ERRORS = {
    'DISARM_FIRST': 'disarm first',
    'HEARTBEAT_REQUIRED': 'no heartbeat from this PC yet (wait a second and retry)',
    'ARM_FIRST': 'arm the ESC first',
    'INVALID_FREQ': f'frequency must be {FREQ_MIN}-{FREQ_MAX} Hz',
}
POWER_ERRORS = {
    'INVALID_VMULT': f'voltage scale must be {VMULT_MIN:g}-{VMULT_MAX:g}',
    'INVALID_AMPV': f'current scale must be {AMPV_MIN:g}-{AMPV_MAX:g}',
    'INVALID_AOFS': f'current offset must be {AOFS_MIN:g}-{AOFS_MAX:g} V',
}
APD_ERRORS = {
    'NOT_USED_APD_BUILD': 'the APD build has no Mauch sensor (power comes from the ESC telemetry)',
}
