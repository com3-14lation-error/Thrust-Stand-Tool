"""Serial protocol of the static thrust stand (two Arduinos, 115200 baud, text lines).

Everything the GUI knows about the firmware lives here, so a firmware change
means editing this file only. Matches the firmware in ..\Firmware (Static_Stand_Nano V16, Static_Stand_Mega V16).
The earlier Nano V15 / Mega V15.2 firmware in "External Resources" speaks the same
protocol and is accepted too.

Arduino Nano (measurement: HX711 on D3/D4, E18-D80NK RPM sensor on D2)
  sends   DATA,<ms>,<raw>,<kg>,<N>,<rpm>,<ppr>   calibrated sample
          RAW,<ms>,<raw>,<rpm>                    not calibrated yet
          INFO,NANO_THRUST_RPM_V16                start-up (the Nano tares itself at start-up)
          STATE,TARING|CALIBRATING|UNCALIBRATED|HX711_READY
          ACK,TARE   ACK,CALG,<factor>   ACK,PPR,<n>   ACK,RATE,<hz>
          CAL,<factor>|UNCALIBRATED   PPR,<n>   RATE,<hz>   ERR,<reason>
  accepts TARE  CALG,<grams>  GETCAL  PPR,<1-1000>  GETPPR  RATE,<1|2|5|10|20>  GETRATE

Arduino Mega 2560 (ESC signal on D11, Timer1)
  sends   MOTOR,<ms>,<DISARMED|ARMING|ARMED_IDLE|MANUAL>,<pwm_us>,<freq_hz>   every 100 ms
          INFO,MEGA_ESC_V16   STATUS,<text>   STOPPED,<reason>   ERR,<reason>
  accepts HB (heartbeat, needed every < 750 ms while armed)  ARM (5 s)  ESCARM (10 s)
          STOP / DISARM  RUNPWM,<1000-2000>  FREQ,<50-490> (disarmed)  REINIT  ID  GETMOTOR
"""
import math

BAUD = 115200

# Mega limits (firmware constants ESC_DISARM_US / ESC_MAX_US)
PWM_MIN = 1000
PWM_MAX = 2000             # Static_Stand_Mega V16 (the older V15.2 firmware stops at 1600)
FREQ_MIN, FREQ_MAX = 50, 490
MEGA_STATES = ('DISARMED', 'ARMING', 'ARMED_IDLE', 'MANUAL')
MEGA_HEARTBEAT_S = 0.25       # firmware needs one within 750 ms of RUNPWM / ARM
MEGA_STALE_S = 0.75           # MOTOR reports come every 100 ms
NANO_RATES = (1, 2, 5, 10, 20)
PPR_MIN, PPR_MAX = 1, 1000

MEGA_ID_PREFIX = 'INFO,MEGA_ESC'
MEGA_ID_OLD = 'INFO,MEGA_ESC_V15'          # V15 had known faults; V15.2 or newer is required
NANO_ID_PREFIX = 'INFO,NANO_THRUST_RPM'
GRAMS_PER_NEWTON = 1000.0 / 9.80665


def _num(text, cast=float):
    value = cast(text)
    if isinstance(value, float) and not math.isfinite(value):
        raise ValueError('non-finite')
    return value


def parse_nano(line):
    """One Nano line -> dict with 'kind'. Never raises; malformed data -> kind 'bad'."""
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
    except (ValueError, IndexError):
        return {'kind': 'bad', 'line': line}
    if head == 'INFO':
        return {'kind': 'info', 'id': line[5:], 'is_nano': line.startswith(NANO_ID_PREFIX)}
    if head == 'STATE' and len(p) > 1:
        return {'kind': 'state', 'state': p[1]}
    if head == 'ACK' and len(p) > 1:
        return {'kind': 'ack', 'what': p[1], 'value': p[2] if len(p) > 2 else ''}
    if head in ('CAL', 'PPR', 'RATE') and len(p) > 1:
        return {'kind': head.lower(), 'value': p[1]}
    if head == 'ERR':
        return {'kind': 'err', 'reason': ','.join(p[1:])}
    return {'kind': 'other', 'line': line}


def parse_mega(line):
    """One Mega line -> dict with 'kind'. Never raises."""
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
        ok = line.startswith(MEGA_ID_PREFIX) and line != MEGA_ID_OLD
        return {'kind': 'info', 'id': line[5:], 'is_mega': line.startswith(MEGA_ID_PREFIX),
                'supported': ok}
    if head == 'STATUS':
        return {'kind': 'status', 'text': ','.join(p[1:])}
    if head == 'STOPPED':
        return {'kind': 'stopped', 'reason': ','.join(p[1:])}
    if head == 'ERR':
        return {'kind': 'err', 'reason': ','.join(p[1:])}
    return {'kind': 'other', 'line': line}


def mega_max_pwm(firmware_id):
    """Highest RUNPWM the Mega firmware accepts: 1600 on the older V15.x, else PWM_MAX."""
    return 1600 if (firmware_id or '').startswith('MEGA_ESC_V15') else PWM_MAX


def board_of(line):
    """Which board a line came from, judging by its content ('nano', 'mega' or None).

    Used to spot swapped COM ports."""
    line = (line or '').strip()
    if line.startswith(MEGA_ID_PREFIX) or line.startswith('MOTOR,') or line.startswith('STOPPED,'):
        return 'mega'
    if line.startswith(NANO_ID_PREFIX) or line.startswith('DATA,') or line.startswith('RAW,'):
        return 'nano'
    return None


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


def cmd_ppr(n):
    n = int(n)
    if not PPR_MIN <= n <= PPR_MAX:
        raise ValueError(f'Pulses per revolution must be {PPR_MIN}-{PPR_MAX}')
    return f'PPR,{n}'


def cmd_rate(hz):
    hz = int(hz)
    if hz not in NANO_RATES:
        raise ValueError('Report rate must be 1, 2, 5, 10 or 20 Hz')
    return f'RATE,{hz}'


NANO_ERRORS = {
    'HX711_NOT_READY': 'the HX711 is not sending samples (check D3/D4 wiring and 5 V)',
    'HX711_TIMEOUT_DURING_TARE_OR_CAL': 'the HX711 stopped during tare/calibration',
    'CALIBRATION_SIGNAL_TOO_SMALL': 'the weight made too small a change (use a heavier mass, check wiring)',
    'INVALID_MASS_GRAMS': 'the mass was not valid',
    'BUSY': 'the Nano is still taring or calibrating',
    'INVALID_PPR': 'pulses per revolution must be 1-1000',
    'INVALID_RATE': 'rate must be 1, 2, 5, 10 or 20 Hz',
}
MEGA_ERRORS = {
    'DISARM_FIRST': 'disarm first',
    'HEARTBEAT_REQUIRED': 'no heartbeat from this PC yet (wait a second and retry)',
    'ARM_FIRST': 'arm the ESC first',
    'INVALID_FREQ': 'frequency must be 50-490 Hz',
}
