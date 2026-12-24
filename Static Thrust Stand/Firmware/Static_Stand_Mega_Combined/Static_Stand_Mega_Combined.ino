/*
  Pushpak Static Thrust Stand - single Arduino Mega 2560  V18
  ESC control + load cell (HX711) + two RPM sensors + Mauch current / voltage, on one board and one COM port.

  Replaces the two-board setup (Static_Stand_Nano + Static_Stand_Mega) once the app supports it.
  Wiring diagram: Hardware\Wiring\static_stand_single_mega_wiring.png (Rev C)
  V18: the HX711 and the E18 use the same signal pins as Static_Stand_Mega_APD_Telemetry, so those wires stay
  put when changing ESC type (V17 used DT D4, SCK D5, E18 D3).

  Wiring (every wire is a jumper straight onto a Mega pin; all Mega GND pins are joined on the board)
    ESC            S -> D11 (Timer1 OC1A)          G -> power-header GND        (twist S and G together)
    HX711          DT -> D24   SCK -> D22          VCC -> end-header 5V         GND -> top-header GND
    E18-D80NK      black -> D20 (INT1)             brown -> end-header 5V       blue -> ICSP pin 6 (GND)
    Hobbywing RPM  signal -> D2 (INT4)             + -> ICSP pin 2 (5V)         - -> end-header GND
    Mauch sensor   current -> A0   voltage -> A1   GND -> power-header GND
                   5 V -> power-header 5V ONLY if a meter check shows the sensor needs supply
    Power: USB only. A physical way to cut the ESC battery is still required.

  Serial 115200 baud, one text line per message.
    Sends   DATA,<ms>,<raw>,<kg>,<N>,<rpm_opt>,<ppr_opt>      calibrated thrust sample (same format as the Nano V16)
            RAW,<ms>,<raw>,<rpm_opt>                          thrust not calibrated yet
            AUX,<ms>,<rpm_opt>,<rpm_bemf>,<V>,<A>,<W>,<vcc>   both RPM sensors and the Mauch sensor, every report tick
            MOTOR,<ms>,<DISARMED|ARMING|ARMED_IDLE|MANUAL>,<pwm_us>,<freq_hz>   every 100 ms
            INFO,STATIC_STAND_MEGA_V18                        start-up and on ID
            STATE,TARING | CALIBRATING | UNCALIBRATED | HX711_READY | PWR_UNCALIBRATED
            STATUS,<text>   STOPPED,<reason>   ERR,<reason>
            ACK,TARE   ACK,CALG,<counts/kg>   ACK,PPR,<n>   ACK,PPR2,<n>   ACK,RATE,<hz>
            ACK,VMULT,<x>   ACK,AMPV,<x>   ACK,AOFS,<V>   ACK,IZERO,<V>
            CAL,<counts/kg> | CAL,UNCALIBRATED   PPR,<n>   PPR2,<n>   RATE,<hz>   PWRCAL,<vmult>,<ampv>,<aofs>
    Accepts (motor)        HB  ARM  ESCARM  STOP | DISARM  RUNPWM,<1000-2000>  FREQ,<50-400>  REINIT  ID  GETMOTOR
            (thrust, rpm)  TARE  CALG,<grams>  GETCAL  PPR,<1-1000>  GETPPR  PPR2,<1-1000>  GETPPR2
                           RATE,<1|2|5|10|20>  GETRATE
            (Mauch)        VMULT,<volts per pin volt>  AMPV,<amps per pin volt>  AOFS,<pin volts at 0 A>
                           IZERO (measure AOFS now: no current flowing, motor disarmed)  GETPWR

  RPM
    rpm_opt  = E18-D80NK optical, PPR  = propeller blades   (also the rpm field of DATA / RAW)
    rpm_bemf = Hobbywing back-EMF, PPR2 = motor pole pairs (magnets / 2)
    Both are measured from the time between pulses, updated every 250 ms, 0 after 1 s without a pulse.

  Mauch sensor
    V = pin volts x VMULT,  A = (pin volts - AOFS) x AMPV,  W = V x A.
    Defaults are VMULT 1, AMPV 1, AOFS 0, so V and A read plain pin volts until set
    (use the values on the Mauch calibration sheet, then check against a meter).
    Pin volts are measured against the Mega's 1.1 V bandgap, so they do not move with the USB 5 V.
    <vcc> in AUX is the Mega's own supply as measured (diagnostic).

  Safety (ESC)
    * The ESC signal pin stays LOW (no pulses) from power-up until ARM. On ARM it starts at 1000 us.
      After STOP / DISARM / a fault it holds 1000 us for 1 s, then the pulses stop again.
    * Output is always 1000-2000 us. ARM and RUNPWM need a heartbeat (HB) in the last 750 ms.
    * Armed and no heartbeat for 1.5 s -> STOPPED,HEARTBEAT_TIMEOUT.
    * A RUNPWM value out of range, or a command line too long, stops the motor.
    * PWM frequency is capped at 400 Hz, so a 2000 us pulse always has a gap after it.
    * The PC plays ramps and sweeps as a stream of RUNPWM commands; no ESC calibration routine here.
    * The hardware watchdog is left off: some Mega bootloaders loop after a watchdog reset.

  Thrust
    * Tares itself after start-up (opening the USB port restarts the Mega): keep the stand unloaded
      and the propeller still while connecting. If the HX711 is missing at start-up, the tare runs as
      soon as it starts sending.
    * Calibration (counts per kg), PPR, PPR2, report rate and the Mauch values are kept in EEPROM
      (new layout: a calibration done on the Nano does not carry over; calibrate once on this board).
    * A DATA / RAW line is sent only for a fresh HX711 sample: no made-up thrust values.
    * Interrupts stay on while reading the HX711 (only each short clock pulse is protected), so
      serial characters and RPM pulses are not lost.

  No libraries needed beyond the Arduino core (EEPROM is part of it).
*/

#include <Arduino.h>
#include <EEPROM.h>
#include <avr/wdt.h>
#include <math.h>

// ---------------------------------------------------------------- pins
const byte ESC_PIN = 11;          // OC1A
const byte HX_DT = 24;
const byte HX_SCK = 22;
const byte RPM_BEMF_PIN = 2;      // Hobbywing, INT4
const byte RPM_OPT_PIN = 20;      // E18-D80NK, INT1 (board has a 10 k pull-up on D20)
const byte MAUCH_I_MUX = 0;       // A0
const byte MAUCH_V_MUX = 1;       // A1
const byte BANDGAP_MUX = 0x1E;    // internal 1.1 V reference

// ---------------------------------------------------------------- ESC limits
const uint16_t ESC_MIN_US = 1000;
const uint16_t ESC_MAX_US = 2000;
const uint16_t FREQ_MIN = 50;
const uint16_t FREQ_MAX = 400;
const uint32_t HB_REQUIRED_MS = 750;
const uint32_t HB_TIMEOUT_MS = 1500;
const uint32_t ARM_MS = 5000;
const uint32_t ESCARM_MS = 10000;
const uint32_t ARM_LOW_STAGE_MS = 3000;    // STATUS message only; output stays 1000 us
const uint32_t SIGNAL_OFF_DELAY_MS = 1000; // 1000 us held this long after a stop, then pulses off
const uint32_t MOTOR_REPORT_MS = 100;

// ---------------------------------------------------------------- measurement
const float GRAVITY = 9.80665f;
const uint32_t RPM_UPDATE_MS = 250;
const uint32_t RPM_ZERO_AFTER_US = 1000000UL;
const uint32_t OPT_DEBOUNCE_US = 500;      // optical: up to 2000 pulses/s
const uint32_t BEMF_DEBOUNCE_US = 100;     // back-EMF: up to 10000 pulses/s
const uint32_t NO_SAMPLE_TIMEOUT_MS = 2000;
const uint32_t HX_RETRY_MS = 10;           // after a bad read, wait before clocking again
const uint8_t AVG_SAMPLES = 10;
const uint32_t ADC_SAMPLE_MS = 10;
const uint32_t BANDGAP_EVERY_MS = 1000;
const uint32_t BANDGAP_SETTLE_MS = 3;
const float BANDGAP_V = 1.1f;
const uint8_t IZERO_SAMPLES = 50;          // 0.5 s

// ---------------------------------------------------------------- EEPROM
const uint32_t MAGIC = 0x53544D31UL;       // "STM1": layout of this firmware
struct Settings {
  uint32_t magic;
  float factor;        // counts per kg
  uint16_t pprOpt;
  uint16_t pprBemf;
  uint16_t outputMs;
  float vMult;
  float ampPerV;
  float ampOffsetV;
  uint8_t pwrCal;      // bit 0 VMULT set, bit 1 AMPV set
};

// ---------------------------------------------------------------- HX711 driver
class HX711Lite {
  byte dout, clk;
public:
  void begin(byte d, byte c) {
    dout = d;
    clk = c;
    pinMode(dout, INPUT_PULLUP);   // unplugged DOUT reads HIGH (never "ready") instead of floating
    pinMode(clk, OUTPUT);
    digitalWrite(clk, LOW);        // CLK high > 60 us would power the chip down
  }
  bool ready() const { return digitalRead(dout) == LOW; }
  // Call only when ready(). 24-bit two's complement, MSB first; 25th pulse = channel A, gain 128.
  // Returns false when DOUT does not go back HIGH after the read (stuck line / wiring fault).
  bool read(long &out) {
    uint32_t value = 0;
    for (byte i = 0; i < 25; i++) {
      uint8_t sreg = SREG;
      cli();                       // only the HIGH phase is protected (must stay < 60 us)
      digitalWrite(clk, HIGH);
      delayMicroseconds(1);
      if (i < 24) value = (value << 1) | (digitalRead(dout) == HIGH ? 1UL : 0UL);
      digitalWrite(clk, LOW);
      SREG = sreg;
      delayMicroseconds(1);
    }
    if (digitalRead(dout) != HIGH) return false;
    if (value & 0x800000UL) value |= 0xFF000000UL;
    out = (long)value;
    return true;
  }
};
HX711Lite scale;

// ---------------------------------------------------------------- RPM channels
struct RpmChannel {
  volatile uint32_t pulses;
  volatile uint32_t lastEdgeUs;
  uint32_t debounceUs;
  bool haveRef;
  uint32_t refUs;
  float rpm;
};
RpmChannel opt = {0, 0, OPT_DEBOUNCE_US, false, 0, 0.0f};
RpmChannel bemf = {0, 0, BEMF_DEBOUNCE_US, false, 0, 0.0f};

static inline void countEdge(RpmChannel &c) {
  uint32_t us = micros();
  if ((uint32_t)(us - c.lastEdgeUs) >= c.debounceUs) {
    c.pulses++;
    c.lastEdgeUs = us;
  }
}
void onOptPulse() { countEdge(opt); }
void onBemfPulse() { countEdge(bemf); }

// ---------------------------------------------------------------- state: ESC
enum Mode { DISARMED, ARMING, ARMED_IDLE, MANUAL };
Mode mode = DISARMED;
uint16_t pwmFrequency = 50;
uint16_t pulseUs = ESC_MIN_US;
bool signalOn = false;
uint32_t signalOffAt = 0;
uint32_t lastHB = 0, armStart = 0, armDuration = 0, lastMotorReport = 0;
bool hbSeen = false, armStage2 = false;

// ---------------------------------------------------------------- state: thrust / rpm / power
uint16_t pprOpt = 2;
uint16_t pprBemf = 7;
uint16_t outputMs = 100;
float factor = 0.0f;
bool calibrated = false;
float vMult = 1.0f, ampPerV = 1.0f, ampOffsetV = 0.0f;
uint8_t pwrCal = 0;

long lastRaw = 0;
long offset = 0;
bool freshSample = false;
bool sensorFault = false;
bool bootTarePending = true;
uint32_t lastSensorMs = 0, lastOutputMs = 0, lastRpmMs = 0, hxRetryAt = 0;

enum Operation { NORMAL, TARING, CALIBRATING };
Operation op = NORMAL;
bool opIsBootTare = false;
uint8_t opCount = 0;
int64_t opSum = 0;
float targetMassKg = 0.0f;

enum AdcPhase { ADC_PINS, ADC_BG_SETTLING };
AdcPhase adcPhase = ADC_PINS;
uint32_t lastAdcMs = 0, lastBgMs = 0, bgSelectMs = 0;
float bgAvg = 0.0f;                // bandgap reading against AVcc; 0 = not measured yet
uint32_t sumI = 0, sumV = 0;
uint16_t nAdc = 0;
float volts = 0.0f, amps = 0.0f;
bool izeroActive = false;
uint8_t izeroCount = 0;
float izeroSum = 0.0f;

char rx[48];
byte rxLen = 0;
bool rxOverflow = false;

// ---------------------------------------------------------------- settings
void saveSettings() {
  Settings s = {MAGIC, factor, pprOpt, pprBemf, outputMs, vMult, ampPerV, ampOffsetV, pwrCal};
  EEPROM.put(0, s);                // put() only rewrites bytes that changed
}

void loadSettings() {
  Settings s;
  EEPROM.get(0, s);
  if (s.magic != MAGIC) return;
  if (isfinite(s.factor) && fabs(s.factor) >= 1.0f) { factor = s.factor; calibrated = true; }
  if (s.pprOpt >= 1 && s.pprOpt <= 1000) pprOpt = s.pprOpt;
  if (s.pprBemf >= 1 && s.pprBemf <= 1000) pprBemf = s.pprBemf;
  if (s.outputMs == 50 || s.outputMs == 100 || s.outputMs == 200 || s.outputMs == 500 || s.outputMs == 1000)
    outputMs = s.outputMs;
  if (isfinite(s.vMult) && s.vMult > 0.0f && s.vMult <= 1000.0f) vMult = s.vMult;
  if (isfinite(s.ampPerV) && s.ampPerV > 0.0f && s.ampPerV <= 10000.0f) ampPerV = s.ampPerV;
  if (isfinite(s.ampOffsetV) && s.ampOffsetV >= 0.0f && s.ampOffsetV <= 5.0f) ampOffsetV = s.ampOffsetV;
  pwrCal = s.pwrCal & 3;
}

// ---------------------------------------------------------------- PWM (Timer1, mode 14)
void initPWM() {
  TCCR1A = 0;
  TCCR1B = 0;
  TCNT1 = 0;
  ICR1 = (F_CPU / (8UL * pwmFrequency)) - 1;   // prescaler 8: 0.5 us per tick at 16 MHz
  OCR1A = pulseUs * 2;
  TCCR1A = _BV(WGM11) | (signalOn ? _BV(COM1A1) : 0);
  TCCR1B = _BV(WGM13) | _BV(WGM12) | _BV(CS11);
}

void writePWM(uint16_t us) {
  pulseUs = constrain(us, ESC_MIN_US, ESC_MAX_US);
  OCR1A = pulseUs * 2;                          // double-buffered: changes at the next period
}

void setSignal(bool on) {
  if (on == signalOn) return;
  // Switch just after this period's pulse ended, so the ESC never sees a cut-short pulse.
  uint32_t t0 = micros();
  while (TCNT1 <= OCR1A && (uint32_t)(micros() - t0) < 3000) {}
  if (on) {
    TCCR1A |= _BV(COM1A1);
    signalOn = true;
    Serial.println(F("STATUS,ESC_SIGNAL_ON_1000"));
  } else {
    TCCR1A &= ~_BV(COM1A1);
    digitalWrite(ESC_PIN, LOW);
    signalOn = false;
    Serial.println(F("STATUS,ESC_SIGNAL_OFF"));
  }
}

// ---------------------------------------------------------------- messages
const char *stateName() {
  switch (mode) {
    case ARMING: return "ARMING";
    case ARMED_IDLE: return "ARMED_IDLE";
    case MANUAL: return "MANUAL";
    default: return "DISARMED";
  }
}

void motorReport() {
  Serial.print(F("MOTOR,"));
  Serial.print(millis());
  Serial.print(',');
  Serial.print(stateName());
  Serial.print(',');
  Serial.print(pulseUs);
  Serial.print(',');
  Serial.println(pwmFrequency);
}

void sendError(const __FlashStringHelper *reason) {
  Serial.print(F("ERR,"));
  Serial.println(reason);
}

void stopMotor(const __FlashStringHelper *why) {
  writePWM(ESC_MIN_US);
  bool wasRunning = mode != DISARMED;
  mode = DISARMED;
  signalOffAt = millis() + SIGNAL_OFF_DELAY_MS;
  if (wasRunning) {
    Serial.print(F("STOPPED,"));
    Serial.println(why);
  }
  motorReport();
}

void sendPwrCal() {
  Serial.print(F("PWRCAL,"));
  Serial.print(vMult, 5);
  Serial.print(',');
  Serial.print(ampPerV, 5);
  Serial.print(',');
  Serial.println(ampOffsetV, 5);
}

bool heartbeatRecent() {
  return hbSeen && (uint32_t)(millis() - lastHB) <= HB_REQUIRED_MS;
}

bool parseLong(const char *s, long &out) {
  char *end;
  out = strtol(s, &end, 10);
  return end != s && *end == 0;
}

bool parseFloat(const char *s, float lo, float hi, float &out) {
  char *end;
  double v = strtod(s, &end);
  if (end == s || *end != 0 || !isfinite(v) || v < lo || v > hi) return false;
  out = (float)v;
  return true;
}

void startTare(bool boot) {
  op = TARING;
  opIsBootTare = boot;
  opSum = 0;
  opCount = 0;
  freshSample = false;
  Serial.println(F("STATE,TARING"));
}

// ---------------------------------------------------------------- commands
bool motorCommand(char *s) {
  if (!strcmp(s, "STOP") || !strcmp(s, "DISARM")) { stopMotor(F("USER")); return true; }
  if (!strcmp(s, "HB")) { lastHB = millis(); hbSeen = true; return true; }
  if (!strcmp(s, "ID")) { Serial.println(F("INFO,STATIC_STAND_MEGA_V18")); return true; }
  if (!strcmp(s, "GETMOTOR")) { motorReport(); return true; }

  if (!strcmp(s, "ARM") || !strcmp(s, "ESCARM")) {
    if (mode != DISARMED) { sendError(F("DISARM_FIRST")); return true; }
    if (!heartbeatRecent()) { sendError(F("HEARTBEAT_REQUIRED")); return true; }
    writePWM(ESC_MIN_US);
    setSignal(true);
    mode = ARMING;
    armStart = millis();
    armStage2 = false;
    armDuration = !strcmp(s, "ESCARM") ? ESCARM_MS : ARM_MS;
    Serial.println(F("STATUS,ARM_LOW_1000"));
    motorReport();
    return true;
  }
  if (!strcmp(s, "REINIT")) {
    if (mode != DISARMED) { sendError(F("DISARM_FIRST")); return true; }
    writePWM(ESC_MIN_US);
    initPWM();
    Serial.println(F("STATUS,PWM_REINITIALIZED_LOW_1000"));
    motorReport();
    return true;
  }
  long n;
  if (!strncmp(s, "FREQ,", 5)) {
    if (mode != DISARMED) { sendError(F("DISARM_FIRST")); return true; }
    if (!parseLong(s + 5, n) || n < FREQ_MIN || n > FREQ_MAX) { sendError(F("INVALID_FREQ")); return true; }
    pwmFrequency = (uint16_t)n;
    writePWM(ESC_MIN_US);
    initPWM();
    motorReport();
    return true;
  }
  if (!strncmp(s, "RUNPWM,", 7)) {
    if (mode != ARMED_IDLE && mode != MANUAL) { sendError(F("ARM_FIRST")); return true; }
    if (!heartbeatRecent()) { stopMotor(F("HEARTBEAT")); return true; }
    if (!parseLong(s + 7, n) || n < ESC_MIN_US || n > ESC_MAX_US) { stopMotor(F("INVALID_PWM")); return true; }
    writePWM((uint16_t)n);
    mode = (n == ESC_MIN_US) ? ARMED_IDLE : MANUAL;
    motorReport();
    return true;
  }
  return false;
}

bool measureCommand(char *s) {
  long v;
  float f;
  if (!strcmp(s, "TARE")) {
    if (op != NORMAL) { sendError(F("BUSY")); return true; }
    if (sensorFault) { sendError(F("HX711_NOT_READY")); return true; }
    bootTarePending = false;
    startTare(false);
    return true;
  }
  if (!strncmp(s, "CALG,", 5)) {
    if (op != NORMAL) { sendError(F("BUSY")); return true; }
    if (sensorFault || (uint32_t)(millis() - lastSensorMs) > 500) { sendError(F("HX711_NOT_READY")); return true; }
    if (!parseFloat(s + 5, 1e-6f, 1000000.0f, f)) { sendError(F("INVALID_MASS_GRAMS")); return true; }
    targetMassKg = f / 1000.0f;
    op = CALIBRATING;
    opIsBootTare = false;
    opSum = 0;
    opCount = 0;
    freshSample = false;
    Serial.println(F("STATE,CALIBRATING"));
    return true;
  }
  if (!strncmp(s, "FACTOR,", 7)) {          // enter a known counts-per-kg directly (no weighing)
    if (op != NORMAL) { sendError(F("BUSY")); return true; }
    if (!parseFloat(s + 7, -1e9f, 1e9f, f) || fabs(f) < 1.0f) { sendError(F("INVALID_FACTOR")); return true; }
    factor = f;
    calibrated = true;
    saveSettings();
    Serial.print(F("ACK,FACTOR,"));
    Serial.println(factor, 6);
    Serial.print(F("CAL,"));
    Serial.println(factor, 6);
    return true;
  }
  if (!strcmp(s, "GETCAL")) {
    if (calibrated) { Serial.print(F("CAL,")); Serial.println(factor, 6); }
    else Serial.println(F("CAL,UNCALIBRATED"));
    return true;
  }
  if (!strncmp(s, "PPR,", 4)) {
    if (!parseLong(s + 4, v) || v < 1 || v > 1000) { sendError(F("INVALID_PPR")); return true; }
    pprOpt = (uint16_t)v;
    saveSettings();
    Serial.print(F("ACK,PPR,"));
    Serial.println(pprOpt);
    return true;
  }
  if (!strcmp(s, "GETPPR")) { Serial.print(F("PPR,")); Serial.println(pprOpt); return true; }
  if (!strncmp(s, "PPR2,", 5)) {
    if (!parseLong(s + 5, v) || v < 1 || v > 1000) { sendError(F("INVALID_PPR")); return true; }
    pprBemf = (uint16_t)v;
    saveSettings();
    Serial.print(F("ACK,PPR2,"));
    Serial.println(pprBemf);
    return true;
  }
  if (!strcmp(s, "GETPPR2")) { Serial.print(F("PPR2,")); Serial.println(pprBemf); return true; }
  if (!strncmp(s, "RATE,", 5)) {
    if (!parseLong(s + 5, v) || (v != 1 && v != 2 && v != 5 && v != 10 && v != 20)) {
      sendError(F("INVALID_RATE"));
      return true;
    }
    outputMs = (uint16_t)(1000 / v);
    lastOutputMs = millis();
    saveSettings();
    Serial.print(F("ACK,RATE,"));
    Serial.println(v);
    return true;
  }
  if (!strcmp(s, "GETRATE")) { Serial.print(F("RATE,")); Serial.println(1000 / outputMs); return true; }
  return false;
}

bool powerCommand(char *s) {
  float f;
  if (!strncmp(s, "VMULT,", 6)) {
    if (!parseFloat(s + 6, 0.001f, 1000.0f, f)) { sendError(F("INVALID_VMULT")); return true; }
    vMult = f;
    pwrCal |= 1;
    saveSettings();
    Serial.print(F("ACK,VMULT,"));
    Serial.println(vMult, 5);
    return true;
  }
  if (!strncmp(s, "AMPV,", 5)) {
    if (!parseFloat(s + 5, 0.001f, 10000.0f, f)) { sendError(F("INVALID_AMPV")); return true; }
    ampPerV = f;
    pwrCal |= 2;
    saveSettings();
    Serial.print(F("ACK,AMPV,"));
    Serial.println(ampPerV, 5);
    return true;
  }
  if (!strncmp(s, "AOFS,", 5)) {
    if (!parseFloat(s + 5, 0.0f, 5.0f, f)) { sendError(F("INVALID_AOFS")); return true; }
    ampOffsetV = f;
    saveSettings();
    Serial.print(F("ACK,AOFS,"));
    Serial.println(ampOffsetV, 5);
    return true;
  }
  if (!strcmp(s, "IZERO")) {
    if (mode != DISARMED) { sendError(F("DISARM_FIRST")); return true; }
    if (izeroActive) { sendError(F("BUSY")); return true; }
    izeroActive = true;
    izeroCount = 0;
    izeroSum = 0.0f;
    return true;
  }
  if (!strcmp(s, "GETPWR")) { sendPwrCal(); return true; }
  return false;
}

void handle(char *cmd) {
  for (char *p = cmd; *p; p++) *p = toupper(*p);
  if (motorCommand(cmd) || measureCommand(cmd) || powerCommand(cmd)) return;
  sendError(F("UNKNOWN_COMMAND"));
}

void readSerial() {
  // At most 64 characters per loop so the timing checks always run.
  for (byte i = 0; i < 64 && Serial.available(); i++) {
    char c = (char)Serial.read();
    if (c == '\r' || c == '\n') {
      if (rxLen && !rxOverflow) {
        rx[rxLen] = 0;
        handle(rx);
      }
      rxLen = 0;
      rxOverflow = false;
    } else if (!rxOverflow) {
      if (rxLen < sizeof(rx) - 1) {
        rx[rxLen++] = c;
      } else {
        rxOverflow = true;             // too long: drop the whole line
        if (mode != DISARMED) stopMotor(F("LINE_OVERFLOW"));
      }
    }
  }
}

// ---------------------------------------------------------------- RPM
void updateRpm(RpmChannel &c, uint16_t ppr) {
  noInterrupts();
  uint32_t n = c.pulses;
  uint32_t edgeUs = c.lastEdgeUs;
  c.pulses = 0;
  interrupts();

  if (n > 0) {
    if (c.haveRef) {
      // n pulses arrived between the previous reference edge and this last edge.
      uint32_t dt = edgeUs - c.refUs;
      if (dt > 0) c.rpm = (60.0e6f * (float)n) / ((float)dt * (float)ppr);
    }
    c.refUs = edgeUs;
    c.haveRef = true;
  } else if (!c.haveRef || (uint32_t)(micros() - c.refUs) > RPM_ZERO_AFTER_US) {
    c.rpm = 0.0f;
    c.haveRef = false;
  }
}

// ---------------------------------------------------------------- ADC (Mauch sensor)
void adcSelect(uint8_t mux) {
  ADCSRB &= ~_BV(MUX5);
  ADMUX = _BV(REFS0) | (mux & 0x1F);   // reference AVcc
}

uint16_t adcConvert() {
  ADCSRA |= _BV(ADSC);
  while (ADCSRA & _BV(ADSC)) {}
  return ADC;
}

uint16_t adcRead(uint8_t mux) {
  adcSelect(mux);
  adcConvert();                        // first conversion after a switch is discarded
  return adcConvert();
}

float pinVolts(float counts) {
  if (bgAvg <= 0.0f) return counts * 5.0f / 1024.0f;   // until the bandgap is measured
  return counts * BANDGAP_V / bgAvg;
}

void serviceAdc(uint32_t now) {
  if (adcPhase == ADC_BG_SETTLING) {
    if ((uint32_t)(now - bgSelectMs) < BANDGAP_SETTLE_MS) return;
    adcConvert();
    uint16_t b = adcConvert();
    if (b >= 150 && b <= 350) bgAvg = (bgAvg <= 0.0f) ? (float)b : bgAvg * 0.75f + (float)b * 0.25f;
    adcPhase = ADC_PINS;
    lastBgMs = now;
    return;
  }
  if ((uint32_t)(now - lastBgMs) >= BANDGAP_EVERY_MS) {
    adcSelect(BANDGAP_MUX);
    bgSelectMs = now;
    adcPhase = ADC_BG_SETTLING;
    return;
  }
  if ((uint32_t)(now - lastAdcMs) < ADC_SAMPLE_MS) return;
  lastAdcMs = now;
  uint16_t ci = adcRead(MAUCH_I_MUX);
  uint16_t cv = adcRead(MAUCH_V_MUX);
  sumI += ci;
  sumV += cv;
  nAdc++;
  if (izeroActive) {
    izeroSum += pinVolts(ci);
    if (++izeroCount >= IZERO_SAMPLES) {
      izeroActive = false;
      ampOffsetV = izeroSum / (float)izeroCount;
      saveSettings();
      Serial.print(F("ACK,IZERO,"));
      Serial.println(ampOffsetV, 5);
    }
  }
}

void updatePower() {
  if (nAdc == 0) return;
  float vi = pinVolts((float)sumI / (float)nAdc);
  float vv = pinVolts((float)sumV / (float)nAdc);
  sumI = sumV = 0;
  nAdc = 0;
  volts = vv * vMult;
  amps = (vi - ampOffsetV) * ampPerV;
}

// ---------------------------------------------------------------- thrust
void processSample(long raw) {
  lastRaw = raw;
  lastSensorMs = millis();
  if (sensorFault) {
    sensorFault = false;
    Serial.println(F("STATE,HX711_READY"));
  }
  if (bootTarePending && op == NORMAL) {
    bootTarePending = false;
    startTare(true);
  }
  if (op == NORMAL) {
    freshSample = true;
    return;
  }
  opSum += raw;
  if (++opCount < AVG_SAMPLES) return;
  float mean = (float)opSum / (float)opCount;
  Operation done = op;
  op = NORMAL;
  if (done == TARING) {
    offset = (long)mean;
    Serial.println(F("ACK,TARE"));
    return;
  }
  float f = (mean - (float)offset) / targetMassKg;
  if (!isfinite(f) || fabs(f) < 1.0f) {
    sendError(F("CALIBRATION_SIGNAL_TOO_SMALL"));
    return;
  }
  factor = f;
  calibrated = true;
  saveSettings();
  Serial.print(F("ACK,CALG,"));
  Serial.println(factor, 6);
}

void sendThrust(uint32_t nowMs) {
  if (!calibrated) {
    Serial.print(F("RAW,"));
    Serial.print(nowMs);
    Serial.print(',');
    Serial.print(lastRaw);
    Serial.print(',');
    Serial.println(opt.rpm, 1);
    return;
  }
  float kg = ((float)lastRaw - (float)offset) / factor;
  Serial.print(F("DATA,"));
  Serial.print(nowMs);
  Serial.print(',');
  Serial.print(lastRaw);
  Serial.print(',');
  Serial.print(kg, 5);
  Serial.print(',');
  Serial.print(kg * GRAVITY, 4);
  Serial.print(',');
  Serial.print(opt.rpm, 1);
  Serial.print(',');
  Serial.println(pprOpt);
}

void sendAux(uint32_t nowMs) {
  Serial.print(F("AUX,"));
  Serial.print(nowMs);
  Serial.print(',');
  Serial.print(opt.rpm, 1);
  Serial.print(',');
  Serial.print(bemf.rpm, 1);
  Serial.print(',');
  Serial.print(volts, 3);
  Serial.print(',');
  Serial.print(amps, 3);
  Serial.print(',');
  Serial.print(volts * amps, 2);
  Serial.print(',');
  Serial.println(bgAvg > 0.0f ? BANDGAP_V * 1024.0f / bgAvg : 0.0f, 3);
}

// ---------------------------------------------------------------- setup / loop
void setup() {
  MCUSR &= ~_BV(WDRF);       // clear an inherited watchdog reset flag and keep the watchdog off
  wdt_disable();
  pinMode(ESC_PIN, OUTPUT);
  digitalWrite(ESC_PIN, LOW); // no pulses until ARM
  initPWM();                  // timer runs at 1000 us, pin not connected to it

  Serial.begin(115200);
  DIDR0 |= _BV(ADC0D) | _BV(ADC1D);   // A0 / A1 analog only
  pinMode(RPM_OPT_PIN, INPUT_PULLUP);  // E18 is open collector
  pinMode(RPM_BEMF_PIN, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(RPM_OPT_PIN), onOptPulse, FALLING);
  attachInterrupt(digitalPinToInterrupt(RPM_BEMF_PIN), onBemfPulse, FALLING);

  loadSettings();
  scale.begin(HX_DT, HX_SCK);
  uint32_t now = millis();
  lastSensorMs = lastOutputMs = lastRpmMs = lastAdcMs = now;
  lastBgMs = now - BANDGAP_EVERY_MS;   // measure the bandgap first

  Serial.println(F("INFO,STATIC_STAND_MEGA_V18"));
  Serial.println(F("STATUS,BOOT_ESC_SIGNAL_OFF_UNTIL_ARM"));
  if (!calibrated) Serial.println(F("STATE,UNCALIBRATED"));
  if (pwrCal != 3) Serial.println(F("STATE,PWR_UNCALIBRATED"));
  Serial.print(F("PPR,"));
  Serial.println(pprOpt);
  Serial.print(F("PPR2,"));
  Serial.println(pprBemf);
  Serial.print(F("RATE,"));
  Serial.println(1000 / outputMs);
  sendPwrCal();
  motorReport();
}

void loop() {
  uint32_t now = millis();

  // ---- ESC safety and timing
  if (mode != DISARMED && (uint32_t)(now - lastHB) > HB_TIMEOUT_MS) stopMotor(F("HEARTBEAT_TIMEOUT"));
  if (mode == ARMING) {
    if (!armStage2 && (uint32_t)(now - armStart) >= ARM_LOW_STAGE_MS) {
      armStage2 = true;
      Serial.println(F("STATUS,ARM_IDLE_1000"));
    }
    if ((uint32_t)(now - armStart) >= armDuration) {
      mode = ARMED_IDLE;
      Serial.println(F("STATUS,ARM_SIGNAL_COMPLETE_NOT_ESC_CONFIRMATION"));
      motorReport();
    }
  }
  if (mode == DISARMED && signalOn && (int32_t)(now - signalOffAt) >= 0) setSignal(false);

  readSerial();

  // ---- measurement
  now = millis();
  if ((uint32_t)(now - lastRpmMs) >= RPM_UPDATE_MS) {
    lastRpmMs = now;
    updateRpm(opt, pprOpt);
    updateRpm(bemf, pprBemf);
  }

  // Read only when the HX711 says a sample is ready: never wait for it.
  if ((int32_t)(now - hxRetryAt) >= 0 && scale.ready()) {
    long raw;
    if (scale.read(raw)) processSample(raw);
    else hxRetryAt = now + HX_RETRY_MS;
  }

  serviceAdc(now);

  now = millis();
  if ((uint32_t)(now - lastSensorMs) > NO_SAMPLE_TIMEOUT_MS && !sensorFault) {
    sensorFault = true;
    freshSample = false;
    if (op != NORMAL) {
      if (opIsBootTare) bootTarePending = true;   // retried when the HX711 comes back
      op = NORMAL;
      sendError(F("HX711_TIMEOUT_DURING_TARE_OR_CAL"));
    } else {
      sendError(F("HX711_NOT_READY"));
    }
  }

  // ---- reports
  if ((uint32_t)(now - lastOutputMs) >= outputMs) {
    lastOutputMs += outputMs;
    if ((uint32_t)(now - lastOutputMs) >= outputMs) lastOutputMs = now;   // fell behind: resync
    if (freshSample && !sensorFault && op == NORMAL) {
      sendThrust(now);
      freshSample = false;
    }
    updatePower();
    sendAux(now);
  }
  if ((uint32_t)(now - lastMotorReport) >= MOTOR_REPORT_MS && Serial.availableForWrite() >= 48) {
    lastMotorReport = now;
    motorReport();
  }
}
