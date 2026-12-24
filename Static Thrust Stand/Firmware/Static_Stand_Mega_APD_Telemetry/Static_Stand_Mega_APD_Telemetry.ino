/*
  Pushpak Static Thrust Stand - single Arduino Mega 2560, APD 120F3 telemetry build  APD-V1
  SPECIAL CASE: use this only with an APD 120F3 ESC. Any other ESC: Static_Stand_Mega_Combined (V17).

  The Mega drives the ESC with DShot300 and reads the ESC's own telemetry (voltage, current, mAh,
  eRPM, temperature), so the Mauch current sensor and the Hobbywing RPM sensor are not used.
  Wiring diagram: Hardware\Wiring\APD_120F3_Telemetry\static_stand_apd_telemetry_wiring.png

  Wiring (jumpers straight onto Mega pins; all Mega GND pins are joined on the board)
    ESC            S -> D11 (DShot out)   T -> D19 (Serial1 RX)   G -> power-header GND
                   (twist T, S and G together and run them along the power leads)
    HX711          SCK -> D22   DT -> D24   VCC -> end-header 5V   GND -> ICSP pin 6
    E18-D80NK      black -> D20 (INT1)   brown -> ICSP pin 2 (5V)   blue -> end-header GND   (optional)
    Power: USB only. A physical way to cut the ESC battery is still required.

  ESC settings (APD Configurator, only if they were ever changed from the defaults)
    Telemetry Enabled = on, Telemetry Type = DShot/Betaflight Telemetry, Input Signal Type = Auto.
    Power-cycle the ESC after changing the signal type.

  Why DShot300 (not DShot600)
    The telemetry comes back on its own 115200 baud line, so its rate does not depend on the DShot
    speed, and throttle changes from the PC arrive at about 50 Hz: DShot600 would gain nothing here.
    DShot300 has twice the timing margin on a jumper wire next to the motor leads, and both APD
    manuals list it as supported. Frames are bit-banged with cycle-exact timing (53 cycles per bit,
    3.31 us; 1-bits high 2.50 us, 0-bits high 1.25 us), 1000 frames a second from a Timer1 interrupt.

  Serial 115200 baud, one text line per message. Same lines as V17, so the V17 app works with it:
    Sends   DATA,<ms>,<raw>,<kg>,<N>,<rpm_opt>,<ppr_opt>      calibrated thrust sample
            RAW,<ms>,<raw>,<rpm_opt>                          thrust not calibrated yet
            AUX,<ms>,<rpm_opt>,<rpm_esc>,<V>,<A>,<W>,<vcc>    every report tick. In this build
                    rpm_esc (the V17 back-EMF slot) is the ESC's eRPM / PPR2, and V / A / W come from
                    the ESC telemetry. They read 0 while there is no fresh telemetry (before ARM:
                    the ESC only answers DShot frames, and it gets none until ARM).
            TLM,<ms>,<temp_C>,<mAh>,<eRPM>,<age_ms>,<frames_ok>,<crc_bad>,<missed>,<dshot>
                    every report tick: the rest of the telemetry and link health (new in this build;
                    the V17 app ignores it). age_ms -1 = no frame received yet.
            MOTOR,<ms>,<DISARMED|ARMING|ARMED_IDLE|MANUAL>,<pwm_us>,<freq_hz>   every 100 ms
                    pwm_us = the throttle asked for, in the usual 1000-2000 us scale;
                    freq_hz = the value FREQ last set (kept only so the app is happy: not used).
            INFO,STATIC_STAND_MEGA_APD_V1                     start-up and on ID
            STATE,TARING | CALIBRATING | UNCALIBRATED | HX711_READY
            STATUS,<text>   STOPPED,<reason>   ERR,<reason>
            STATUS,TLM_OK / STATUS,TLM_LOST   when the telemetry starts / stops while the signal is on
            ACK,TARE   ACK,CALG,<counts/kg>   ACK,PPR,<n>   ACK,PPR2,<n>   ACK,RATE,<hz>
            CAL,<counts/kg> | CAL,UNCALIBRATED   PPR,<n>   PPR2,<n>   RATE,<hz>
    Accepts (motor)        HB  ARM  ESCARM  STOP | DISARM  RUNPWM,<1000-2000>  FREQ,<50-400> (no effect)
                           REINIT  ID  GETMOTOR
            (thrust, rpm)  TARE  CALG,<grams>  GETCAL  PPR,<1-1000>  GETPPR  PPR2,<1-1000>  GETPPR2
                           RATE,<1|2|5|10|20>  GETRATE  GETTLM
            VMULT / AMPV / AOFS / IZERO / GETPWR answer ERR,NOT_USED_APD_BUILD (no Mauch sensor).

  Throttle
    RUNPWM 1000 -> DShot 0 (motor stopped). RUNPWM 1001-2000 -> DShot 48-2047 (48 = lowest throttle),
    linear: dshot = 48 + (us - 1000) x 1999 / 1000.

  RPM
    rpm_opt = E18-D80NK optical, PPR = propeller blades (0 when the E18 is not fitted).
    rpm_esc = ESC eRPM / PPR2, PPR2 = motor pole pairs (magnets / 2). Default 21 (42 magnets, 36N/42P motor).

  ESC telemetry (Betaflight / KISS format)
    10 bytes, 115200 8N1 on the T pad: temperature (C), voltage (0.01 V), current (0.01 A),
    consumption (mAh), eRPM / 100, CRC8. The ESC sends one frame only when a DShot frame has its
    telemetry bit set; this firmware asks every 20 ms (50 frames a second).
    ESC current is not a calibrated shunt and APD gives no accuracy figure: check it once against a
    clamp meter or the Mauch sensor before relying on it.
    T is 3.3 V logic; the Mega reads it directly. Many crc_bad / missed counts: shorten the T wire.

  Safety (ESC)
    * No DShot frames from power-up until ARM (the ESC arms as soon as it sees valid frames).
      On ARM it sends DShot 0. After STOP / DISARM / a fault it sends DShot 0 for 1 s, then stops
      the frames again; the ESC then stops the motor on signal loss as well.
    * ARM and RUNPWM need a heartbeat (HB) in the last 750 ms. Armed and no heartbeat for
      1.5 s -> STOPPED,HEARTBEAT_TIMEOUT. A RUNPWM value out of range, or a command line too long,
      stops the motor.
    * Frames come from a timer interrupt, so a busy main loop never stretches or stops them.
    * The hardware watchdog is left off: some Mega bootloaders loop after a watchdog reset.

  Thrust
    * Tares itself after start-up: keep the stand unloaded and the propeller still while connecting.
    * Calibration (counts per kg), PPR, PPR2 and the report rate use the same EEPROM layout as V17,
      so a calibration done with V17 carries over (and back). The Mauch values stored by V17 are kept.
    * A DATA / RAW line is sent only for a fresh HX711 sample.
    * Only each short HX711 clock pulse is protected from interrupts (CLK high must stay < 60 us);
      a DShot frame (53 us) can only land while the clock is low, which the HX711 does not mind.

  No libraries needed beyond the Arduino core (EEPROM is part of it).
*/

#include <Arduino.h>
#include <EEPROM.h>
#include <avr/wdt.h>
#include <math.h>

// ---------------------------------------------------------------- pins
// ESC signal is D11 = PB5 (written directly in the DShot routine below).
const byte ESC_PIN = 11;
const byte HX_SCK = 22;
const byte HX_DT = 24;
const byte RPM_OPT_PIN = 20;      // E18-D80NK, INT1 (board has a 10 k pull-up on D20)
const byte BANDGAP_MUX = 0x1E;    // internal 1.1 V reference (only for the <vcc> diagnostic)

// ---------------------------------------------------------------- ESC limits
const uint16_t ESC_MIN_US = 1000;
const uint16_t ESC_MAX_US = 2000;
const uint16_t FREQ_MIN = 50;
const uint16_t FREQ_MAX = 400;
const uint16_t DSHOT_MIN_THROTTLE = 48;
const uint16_t DSHOT_MAX_THROTTLE = 2047;
const uint32_t HB_REQUIRED_MS = 750;
const uint32_t HB_TIMEOUT_MS = 1500;
const uint32_t ARM_MS = 5000;
const uint32_t ESCARM_MS = 10000;
const uint32_t ARM_LOW_STAGE_MS = 3000;    // STATUS message only; output stays DShot 0
const uint32_t SIGNAL_OFF_DELAY_MS = 1000; // DShot 0 held this long after a stop, then frames off
const uint32_t MOTOR_REPORT_MS = 100;

// ---------------------------------------------------------------- telemetry
const uint32_t TLM_PERIOD_MS = 20;         // one request every 20 ms
const uint32_t TLM_STALE_MS = 500;         // older than this -> V / A / rpm_esc read 0
const uint32_t TLM_GRACE_MS = 1000;        // after the signal starts, before TLM_LOST is reported
const uint8_t TLM_FRAME = 10;

// ---------------------------------------------------------------- measurement
const float GRAVITY = 9.80665f;
const uint32_t RPM_UPDATE_MS = 250;
const uint32_t RPM_ZERO_AFTER_US = 1000000UL;
const uint32_t OPT_DEBOUNCE_US = 500;      // optical: up to 2000 pulses/s
const uint32_t NO_SAMPLE_TIMEOUT_MS = 2000;
const uint32_t HX_RETRY_MS = 10;
const uint8_t AVG_SAMPLES = 10;
const uint32_t BANDGAP_EVERY_MS = 1000;
const uint32_t BANDGAP_SETTLE_MS = 3;
const float BANDGAP_V = 1.1f;

// ---------------------------------------------------------------- EEPROM (same layout as V17)
const uint32_t MAGIC = 0x53544D31UL;       // "STM1"
struct Settings {
  uint32_t magic;
  float factor;        // counts per kg
  uint16_t pprOpt;
  uint16_t pprBemf;    // motor pole pairs (V17: Hobbywing sensor; here: ESC eRPM)
  uint16_t outputMs;
  float vMult;         // Mauch values: not used here, kept for V17
  float ampPerV;
  float ampOffsetV;
  uint8_t pwrCal;
};
Settings stored;

// ---------------------------------------------------------------- optical RPM channel
// Declared before the first function: the Arduino IDE puts its generated function prototypes there,
// and updateRpm(RpmChannel &) needs this type to exist at that point.
struct RpmChannel {
  volatile uint32_t pulses;
  volatile uint32_t lastEdgeUs;
  uint32_t debounceUs;
  bool haveRef;
  uint32_t refUs;
  float rpm;
};
RpmChannel opt = {0, 0, OPT_DEBOUNCE_US, false, 0, 0.0f};

// ---------------------------------------------------------------- DShot300 output (Timer1 interrupt)
volatile bool dshotOn = false;             // frames are sent only while true
volatile uint16_t dshotValue = 0;          // 0 or 48-2047
volatile bool tlmRequest = false;          // set the telemetry bit in the next frame

// Sends one 16-bit frame on PB5 (D11), MSB first. Call with interrupts off.
// Each bit is exactly 53 cycles (3.3125 us at 16 MHz): 1 = high 40 cycles (2.50 us),
// 0 = high 20 cycles (1.25 us). Cycle counts are given from the moment the pin goes high.
static inline void dshotSendFrame(uint16_t packet) {
  uint8_t lo = (uint8_t)packet, hi = (uint8_t)(packet >> 8), n = 16, d;
  asm volatile(
    "1:                     \n\t"
    "sbi  %[port], %[bit]   \n\t"   // high                         t = 0
    "lsl  %[lo]             \n\t"   // 1
    "rol  %[hi]             \n\t"   // 2   carry = next bit
    "brcs 3f                \n\t"   // 3 (zero) / 4 (one)
    // ---- 0-bit
    "ldi  %[d], 5           \n\t"   // 3n = 15 cycles         -> 18
    "2: dec  %[d]           \n\t"
    "brne 2b                \n\t"
    "cbi  %[port], %[bit]   \n\t"   // low                          t = 20
    "ldi  %[d], 9           \n\t"   // 27                     -> 47
    "4: dec  %[d]           \n\t"
    "brne 4b                \n\t"
    "nop                    \n\t"   // 48
    "dec  %[n]              \n\t"   // 49
    "brne 1b                \n\t"   // 51, next sbi done at 53
    "rjmp 6f                \n\t"
    // ---- 1-bit
    "3: ldi %[d], 11        \n\t"   // 33                     -> 37
    "5: dec  %[d]           \n\t"
    "brne 5b                \n\t"
    "nop                    \n\t"   // 38
    "cbi  %[port], %[bit]   \n\t"   // low                          t = 40
    "ldi  %[d], 2           \n\t"   // 6                      -> 46
    "7: dec  %[d]           \n\t"
    "brne 7b                \n\t"
    "nop                    \n\t"   // 47
    "nop                    \n\t"   // 48
    "dec  %[n]              \n\t"   // 49
    "brne 1b                \n\t"   // 51, next sbi done at 53
    "6:                     \n\t"
    : [lo] "+r"(lo), [hi] "+r"(hi), [n] "+r"(n), [d] "=&d"(d)
    : [port] "I"(_SFR_IO_ADDR(PORTB)), [bit] "I"(PB5));
}

static inline uint16_t dshotPacket(uint16_t value, bool telemetry) {
  uint16_t v = (value << 1) | (telemetry ? 1 : 0);
  uint16_t crc = (v ^ (v >> 4) ^ (v >> 8)) & 0x0F;
  return (v << 4) | crc;
}

ISR(TIMER1_COMPA_vect) {          // 1 kHz; interrupts are off inside an ISR
  if (!dshotOn) return;
  bool t = tlmRequest;
  tlmRequest = false;
  dshotSendFrame(dshotPacket(dshotValue, t));
}

void initDshotTimer() {
  TIMSK1 = 0;
  TCCR1A = 0;                     // normal port operation: D11 is driven by the routine above
  TCCR1B = 0;
  TCNT1 = 0;
  OCR1A = (F_CPU / 8 / 1000) - 1; // prescaler 8, CTC -> 1000 frames per second
  TCCR1B = _BV(WGM12) | _BV(CS11);
  TIFR1 = _BV(OCF1A);
  TIMSK1 = _BV(OCIE1A);
}

uint16_t usToDshot(uint16_t us) {
  if (us <= ESC_MIN_US) return 0;
  if (us >= ESC_MAX_US) return DSHOT_MAX_THROTTLE;
  return DSHOT_MIN_THROTTLE + (uint16_t)(((uint32_t)(us - ESC_MIN_US) * 1999UL) / 1000UL);
}

// ---------------------------------------------------------------- HX711 driver
class HX711Lite {
  byte dout, clk;
public:
  void begin(byte d, byte c) {
    dout = d;
    clk = c;
    pinMode(dout, INPUT_PULLUP);
    pinMode(clk, OUTPUT);
    digitalWrite(clk, LOW);
  }
  bool ready() const { return digitalRead(dout) == LOW; }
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

// ---------------------------------------------------------------- optical RPM
void onOptPulse() {
  uint32_t us = micros();
  if ((uint32_t)(us - opt.lastEdgeUs) >= opt.debounceUs) {
    opt.pulses++;
    opt.lastEdgeUs = us;
  }
}

// ---------------------------------------------------------------- state: ESC
enum Mode { DISARMED, ARMING, ARMED_IDLE, MANUAL };
Mode mode = DISARMED;
uint16_t pwmFrequency = 50;       // reported only
uint16_t pulseUs = ESC_MIN_US;    // throttle asked for, 1000-2000 scale
uint32_t signalOffAt = 0, signalOnMs = 0;
uint32_t lastHB = 0, armStart = 0, armDuration = 0, lastMotorReport = 0;
bool hbSeen = false, armStage2 = false;

// ---------------------------------------------------------------- state: telemetry
uint8_t tlmBuf[TLM_FRAME];
uint8_t tlmIdx = 0;
bool tlmAwaiting = false, tlmHave = false, tlmLinkOk = false, tlmLostSaid = false;
uint32_t lastTlmReqMs = 0, lastTlmMs = 0;
uint32_t tlmOk = 0, tlmBad = 0, tlmMissed = 0;
uint8_t escTempC = 0;
float escVolts = 0.0f, escAmps = 0.0f;
uint16_t escMah = 0;
uint32_t escErpm = 0;

// ---------------------------------------------------------------- state: thrust / rpm
uint16_t pprOpt = 2;
uint16_t polePairs = 21;         // Vector Technics 8020 Pro: 36N / 42P -> 21 pole pairs
uint16_t outputMs = 100;
float factor = 0.0f;
bool calibrated = false;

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

bool bgSettling = false;
uint32_t lastBgMs = 0, bgSelectMs = 0;
float bgAvg = 0.0f;

char rx[48];
byte rxLen = 0;
bool rxOverflow = false;

// ---------------------------------------------------------------- settings
void saveSettings() {
  stored.magic = MAGIC;
  stored.factor = calibrated ? factor : 0.0f;
  stored.pprOpt = pprOpt;
  stored.pprBemf = polePairs;
  stored.outputMs = outputMs;
  EEPROM.put(0, stored);           // V17's Mauch fields go back unchanged
}

void loadSettings() {
  EEPROM.get(0, stored);
  if (stored.magic != MAGIC) {     // fresh EEPROM: neutral Mauch fields for V17
    stored.vMult = 1.0f;
    stored.ampPerV = 1.0f;
    stored.ampOffsetV = 0.0f;
    stored.pwrCal = 0;
    return;
  }
  if (isfinite(stored.factor) && fabs(stored.factor) >= 1.0f) { factor = stored.factor; calibrated = true; }
  if (stored.pprOpt >= 1 && stored.pprOpt <= 1000) pprOpt = stored.pprOpt;
  if (stored.pprBemf >= 1 && stored.pprBemf <= 1000) polePairs = stored.pprBemf;
  if (stored.outputMs == 50 || stored.outputMs == 100 || stored.outputMs == 200 || stored.outputMs == 500
      || stored.outputMs == 1000)
    outputMs = stored.outputMs;
}

// ---------------------------------------------------------------- ESC output
void writeThrottle(uint16_t us) {
  pulseUs = constrain(us, ESC_MIN_US, ESC_MAX_US);
  uint16_t v = usToDshot(pulseUs);
  noInterrupts();
  dshotValue = v;
  interrupts();
}

void setSignal(bool on) {
  if (on == dshotOn) return;
  dshotOn = on;                    // one byte: atomic
  if (on) {
    signalOnMs = millis();
    tlmLinkOk = false;
    tlmLostSaid = false;
    Serial.println(F("STATUS,ESC_SIGNAL_ON_DSHOT0"));
  } else {
    digitalWrite(ESC_PIN, LOW);
    tlmAwaiting = false;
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
  writeThrottle(ESC_MIN_US);
  bool wasRunning = mode != DISARMED;
  mode = DISARMED;
  signalOffAt = millis() + SIGNAL_OFF_DELAY_MS;
  if (wasRunning) {
    Serial.print(F("STOPPED,"));
    Serial.println(why);
  }
  motorReport();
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

bool tlmFresh(uint32_t now) {
  return tlmHave && (uint32_t)(now - lastTlmMs) <= TLM_STALE_MS;
}

float escRpm(uint32_t now) {
  return tlmFresh(now) ? (float)escErpm / (float)polePairs : 0.0f;
}

void sendTlm(uint32_t now) {
  Serial.print(F("TLM,"));
  Serial.print(now);
  Serial.print(',');
  Serial.print(escTempC);
  Serial.print(',');
  Serial.print(escMah);
  Serial.print(',');
  Serial.print(escErpm);
  Serial.print(',');
  if (tlmHave) Serial.print(now - lastTlmMs);
  else Serial.print(F("-1"));
  Serial.print(',');
  Serial.print(tlmOk);
  Serial.print(',');
  Serial.print(tlmBad);
  Serial.print(',');
  Serial.print(tlmMissed);
  Serial.print(',');
  noInterrupts();
  uint16_t v = dshotValue;
  bool on = dshotOn;
  interrupts();
  if (on) Serial.println(v);
  else Serial.println(F("OFF"));
}

// ---------------------------------------------------------------- commands
bool motorCommand(char *s) {
  if (!strcmp(s, "STOP") || !strcmp(s, "DISARM")) { stopMotor(F("USER")); return true; }
  if (!strcmp(s, "HB")) { lastHB = millis(); hbSeen = true; return true; }
  if (!strcmp(s, "ID")) { Serial.println(F("INFO,STATIC_STAND_MEGA_APD_V1")); return true; }
  if (!strcmp(s, "GETMOTOR")) { motorReport(); return true; }

  if (!strcmp(s, "ARM") || !strcmp(s, "ESCARM")) {
    if (mode != DISARMED) { sendError(F("DISARM_FIRST")); return true; }
    if (!heartbeatRecent()) { sendError(F("HEARTBEAT_REQUIRED")); return true; }
    writeThrottle(ESC_MIN_US);
    setSignal(true);
    mode = ARMING;
    armStart = millis();
    armStage2 = false;
    armDuration = !strcmp(s, "ESCARM") ? ESCARM_MS : ARM_MS;
    Serial.println(F("STATUS,ARM_LOW_DSHOT0"));
    motorReport();
    return true;
  }
  if (!strcmp(s, "REINIT")) {
    if (mode != DISARMED) { sendError(F("DISARM_FIRST")); return true; }
    writeThrottle(ESC_MIN_US);
    initDshotTimer();
    Serial.println(F("STATUS,DSHOT300_REINITIALIZED_ZERO"));
    motorReport();
    return true;
  }
  long n;
  if (!strncmp(s, "FREQ,", 5)) {
    if (mode != DISARMED) { sendError(F("DISARM_FIRST")); return true; }
    if (!parseLong(s + 5, n) || n < FREQ_MIN || n > FREQ_MAX) { sendError(F("INVALID_FREQ")); return true; }
    pwmFrequency = (uint16_t)n;
    Serial.println(F("STATUS,FREQ_NOT_USED_DSHOT300_1000_FRAMES_PER_S"));
    motorReport();
    return true;
  }
  if (!strncmp(s, "RUNPWM,", 7)) {
    if (mode != ARMED_IDLE && mode != MANUAL) { sendError(F("ARM_FIRST")); return true; }
    if (!heartbeatRecent()) { stopMotor(F("HEARTBEAT")); return true; }
    if (!parseLong(s + 7, n) || n < ESC_MIN_US || n > ESC_MAX_US) { stopMotor(F("INVALID_PWM")); return true; }
    writeThrottle((uint16_t)n);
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
    polePairs = (uint16_t)v;
    saveSettings();
    Serial.print(F("ACK,PPR2,"));
    Serial.println(polePairs);
    return true;
  }
  if (!strcmp(s, "GETPPR2")) { Serial.print(F("PPR2,")); Serial.println(polePairs); return true; }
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
  if (!strcmp(s, "GETTLM")) { sendTlm(millis()); return true; }
  return false;
}

bool powerCommand(char *s) {
  if (!strncmp(s, "VMULT,", 6) || !strncmp(s, "AMPV,", 5) || !strncmp(s, "AOFS,", 5)
      || !strcmp(s, "IZERO") || !strcmp(s, "GETPWR")) {
    sendError(F("NOT_USED_APD_BUILD"));
    return true;
  }
  return false;
}

void handle(char *cmd) {
  for (char *p = cmd; *p; p++) *p = toupper(*p);
  if (motorCommand(cmd) || measureCommand(cmd) || powerCommand(cmd)) return;
  sendError(F("UNKNOWN_COMMAND"));
}

void readSerial() {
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
        rxOverflow = true;
        if (mode != DISARMED) stopMotor(F("LINE_OVERFLOW"));
      }
    }
  }
}

// ---------------------------------------------------------------- ESC telemetry
uint8_t crc8Update(uint8_t crc, uint8_t b) {
  crc ^= b;
  for (uint8_t i = 0; i < 8; i++) crc = (crc & 0x80) ? (uint8_t)((crc << 1) ^ 0x07) : (uint8_t)(crc << 1);
  return crc;
}

void parseTlmFrame(uint32_t now) {
  uint8_t crc = 0;
  for (uint8_t i = 0; i < TLM_FRAME - 1; i++) crc = crc8Update(crc, tlmBuf[i]);
  if (crc != tlmBuf[TLM_FRAME - 1]) { tlmBad++; return; }
  escTempC = tlmBuf[0];
  escVolts = (float)(((uint16_t)tlmBuf[1] << 8) | tlmBuf[2]) * 0.01f;
  escAmps = (float)(((uint16_t)tlmBuf[3] << 8) | tlmBuf[4]) * 0.01f;
  escMah = ((uint16_t)tlmBuf[5] << 8) | tlmBuf[6];
  escErpm = (uint32_t)(((uint16_t)tlmBuf[7] << 8) | tlmBuf[8]) * 100UL;
  tlmOk++;
  tlmHave = true;
  lastTlmMs = now;
}

void serviceTelemetry(uint32_t now) {
  while (Serial1.available()) {
    uint8_t b = (uint8_t)Serial1.read();
    if (!tlmAwaiting || tlmIdx >= TLM_FRAME) continue;   // not asked for: line noise, dropped
    tlmBuf[tlmIdx++] = b;
    if (tlmIdx == TLM_FRAME) {
      tlmAwaiting = false;
      parseTlmFrame(now);
    }
  }
  if (!dshotOn) return;

  if ((uint32_t)(now - lastTlmReqMs) >= TLM_PERIOD_MS) {
    if (tlmAwaiting) tlmMissed++;                        // last request got no full frame
    while (Serial1.available()) Serial1.read();          // start the next frame clean
    tlmIdx = 0;
    tlmAwaiting = true;
    lastTlmReqMs = now;
    tlmRequest = true;                                   // the next DShot frame asks for telemetry
  }

  bool fresh = tlmFresh(now);
  if (fresh) {
    if (!tlmLinkOk) Serial.println(F("STATUS,TLM_OK"));
    tlmLinkOk = true;
    tlmLostSaid = false;
  } else if (!tlmLostSaid && (tlmLinkOk || (uint32_t)(now - signalOnMs) >= TLM_GRACE_MS)) {
    Serial.println(F("STATUS,TLM_LOST"));   // lost while running, or never came after the signal started
    tlmLinkOk = false;
    tlmLostSaid = true;
  }
}

// ---------------------------------------------------------------- optical RPM
void updateRpm(RpmChannel &c, uint16_t ppr) {
  noInterrupts();
  uint32_t n = c.pulses;
  uint32_t edgeUs = c.lastEdgeUs;
  c.pulses = 0;
  interrupts();

  if (n > 0) {
    if (c.haveRef) {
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

// ---------------------------------------------------------------- Mega supply (diagnostic only)
uint16_t adcConvert() {
  ADCSRA |= _BV(ADSC);
  while (ADCSRA & _BV(ADSC)) {}
  return ADC;
}

void serviceBandgap(uint32_t now) {
  if (bgSettling) {
    if ((uint32_t)(now - bgSelectMs) < BANDGAP_SETTLE_MS) return;
    adcConvert();
    uint16_t b = adcConvert();
    if (b >= 150 && b <= 350) bgAvg = (bgAvg <= 0.0f) ? (float)b : bgAvg * 0.75f + (float)b * 0.25f;
    bgSettling = false;
    lastBgMs = now;
    return;
  }
  if ((uint32_t)(now - lastBgMs) >= BANDGAP_EVERY_MS) {
    ADCSRB &= ~_BV(MUX5);
    ADMUX = _BV(REFS0) | (BANDGAP_MUX & 0x1F);   // measure 1.1 V against AVcc
    bgSelectMs = now;
    bgSettling = true;
  }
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
  bool fresh = tlmFresh(nowMs);
  float v = fresh ? escVolts : 0.0f;
  float a = fresh ? escAmps : 0.0f;
  Serial.print(F("AUX,"));
  Serial.print(nowMs);
  Serial.print(',');
  Serial.print(opt.rpm, 1);
  Serial.print(',');
  Serial.print(escRpm(nowMs), 1);
  Serial.print(',');
  Serial.print(v, 3);
  Serial.print(',');
  Serial.print(a, 3);
  Serial.print(',');
  Serial.print(v * a, 2);
  Serial.print(',');
  Serial.println(bgAvg > 0.0f ? BANDGAP_V * 1024.0f / bgAvg : 0.0f, 3);
}

// ---------------------------------------------------------------- setup / loop
void setup() {
  MCUSR &= ~_BV(WDRF);
  wdt_disable();
  pinMode(ESC_PIN, OUTPUT);
  digitalWrite(ESC_PIN, LOW);      // no frames until ARM
  initDshotTimer();                // timer runs; frames only while dshotOn

  Serial.begin(115200);
  Serial1.begin(115200);           // ESC telemetry on RX1 (D19); TX1 (D18) is not connected
  pinMode(RPM_OPT_PIN, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(RPM_OPT_PIN), onOptPulse, FALLING);

  loadSettings();
  scale.begin(HX_DT, HX_SCK);
  uint32_t now = millis();
  lastSensorMs = lastOutputMs = lastRpmMs = now;
  lastBgMs = now - BANDGAP_EVERY_MS;

  Serial.println(F("INFO,STATIC_STAND_MEGA_APD_V1"));
  Serial.println(F("STATUS,BOOT_ESC_SIGNAL_OFF_UNTIL_ARM"));
  Serial.println(F("STATUS,DSHOT300_APD_TELEMETRY_BUILD"));
  if (!calibrated) Serial.println(F("STATE,UNCALIBRATED"));
  Serial.print(F("PPR,"));
  Serial.println(pprOpt);
  Serial.print(F("PPR2,"));
  Serial.println(polePairs);
  Serial.print(F("RATE,"));
  Serial.println(1000 / outputMs);
  motorReport();
}

void loop() {
  uint32_t now = millis();

  // ---- ESC safety and timing
  if (mode != DISARMED && (uint32_t)(now - lastHB) > HB_TIMEOUT_MS) stopMotor(F("HEARTBEAT_TIMEOUT"));
  if (mode == ARMING) {
    if (!armStage2 && (uint32_t)(now - armStart) >= ARM_LOW_STAGE_MS) {
      armStage2 = true;
      Serial.println(F("STATUS,ARM_IDLE_DSHOT0"));
    }
    if ((uint32_t)(now - armStart) >= armDuration) {
      mode = ARMED_IDLE;
      Serial.println(F("STATUS,ARM_SIGNAL_COMPLETE_NOT_ESC_CONFIRMATION"));
      motorReport();
    }
  }
  if (mode == DISARMED && dshotOn && (int32_t)(now - signalOffAt) >= 0) setSignal(false);

  readSerial();

  now = millis();
  serviceTelemetry(now);

  // ---- measurement
  if ((uint32_t)(now - lastRpmMs) >= RPM_UPDATE_MS) {
    lastRpmMs = now;
    updateRpm(opt, pprOpt);
  }

  if ((int32_t)(now - hxRetryAt) >= 0 && scale.ready()) {
    long raw;
    if (scale.read(raw)) processSample(raw);
    else hxRetryAt = now + HX_RETRY_MS;
  }

  serviceBandgap(now);

  now = millis();
  if ((uint32_t)(now - lastSensorMs) > NO_SAMPLE_TIMEOUT_MS && !sensorFault) {
    sensorFault = true;
    freshSample = false;
    if (op != NORMAL) {
      if (opIsBootTare) bootTarePending = true;
      op = NORMAL;
      sendError(F("HX711_TIMEOUT_DURING_TARE_OR_CAL"));
    } else {
      sendError(F("HX711_NOT_READY"));
    }
  }

  // ---- reports
  if ((uint32_t)(now - lastOutputMs) >= outputMs) {
    lastOutputMs += outputMs;
    if ((uint32_t)(now - lastOutputMs) >= outputMs) lastOutputMs = now;
    if (freshSample && !sensorFault && op == NORMAL) {
      sendThrust(now);
      freshSample = false;
    }
    sendAux(now);
    sendTlm(now);
  }
  if ((uint32_t)(now - lastMotorReport) >= MOTOR_REPORT_MS && Serial.availableForWrite() >= 48) {
    lastMotorReport = now;
    motorReport();
  }
}
