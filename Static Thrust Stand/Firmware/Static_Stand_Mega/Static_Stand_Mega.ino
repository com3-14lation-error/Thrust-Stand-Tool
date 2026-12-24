/*
  Pushpak Static Thrust Stand - Arduino Mega 2560 (ESC control only)  V16

  Wiring
    ESC signal -> D11 (Timer1 output OC1A)     ESC signal GND -> Mega GND
    Do NOT connect the ESC signal to the Nano.
    A physical power cut-off for the ESC battery is still required.

  Serial 115200 baud, one text line per message (matches Software\stand_protocol.py).
    Sends   MOTOR,<ms>,<DISARMED|ARMING|ARMED_IDLE|MANUAL>,<pwm_us>,<freq_hz>   every 100 ms
            INFO,MEGA_ESC_V16   STATUS,<text>   STOPPED,<reason>   ERR,<reason>
    Accepts HB                 heartbeat from the PC (the app sends one every 250 ms)
            ARM                hold 1000 us for 5 s, then ARMED_IDLE
            ESCARM             same, 10 s (time to connect the ESC battery)
            STOP | DISARM      1000 us and DISARMED, immediately
            RUNPWM,<1000-2000> set the output (armed only)
            FREQ,<50-490>      PWM frequency (disarmed only)
            REINIT             restart the PWM timer at 1000 us (disarmed only)
            ID | GETMOTOR

  Safety
    * Output is always 1000-2000 us. It starts at 1000 us and stays there unless armed.
    * ARM and RUNPWM are refused unless a heartbeat arrived in the last 750 ms.
    * Armed and no heartbeat for 1.5 s -> STOPPED,HEARTBEAT_TIMEOUT (PC crashed or USB pulled).
    * A RUNPWM value out of range, or a command line too long, stops the motor.
    * No ramps here: the PC plays ramps and sweeps as a stream of RUNPWM commands.
    * No ESC throttle-range calibration routine (calibrate the ESC separately if it needs it).
    * The hardware watchdog is left off: some Mega bootloaders loop after a watchdog reset.
    * No libraries needed.
*/

#include <Arduino.h>
#include <avr/wdt.h>

const int THROTTLE_PIN = 11;            // OC1A on the Mega 2560
const int ESC_MIN_US = 1000;
const int ESC_MAX_US = 2000;
const uint32_t HB_REQUIRED_MS = 750;    // ARM / RUNPWM need a heartbeat this recent
const uint32_t HB_TIMEOUT_MS = 1500;    // armed and silent this long -> stop
const uint32_t ARM_MS = 5000;
const uint32_t ESCARM_MS = 10000;
const uint32_t ARM_LOW_STAGE_MS = 3000; // STATUS message only; output stays 1000 us
const uint32_t REPORT_MS = 100;

enum Mode { DISARMED, ARMING, ARMED_IDLE, MANUAL };
Mode mode = DISARMED;
uint16_t pwmFrequency = 50;
uint16_t pulseUs = ESC_MIN_US;

uint32_t lastHB = 0, armStart = 0, armDuration = 0, lastReport = 0;
bool hbSeen = false, armStage2 = false;

char line[48];
byte used = 0;
bool overflow = false;

// ---------------------------------------------------------------- PWM (Timer1, mode 14)
void initPWM() {
  TCCR1A = 0;
  TCCR1B = 0;
  pinMode(THROTTLE_PIN, OUTPUT);
  digitalWrite(THROTTLE_PIN, LOW);
  TCNT1 = 0;
  ICR1 = (F_CPU / (8UL * pwmFrequency)) - 1;   // prescaler 8: 0.5 us per tick at 16 MHz
  OCR1A = ESC_MIN_US * 2;
  TCCR1A = _BV(COM1A1) | _BV(WGM11);           // fast PWM, TOP = ICR1, non-inverting on OC1A
  TCCR1B = _BV(WGM13) | _BV(WGM12) | _BV(CS11);
}

void writePWM(int us) {
  pulseUs = constrain(us, ESC_MIN_US, ESC_MAX_US);
  OCR1A = pulseUs * 2;                          // double-buffered: changes at the next period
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

void report() {
  Serial.print(F("MOTOR,"));
  Serial.print(millis());
  Serial.print(',');
  Serial.print(stateName());
  Serial.print(',');
  Serial.print(pulseUs);
  Serial.print(',');
  Serial.println(pwmFrequency);
}

void stopMotor(const __FlashStringHelper *why) {
  writePWM(ESC_MIN_US);
  mode = DISARMED;
  Serial.print(F("STOPPED,"));
  Serial.println(why);
  report();
}

void sendError(const __FlashStringHelper *reason) {
  Serial.print(F("ERR,"));
  Serial.println(reason);
}

bool heartbeatRecent() {
  return hbSeen && (uint32_t)(millis() - lastHB) <= HB_REQUIRED_MS;
}

bool parseLong(const char *s, long &out) {
  char *end;
  out = strtol(s, &end, 10);
  return end != s && *end == 0;
}

// ---------------------------------------------------------------- commands
void command(char *s) {
  for (char *p = s; *p; p++) *p = toupper(*p);

  if (!strcmp(s, "STOP") || !strcmp(s, "DISARM")) { stopMotor(F("USER")); return; }
  if (!strcmp(s, "HB")) { lastHB = millis(); hbSeen = true; return; }
  if (!strcmp(s, "ID")) { Serial.println(F("INFO,MEGA_ESC_V16")); return; }
  if (!strcmp(s, "GETMOTOR")) { report(); return; }

  if (!strcmp(s, "ARM") || !strcmp(s, "ESCARM")) {
    if (mode != DISARMED) { sendError(F("DISARM_FIRST")); return; }
    if (!heartbeatRecent()) { sendError(F("HEARTBEAT_REQUIRED")); return; }
    writePWM(ESC_MIN_US);
    mode = ARMING;
    armStart = millis();
    armStage2 = false;
    armDuration = !strcmp(s, "ESCARM") ? ESCARM_MS : ARM_MS;
    Serial.println(F("STATUS,ARM_LOW_1000"));
    report();
    return;
  }
  if (!strcmp(s, "REINIT")) {
    if (mode != DISARMED) { sendError(F("DISARM_FIRST")); return; }
    initPWM();
    writePWM(ESC_MIN_US);
    Serial.println(F("STATUS,PWM_REINITIALIZED_LOW_1000"));
    report();
    return;
  }

  long n;
  if (!strncmp(s, "FREQ,", 5)) {
    if (mode != DISARMED) { sendError(F("DISARM_FIRST")); return; }
    if (!parseLong(s + 5, n) || n < 50 || n > 490) { sendError(F("INVALID_FREQ")); return; }
    pwmFrequency = (uint16_t)n;
    initPWM();
    writePWM(ESC_MIN_US);
    report();
    return;
  }
  if (!strncmp(s, "RUNPWM,", 7)) {
    if (mode != ARMED_IDLE && mode != MANUAL) { sendError(F("ARM_FIRST")); return; }
    if (!heartbeatRecent()) { stopMotor(F("HEARTBEAT")); return; }
    if (!parseLong(s + 7, n) || n < ESC_MIN_US || n > ESC_MAX_US) { stopMotor(F("INVALID_PWM")); return; }
    writePWM((int)n);
    mode = (n == ESC_MIN_US) ? ARMED_IDLE : MANUAL;
    report();
    return;
  }
  sendError(F("UNKNOWN_COMMAND"));
}

void readSerial() {
  // At most 64 characters per loop so the timing checks below always run.
  for (byte i = 0; i < 64 && Serial.available(); i++) {
    char c = (char)Serial.read();
    if (c == '\r' || c == '\n') {
      if (used && !overflow) {
        line[used] = 0;
        command(line);
      }
      used = 0;
      overflow = false;
    } else if (!overflow) {
      if (used < sizeof(line) - 1) {
        line[used++] = c;
      } else {
        overflow = true;
        if (mode != DISARMED) stopMotor(F("LINE_OVERFLOW"));
      }
    }
  }
}

// ---------------------------------------------------------------- setup / loop
void setup() {
  MCUSR &= ~_BV(WDRF);   // clear an inherited watchdog reset flag and keep the watchdog off
  wdt_disable();
  initPWM();             // 1000 us on D11 before anything else
  writePWM(ESC_MIN_US);
  Serial.begin(115200);
  Serial.println(F("INFO,MEGA_ESC_V16"));
  Serial.println(F("STATUS,BOOT_LOW_1000_50HZ"));
  report();
}

void loop() {
  uint32_t now = millis();

  if (mode != DISARMED && (uint32_t)(now - lastHB) > HB_TIMEOUT_MS) stopMotor(F("HEARTBEAT_TIMEOUT"));

  if (mode == ARMING) {
    if (!armStage2 && (uint32_t)(now - armStart) >= ARM_LOW_STAGE_MS) {
      armStage2 = true;
      Serial.println(F("STATUS,ARM_IDLE_1000"));
    }
    if ((uint32_t)(now - armStart) >= armDuration) {
      mode = ARMED_IDLE;
      Serial.println(F("STATUS,ARM_SIGNAL_COMPLETE_NOT_ESC_CONFIRMATION"));
      report();
    }
  }

  readSerial();

  now = millis();
  if ((uint32_t)(now - lastReport) >= REPORT_MS && Serial.availableForWrite() >= 48) {
    lastReport = now;
    report();
  }
}
