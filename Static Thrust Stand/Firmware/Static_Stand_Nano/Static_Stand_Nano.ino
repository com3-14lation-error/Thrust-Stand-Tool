/*
  Pushpak Static Thrust Stand - Arduino Nano (measurement only)  V16

  Wiring
    HX711   VCC -> 5V   GND -> GND   SCK/CLK -> D3   DT/DOUT -> D4
            Load cell E+/E-/A+/A- go to the HX711 only.
    E18-D80NK  brown -> 5V   blue -> GND   black (signal) -> D2
            Open-collector output: the internal pull-up is enabled; add 10 kOhm D2 -> 5V
            if the wire is long or the reading is noisy.
    The ESC signal is NOT connected to this board (it goes to the Mega, D11).

  Serial 115200 baud, one text line per message (matches Software\stand_protocol.py).
    Sends   DATA,<ms>,<raw>,<kg>,<N>,<rpm>,<ppr>   calibrated sample
            RAW,<ms>,<raw>,<rpm>                    not calibrated yet
            INFO,NANO_THRUST_RPM_V16                at start-up
            STATE,TARING | CALIBRATING | UNCALIBRATED | HX711_READY
            ACK,TARE   ACK,CALG,<counts/kg>   ACK,PPR,<n>   ACK,RATE,<hz>
            CAL,<counts/kg> | CAL,UNCALIBRATED   PPR,<n>   RATE,<hz>   ERR,<reason>
    Accepts TARE   CALG,<grams>   GETCAL   PPR,<1-1000>   GETPPR   RATE,<1|2|5|10|20>   GETRATE

  Behaviour
    * Tares itself at every start-up (opening the USB port restarts the Nano):
      keep the stand unloaded and the propeller still while connecting.
    * The calibration factor (counts per kg) and pulses/rev are kept in EEPROM.
      The EEPROM layout is the same as the earlier V15 firmware, so an existing
      calibration carries over.
    * A line is sent only for a fresh HX711 sample: no made-up thrust values.
    * RPM is measured from the time between sensor pulses (not by counting pulses
      in a fixed window), so it stays precise at low speed. It is updated every
      250 ms and drops to 0 after 1 s without a pulse.
    * No libraries needed.
*/

#include <EEPROM.h>
#include <math.h>

// ---------------------------------------------------------------- pins / limits
const byte HX_DT = 4;
const byte HX_SCK = 3;
const byte RPM_PIN = 2;                       // INT0

const float GRAVITY = 9.80665f;
const uint32_t RPM_UPDATE_MS = 250;
const uint32_t RPM_ZERO_AFTER_US = 1000000UL; // no pulse for 1 s -> 0 rpm
const uint32_t DEBOUNCE_US = 500;             // ignores edges closer than 0.5 ms (max 2000 pulses/s)
const uint32_t NO_SAMPLE_TIMEOUT_MS = 2000;   // HX711 silent this long -> error
const uint8_t AVG_SAMPLES = 10;               // samples averaged for TARE and CALG

// Same layout and magic as V15, so a stored calibration is kept.
const uint32_t MAGIC = 0x54525039UL;
struct Settings {
  uint32_t magic;
  float factor;   // counts per kg
  uint16_t ppr;
};

// ---------------------------------------------------------------- HX711 driver
class HX711Lite {
  byte dout, clk;
public:
  void begin(byte d, byte c) {
    dout = d;
    clk = c;
    pinMode(dout, INPUT);
    pinMode(clk, OUTPUT);
    digitalWrite(clk, LOW);   // CLK held high > 60 us would power the chip down
  }
  bool ready() const { return digitalRead(dout) == LOW; }
  // Call only when ready(). 24-bit two's complement, MSB first; 25th pulse = channel A, gain 128.
  long read() {
    uint32_t value = 0;
    noInterrupts();
    for (byte i = 0; i < 24; i++) {
      digitalWrite(clk, HIGH);
      value = (value << 1) | (digitalRead(dout) == HIGH ? 1UL : 0UL);
      digitalWrite(clk, LOW);
    }
    digitalWrite(clk, HIGH);
    digitalWrite(clk, LOW);
    interrupts();
    if (value & 0x800000UL) value |= 0xFF000000UL;
    return (long)value;
  }
};
HX711Lite scale;

// ---------------------------------------------------------------- state
volatile uint32_t isrPulses = 0;
volatile uint32_t isrLastEdgeUs = 0;

uint16_t ppr = 1;
uint16_t outputMs = 100;          // 10 lines/s by default
float factor = 0.0f;
bool calibrated = false;

long lastRaw = 0;
long offset = 0;
bool freshSample = false;         // a sample not yet sent
bool sensorFault = false;
uint32_t lastSensorMs = 0, lastOutputMs = 0, lastRpmMs = 0;

float rpm = 0.0f;
bool haveRefEdge = false;
uint32_t refEdgeUs = 0;

enum Operation { NORMAL, TARING, CALIBRATING };
Operation op = NORMAL;
uint8_t opCount = 0;
int64_t opSum = 0;
float targetMassKg = 0.0f;

char rx[40];
byte rxLen = 0;
bool rxOverflow = false;

// ---------------------------------------------------------------- helpers
void onPulse() {
  uint32_t us = micros();
  if ((uint32_t)(us - isrLastEdgeUs) >= DEBOUNCE_US) {
    isrPulses++;
    isrLastEdgeUs = us;
  }
}

void saveSettings() {
  Settings s = {MAGIC, factor, ppr};
  EEPROM.put(0, s);
}

void sendError(const __FlashStringHelper *reason) {
  Serial.print(F("ERR,"));
  Serial.println(reason);
}

void startTare() {
  op = TARING;
  opSum = 0;
  opCount = 0;
  freshSample = false;
  Serial.println(F("STATE,TARING"));
}

bool parseLong(const char *s, long &out) {
  char *end;
  out = strtol(s, &end, 10);
  return end != s && *end == 0;
}

// ---------------------------------------------------------------- commands
void handle(char *cmd) {
  for (char *p = cmd; *p; p++) *p = toupper(*p);

  if (!strcmp(cmd, "TARE")) {
    startTare();
    return;
  }
  if (!strncmp(cmd, "CALG,", 5)) {
    if (op != NORMAL) { sendError(F("BUSY")); return; }
    if (sensorFault || (uint32_t)(millis() - lastSensorMs) > 500) { sendError(F("HX711_NOT_READY")); return; }
    char *end;
    double grams = strtod(cmd + 5, &end);
    if (end == cmd + 5 || *end != 0 || !(grams > 0 && grams <= 1000000.0) || !isfinite(grams)) {
      sendError(F("INVALID_MASS_GRAMS"));
      return;
    }
    targetMassKg = (float)(grams / 1000.0);
    op = CALIBRATING;
    opSum = 0;
    opCount = 0;
    freshSample = false;
    Serial.println(F("STATE,CALIBRATING"));
    return;
  }
  if (!strcmp(cmd, "GETCAL")) {
    if (calibrated) { Serial.print(F("CAL,")); Serial.println(factor, 6); }
    else Serial.println(F("CAL,UNCALIBRATED"));
    return;
  }
  long v;
  if (!strncmp(cmd, "PPR,", 4)) {
    if (!parseLong(cmd + 4, v) || v < 1 || v > 1000) { sendError(F("INVALID_PPR")); return; }
    ppr = (uint16_t)v;
    saveSettings();
    Serial.print(F("ACK,PPR,"));
    Serial.println(ppr);
    return;
  }
  if (!strcmp(cmd, "GETPPR")) {
    Serial.print(F("PPR,"));
    Serial.println(ppr);
    return;
  }
  if (!strncmp(cmd, "RATE,", 5)) {
    if (!parseLong(cmd + 5, v) || (v != 1 && v != 2 && v != 5 && v != 10 && v != 20)) {
      sendError(F("INVALID_RATE"));
      return;
    }
    outputMs = (uint16_t)(1000 / v);
    lastOutputMs = millis();
    Serial.print(F("ACK,RATE,"));
    Serial.println(v);
    return;
  }
  if (!strcmp(cmd, "GETRATE")) {
    Serial.print(F("RATE,"));
    Serial.println(1000 / outputMs);
    return;
  }
  sendError(F("UNKNOWN_COMMAND"));
}

void readSerial() {
  while (Serial.available()) {
    char c = (char)Serial.read();
    if (c == '\n' || c == '\r') {
      if (rxLen && !rxOverflow) {
        rx[rxLen] = 0;
        handle(rx);
      }
      rxLen = 0;
      rxOverflow = false;
    } else if (!rxOverflow) {
      if (rxLen < sizeof(rx) - 1) rx[rxLen++] = c;
      else rxOverflow = true;          // too long: drop the whole line
    }
  }
}

// ---------------------------------------------------------------- measurement
void updateRpm(uint32_t nowMs) {
  if ((uint32_t)(nowMs - lastRpmMs) < RPM_UPDATE_MS) return;
  lastRpmMs = nowMs;
  noInterrupts();
  uint32_t n = isrPulses;
  uint32_t edgeUs = isrLastEdgeUs;
  isrPulses = 0;
  interrupts();

  if (n > 0) {
    if (haveRefEdge) {
      // n pulses arrived between the previous reference edge and this last edge.
      uint32_t dt = edgeUs - refEdgeUs;
      if (dt > 0) rpm = (60.0e6f * (float)n) / ((float)dt * (float)ppr);
    }
    refEdgeUs = edgeUs;
    haveRefEdge = true;
  } else if (!haveRefEdge || (uint32_t)(micros() - refEdgeUs) > RPM_ZERO_AFTER_US) {
    rpm = 0.0f;
    haveRefEdge = false;
  }
}

void processSample(long raw) {
  lastRaw = raw;
  lastSensorMs = millis();
  if (sensorFault) {
    sensorFault = false;
    Serial.println(F("STATE,HX711_READY"));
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

void sendSample(uint32_t nowMs) {
  if (!calibrated) {
    Serial.print(F("RAW,"));
    Serial.print(nowMs);
    Serial.print(',');
    Serial.print(lastRaw);
    Serial.print(',');
    Serial.println(rpm, 1);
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
  Serial.print(rpm, 1);
  Serial.print(',');
  Serial.println(ppr);
}

// ---------------------------------------------------------------- setup / loop
void setup() {
  Serial.begin(115200);
  pinMode(RPM_PIN, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(RPM_PIN), onPulse, FALLING);

  Settings s;
  EEPROM.get(0, s);
  if (s.magic == MAGIC && s.ppr >= 1 && s.ppr <= 1000) ppr = s.ppr;
  if (s.magic == MAGIC && isfinite(s.factor) && fabs(s.factor) >= 1.0f) {
    factor = s.factor;
    calibrated = true;
  }

  scale.begin(HX_DT, HX_SCK);
  lastSensorMs = lastOutputMs = lastRpmMs = millis();

  Serial.println(F("INFO,NANO_THRUST_RPM_V16"));
  if (!calibrated) Serial.println(F("STATE,UNCALIBRATED"));
  Serial.print(F("PPR,"));
  Serial.println(ppr);
  Serial.print(F("RATE,"));
  Serial.println(1000 / outputMs);
  startTare();
}

void loop() {
  readSerial();

  uint32_t now = millis();
  updateRpm(now);

  // Read only when the HX711 says a sample is ready: never wait for it.
  if (scale.ready()) processSample(scale.read());

  now = millis();
  if ((uint32_t)(now - lastSensorMs) > NO_SAMPLE_TIMEOUT_MS && !sensorFault) {
    sensorFault = true;
    freshSample = false;
    if (op != NORMAL) {
      op = NORMAL;
      sendError(F("HX711_TIMEOUT_DURING_TARE_OR_CAL"));
    } else {
      sendError(F("HX711_NOT_READY"));
    }
  }

  if ((uint32_t)(now - lastOutputMs) >= outputMs) {
    lastOutputMs = now;
    if (freshSample && !sensorFault && op == NORMAL) {
      sendSample(now);
      freshSample = false;
    }
  }
}
