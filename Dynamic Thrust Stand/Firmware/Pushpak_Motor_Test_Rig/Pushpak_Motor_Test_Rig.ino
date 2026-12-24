#include <Wire.h>
#include <EEPROM.h>
#include <limits.h>

// -----------------------------------------------------------------------------
// SELF-CONTAINED DRIVERS
// No external HX711 or Adafruit ADS1X15 library is required.
// Only the Arduino core libraries Wire and EEPROM are used.
// Target board: Arduino Mega 2560 (Serial1 + Timer1/PIN 11 are used).
// -----------------------------------------------------------------------------

// Keeps USB telemetry flowing while a slow, motor-stopped routine (tare,
// load-cell calibration, current zero) blocks loop(). Defined after sendData().
void keepLinkAlive();

class HX711 {
public:
  HX711() : doutPin(255), sckPin(255), offset(0), scale(1.0f) {}

  void begin(uint8_t dout, uint8_t sck) {
    doutPin = dout;
    sckPin = sck;
    pinMode(sckPin, OUTPUT);
    pinMode(doutPin, INPUT);
    digitalWrite(sckPin, LOW);
  }

  bool is_ready() const {
    return doutPin != 255 && digitalRead(doutPin) == LOW;
  }

  long read() {
    unsigned long start = millis();
    while (!is_ready()) {
      if (millis() - start > 120UL) return 0;
      keepLinkAlive();
      delay(1);
    }

    uint32_t value = 0;
    noInterrupts();
    for (uint8_t i = 0; i < 24; i++) {
      digitalWrite(sckPin, HIGH);
      delayMicroseconds(1);
      value = (value << 1) | (digitalRead(doutPin) ? 1UL : 0UL);
      digitalWrite(sckPin, LOW);
      delayMicroseconds(1);
    }
    // 25th pulse selects Channel A, gain 128 for the next conversion.
    digitalWrite(sckPin, HIGH);
    delayMicroseconds(1);
    digitalWrite(sckPin, LOW);
    interrupts();

    if (value & 0x800000UL) value |= 0xFF000000UL;
    return (long)value;
  }

  long read_average(uint8_t times = 10) {
    if (times == 0) times = 1;
    long long sum = 0;
    uint8_t good = 0;
    for (uint8_t i = 0; i < times; i++) {
      long v = read();
      if (v != 0 || is_ready()) {
        sum += v;
        good++;
      }
    }
    return good ? (long)(sum / good) : 0;
  }

  double get_value(uint8_t times = 1) {
    return (double)read_average(times) - (double)offset;
  }

  float get_units(uint8_t times = 1) {
    if (fabs(scale) < 0.000001f) return 0.0f;
    return (float)(get_value(times) / (double)scale);
  }

  void tare(uint8_t times = 10) {
    long avg = read_average(times);
    if (avg != 0) offset = avg;
  }

  void set_scale(float value = 1.0f) { scale = value; }
  float get_scale() const { return scale; }
  long get_offset() const { return offset; }

private:
  uint8_t doutPin;
  uint8_t sckPin;
  long offset;
  float scale;
};

void serviceRampDuringSlowRead();  // cooperative motor/sweep service during ADC polls
void updateArduinoSweepTest();  // the step holds must not wait behind I2C retries
void disableAirspeedBus(const __FlashStringHelper *reason);

// ADS1115 single-shot acquisition, based on measured hardware diagnostics.
// An ADS1115 conversion register retains the PREVIOUS channel's sample while
// OS (conversion-ready) is 0. Never read/return that stale conversion.
// Start exactly ONE conversion per requested channel, then poll OS until ready.
// The user's board takes longer than nominal advertised sample periods.
// ADC failures return INVALID_ADC; they are not represented as zero amps/volts.
#define GAIN_ONE 1
#define RATE_ADS1115_128SPS 0x0080
class Adafruit_ADS1115 {
public:
  Adafruit_ADS1115(uint8_t address = 0x48) : addr(address), dataRateBits(RATE_ADS1115_128SPS) {}
  bool begin() {
    Wire.beginTransmission(addr);
    return Wire.endTransmission() == 0;
  }
  void setGain(int) { /* Fixed +/-4.096 V, 125 uV/count. */ }
  void setDataRate(uint16_t bits) { dataRateBits = bits & 0x00E0; }
  static const int16_t INVALID_ADC = INT16_MIN;

  int16_t readADC_SingleEnded(uint8_t channel) {
    if (channel > 3) return INVALID_ADC;
    const uint16_t mux = ((uint16_t)(0x04 + channel)) << 12;
    const uint16_t cfg = 0x8000 | mux | 0x0200 | 0x0100 | dataRateBits | 0x0003;
    // The bench diagnostic showed valid samples only when OS=1, and occasional
    // I2C write/read failures. Retry the *whole* conversion, never return a
    // cached conversion from the other mux channel.
    for (uint8_t attempt = 0; attempt < 3; ++attempt) {
      if (!writeRegister(0x01, cfg)) { delay(3); continue; }
      unsigned long start = millis();
      bool retry = false;
      while (millis() - start < 120UL) {
        serviceRampDuringSlowRead();
        uint16_t status = 0;
        if (!readRegister(0x01, status)) { retry = true; break; }
        // Match channel, PGA, data rate and single-shot mode, ignoring OS.
        const uint16_t cfgMask = 0x7FE3;
        if ((status & cfgMask) != (cfg & cfgMask)) { retry = true; break; }
        // Wait at least a complete nominal sample period before accepting OS.
        // This protects against a stale ready flag near a channel switch.
        if (status & 0x8000) {
          if (millis() - start >= 9UL) {
            uint16_t result = 0;
            if (readRegister(0x00, result)) return (int16_t)result;
            retry = true;
            break;
          }
        }
        delay(2);
      }
      (void)retry;
      delay(3);
    }
    return INVALID_ADC;
  }
private:
  uint8_t addr;
  uint16_t dataRateBits;
  bool writeRegister(uint8_t reg, uint16_t value) {
    // Retry intermittent I2C transaction failures without fabricating samples.
    for (uint8_t attempt = 0; attempt < 3; ++attempt) {
      Wire.beginTransmission(addr);
      Wire.write(reg);
      Wire.write((uint8_t)(value >> 8));
      Wire.write((uint8_t)(value & 0xFF));
      if (Wire.endTransmission() == 0) return true;
      delay(2);
    }
    return false;
  }
  bool readRegister(uint8_t reg, uint16_t &value) {
    for (uint8_t attempt = 0; attempt < 3; ++attempt) {
      Wire.beginTransmission(addr);
      Wire.write(reg);
      if (Wire.endTransmission(false) == 0) {
        if (Wire.requestFrom((int)addr, 2) == 2 && Wire.available() >= 2) {
          value = ((uint16_t)Wire.read() << 8) | (uint16_t)Wire.read();
          return true;
        }
        while (Wire.available()) Wire.read();
      }
      delay(2);
    }
    return false;
  }
};

Adafruit_ADS1115 ads;
HX711 thrust_scale, torque_l_scale, torque_r_scale;

const int THROTTLE_PIN = 11;
const int RPM_PIN = 2;
const int THRUST_DT = 4, THRUST_SCK = 5;
const int TORQUE_L_DT = 6, TORQUE_L_SCK = 7;
const int TORQUE_R_DT = 8, TORQUE_R_SCK = 9;
const long USB_BAUD = 115200;
const long TELEMETRY_BAUD = 57600;

// Factory/default calibration values. Runtime calibration can replace these
// and save them to EEPROM from the GUI.
const float DEFAULT_CAL_THRUST = 92.05;
const float DEFAULT_CAL_TORQUE_L = 189.19;
const float DEFAULT_CAL_TORQUE_R = 184.19;
const float DEFAULT_VOLT_SCALE = 19.25400;
const float DEFAULT_CURRENT_A_PER_V = 76.44267;

float cal_thrust = DEFAULT_CAL_THRUST;
float cal_torque_l = DEFAULT_CAL_TORQUE_L;
float cal_torque_r = DEFAULT_CAL_TORQUE_R;
float volt_scale = DEFAULT_VOLT_SCALE;
float current_a_per_v = DEFAULT_CURRENT_A_PER_V;

// Torque combine modes:
// 0=AUTO, 1=R-L, 2=L-R, 3=R+L, 4=-(R+L)
int torqueCombineMode = 0;

const uint32_t LEGACY_LOADCAL_MAGIC = 0x50534B31UL; // old sketch "PSK1"
const uint32_t CALDATA_MAGIC_V2 = 0x50534B32UL;     // prior sketch "PSK2"
const uint32_t CALDATA_MAGIC_V3 = 0x50534B33UL;     // new sketch "PSK3", stores zero offset

struct LegacyLoadCellCalibrationData {
  uint32_t magic;
  float thrust;
  float torqueL;
  float torqueR;
};

struct CalibrationDataV3 {
  uint32_t magic;
  float thrust;
  float torqueL;
  float torqueR;
  float voltageScale;
  float currentAPerV;
  int16_t torqueMode;
  uint16_t reserved;
  float currentZeroRaw;
  uint8_t currentZeroValid;
};

struct CalibrationDataV2 {
  uint32_t magic;
  float thrust;
  float torqueL;
  float torqueR;
  float voltageScale;
  float currentAPerV;
  int16_t torqueMode;
  uint16_t reserved;
};

const float ADS_BIT_VOLT = 0.000125;
const int DLVR_ADDR = 0x28;
// Motor-test-safe default: airspeed transactions are opt-in (GUI button / i1).
// This allows isolation of I2C traffic without unplugging sensor wires live.
// Turning airspeed off does not electrically isolate a device: if pullups / ground
// / power are incompatible, the physical bus must still be corrected.
bool airspeedI2cEnabled = false;
bool airspeedHealthy = false;
uint8_t airspeedConsecutiveFailures = 0;
uint8_t adcConsecutiveFaultsWhileAirspeed = 0;
// When I2C airspeed is enabled while idle, compare fresh A0 against its
// immediately preceding baseline. A large jump without motor commands is a
// possible shared-ground/pull-up fault, NOT a valid new motor-current sample.
float airspeedEnableCurrentRaw = NAN;
uint8_t airspeedBaselineSamplesLeft = 0;
uint8_t airspeedBaselineShiftCount = 0;
bool airspeedCurrentBaselineFaultLatched = false;
unsigned long lastCurrentAdcGoodMs = 0;
unsigned long lastAirspeedGoodMs = 0;
const unsigned long AIRSPEED_FRESH_MAX_MS = 600UL;
const uint8_t AIRSPEED_FAILURE_LIMIT = 3;
// Airspeed tare (zero-airflow offset) acceptance. DLVR zero is nominally 8192
// counts (about 0.19 Pa per count with the conversion used below).
const uint8_t AIRSPEED_TARE_SAMPLES = 20;
const uint8_t AIRSPEED_TARE_MIN_GOOD = 16;
const uint16_t AIRSPEED_TARE_MAX_SPREAD = 60;    // unsteady air if exceeded
const float AIRSPEED_TARE_MAX_DEVIATION = 800.0f; // airflow or sensor fault if exceeded

float airspeed_ms = 0, pressure_pa = 0, pressure_offset = 8192.0, air_density = 1.225;
float torque_arm_cm = 10.0;
float voltage = 0, filteredCurrent = 0, thrust_g = 0, net_torque_gcm = 0, rpm = 0;
float torque_l_g = 0, torque_r_g = 0;
bool bypassArduinoTorque = false;
unsigned long lastThrustReadyMs = 0;
uint32_t thrustSequence = 0;
float thrust_idle_offset_g = 0;
float torque_idle_offset_gcm = 0;
int rawVolt = 0, rawCurr = 0;
long cSum = 0, vSum = 0;
int powerSampleCounter = 0;
int powerChannelToggle = 0;
float lastGoodVoltRaw = 0;
float voltageCandidateRaw = 0;
int voltageStepCandidateCount = 0;
const int powerSamplesToAverage = 16;
float currentOffset = 123.4;
bool currentZeroConfirmed = false;
float idleNoiseOffset = 123.4;
int currentPWM = 1000, targetPWM = 1000;
float currentPWMUs = 1000.0;
int pwmFrequency = 50;
bool escArmed = false, isStopping = false;
// The ESC signal is OFF (pin held low, no pulses) until the operator arms.
// The Arduino can be powered from the battery's 5 V BEC before the PC connects,
// and an idle pulse sent from power-up would arm the ESC with nobody at the GUI.
bool escSignalOn = false;
unsigned long lastRampTime = 0, lastUsbSend = 0, lastTelemetrySend = 0;
unsigned long rampStartTime = 0, selectedRampTimeMs = 10000;
unsigned long rampStartMicros = 0;
unsigned long lastSensorUpdate = 0;
int sensorStep = 0;
int rampStartPWM = 1000;
float rampStartPWMUs = 1000.0;
bool rampActive = false;
bool smoothRampEnabled = false;
bool externalFcLogging = false;
float minVoltageDuringTest = 100.0;
bool autoTestActive = false;
int autoTestPhase = 0;
int autoTestTargetPWM = 1000;
unsigned long autoTestHoldMs = 0;
unsigned long autoTestRampDownMs = 0;
unsigned long autoTestPhaseStartMs = 0;
bool sweepTestActive = false;
int sweepTestPhase = 0;
int sweepTargetPWM = 1000;
int sweepStartPWM = 1000;
bool sweepRangeMode = false;
int sweepStepPWM = 50;
unsigned long sweepStepHoldMs = 1000;
unsigned long sweepTopHoldMs = 5000;
unsigned long sweepRampDownMs = 5000;
unsigned long sweepPhaseStartMs = 0;

String serialBuffer = "";
String telemetryBuffer = "";
bool serialOverflow = false;
bool telemetryOverflow = false;

// Host link watchdog. Once a host has sent a heartbeat ('n'), losing every
// command/heartbeat byte for HOST_LINK_TIMEOUT_MS while the motor is active
// ramps the motor down and disarms. Serial-monitor use without heartbeats is
// unaffected until the first 'n' is received.
const unsigned long HOST_LINK_TIMEOUT_MS = 3000UL;
const unsigned long HOST_LINK_LOST_RAMP_MS = 1000UL;
bool hostHeartbeatSeen = false;
unsigned long lastHostRxMs = 0;

enum TimedAction {
  ACTION_NONE,
  ACTION_ARM,
  ACTION_ESC_ARM,
  ACTION_ESC_CAL
};

TimedAction timedAction = ACTION_NONE;
int timedActionStep = 0;
unsigned long timedActionStartMs = 0;

volatile unsigned long lastPulseMicros = 0, pulseInterval = 0, rpmPulseCount = 0;
volatile bool rpmPulseUpdated = false;

const int ESC_DISARM_US = 1000;
const int ESC_MIN_US = 1000;
const int ESC_MAX_US = 2000;
const unsigned long MIN_RAMP_TIME_MS = 500;
const unsigned long MAX_RAMP_TIME_MS = 30000;
const int SAFE_MAX_PWM_US = 2000;
const float IDLE_THRUST_DEADBAND_G = 3.0;
const float IDLE_TORQUE_DEADBAND_GCM = 15.0;
const float TORQUE_FILTER_ALPHA = 0.15;
const float IDLE_AUTOZERO_ALPHA = 0.02;
const float CURRENT_DEADBAND_A = 0.02;
const float CURRENT_FILTER_ALPHA = 0.12;
const float GCM_TO_NM = 0.0000980665;
const int CURRENT_MEDIAN_SAMPLES = 15;
const int VOLT_AVG_SAMPLES = 8;

// A1 voltage conversion uses the same fresh OS-ready method as A0.
// During stationary calibration multiple ready-confirmed samples may be averaged.
const int VOLT_SETTLE_DISCARD_SAMPLES = 0;
const int VOLT_CAL_WINDOWS = 5;
const int VOLT_CAL_SAMPLES_PER_WINDOW = 8;
const unsigned long VOLT_CAL_SETTLE_MS = 1500;
const float VOLT_CAL_STABILITY_RATIO = 0.02f;      // max 2% raw spread
const float VOLT_CAL_STABILITY_MIN_COUNTS = 20.0f;

// Tolerate isolated BUS errors without ever accepting a stale/wrong-channel sample.
// Still require a stable set of independently verified fresh conversions.
// Keep requesting a zero until two clean A0 windows are found, or bounded
// acquisition times out. Reject isolated I2C failures and single-sample spikes,
// but NEVER force EEPROM to zero on a missing/unstable signal.
const int CURRENT_ZERO_MEDIANS = 11; // rolling *fresh* A0 readings per window
const int CURRENT_ZERO_MAX_ATTEMPTS = 75;
const unsigned long CURRENT_ZERO_WINDOW_TIMEOUT_MS = 8000UL;
// Whole on-demand zero (all retry pairs) must finish within this budget;
// readCurrentZeroRaw() also stops at it, so it is a real upper bound.
const unsigned long CURRENT_ZERO_TOTAL_TIMEOUT_MS = 20000UL;
unsigned long currentZeroStartedMs = 0;
const int CURRENT_ZERO_INLIER_COUNTS = 15; // +/- counts about rolling median
const int CURRENT_ZERO_MIN_INLIERS = 9; // tolerate up to two isolated spikes
const int CURRENT_ZERO_MAX_INLIER_SPAN = 22;
const int CURRENT_ZERO_PAIR_MAX_DIFF = 12;
const int CURRENT_ZERO_PAIR_ATTEMPTS = 3;
const int VOLT_RAW_MIN = 1;
const int VOLT_RAW_MAX = 26000;
const int VOLT_RAW_STEP_REJECT_MIN = 500;
const float VOLT_RAW_STEP_REJECT_RATIO = 0.15;
const int VOLT_RAW_STEP_ACCEPT_COUNT = 5;
const unsigned long USB_SEND_INTERVAL_MS = 20;
const unsigned long TELEMETRY_SEND_INTERVAL_MS = 20;
const unsigned long RAMP_SERVICE_INTERVAL_US = 1000;
float rpmPulsesPerRev = 7.0;  // Hobbywing phase sensor on 14-pole motor: 7 electrical cycles per shaft revolution.
const float RPM_FILTER_ALPHA = 0.25;
const unsigned long RPM_MIN_PULSE_US = 60;
const unsigned long RPM_TIMEOUT_US = 500000;
const unsigned long RPM_GATE_MS = 100;
const float RPM_MAX_VALID = 80000.0;
const float RPM_NOISE_FLOOR = 300.0;

float smoothStep01(float x) {
  if (x <= 0.0) return 0.0;
  if (x >= 1.0) return 1.0;
  return x * x * (3.0 - (2.0 * x));
}

void serviceRampDuringSlowRead();

float floatMap(float x, float in_min, float in_max, float out_min, float out_max) {
  return (x - in_min) * (out_max - out_min) / (in_max - in_min) + out_min;
}

void initPWM() {
  TCCR1A = 0;
  TCCR1B = 0;
  pinMode(THROTTLE_PIN, OUTPUT);

  ICR1 = (16000000L / (8L * pwmFrequency)) - 1;
  OCR1A = ESC_DISARM_US * 2;

  // The timer always runs; COM1A1 connects it to the pin only while the signal is on.
  digitalWrite(THROTTLE_PIN, LOW);
  TCCR1A = (escSignalOn ? _BV(COM1A1) : 0) | _BV(WGM11);
  TCCR1B = _BV(WGM13) | _BV(WGM12) | _BV(CS11);
}

void sendStatus(const __FlashStringHelper *msg);  // defined below

void setEscSignal(bool on) {
  if (on == escSignalOn) return;
  escSignalOn = on;
  if (on) {
    TCNT1 = 0;                      // start a clean period
    TCCR1A |= _BV(COM1A1);          // pulses at the current OCR1A (idle while arming)
    sendStatus(F("STATUS:ESC_SIGNAL_ON_IDLE_1000"));
  } else {
    TCCR1A &= ~(_BV(COM1A1) | _BV(COM1A0));
    digitalWrite(THROTTLE_PIN, LOW); // steady low = "no signal" for the ESC
    sendStatus(F("STATUS:ESC_SIGNAL_OFF_LOW"));
  }
}

// Signal only while an arm / ESC sequence runs or the ESC is armed.
void updateEscSignal() {
  setEscSignal(timedAction != ACTION_NONE || escArmed);
}

void writePWM(int microseconds) {
  if (microseconds < ESC_DISARM_US) microseconds = ESC_DISARM_US;
  if (microseconds > ESC_MAX_US) microseconds = ESC_MAX_US;
  OCR1A = microseconds * 2;
}

void writePWMFloat(float microseconds) {
  if (microseconds < ESC_DISARM_US) microseconds = ESC_DISARM_US;
  if (microseconds > ESC_MAX_US) microseconds = ESC_MAX_US;
  OCR1A = (int)round(microseconds * 2.0);
}

void handleRPM() {
  unsigned long now = micros();
  unsigned long diff = now - lastPulseMicros;
  if (diff >= RPM_MIN_PULSE_US) {
    pulseInterval = diff;
    lastPulseMicros = now;
    rpmPulseCount++;
    rpmPulseUpdated = true;
  }
}

void updateRPM() {
  static unsigned long lastGateMs = 0;
  static unsigned long lastPulseCount = 0;

  noInterrupts();
  unsigned long currentInterval = pulseInterval;
  unsigned long lastPulseTime = lastPulseMicros;
  unsigned long currentPulseCount = rpmPulseCount;
  bool hasNewPulse = rpmPulseUpdated;
  rpmPulseUpdated = false;
  interrupts();

  unsigned long nowMs = millis();
  if (nowMs - lastGateMs >= RPM_GATE_MS) {
    unsigned long elapsedMs = nowMs - lastGateMs;
    unsigned long pulseDelta = currentPulseCount - lastPulseCount;
    lastGateMs = nowMs;
    lastPulseCount = currentPulseCount;

    if (micros() - lastPulseTime < RPM_TIMEOUT_US && rpmPulsesPerRev > 0.0) {
      float intervalRpm = 0.0;
      float countRpm = 0.0;

      if (currentInterval > 0) {
        intervalRpm = (60000000.0 / (float)currentInterval) / rpmPulsesPerRev;
      }
      if (pulseDelta > 0 && elapsedMs > 0) {
        countRpm = ((float)pulseDelta * 60000.0) / ((float)elapsedMs * rpmPulsesPerRev);
      }

      float newRpm = countRpm;
      if (newRpm <= 0.0) newRpm = intervalRpm;
      else if (intervalRpm > 0.0) newRpm = (0.65 * countRpm) + (0.35 * intervalRpm);

      if (newRpm >= 0 && newRpm <= RPM_MAX_VALID) {
        if (newRpm < RPM_NOISE_FLOOR) {
          rpm = 0;
          return;
        }
        if (rpm < 1 || hasNewPulse) {
          rpm = (RPM_FILTER_ALPHA * newRpm) + ((1.0 - RPM_FILTER_ALPHA) * rpm);
        }
        if (rpm < RPM_NOISE_FLOOR) rpm = 0;
      }
    } else {
      rpm = 0;
    }
  }
}

void sendStatus(const __FlashStringHelper *msg) {
  Serial.println(msg);
  Serial1.println(msg);
}

void sendStatusText(const String &msg) {
  Serial.println(msg);
  Serial1.println(msg);
}

void sendStatusInt(const __FlashStringHelper *prefix, int value) {
  Serial.print(prefix);
  Serial.println(value);
  Serial1.print(prefix);
  Serial1.println(value);
}

void sendStatusFloat(const __FlashStringHelper *prefix, float value, int decimals) {
  Serial.print(prefix);
  Serial.println(value, decimals);
  Serial1.print(prefix);
  Serial1.println(value, decimals);
}

// Acquisition errors are not numeric zero readings. We preserve last good values
// rather than recording a false current or voltage when the ADC fails.
unsigned long lastAdcErrorStatusMs = 0;
bool adcCurrentHealthy = false;
bool adcVoltageHealthy = false;
bool adcHadFault = false;
void reportAdcErrorThrottled() {
  adcHadFault = true;
  const unsigned long now = millis();
  if (now - lastAdcErrorStatusMs > 2000UL) {
    lastAdcErrorStatusMs = now;
    sendStatus(F("STATUS:ADS1115_READ_FAILED_CHECK_I2C_AND_SENSOR"));
  }
}

float readAdcAverage(uint8_t channel, int samples) {
  long sum = 0;
  for (int i = 0; i < samples; ++i) {
    serviceRampDuringSlowRead();
    int16_t v = ads.readADC_SingleEnded(channel);
    if (v == Adafruit_ADS1115::INVALID_ADC) {
      reportAdcErrorThrottled();
      return NAN;
    }
    sum += v;
  }
  return (float)sum / samples;
}

float readVoltageRawSettled(int samples) {
  // No discard needed: each call starts its own conversion and waits for READY.
  for (int i = 0; i < VOLT_SETTLE_DISCARD_SAMPLES; ++i) {
    serviceRampDuringSlowRead();
    int16_t v = ads.readADC_SingleEnded(1);
    if (v == Adafruit_ADS1115::INVALID_ADC) {
      reportAdcErrorThrottled();
      return NAN;
    }
  }
  return readAdcAverage(1, samples);
}

float readAdcMedian(uint8_t channel, int requestedSamples = CURRENT_MEDIAN_SAMPLES) {
  const int n = constrain(requestedSamples, 1, CURRENT_MEDIAN_SAMPLES);
  int16_t samples[CURRENT_MEDIAN_SAMPLES];
  for (int i = 0; i < n; ++i) {
    serviceRampDuringSlowRead();
    int16_t value = ads.readADC_SingleEnded(channel);
    if (value == Adafruit_ADS1115::INVALID_ADC) {
      reportAdcErrorThrottled();
      return NAN;
    }
    samples[i] = value;
  }
  for (int i = 1; i < n; ++i) {
    int16_t v = samples[i];
    int j = i - 1;
    while (j >= 0 && samples[j] > v) { samples[j + 1] = samples[j]; --j; }
    samples[j + 1] = v;
  }
  return (float)samples[n / 2];
}

float readCurrentZeroRaw() {
  // A0 is the current input. Every sample has passed the ADC ready/channel
  // check inside readADC_SingleEnded(). An invalid transaction contributes
  // NOTHING to calibration and is never replaced by a stale A1 value.
  int16_t recent[CURRENT_ZERO_MEDIANS];
  uint8_t filled = 0, next = 0;
  uint8_t failedReads = 0;
  uint8_t unsettledWindows = 0;
  const unsigned long began = millis();
  for (int attempts = 0;
       attempts < CURRENT_ZERO_MAX_ATTEMPTS &&
       millis() - began < CURRENT_ZERO_WINDOW_TIMEOUT_MS &&
       millis() - currentZeroStartedMs < CURRENT_ZERO_TOTAL_TIMEOUT_MS;
       ++attempts) {
    serviceRampDuringSlowRead();
    keepLinkAlive();
    const int16_t raw = ads.readADC_SingleEnded(0);
    if (raw == Adafruit_ADS1115::INVALID_ADC) {
      if (failedReads < 255) ++failedReads;
      reportAdcErrorThrottled();
      // Do not start zero over from scratch after a single I2C NACK.
      continue;
    }
    recent[next] = raw;
    next = (next + 1) % CURRENT_ZERO_MEDIANS;
    if (filled < CURRENT_ZERO_MEDIANS) ++filled;
    if (filled < CURRENT_ZERO_MEDIANS) continue;

    int16_t sorted[CURRENT_ZERO_MEDIANS];
    for (uint8_t i = 0; i < CURRENT_ZERO_MEDIANS; ++i) sorted[i] = recent[i];
    for (uint8_t i = 1; i < CURRENT_ZERO_MEDIANS; ++i) {
      int16_t v = sorted[i];
      int j = (int)i - 1;
      while (j >= 0 && sorted[j] > v) {
        sorted[j + 1] = sorted[j];
        --j;
      }
      sorted[j + 1] = v;
    }
    const int16_t median = sorted[CURRENT_ZERO_MEDIANS / 2];
    long inlierSum = 0;
    uint8_t inliers = 0;
    int16_t inlierLow = INT16_MAX, inlierHigh = INT16_MIN;
    for (uint8_t i = 0; i < CURRENT_ZERO_MEDIANS; ++i) {
      const int32_t deviation = (int32_t)sorted[i] - median;
      if (deviation >= -CURRENT_ZERO_INLIER_COUNTS &&
          deviation <= CURRENT_ZERO_INLIER_COUNTS) {
        ++inliers;
        inlierSum += sorted[i];
        if (sorted[i] < inlierLow) inlierLow = sorted[i];
        if (sorted[i] > inlierHigh) inlierHigh = sorted[i];
      }
    }
    if (inliers >= CURRENT_ZERO_MIN_INLIERS &&
        (int32_t)inlierHigh - inlierLow <= CURRENT_ZERO_MAX_INLIER_SPAN) {
      if (failedReads) sendStatusInt(F("STATUS:CURR_ZERO_RECOVERED_I2C_ERRORS_"), failedReads);
      return (float)inlierSum / (float)inliers;
    }
    // A motor, ESC or unsettled sensor can produce a changing raw zero.
    // Keep watching for a stable window rather than failing immediately.
    if (++unsettledWindows == 8) {
      sendStatus(F("STATUS:CURR_ZERO_WAITING_FOR_STABLE_A0"));
      unsettledWindows = 0;
    }
  }
  sendStatus(F("STATUS:REJECTED_CURR_ZERO_NO_STABLE_FRESH_A0_SAVED_ZERO_UNCHANGED"));
  return NAN;
}

void processPower() {
  // Hardware verification showed conversion-complete can take many ms.
  // Use one fresh reading per channel here to preserve motor-control latency.
  // Higher sample-count averaging remains available during stationary calibration.
  int voltSamples = 1;
  float adcCurrRaw = readAdcMedian(0, 1);
  float adcVoltRaw = readVoltageRawSettled(voltSamples);

  // Do not let invalid current data stop otherwise valid voltage updates.
  const bool currentAdcOk = isfinite(adcCurrRaw) && adcCurrRaw >= -500 && adcCurrRaw <= 15000;
  adcCurrentHealthy = currentAdcOk && !airspeedCurrentBaselineFaultLatched;
  if (currentAdcOk) {
    lastCurrentAdcGoodMs = millis();
    rawCurr = (int)adcCurrRaw;
    if (airspeedI2cEnabled && airspeedBaselineSamplesLeft > 0 && isfinite(airspeedEnableCurrentRaw)) {
      --airspeedBaselineSamplesLeft;
      if (fabsf(adcCurrRaw - airspeedEnableCurrentRaw) > 45.0f) {
        if (++airspeedBaselineShiftCount >= 3) {
          airspeedCurrentBaselineFaultLatched = true;
          adcCurrentHealthy = false;
          disableAirspeedBus(F("STATUS:AIRSPEED_DISABLED_CURRENT_RAW_STEP_VERIFY_GND_PSU"));
          sendStatus(F("STATUS:CURRENT_ADC_UNTRUSTED_RESTART_AFTER_FIX"));
        }
      } else airspeedBaselineShiftCount = 0;
    }
  }

  bool voltageRawOk = isfinite(adcVoltRaw) && (adcVoltRaw >= VOLT_RAW_MIN && adcVoltRaw <= VOLT_RAW_MAX);
  if (voltageRawOk && lastGoodVoltRaw > 0) {
    float rejectBand = max((float)VOLT_RAW_STEP_REJECT_MIN, lastGoodVoltRaw * VOLT_RAW_STEP_REJECT_RATIO);
    if (abs(adcVoltRaw - lastGoodVoltRaw) > rejectBand) {
      if (abs(adcVoltRaw - voltageCandidateRaw) <= rejectBand) {
        voltageStepCandidateCount++;
      } else {
        voltageCandidateRaw = adcVoltRaw;
        voltageStepCandidateCount = 1;
      }
      voltageRawOk = (voltageStepCandidateCount >= VOLT_RAW_STEP_ACCEPT_COUNT);
    } else {
      voltageCandidateRaw = adcVoltRaw;
      voltageStepCandidateCount = 0;
    }
  }

  adcVoltageHealthy = voltageRawOk;
  // If the ADC starts failing while airspeed is being queried, quarantine
  // airspeed traffic. Never silently make ADC conversion data look valid.
  if (airspeedI2cEnabled) {
    if (!currentAdcOk || !voltageRawOk) {
      if (++adcConsecutiveFaultsWhileAirspeed >= 2) {
        airspeedI2cEnabled = false;
        airspeedHealthy = false;
        sendStatus(F("STATUS:AIRSPEED_DISABLED_ADC_FAULT_CHECK_BUS"));
      }
    } else adcConsecutiveFaultsWhileAirspeed = 0;
  }
  if (currentAdcOk && voltageRawOk && adcHadFault) {
    sendStatus(F("STATUS:ADS1115_RECOVERED_FRESH_CHANNELS"));
    adcHadFault = false;
  }
  if (voltageRawOk) {
    lastGoodVoltRaw = adcVoltRaw;
    voltageCandidateRaw = adcVoltRaw;
    voltageStepCandidateCount = 0;
    rawVolt = (int)lastGoodVoltRaw;
    float newVoltage = (lastGoodVoltRaw * ADS_BIT_VOLT) * volt_scale;
    if (voltage < 0.5) voltage = newVoltage;
    else voltage = (0.10 * newVoltage) + (0.90 * voltage);
  } else if (lastGoodVoltRaw > 0) {
    rawVolt = (int)lastGoodVoltRaw;
  }

  if (currentPWM > 1000 && voltage < minVoltageDuringTest) minVoltageDuringTest = voltage;

  if (!currentAdcOk) return;  // Keep the last good current; report ADC errors separately.
  float currentAmp = (adcCurrRaw - currentOffset) * ADS_BIT_VOLT * current_a_per_v;
  if (currentAmp < 0) currentAmp = 0;
  if (currentAmp < CURRENT_DEADBAND_A) currentAmp = 0;

  if (!externalFcLogging && currentPWM <= 1000 && currentAmp < 0.10) {
    currentAmp = 0;
  }

  if (!externalFcLogging && currentAmp == 0 && currentPWM <= 1000) filteredCurrent = 0;
  else if (filteredCurrent < 0.02) filteredCurrent = currentAmp;
  else filteredCurrent = (CURRENT_FILTER_ALPHA * currentAmp) + ((1.0 - CURRENT_FILTER_ALPHA) * filteredCurrent);
}

void processThrust() {
  if (thrust_scale.is_ready()) {
    float rawThrust = thrust_scale.get_units(1);
    lastThrustReadyMs = millis();
    thrustSequence++;
    thrust_g = rawThrust - thrust_idle_offset_g;
    if (!externalFcLogging && currentPWM <= 1000 && abs(thrust_g) < IDLE_THRUST_DEADBAND_G) thrust_g = 0;
  }
}

float combinedTorqueForceG() {
  int mode = torqueCombineMode;
  if (mode == 0) {
    // AUTO heuristic: opposite calibration-factor signs usually mean the two
    // individually calibrated channels need SUM; same signs usually need DIFFERENCE.
    mode = ((cal_torque_l >= 0.0f) == (cal_torque_r >= 0.0f)) ? 1 : 3;
  }

  if (mode == 1) return torque_r_g - torque_l_g;       // R-L
  if (mode == 2) return torque_l_g - torque_r_g;       // L-R
  if (mode == 3) return torque_r_g + torque_l_g;       // R+L
  if (mode == 4) return -(torque_r_g + torque_l_g);    // -(R+L)
  return torque_r_g - torque_l_g;
}

void processTorque() {
  if (bypassArduinoTorque) return;
  static bool torqueSideToggle = false;
  if (!torqueSideToggle) {
    if (torque_l_scale.is_ready()) {
      torque_l_g = torque_l_scale.get_units(1);
      torqueSideToggle = true;
    }
  } else {
    if (torque_r_scale.is_ready()) {
      torque_r_g = torque_r_scale.get_units(1);
      torqueSideToggle = false;
      float rawTorque = combinedTorqueForceG() * torque_arm_cm;
      float correctedTorque = rawTorque - torque_idle_offset_gcm;
      net_torque_gcm = (TORQUE_FILTER_ALPHA * correctedTorque) + ((1.0 - TORQUE_FILTER_ALPHA) * net_torque_gcm);
      if (!externalFcLogging && currentPWM <= 1000 && abs(net_torque_gcm) < IDLE_TORQUE_DEADBAND_GCM) net_torque_gcm = 0;
    }
  }
}

// DLVR status bits [7:6] indicate normal/stale/command/fault condition.
// NEVER treat a missing sensor or a previous airspeed value as fresh data.
void disableAirspeedBus(const __FlashStringHelper *reason) {
  airspeedI2cEnabled = false;
  airspeedHealthy = false;
  airspeedConsecutiveFailures = 0;
  adcConsecutiveFaultsWhileAirspeed = 0;
  airspeedBaselineSamplesLeft = 0;
  sendStatus(reason);
}

void processAirspeed() {
  if (!airspeedI2cEnabled) { airspeedHealthy = false; return; }
  uint8_t received = Wire.requestFrom((uint8_t)DLVR_ADDR, (uint8_t)4);
  if (received != 4 || Wire.available() < 4) {
    while (Wire.available()) Wire.read();
    airspeedHealthy = false;
    if (++airspeedConsecutiveFailures >= AIRSPEED_FAILURE_LIMIT)
      disableAirspeedBus(F("STATUS:AIRSPEED_I2C_FAILED_DISABLED_CHECK_BUS"));
    return;
  }
  const uint8_t b1 = Wire.read(), b2 = Wire.read();
  const uint8_t tempHi = Wire.read(), tempLo = Wire.read();
  (void)tempHi; (void)tempLo;
  // Status 00 = normal, 10 = stale, 11 = sensor fault, 01 = command mode.
  const uint8_t sensorStatus = b1 >> 6;
  if (sensorStatus != 0) {
    airspeedHealthy = false;
    if (++airspeedConsecutiveFailures >= AIRSPEED_FAILURE_LIMIT)
      disableAirspeedBus(F("STATUS:AIRSPEED_SENSOR_STATUS_INVALID_DISABLED"));
    return;
  }
  const uint16_t bridge_data = ((uint16_t)(b1 & 0x3F) << 8) | b2;
  const float nextPressure = (1.25f * ((float)bridge_data - pressure_offset) / 16384.0f * 10.0f) * 248.84f;
  const float nextSpeed = sqrtf(2.0f * fabsf(nextPressure) / air_density);
  if (!isfinite(nextSpeed)) { airspeedHealthy = false; return; }
  pressure_pa = nextPressure;
  airspeed_ms = (0.3f * nextSpeed) + (0.7f * airspeed_ms);
  lastAirspeedGoodMs = millis();
  airspeedConsecutiveFailures = 0;
  airspeedHealthy = true;
}

// Zero the differential-pressure reading while there is NO airflow. Keeps the
// previous offset and returns false if frames are missing, unsteady or implausible.
// The offset lives in RAM only: it must be repeated after every Arduino restart.
bool tareAirspeed() {
  long pSum = 0;
  uint8_t good = 0;
  uint16_t lowest = 0xFFFF, highest = 0;
  for (uint8_t i = 0; i < AIRSPEED_TARE_SAMPLES; i++) {
    uint8_t count = Wire.requestFrom((uint8_t)DLVR_ADDR, (uint8_t)4);
    if (count == 4 && Wire.available() >= 4) {
      uint8_t b1 = Wire.read(), b2 = Wire.read();
      Wire.read(); Wire.read();
      if ((b1 >> 6) == 0) {
        const uint16_t raw = ((uint16_t)(b1 & 0x3F) << 8) | b2;
        pSum += raw;
        if (raw < lowest) lowest = raw;
        if (raw > highest) highest = raw;
        ++good;
      }
    }
    while (Wire.available()) Wire.read();
    keepLinkAlive();
    delay(10);
  }
  if (good < AIRSPEED_TARE_MIN_GOOD) {
    sendStatus(F("STATUS:REJECTED_AIRSPEED_TARE_INVALID_FRAMES"));
    return false;
  }
  if (highest - lowest > AIRSPEED_TARE_MAX_SPREAD) {
    sendStatus(F("STATUS:REJECTED_AIRSPEED_TARE_UNSTABLE_CHECK_AIRFLOW"));
    return false;
  }
  const float average = (float)pSum / good;
  if (fabsf(average - 8192.0f) > AIRSPEED_TARE_MAX_DEVIATION) {
    sendStatus(F("STATUS:REJECTED_AIRSPEED_TARE_OFFSET_OUT_OF_RANGE"));
    return false;
  }
  pressure_offset = average;
  pressure_pa = 0;
  airspeed_ms = 0;   // restart the smoothing filter from zero
  sendStatusFloat(F("STATUS:AIRSPEED_TARED_OFFSET_"), pressure_offset, 2);
  return true;
}

void updateSensors() {
  unsigned long now = millis();

  int interval = 20;
  if (now - lastSensorUpdate < (unsigned long)interval) return;
  lastSensorUpdate = now;

  switch (sensorStep) {
    case 0: processPower(); sensorStep = 1; break;
    case 1: processThrust(); sensorStep = 2; break;
    case 2: if (!bypassArduinoTorque) processTorque(); sensorStep = 3; break;
    case 3: processAirspeed(); sensorStep = 0; break;
  }
}

void updateMotor() {
  unsigned long now = millis();
  unsigned long nowUs = micros();

  if (timedAction != ACTION_NONE) return;

  if (!escArmed) {
    writePWM(ESC_DISARM_US);
    currentPWM = 1000;
    currentPWMUs = 1000.0;
    rampActive = false;
    return;
  }

  if (rampActive) {
    unsigned long elapsedUs = nowUs - rampStartMicros;
    unsigned long rampDurationUs = selectedRampTimeMs * 1000UL;
    if (elapsedUs >= rampDurationUs || rampDurationUs == 0) {
      currentPWMUs = (float)targetPWM;
      currentPWM = targetPWM;
      rampActive = false;
      sendStatusText(String(F("STATUS:AP_RAMP_DONE_")) + String(currentPWMUs, 2));
    } else {
      float progress = (float)elapsedUs / (float)rampDurationUs;
      if (smoothRampEnabled) progress = smoothStep01(progress);
      currentPWMUs = rampStartPWMUs + (((float)targetPWM - rampStartPWMUs) * progress);
      currentPWM = (int)round(currentPWMUs);
    }

    writePWMFloat(currentPWMUs <= 1000.0 ? (float)ESC_MIN_US : currentPWMUs);

    if (currentPWM == 1000 && isStopping) {
      escArmed = false;
      isStopping = false;
      rampActive = false;
      minVoltageDuringTest = 100.0;
      sendStatus(F("STATUS:STOPPED"));
    }
  } else {
    writePWMFloat(currentPWMUs <= 1000.0 ? (float)ESC_MIN_US : currentPWMUs);
  }
}

void serviceRampDuringSlowRead() {
  // ADS conversions are blocking, but motion must not be: timer-generated ESC
  // pulses continue in hardware and this service advances ramp and step holds.
  static unsigned long lastRampServiceUs = 0;
  static unsigned long lastSweepServiceUs = 0;
  const unsigned long nowUs = micros();
  if (rampActive && nowUs - lastRampServiceUs >= RAMP_SERVICE_INTERVAL_US) {
    lastRampServiceUs = nowUs;
    updateMotor();
  }
  if (sweepTestActive && nowUs - lastSweepServiceUs >= 5000UL) {
    lastSweepServiceUs = nowUs;
    updateArduinoSweepTest();
  }
}

void finishTimedAction() {
  timedAction = ACTION_NONE;
  timedActionStep = 0;
  timedActionStartMs = 0;
}

void startArmSequence() {
  timedAction = ACTION_ARM;
  timedActionStep = 0;
  timedActionStartMs = millis();
  escArmed = false;
  targetPWM = 1000;
  currentPWM = 1000;
  currentPWMUs = 1000.0;
  isStopping = false;
  rampActive = false;
  sendStatus(F("STATUS:ARMING_LOW_1000"));
  writePWM(ESC_DISARM_US);
}

void startEscArmSequence() {
  timedAction = ACTION_ESC_ARM;
  timedActionStep = 0;
  timedActionStartMs = millis();
  escArmed = true;
  targetPWM = 1000;
  currentPWM = 1000;
  currentPWMUs = 1000.0;
  isStopping = false;
  rampActive = false;
  sendStatus(F("STATUS:ESC_ARM_LOW_1000_START"));
  writePWM(ESC_DISARM_US);
}

void startEscCalibrationSequence() {
  timedAction = ACTION_ESC_CAL;
  timedActionStep = 0;
  timedActionStartMs = millis();
  escArmed = false;
  rampActive = false;
  targetPWM = ESC_MAX_US;
  currentPWM = ESC_MAX_US;
  currentPWMUs = (float)ESC_MAX_US;
  sendStatus(F("STATUS:ESC_CAL_START_HIGH_2000_CONNECT_BATTERY_NOW"));
  writePWM(ESC_MAX_US);
}

void cancelTimedActionToSafeIdle() {
  if (timedAction == ACTION_NONE) return;
  finishTimedAction();
  escArmed = false;
  targetPWM = 1000;
  currentPWM = 1000;
  currentPWMUs = 1000.0;
  isStopping = false;
  rampActive = false;
  writePWM(ESC_DISARM_US);
  sendStatus(F("STATUS:TIMED_ACTION_CANCELLED_DISARMED"));
}

void updateTimedAction() {
  if (timedAction == ACTION_NONE) return;

  unsigned long now = millis();
  unsigned long elapsed = now - timedActionStartMs;

  if (timedAction == ACTION_ARM) {
    if (timedActionStep == 0 && elapsed >= 3000) {
      timedActionStep = 1;
      timedActionStartMs = now;
      sendStatus(F("STATUS:ARMING_CONFIRM_IDLE_1000"));
      writePWM(ESC_MIN_US);
    } else if (timedActionStep == 1 && elapsed >= 2000) {
      escArmed = true;
      currentPWM = 1000;
      currentPWMUs = 1000.0;
      targetPWM = 1000;
      rampActive = false;
      lastRampTime = now;
      finishTimedAction();
      sendStatus(F("STATUS:ARMED_READY"));
    }
  } else if (timedAction == ACTION_ESC_ARM) {
    if (timedActionStep == 0 && elapsed >= 3000) {
      timedActionStep = 1;
      timedActionStartMs = now;
      sendStatus(F("STATUS:ESC_ARM_IDLE_1000_START"));
      writePWM(ESC_MIN_US);
    } else if (timedActionStep == 1 && elapsed >= 7000) {
      lastRampTime = now;
      finishTimedAction();
      sendStatus(F("STATUS:ESC_ARM_SIGNAL_1000_DONE"));
    }
  } else if (timedAction == ACTION_ESC_CAL) {
    if (timedActionStep == 0 && elapsed >= 5000) {
      timedActionStep = 1;
      timedActionStartMs = now;
      targetPWM = 1000;
      currentPWM = 1000;
      currentPWMUs = 1000.0;
      sendStatus(F("STATUS:ESC_CAL_LOW_1000_WAIT_FOR_CONFIRM_TONES"));
      writePWM(ESC_MIN_US);
    } else if (timedActionStep == 1 && elapsed >= 8000) {
      writePWM(ESC_DISARM_US);
      escArmed = false;
      targetPWM = 1000;
      currentPWM = 1000;
      currentPWMUs = 1000.0;
      finishTimedAction();
      sendStatus(F("STATUS:ESC_CAL_DONE_DISARMED"));
    }
  }
}

void startRampTo(int pwm) {
  targetPWM = pwm;
  rampStartPWM = currentPWM;
  rampStartPWMUs = currentPWMUs;
  rampStartTime = millis();
  rampStartMicros = micros();
  rampActive = (currentPWM != targetPWM);
  lastRampTime = rampStartTime;

  if (!rampActive) {
    writePWMFloat(currentPWMUs <= 1000.0 ? (float)ESC_MIN_US : currentPWMUs);
  } else {
    sendStatusText(String(F("STATUS:AP_RAMP_START_")) + String(rampStartPWMUs, 2) + String(F("_TO_")) + String(targetPWM) + String(F("_MS_")) + String(selectedRampTimeMs));
  }
}

// Restart the remaining travel of an active ramp from the present output.
// Without this a new 'u' time or 'r' shape is applied to the already-elapsed
// time and the PWM can jump (e.g. straight to the auto-test target).
void rebaseActiveRamp() {
  if (!rampActive) return;
  rampStartPWM = currentPWM;
  rampStartPWMUs = currentPWMUs;
  rampStartTime = millis();
  rampStartMicros = micros();
}

// Auto tests temporarily own the ramp time; restore the operator's manual
// ramp time afterwards so later manual ramps are not silently changed.
bool rampTimeOverridden = false;
unsigned long manualRampTimeMs = 10000;

void overrideRampTime(unsigned long ms) {
  if (!rampTimeOverridden) {
    manualRampTimeMs = selectedRampTimeMs;
    rampTimeOverridden = true;
  }
  selectedRampTimeMs = ms;
}

void restoreManualRampTime() {
  if (!rampTimeOverridden) return;
  selectedRampTimeMs = manualRampTimeMs;
  rampTimeOverridden = false;
}

void stopAutoTestState() {
  autoTestActive = false;
  autoTestPhase = 0;
  autoTestTargetPWM = 1000;
  autoTestHoldMs = 0;
  autoTestRampDownMs = 0;
  autoTestPhaseStartMs = 0;
  if (!sweepTestActive) restoreManualRampTime();
}

void stopSweepTestState() {
  sweepTestActive = false;
  sweepTestPhase = 0;
  sweepTargetPWM = 1000;
  sweepStartPWM = 1000;
  sweepRangeMode = false;
  sweepStepPWM = 50;
  sweepStepHoldMs = 1000;
  sweepTopHoldMs = 5000;
  sweepRampDownMs = 5000;
  sweepPhaseStartMs = 0;
  if (!autoTestActive) restoreManualRampTime();
}

bool parseAutoTestCommand(const String &valStr, int &target, unsigned long &upMs, unsigned long &holdMs, unsigned long &downMs) {
  unsigned long values[4] = {0, 0, 0, 0};
  int count = 0;
  unsigned long value = 0;
  bool inNumber = false;

  for (unsigned int i = 0; i <= valStr.length(); i++) {
    char c = (i < valStr.length()) ? valStr[i] : '\0';
    if (c >= '0' && c <= '9') {
      inNumber = true;
      value = (value * 10UL) + (unsigned long)(c - '0');
    } else if (inNumber) {
      if (count < 4) values[count] = value;
      count++;
      value = 0;
      inNumber = false;
    }
  }

  if (count < 4) return false;

  target = (int)values[0];
  upMs = values[1];
  holdMs = values[2];
  downMs = values[3];
  return true;
}

bool parseSweepTestCommand(const String &valStr, int &target, int &stepPwm, unsigned long &stepHoldMs, unsigned long &topHoldMs, unsigned long &downMs) {
  unsigned long values[5] = {0, 0, 0, 0, 0};
  int count = 0;
  unsigned long value = 0;
  bool inNumber = false;

  for (unsigned int i = 0; i <= valStr.length(); i++) {
    char c = (i < valStr.length()) ? valStr[i] : '\0';
    if (c >= '0' && c <= '9') {
      inNumber = true;
      value = (value * 10UL) + (unsigned long)(c - '0');
    } else if (inNumber) {
      if (count < 5) values[count] = value;
      count++;
      value = 0;
      inNumber = false;
    }
  }

  if (count < 5) return false;

  target = (int)values[0];
  stepPwm = (int)values[1];
  stepHoldMs = values[2];
  topHoldMs = values[3];
  downMs = values[4];
  return true;
}

// New explicit start/end sweep: W<start>;<end>;<step>;<step-hold-ms>;
//                            <extra-top-hold-ms>;<down-ms>;<approach-ms>
// Keep legacy w<end>;<step>;<step-hold-ms>;<top-hold-ms>;<down-ms>.
bool parseSweepRangeCommand(const String &valStr, int &startPwm, int &endPwm, int &stepPwm,
                            unsigned long &stepHoldMs, unsigned long &extraTopHoldMs,
                            unsigned long &downMs, unsigned long &approachMs) {
  unsigned long values[7] = {0, 0, 0, 0, 0, 0, 0};
  int count = 0;
  unsigned long value = 0;
  bool inNumber = false;
  for (unsigned int i = 0; i <= valStr.length(); ++i) {
    char c = (i < valStr.length()) ? valStr[i] : '\0';
    if (c >= '0' && c <= '9') {
      inNumber = true;
      if (value > (ULONG_MAX - 9UL) / 10UL) return false;
      value = (value * 10UL) + (unsigned long)(c - '0');
    } else if (inNumber) {
      if (count >= 7) return false;
      values[count++] = value;
      value = 0;
      inNumber = false;
    } else if (c != ';' && c != '\0') {
      return false;
    }
  }
  if (count != 7) return false;
  // Reject oversized PWM values before narrowing to 16-bit ints on AVR.
  if (values[0] > 2000UL || values[1] > 2000UL || values[2] > 250UL) return false;
  startPwm = (int)values[0];
  endPwm = (int)values[1];
  stepPwm = (int)values[2];
  stepHoldMs = values[3];
  extraTopHoldMs = values[4];
  downMs = values[5];
  approachMs = values[6];
  return true;
}

void writeSweepStepPWM(int pwm) {
  targetPWM = pwm;
  currentPWM = pwm;
  currentPWMUs = (float)pwm;
  rampActive = false;
  isStopping = false;
  writePWMFloat(currentPWMUs <= 1000.0 ? (float)ESC_MIN_US : currentPWMUs);
}

void startArduinoAutoTest(int target, unsigned long upMs, unsigned long holdMs, unsigned long downMs) {
  stopSweepTestState();
  autoTestActive = true;
  autoTestPhase = 0;
  autoTestTargetPWM = target;
  autoTestHoldMs = holdMs;
  autoTestRampDownMs = downMs;
  autoTestPhaseStartMs = millis();
  isStopping = false;
  overrideRampTime(upMs);
  sendStatusText(String(F("STATUS:AUTO_TEST_ARDUINO_START_PWM_")) + String(target) + String(F("_UP_")) + String(upMs) + String(F("_HOLD_")) + String(holdMs) + String(F("_DOWN_")) + String(downMs));
  startRampTo(target);
}

void startArduinoSweepTest(int target, int stepPwm, unsigned long stepHoldMs, unsigned long topHoldMs, unsigned long downMs) {
  stopAutoTestState();
  sweepTestActive = true;
  sweepTestPhase = 0;
  sweepTargetPWM = target;
  sweepStepPWM = stepPwm;
  sweepStepHoldMs = stepHoldMs;
  sweepTopHoldMs = topHoldMs;
  sweepRampDownMs = downMs;
  sweepPhaseStartMs = millis();
  isStopping = false;

  int startPwm = currentPWM;
  if (startPwm < 1000) startPwm = 1000;
  int firstStep = startPwm + sweepStepPWM;
  if (firstStep > sweepTargetPWM) firstStep = sweepTargetPWM;

  sendStatusText(String(F("STATUS:AUTO_TEST_ARDUINO_START_SWEEP_PWM_")) + String(target) + String(F("_STEP_")) + String(stepPwm) + String(F("_STEPHOLD_")) + String(stepHoldMs) + String(F("_HOLD_")) + String(topHoldMs) + String(F("_DOWN_")) + String(downMs));
  writeSweepStepPWM(firstStep);
  sendStatusInt(F("STATUS:SWEEP_STEP_PWM_"), currentPWM);
}

// Approach the user-selected first step smoothly; do not jump abruptly from idle.
void startArduinoSweepRange(int startPwm, int endPwm, int stepPwm,
                            unsigned long stepHoldMs, unsigned long extraTopHoldMs,
                            unsigned long downMs, unsigned long approachMs) {
  stopAutoTestState();
  stopSweepTestState();
  sweepTestActive = true;
  sweepRangeMode = true;
  sweepTestPhase = 3; // approach/start ramp, then normal step holds
  sweepStartPWM = startPwm;
  sweepTargetPWM = endPwm;
  sweepStepPWM = stepPwm;
  sweepStepHoldMs = stepHoldMs;
  sweepTopHoldMs = extraTopHoldMs;
  sweepRampDownMs = downMs;
  sweepPhaseStartMs = millis();
  overrideRampTime(approachMs);
  isStopping = false;
  sendStatus(F("STATUS:AUTO_TEST_ARDUINO_START_SWEEP_RANGE")); // short, reliable ACK
  sendStatusText(String(F("STATUS:SWEEP_CONFIG_START_")) + String(startPwm) +
      String(F("_END_")) + String(endPwm) + String(F("_STEP_")) + String(stepPwm) +
      String(F("_HOLDEACH_")) + String(stepHoldMs));
  startRampTo(startPwm);
}

void updateArduinoAutoTest() {
  if (!autoTestActive) return;

  unsigned long now = millis();

  if (autoTestPhase == 0) {
    if (!rampActive && currentPWM == autoTestTargetPWM) {
      autoTestPhase = 1;
      autoTestPhaseStartMs = now;
      sendStatus(F("STATUS:AUTO_TEST_HOLD_STARTED"));
    }
  } else if (autoTestPhase == 1) {
    if (now - autoTestPhaseStartMs >= autoTestHoldMs) {
      autoTestPhase = 2;
      autoTestPhaseStartMs = now;
      overrideRampTime(autoTestRampDownMs);
      isStopping = true;
      sendStatus(F("STATUS:AUTO_TEST_RAMP_DOWN_STARTED"));
      startRampTo(1000);
    }
  } else if (autoTestPhase == 2) {
    if (!rampActive && currentPWM <= 1000) {
      stopAutoTestState();
      sendStatus(F("STATUS:AUTO_TEST_DONE_STOPPED"));
    }
  }
}

void updateArduinoSweepTest() {
  if (!sweepTestActive) return;

  unsigned long now = millis();

  if (sweepTestPhase == 3) {
    // Initial ramp to selected Start PWM is not an additional step hold.
    if (!rampActive && currentPWM == sweepStartPWM) {
      sweepTestPhase = 0;
      sweepPhaseStartMs = now;
      sendStatusInt(F("STATUS:SWEEP_STEP_PWM_"), currentPWM);
    }
  } else if (sweepTestPhase == 0) {
    if (currentPWM >= sweepTargetPWM) {
      // Explicit range mode: end PWM receives the normal per-step hold too.
      if (sweepRangeMode && now - sweepPhaseStartMs < sweepStepHoldMs) return;
      sweepTestPhase = 1;
      sweepPhaseStartMs = now;
      sendStatus(F("STATUS:SWEEP_TOP_HOLD_STARTED"));
      return;
    }
    if (now - sweepPhaseStartMs >= sweepStepHoldMs) {
      int nextPWM = currentPWM + sweepStepPWM;
      if (nextPWM > sweepTargetPWM) nextPWM = sweepTargetPWM;
      writeSweepStepPWM(nextPWM);
      sweepPhaseStartMs = now;
      sendStatusInt(F("STATUS:SWEEP_STEP_PWM_"), currentPWM);
    }
  } else if (sweepTestPhase == 1) {
    if (now - sweepPhaseStartMs >= sweepTopHoldMs) {
      sweepTestPhase = 2;
      sweepPhaseStartMs = now;
      overrideRampTime(sweepRampDownMs);
      isStopping = true;
      sendStatus(F("STATUS:AUTO_TEST_RAMP_DOWN_STARTED"));
      startRampTo(1000);
    }
  } else if (sweepTestPhase == 2) {
    if (!rampActive && currentPWM <= 1000) {
      stopSweepTestState();
      sendStatus(F("STATUS:AUTO_TEST_DONE_STOPPED"));
    }
  }
}

bool validLoadCellFactor(float factor) {
  float a = fabs(factor);
  return a >= 0.01f && a <= 10000000.0f;
}

bool validVoltageScale(float factor) {
  return factor >= 0.1f && factor <= 1000.0f;
}

bool validCurrentScale(float factor) {
  float a = fabs(factor);
  return a >= 0.01f && a <= 100000.0f;
}

bool validTorqueMode(int mode) {
  return mode >= 0 && mode <= 4;
}

bool validCurrentZeroRaw(float v) { return isfinite(v) && v >= -500.0f && v <= 15000.0f; }

// Frequency is an operator-chosen ESC input setting, NOT an ESC wake-up command.
// Store separately from all calibration records to preserve the Mauch factors.
const int ESC_FREQ_EEPROM_ADDR = 96;
const uint32_t ESC_FREQ_EEPROM_MAGIC = 0x50574631UL;  // PWF1
struct StoredEscFrequency {
  uint32_t magic;
  uint16_t hz;
  uint16_t inverse;
};

int loadEscFrequency() {
  StoredEscFrequency stored;
  EEPROM.get(ESC_FREQ_EEPROM_ADDR, stored);
  if (stored.magic != ESC_FREQ_EEPROM_MAGIC ||
      stored.hz < 50 || stored.hz > 490 ||
      stored.inverse != (uint16_t)~stored.hz) return 50;
  return (int)stored.hz;
}

void saveEscFrequency(int hz) {
  if (hz < 50 || hz > 490) return;
  StoredEscFrequency previous;
  EEPROM.get(ESC_FREQ_EEPROM_ADDR, previous);
  if (previous.magic == ESC_FREQ_EEPROM_MAGIC &&
      previous.hz == hz && previous.inverse == (uint16_t)~(uint16_t)hz) return;
  StoredEscFrequency stored = {ESC_FREQ_EEPROM_MAGIC,
                               (uint16_t)hz,
                               (uint16_t)~(uint16_t)hz};
  EEPROM.put(ESC_FREQ_EEPROM_ADDR, stored); // EEPROM.update semantics: unchanged bytes not rewritten
}

void saveLoadCellCalibration() {
  CalibrationDataV3 data;
  data.magic = CALDATA_MAGIC_V3;
  data.thrust = cal_thrust;
  data.torqueL = cal_torque_l;
  data.torqueR = cal_torque_r;
  data.voltageScale = volt_scale;
  data.currentAPerV = current_a_per_v;
  data.torqueMode = (int16_t)torqueCombineMode;
  data.reserved = 0;
  data.currentZeroRaw = currentOffset;
  data.currentZeroValid = currentZeroConfirmed ? 1 : 0;
  EEPROM.put(0, data);
}

void loadLoadCellCalibration() {
  CalibrationDataV3 newer;
  EEPROM.get(0, newer);
  if (newer.magic == CALDATA_MAGIC_V3 &&
      validLoadCellFactor(newer.thrust) &&
      validLoadCellFactor(newer.torqueL) &&
      validLoadCellFactor(newer.torqueR) &&
      validVoltageScale(newer.voltageScale) &&
      validCurrentScale(newer.currentAPerV) &&
      validTorqueMode(newer.torqueMode)) {
    cal_thrust = newer.thrust;
    cal_torque_l = newer.torqueL;
    cal_torque_r = newer.torqueR;
    volt_scale = newer.voltageScale;
    current_a_per_v = newer.currentAPerV;
    torqueCombineMode = newer.torqueMode;
    if (newer.currentZeroValid && validCurrentZeroRaw(newer.currentZeroRaw)) {
      currentOffset = newer.currentZeroRaw;
      idleNoiseOffset = currentOffset;
      currentZeroConfirmed = true;
      sendStatus(F("STATUS:CURRENT_ZERO_LOADED_VERIFY_AT_ZERO_AMPS"));
    } else {
      currentZeroConfirmed = false;
      sendStatus(F("STATUS:CURRENT_ZERO_REQUIRED_TRUE_ZERO_CURRENT"));
    }
    sendStatus(F("STATUS:CAL_EEPROM_V3_LOADED"));
    return;
  }
  // Upgrade V2 without losing its existing current or voltage calibration.
  CalibrationDataV2 old;
  EEPROM.get(0, old);
  if (old.magic == CALDATA_MAGIC_V2 &&
      validLoadCellFactor(old.thrust) &&
      validLoadCellFactor(old.torqueL) &&
      validLoadCellFactor(old.torqueR) &&
      validVoltageScale(old.voltageScale) &&
      validCurrentScale(old.currentAPerV) &&
      validTorqueMode(old.torqueMode)) {
    cal_thrust = old.thrust;
    cal_torque_l = old.torqueL;
    cal_torque_r = old.torqueR;
    volt_scale = old.voltageScale;
    current_a_per_v = old.currentAPerV;
    torqueCombineMode = old.torqueMode;
    currentZeroConfirmed = false;
    saveLoadCellCalibration();
    sendStatus(F("STATUS:CAL_EEPROM_V2_UPGRADED_V3_ZERO_REQUIRED"));
    return;
  }

  LegacyLoadCellCalibrationData legacy;
  EEPROM.get(0, legacy);
  if (legacy.magic == LEGACY_LOADCAL_MAGIC &&
      validLoadCellFactor(legacy.thrust) &&
      validLoadCellFactor(legacy.torqueL) &&
      validLoadCellFactor(legacy.torqueR)) {
    cal_thrust = legacy.thrust;
    cal_torque_l = legacy.torqueL;
    cal_torque_r = legacy.torqueR;
    volt_scale = DEFAULT_VOLT_SCALE;
    current_a_per_v = DEFAULT_CURRENT_A_PER_V;
    torqueCombineMode = 0;
    currentZeroConfirmed = false;
    saveLoadCellCalibration();
    sendStatus(F("STATUS:CAL_LEGACY_MIGRATED_V3_ZERO_REQUIRED"));
  } else {
    cal_thrust = DEFAULT_CAL_THRUST;
    cal_torque_l = DEFAULT_CAL_TORQUE_L;
    cal_torque_r = DEFAULT_CAL_TORQUE_R;
    volt_scale = DEFAULT_VOLT_SCALE;
    current_a_per_v = DEFAULT_CURRENT_A_PER_V;
    torqueCombineMode = 0;
    currentZeroConfirmed = false;
    sendStatus(F("STATUS:CAL_DEFAULTS_ACTIVE_ZERO_REQUIRED"));
  }
}

void reportTorqueMode() {
  sendStatusInt(F("STATUS:TORQUE_MODE_"), torqueCombineMode);
  int resolved = torqueCombineMode;
  if (resolved == 0) resolved = ((cal_torque_l >= 0.0f) == (cal_torque_r >= 0.0f)) ? 1 : 3;
  sendStatusInt(F("STATUS:TORQUE_MODE_RESOLVED_"), resolved);
}

void reportLoadCellCalibration() {
  sendStatusFloat(F("STATUS:LOADCAL_THRUST_FACTOR_"), cal_thrust, 5);
  sendStatusFloat(F("STATUS:LOADCAL_TORQUE_L_FACTOR_"), cal_torque_l, 5);
  sendStatusFloat(F("STATUS:LOADCAL_TORQUE_R_FACTOR_"), cal_torque_r, 5);
  sendStatusFloat(F("STATUS:POWERCAL_VOLT_SCALE_"), volt_scale, 6);
  sendStatusFloat(F("STATUS:POWERCAL_CURRENT_A_PER_V_"), current_a_per_v, 6);
  sendStatusFloat(F("STATUS:POWERCAL_CURRENT_ZERO_RAW_"), currentOffset, 2);
  sendStatus(currentZeroConfirmed ? F("STATUS:POWERCAL_CURRENT_ZERO_CONFIRMED") : F("STATUS:POWERCAL_CURRENT_ZERO_REQUIRED"));
  reportTorqueMode();
}

void calibrateOneLoadCell(char sensorCode, float knownGrams) {
  if (timedAction != ACTION_NONE) {
    sendStatus(F("STATUS:BUSY_TIMED_ACTION_RUNNING"));
    return;
  }
  if (currentPWM > 1000 || rampActive || autoTestActive || sweepTestActive) {
    sendStatus(F("STATUS:REJECTED_LOADCAL_STOP_MOTOR_FIRST"));
    return;
  }
  if (knownGrams < 1.0f || knownGrams > 100000.0f) {
    sendStatus(F("STATUS:REJECTED_LOADCAL_KNOWN_GRAMS_RANGE_1_100000"));
    return;
  }

  HX711 *scale = NULL;
  float *factor = NULL;
  const __FlashStringHelper *label = F("UNKNOWN");

  if (sensorCode == 'T' || sensorCode == 't') {
    scale = &thrust_scale;
    factor = &cal_thrust;
    label = F("THRUST");
  } else if (sensorCode == 'L' || sensorCode == 'l') {
    scale = &torque_l_scale;
    factor = &cal_torque_l;
    label = F("TORQUE_L");
  } else if (sensorCode == 'R' || sensorCode == 'r') {
    scale = &torque_r_scale;
    factor = &cal_torque_r;
    label = F("TORQUE_R");
  } else {
    sendStatus(F("STATUS:REJECTED_LOADCAL_SENSOR_USE_T_L_R"));
    return;
  }

  if (!scale->is_ready()) {
    sendStatusText(String(F("STATUS:LOADCAL_")) + String(label) + String(F("_HX711_NOT_READY")));
    return;
  }

  float rawCounts = (float)scale->get_value(20);
  if (fabs(rawCounts) < 100.0f) {
    sendStatusText(String(F("STATUS:LOADCAL_")) + String(label) + String(F("_SIGNAL_TOO_SMALL")));
    return;
  }

  float newFactor = rawCounts / knownGrams;
  if (!validLoadCellFactor(newFactor)) {
    sendStatusText(String(F("STATUS:LOADCAL_")) + String(label) + String(F("_INVALID_FACTOR")));
    return;
  }

  *factor = newFactor;
  scale->set_scale(newFactor);
  saveLoadCellCalibration();

  sendStatusText(String(F("STATUS:LOADCAL_")) + String(label) + String(F("_DONE")));
  reportLoadCellCalibration();
}

void calibrateVoltage(float knownVolts) {
  if (timedAction != ACTION_NONE || rampActive || autoTestActive || sweepTestActive || currentPWM > 1000) {
    sendStatus(F("STATUS:REJECTED_POWERCAL_VOLT_STOP_MOTOR_FIRST"));
    return;
  }
  if (knownVolts < 0.1f || knownVolts > 100.0f) {
    sendStatus(F("STATUS:REJECTED_POWERCAL_VOLT_RANGE_0.1_100"));
    return;
  }

  // Important: calibration and normal runtime now use the SAME A1 settled-read method.
  // Wait first so a slow sensor/divider/RC network cannot be calibrated during a transient.
  sendStatus(F("STATUS:POWERCAL_VOLT_SETTLING_KEEP_METER_CONNECTED"));
  for (unsigned long settleStart = millis(); millis() - settleStart < VOLT_CAL_SETTLE_MS;) {
    keepLinkAlive();
    delay(5);
  }

  float rawSum = 0.0f;
  float rawMin = 1000000.0f;
  float rawMax = -1000000.0f;

  for (int i = 0; i < VOLT_CAL_WINDOWS; i++) {
    float w = readVoltageRawSettled(VOLT_CAL_SAMPLES_PER_WINDOW);
    if (!isfinite(w)) { sendStatus(F("STATUS:REJECTED_POWERCAL_VOLT_ADC_READ_FAILED")); return; }
    rawSum += w;
    if (w < rawMin) rawMin = w;
    if (w > rawMax) rawMax = w;
    delay(60);
  }

  float raw = rawSum / (float)VOLT_CAL_WINDOWS;
  float adcVolts = raw * ADS_BIT_VOLT;

  if (raw < 1.0f || adcVolts < 0.001f) {
    sendStatus(F("STATUS:POWERCAL_VOLT_SIGNAL_TOO_SMALL"));
    return;
  }

  // Reject calibration if A1 is still drifting. Do not save a false scale.
  float allowedSpread = max(VOLT_CAL_STABILITY_MIN_COUNTS, fabs(raw) * VOLT_CAL_STABILITY_RATIO);
  float actualSpread = rawMax - rawMin;

  sendStatusFloat(F("STATUS:POWERCAL_VOLT_RAW_AVG_"), raw, 2);
  sendStatusFloat(F("STATUS:POWERCAL_VOLT_RAW_MIN_"), rawMin, 2);
  sendStatusFloat(F("STATUS:POWERCAL_VOLT_RAW_MAX_"), rawMax, 2);

  if (actualSpread > allowedSpread) {
    sendStatus(F("STATUS:REJECTED_POWERCAL_VOLT_UNSTABLE_WAIT_AND_RETRY"));
    return;
  }

  float newScale = knownVolts / adcVolts;
  if (!validVoltageScale(newScale)) {
    sendStatus(F("STATUS:POWERCAL_VOLT_INVALID_FACTOR"));
    return;
  }

  volt_scale = newScale;
  voltage = knownVolts;
  lastGoodVoltRaw = raw;
  voltageCandidateRaw = raw;
  voltageStepCandidateCount = 0;
  rawVolt = (int)raw;

  saveLoadCellCalibration();

  sendStatusFloat(F("STATUS:POWERCAL_VOLT_REFERENCE_"), knownVolts, 3);
  sendStatusFloat(F("STATUS:POWERCAL_VOLT_NEW_SCALE_"), volt_scale, 6);
  sendStatus(F("STATUS:POWERCAL_VOLT_DONE"));
  reportLoadCellCalibration();
}

void calibrateCurrent(float knownAmps) {
  // Calibrate at stable DC supply current through the MAUCH Hall sensor.
  // Do NOT alter the offset here: the operator must zero at physically ZERO current first.
  if (timedAction != ACTION_NONE || rampActive || autoTestActive || sweepTestActive) {
    sendStatus(F("STATUS:REJECTED_POWERCAL_CURRENT_REQUIRE_STABLE_CONDITION"));
    return;
  }
  if (!isfinite(knownAmps) || knownAmps < 0.05f || knownAmps > 500.0f) {
    sendStatus(F("STATUS:REJECTED_POWERCAL_CURRENT_RANGE_0.05_500"));
    return;
  }

  if (!currentZeroConfirmed) {
    sendStatus(F("STATUS:REJECTED_POWERCAL_CURRENT_ZERO_REQUIRED_FIRST"));
    return;
  }
  // Several independent settled median windows, rather than one unverified sample.
  // Same channel and median acquisition method as normal steady-state readings.
  const int WINDOWS = 8;
  float rawSum = 0.0f;
  float rawMin = 32767.0f;
  float rawMax = -32768.0f;
  sendStatus(F("STATUS:POWERCAL_CURRENT_SAMPLING_HOLD_LOAD_STABLE"));
  delay(350);
  for (int i = 0; i < WINDOWS; ++i) {
    float sample = readAdcMedian(0, 5);  // five fresh samples per window
    if (!isfinite(sample)) { sendStatus(F("STATUS:REJECTED_POWERCAL_CURRENT_ADC_READ_FAILED")); return; }
    rawSum += sample;
    if (sample < rawMin) rawMin = sample;
    if (sample > rawMax) rawMax = sample;
    delay(30);
  }
  float raw = rawSum / (float)WINDOWS;
  float deltaCounts = raw - currentOffset;
  sendStatusFloat(F("STATUS:POWERCAL_CURRENT_RAW_AVG_"), raw, 2);
  sendStatusFloat(F("STATUS:POWERCAL_CURRENT_RAW_MIN_"), rawMin, 2);
  sendStatusFloat(F("STATUS:POWERCAL_CURRENT_RAW_MAX_"), rawMax, 2);
  sendStatusFloat(F("STATUS:POWERCAL_CURRENT_DELTA_COUNTS_"), deltaCounts, 2);

  // Must be a positive, measurable sensor rise from a *true* zero-current offset.
  if (deltaCounts < 8.0f) {
    sendStatus(F("STATUS:REJECTED_POWERCAL_CURRENT_SIGNAL_TOO_SMALL_OR_WRONG_DIRECTION_CHECK_ZERO_WIRING"));
    return;
  }
  // A drifting reading invalidates a one-point scale calibration.
  float allowedSpread = max(10.0f, fabs(deltaCounts) * 0.05f);
  if ((rawMax - rawMin) > allowedSpread) {
    sendStatus(F("STATUS:REJECTED_POWERCAL_CURRENT_UNSTABLE_WAIT_AND_RETRY"));
    return;
  }

  float sensorVolts = deltaCounts * ADS_BIT_VOLT;
  float newScale = knownAmps / sensorVolts;
  if (!isfinite(newScale) || !validCurrentScale(newScale)) {
    sendStatus(F("STATUS:POWERCAL_CURRENT_INVALID_FACTOR"));
    return;
  }

  current_a_per_v = newScale;
  filteredCurrent = knownAmps;
  rawCurr = (int)raw;
  saveLoadCellCalibration();
  sendStatusFloat(F("STATUS:POWERCAL_CURRENT_REFERENCE_A_"), knownAmps, 3);
  sendStatusFloat(F("STATUS:POWERCAL_CURRENT_NEW_A_PER_V_"), current_a_per_v, 6);
  sendStatus(F("STATUS:POWERCAL_CURRENT_DONE"));
  reportLoadCellCalibration();
}

void setTorqueCombineMode(int mode) {
  if (!validTorqueMode(mode)) {
    sendStatus(F("STATUS:REJECTED_TORQUE_MODE_USE_0_TO_4"));
    return;
  }
  torqueCombineMode = mode;
  net_torque_gcm = 0;
  saveLoadCellCalibration();
  sendStatusInt(F("STATUS:TORQUE_MODE_SET_"), torqueCombineMode);
  reportTorqueMode();
}

void processCommand(String fullCmd) {
  if (fullCmd.length() == 0) return;
  if (fullCmd[0] == 'n') {  // heartbeat: silent, no CMD_RCVD echo spam
    hostHeartbeatSeen = true;
    return;
  }
  sendStatusText(String(F("STATUS:CMD_RCVD_")) + fullCmd);

  char cmd = fullCmd[0];
  String valStr = fullCmd.substring(1);
  if (airspeedCurrentBaselineFaultLatched &&
      (cmd == 's' || cmd == 'm' || cmd == 'j' || cmd == 'v' || cmd == 'o' || cmd == 'w' || cmd == 'W' || cmd == 'c')) {
    sendStatus(F("STATUS:REJECTED_CURRENT_ADC_UNTRUSTED_FIX_BUS_RESTART"));
    return;
  }

  if (externalFcLogging && (cmd == 's' || cmd == 'v' || cmd == 'j' || cmd == 'o' || cmd == 'w' || cmd == 'W' || cmd == 'm')) {
    sendStatus(F("STATUS:REJECTED_EXTERNAL_FC_LOGGING_ON"));
    return;
  }

  if (cmd == 'h') {
    // h1: skip Arduino torque HX711 processing, h0: restore it.
    if (valStr != "0" && valStr != "1") {
      sendStatus(F("STATUS:REJECTED_TORQUE_BYPASS_USE_h0_OR_h1"));
      return;
    }
    bypassArduinoTorque = (valStr == "1");
    torque_l_g = 0;
    torque_r_g = 0;
    net_torque_gcm = 0;
    if (bypassArduinoTorque) sendStatus(F("STATUS:ARDUINO_TORQUE_DISABLED"));
    else sendStatus(F("STATUS:ARDUINO_TORQUE_ENABLED"));
  } else if (cmd == 's') {
    if (timedAction != ACTION_NONE) {
      sendStatus(F("STATUS:BUSY_TIMED_ACTION_RUNNING"));
      return;
    }
    if (!escArmed) {
      startArmSequence();
    } else {
      if (currentPWM > 1000) {
        sendStatus(F("STATUS:REJECTED_DISARM_STOP_MOTOR_FIRST"));
        return;
      }
      escArmed = false;
      targetPWM = 1000;
      currentPWM = 1000;
      currentPWMUs = 1000.0;
      isStopping = false;
      rampActive = false;
      writePWM(ESC_DISARM_US);
      sendStatus(F("STATUS:DISARMED_IDLE"));
    }
  } else if (cmd == 'x') {
    stopAutoTestState();
    stopSweepTestState();
    if (timedAction != ACTION_NONE) {
      cancelTimedActionToSafeIdle();
      return;
    }
    if (currentPWM <= 1000 && !rampActive) {
      escArmed = false;
      targetPWM = 1000;
      currentPWM = 1000;
      currentPWMUs = 1000.0;
      isStopping = false;
      writePWM(ESC_DISARM_US);
      sendStatus(F("STATUS:STOPPED"));
    } else {
      startRampTo(1000);
      isStopping = true;
      escArmed = true;
      sendStatus(F("STATUS:STOPPING_RAMP"));
    }
  } else if (cmd == 'v') {
    stopAutoTestState();
    stopSweepTestState();
    if (timedAction != ACTION_NONE) {
      sendStatus(F("STATUS:BUSY_TIMED_ACTION_RUNNING"));
      return;
    }
    int val = valStr.toInt();
    if (val >= 1000 && val <= SAFE_MAX_PWM_US) {
      if (!escArmed && val > 1000) {
        sendStatus(F("STATUS:REJECTED_ARM_FIRST"));
        return;
      }
      if (val == 1000) {
        startRampTo(1000);
        // Already at idle: nothing will ramp, so a stop flag would stay latched
        // and later reject ZERO CURRENT. Only flag a real ramp-down.
        isStopping = rampActive;
        sendStatus(F("STATUS:STOPPING_RAMP"));
      } else {
        isStopping = false;
        startRampTo(val);
        sendStatusInt(F("STATUS:RUNNING_TO_"), targetPWM);
        sendStatusInt(F("STATUS:RAMP_TIME_MS_"), (int)selectedRampTimeMs);
      }
    }
  } else if (cmd == 'j') {
    stopAutoTestState();
    stopSweepTestState();
    if (timedAction != ACTION_NONE) {
      sendStatus(F("STATUS:BUSY_TIMED_ACTION_RUNNING"));
      return;
    }
    int val = valStr.toInt();
    if (val >= 1000 && val <= SAFE_MAX_PWM_US) {
      if (!escArmed && val > 1000) {
        sendStatus(F("STATUS:REJECTED_ARM_FIRST"));
        return;
      }
      targetPWM = val;
      currentPWM = val;
      currentPWMUs = (float)val;
      rampActive = false;
      isStopping = false;  // a direct step has no ramp that could clear this flag
      writePWMFloat(currentPWMUs <= 1000.0 ? (float)ESC_MIN_US : currentPWMUs);
      sendStatusInt(F("STATUS:DIRECT_PWM_"), currentPWM);
    }
  } else if (cmd == 'u') {
    unsigned long rampMs = (unsigned long)valStr.toInt();
    if (rampMs < MIN_RAMP_TIME_MS) rampMs = MIN_RAMP_TIME_MS;
    if (rampMs > MAX_RAMP_TIME_MS) rampMs = MAX_RAMP_TIME_MS;
    selectedRampTimeMs = rampMs;
    rebaseActiveRamp();
    sendStatusInt(F("STATUS:RAMP_SELECTED_MS_"), (int)selectedRampTimeMs);
  } else if (cmd == 'i') {
    // 'i0' disable all airspeed I2C traffic; 'i1' enable after bench check.
    // Never switch the airspeed bus mode during running motor tests.
    if (valStr != "0" && valStr != "1") {
      sendStatus(F("STATUS:REJECTED_AIRSPEED_COMMAND_USE_i0_OR_i1"));
      return;
    }
    if (valStr == "0") {
      disableAirspeedBus(F("STATUS:AIRSPEED_I2C_OFF"));
    } else {
      if (escArmed || currentPWM > 1000 || rampActive || autoTestActive || sweepTestActive) {
        sendStatus(F("STATUS:REJECTED_AIRSPEED_ENABLE_MOTOR_MUST_BE_DISARMED"));
        return;
      }
      Wire.beginTransmission((uint8_t)DLVR_ADDR);
      if (Wire.endTransmission() != 0) {
        disableAirspeedBus(F("STATUS:AIRSPEED_SENSOR_MISSING_I2C_OFF"));
        return;
      }
      if (airspeedCurrentBaselineFaultLatched || !adcCurrentHealthy ||
          millis() - lastCurrentAdcGoodMs > 1000UL) {
        disableAirspeedBus(F("STATUS:REJECTED_AIRSPEED_ADC_UNHEALTHY"));
        return;
      }
      airspeedEnableCurrentRaw = (float)rawCurr;
      airspeedBaselineSamplesLeft = 8;
      airspeedBaselineShiftCount = 0;
      airspeedI2cEnabled = true;
      airspeedHealthy = false;
      airspeedConsecutiveFailures = 0;
      adcConsecutiveFaultsWhileAirspeed = 0;
      sendStatus(F("STATUS:AIRSPEED_I2C_ON_WAITING_FRESH"));
    }
  } else if (cmd == 'r') {
    int shape = valStr.toInt();
    smoothRampEnabled = (shape == 1);
    rebaseActiveRamp();
    if (smoothRampEnabled) sendStatus(F("STATUS:RAMP_SHAPE_S_CURVE"));
    else sendStatus(F("STATUS:RAMP_SHAPE_LINEAR"));
  } else if (cmd == 'e') {
    int mode = valStr.toInt();
    externalFcLogging = (mode == 1);
    if (externalFcLogging) {
      escArmed = false;
      targetPWM = 1000;
      currentPWM = 1000;
      currentPWMUs = 1000.0;
      rampActive = false;
      isStopping = false;
      writePWM(ESC_DISARM_US);
      sendStatus(F("STATUS:EXTERNAL_FC_LOGGING_ON"));
    } else {
      sendStatus(F("STATUS:EXTERNAL_FC_LOGGING_OFF"));
    }
  } else if (cmd == 'o') {
    if (timedAction != ACTION_NONE) {
      sendStatus(F("STATUS:BUSY_TIMED_ACTION_RUNNING"));
      return;
    }
    if (!escArmed) {
      sendStatus(F("STATUS:REJECTED_ARM_FIRST"));
      return;
    }
    int target = 1000;
    unsigned long upMs = 0, holdMs = 0, downMs = 0;
    if (!parseAutoTestCommand(valStr, target, upMs, holdMs, downMs)) {
      sendStatus(F("STATUS:REJECTED_AUTO_TEST_FORMAT"));
      return;
    }
    if (target <= 1000 || target > SAFE_MAX_PWM_US) {
      sendStatus(F("STATUS:REJECTED_AUTO_TEST_PWM_RANGE"));
      return;
    }
    if (upMs < MIN_RAMP_TIME_MS) upMs = MIN_RAMP_TIME_MS;
    if (upMs > MAX_RAMP_TIME_MS) upMs = MAX_RAMP_TIME_MS;
    if (downMs < MIN_RAMP_TIME_MS) downMs = MIN_RAMP_TIME_MS;
    if (downMs > MAX_RAMP_TIME_MS) downMs = MAX_RAMP_TIME_MS;
    startArduinoAutoTest(target, upMs, holdMs, downMs);
  } else if (cmd == 'w') {
    if (timedAction != ACTION_NONE) {
      sendStatus(F("STATUS:BUSY_TIMED_ACTION_RUNNING"));
      return;
    }
    if (!escArmed) {
      sendStatus(F("STATUS:REJECTED_ARM_FIRST"));
      return;
    }
    int target = 1000;
    int stepPwm = 50;
    unsigned long stepHoldMs = 0, topHoldMs = 0, downMs = 0;
    if (!parseSweepTestCommand(valStr, target, stepPwm, stepHoldMs, topHoldMs, downMs)) {
      sendStatus(F("STATUS:REJECTED_SWEEP_TEST_FORMAT"));
      return;
    }
    if (target <= 1000 || target > SAFE_MAX_PWM_US) {
      sendStatus(F("STATUS:REJECTED_SWEEP_PWM_RANGE"));
      return;
    }
    if (stepPwm < 1) stepPwm = 1;
    if (stepPwm > 250) stepPwm = 250;
    if (stepHoldMs < 100) stepHoldMs = 100;
    if (stepHoldMs > 60000) stepHoldMs = 60000;
    if (topHoldMs > 3600000UL) topHoldMs = 3600000UL;
    if (downMs < MIN_RAMP_TIME_MS) downMs = MIN_RAMP_TIME_MS;
    if (downMs > MAX_RAMP_TIME_MS) downMs = MAX_RAMP_TIME_MS;
    startArduinoSweepTest(target, stepPwm, stepHoldMs, topHoldMs, downMs);
  } else if (cmd == 'W') {
    if (timedAction != ACTION_NONE) { sendStatus(F("STATUS:BUSY_TIMED_ACTION_RUNNING")); return; }
    if (!escArmed) { sendStatus(F("STATUS:REJECTED_ARM_FIRST")); return; }
    int startPwm = 1000, endPwm = 1000, stepPwm = 50;
    unsigned long stepHoldMs = 0, extraTopHoldMs = 0, downMs = 0, approachMs = 0;
    if (!parseSweepRangeCommand(valStr, startPwm, endPwm, stepPwm, stepHoldMs,
                                 extraTopHoldMs, downMs, approachMs)) {
      sendStatus(F("STATUS:REJECTED_SWEEP_RANGE_FORMAT")); return;
    }
    if (startPwm < 1000 || endPwm <= 1000 || startPwm > endPwm || endPwm > SAFE_MAX_PWM_US ||
        stepPwm < 1 || stepPwm > 250 || stepHoldMs < 100UL || stepHoldMs > 60000UL ||
        extraTopHoldMs > 3600000UL || downMs < MIN_RAMP_TIME_MS || downMs > MAX_RAMP_TIME_MS ||
        approachMs < MIN_RAMP_TIME_MS || approachMs > MAX_RAMP_TIME_MS) {
      sendStatus(F("STATUS:REJECTED_SWEEP_RANGE_LIMITS")); return;
    }
    if (rampActive || autoTestActive || sweepTestActive || currentPWM != 1000) {
      sendStatus(F("STATUS:REJECTED_SWEEP_RANGE_START_FROM_IDLE")); return;
    }
    startArduinoSweepRange(startPwm, endPwm, stepPwm, stepHoldMs,
                           extraTopHoldMs, downMs, approachMs);
  } else if (cmd == 'p') {
    sendStatus(F("STATUS:START_PULSE_DISABLED"));
  } else if (cmd == 'm') {
    if (timedAction != ACTION_NONE) {
      sendStatus(F("STATUS:BUSY_TIMED_ACTION_RUNNING"));
      return;
    }
    startEscArmSequence();
  } else if (cmd == 't') {
    if (timedAction != ACTION_NONE) {
      sendStatus(F("STATUS:BUSY_TIMED_ACTION_RUNNING"));
      return;
    }
    if (currentPWM > 1000) {
      sendStatus(F("STATUS:REJECTED_TARE_STOP_MOTOR_FIRST"));
      return;
    }
    thrust_scale.tare();
    if (!bypassArduinoTorque) {
      torque_l_scale.tare();
      torque_r_scale.tare();
    }
    thrust_g = 0;
    torque_l_g = 0;
    torque_r_g = 0;
    net_torque_gcm = 0;
    thrust_idle_offset_g = 0;
    torque_idle_offset_gcm = 0;
    // Only tare airspeed if it is enabled and returning valid fresh frames.
    // Do not introduce I2C errors while taring the load cells.
    if (airspeedI2cEnabled && airspeedHealthy) {
      if (!tareAirspeed()) sendStatus(F("STATUS:AIRSPEED_TARE_SKIPPED_INVALID"));
    }
    sendStatus(F("STATUS:SENSORS_TARED"));
  } else if (cmd == 'd') {
    // Airspeed-only tare: leaves the load cells untouched.
    if (timedAction != ACTION_NONE || currentPWM > 1000 || rampActive ||
        autoTestActive || sweepTestActive || isStopping) {
      sendStatus(F("STATUS:REJECTED_AIRSPEED_TARE_MOTOR_MUST_BE_IDLE"));
      return;
    }
    if (!airspeedI2cEnabled || !airspeedHealthy) {
      sendStatus(F("STATUS:REJECTED_AIRSPEED_TARE_ENABLE_AIRSPEED_FIRST"));
      return;
    }
    tareAirspeed();
  } else if (cmd == 'c') {
    // On-demand zero can be REQUESTED at any time, but never apply offset
    // while motor, ESC arming, external FC or an automated test is active.
    // GUI also asks the operator to independently verify truly 0 A.
    if (timedAction != ACTION_NONE || escArmed || currentPWM > 1000 ||
        rampActive || autoTestActive || sweepTestActive || externalFcLogging || isStopping ||
        rpm > RPM_NOISE_FLOOR) {
      sendStatus(F("STATUS:REJECTED_CURR_ZERO_DISARM_AND_VERIFY_ZERO_AMPS"));
      return;
    }
    // Automatic traffic isolation, not electrical disconnection. Leave OFF
    // after zero; re-enable manually only when electrical I2C is healthy.
    if (airspeedI2cEnabled) {
      disableAirspeedBus(F("STATUS:AIRSPEED_I2C_OFF_FOR_CURR_ZERO"));
      sendStatus(F("STATUS:CURR_ZERO_AIRSPEED_POLLING_PAUSED"));
      delay(250);  // allow I2C bus and analog baseline to settle
    }
    sendStatus(F("STATUS:CURR_ZERO_MEASURING_FRESH_ADC"));
    // Do not reject on one noisy pair. Automatically retry the confirmation
    // pair while the disarmed state remains unchanged. Save only if BOTH
    // independently acquired windows agree.
    float firstOffset = NAN, secondOffset = NAN;
    bool confirmedPair = false;
    currentZeroStartedMs = millis();
    for (int pairAttempt = 0; pairAttempt < CURRENT_ZERO_PAIR_ATTEMPTS; ++pairAttempt) {
      if (millis() - currentZeroStartedMs >= CURRENT_ZERO_TOTAL_TIMEOUT_MS) break;
      firstOffset = readCurrentZeroRaw();
      if (!isfinite(firstOffset)) {
        sendStatus(F("STATUS:CURR_ZERO_RETRY_FRESH_A0"));
        continue;
      }
      sendStatusFloat(F("STATUS:CURR_ZERO_FIRST_WINDOW_RAW_"), firstOffset, 2);
      delay(100); // independent second window, not a duplicate cached sample
      secondOffset = readCurrentZeroRaw();
      if (!isfinite(secondOffset)) {
        sendStatus(F("STATUS:CURR_ZERO_RETRY_SECOND_WINDOW"));
        continue;
      }
      if (fabsf(firstOffset - secondOffset) <= CURRENT_ZERO_PAIR_MAX_DIFF) {
        confirmedPair = true;
        break;
      }
      sendStatus(F("STATUS:CURR_ZERO_RETRY_WINDOWS_DIFFER"));
    }
    if (!confirmedPair) {
      // Never overwrite EEPROM with a guessed zero or when ADC is missing.
      sendStatus(F("STATUS:REJECTED_CURR_ZERO_WINDOWS_DISAGREE_OR_ADC_UNAVAILABLE"));
      return;
    }
    idleNoiseOffset = (firstOffset + secondOffset) * 0.5;
    currentOffset = idleNoiseOffset;
    currentZeroConfirmed = true;
    saveLoadCellCalibration(); // Saves true zero and existing factors to V3 EEPROM.
    filteredCurrent = 0;
    cSum = 0;
    vSum = 0;
    powerSampleCounter = 0;
    rawCurr = (int)currentOffset;
    float zeroOffsetVolt = idleNoiseOffset * ADS_BIT_VOLT;
    sendStatusFloat(F("STATUS:CURR_ZEROED_"), zeroOffsetVolt, 4);
    reportLoadCellCalibration();
  } else if (cmd == 'a') {
    float arm = valStr.toFloat();
    if (arm > 0) torque_arm_cm = arm;
    sendStatusFloat(F("STATUS:ARM_SET_"), torque_arm_cm, 1);
  } else if (cmd == 'f') {
    if (timedAction != ACTION_NONE) {
      sendStatus(F("STATUS:BUSY_TIMED_ACTION_RUNNING"));
      return;
    }
    int freq = valStr.toInt();
    if (currentPWM > 1000) {
      sendStatus(F("STATUS:REJECTED_FREQ_STOP_MOTOR_FIRST"));
      return;
    }
    if (freq < 50 || freq > 490) {
      sendStatus(F("STATUS:REJECTED_FREQ_RANGE_50_490"));
      return;
    }
    if (freq == pwmFrequency) {
      sendStatusInt(F("STATUS:PWM_FREQ_ALREADY_"), pwmFrequency);
      return;
    }
    escArmed = false;
    targetPWM = 1000;
    currentPWM = 1000;
    currentPWMUs = 1000.0;
    rampActive = false;
    pwmFrequency = freq;
    initPWM();
    writePWM(ESC_DISARM_US);
    saveEscFrequency(pwmFrequency);
    sendStatusText(String(F("STATUS:PWM_FREQ_SET_")) + String(pwmFrequency) + String(F("_DISARMED_FOR_SAFETY")));
    sendStatus(F("STATUS:PWM_FREQ_SAVED_NEXT_BOOT"));
  } else if (cmd == 'q') {
    float ppr = valStr.toFloat();
    if (ppr < 1.0 || ppr > 60.0) {
      sendStatus(F("STATUS:REJECTED_RPM_PPR_RANGE_1_60"));
      return;
    }
    rpmPulsesPerRev = ppr;
    rpm = 0;
    noInterrupts();
    pulseInterval = 0;
    rpmPulseCount = 0;
    rpmPulseUpdated = false;
    lastPulseMicros = micros();
    interrupts();
    sendStatusFloat(F("STATUS:RPM_PPR_SET_"), rpmPulsesPerRev, 2);
  } else if (cmd == 'y') {
    // Load-cell calibration command from GUI: yT;1000, yL;1000, yR;1000
    int sep = valStr.indexOf(';');
    if (sep <= 0) {
      sendStatus(F("STATUS:REJECTED_LOADCAL_FORMAT_USE_yT;grams"));
      return;
    }
    char sensorCode = valStr[0];
    float knownGrams = valStr.substring(sep + 1).toFloat();
    calibrateOneLoadCell(sensorCode, knownGrams);
  } else if (cmd == 'b') {
    // Power calibration: bV;12.50 or bI;10.00
    int sep = valStr.indexOf(';');
    if (sep <= 0) {
      sendStatus(F("STATUS:REJECTED_POWERCAL_FORMAT_USE_bV;volts_OR_bI;amps"));
      return;
    }
    char sensorCode = valStr[0];
    float knownValue = valStr.substring(sep + 1).toFloat();
    if (sensorCode == 'V' || sensorCode == 'v') calibrateVoltage(knownValue);
    else if (sensorCode == 'I' || sensorCode == 'i') calibrateCurrent(knownValue);
    else sendStatus(F("STATUS:REJECTED_POWERCAL_SENSOR_USE_V_OR_I"));
  } else if (cmd == 'g') {
    setTorqueCombineMode(valStr.toInt());
  } else if (cmd == 'z') {
    reportLoadCellCalibration();
  } else if (cmd == 'k') {
    if (timedAction != ACTION_NONE) {
      sendStatus(F("STATUS:BUSY_TIMED_ACTION_RUNNING"));
      return;
    }
    startEscCalibrationSequence();
  }
}

void handleSerialInput(Stream &port, String &buffer, bool &overflow) {
  while (port.available() > 0) {
    char c = port.read();
    if (c == '\n' || c == '\r') {
      if (overflow) {
        // Tail of an overlong line: never execute it as a command.
        overflow = false;
        buffer = "";
      } else if (buffer.length() > 0) {
        char cmd = buffer[0];
        // Only complete lines count as host activity, not line noise.
        lastHostRxMs = millis();
        if (cmd == 'n' || cmd == 's' || cmd == 'x' || cmd == 'v' || cmd == 'j' || cmd == 'u' || cmd == 'r' || cmd == 'e' || cmd == 'o' || cmd == 'w' || cmd == 'W' || cmd == 'p' ||
            cmd == 'm' || cmd == 't' || cmd == 'c' || cmd == 'a' || cmd == 'f' ||
            cmd == 'q' || cmd == 'y' || cmd == 'b' || cmd == 'g' || cmd == 'z' || cmd == 'k' || cmd == 'h' || cmd == 'i' || cmd == 'd') {
          processCommand(buffer);
        }
        buffer = "";
      }
    } else if (overflow) {
      // keep discarding until end of line
    } else if (buffer.length() < 64) {
      buffer += c;
    } else {
      buffer = "";
      overflow = true;
    }
  }
}

void handleSerial() {
  handleSerialInput(Serial, serialBuffer, serialOverflow);
  handleSerialInput(Serial1, telemetryBuffer, telemetryOverflow);
}

void checkHostLink() {
  if (!hostHeartbeatSeen || externalFcLogging) return;
  if (millis() - lastHostRxMs < HOST_LINK_TIMEOUT_MS) return;
  const bool motorActive = timedAction != ACTION_NONE || currentPWM > 1000 ||
                           rampActive || autoTestActive || sweepTestActive;
  hostHeartbeatSeen = false;  // re-armed by the next heartbeat
  if (!motorActive) {
    // Do not leave an ESC armed with no host to command or stop it.
    if (escArmed) {
      escArmed = false;
      targetPWM = 1000;
      currentPWM = 1000;
      currentPWMUs = 1000.0;
      isStopping = false;
      writePWM(ESC_DISARM_US);
      sendStatus(F("STATUS:HOST_LINK_LOST_DISARMED_IDLE"));
    }
    return;
  }
  if (timedAction != ACTION_NONE) {
    cancelTimedActionToSafeIdle();
  } else {
    stopAutoTestState();
    stopSweepTestState();
    // Restored to the operator's ramp time by the next stop/test command.
    overrideRampTime(HOST_LINK_LOST_RAMP_MS);
    startRampTo(1000);
    isStopping = true;
    escArmed = true;
  }
  sendStatus(F("STATUS:HOST_LINK_LOST_MOTOR_STOPPING"));
}

void sendData(Stream &port, bool usbFreshness) {
  float torque_Nm = net_torque_gcm * GCM_TO_NM;
  port.print(F("DATA:")); port.print(currentPWMUs, 2);
  port.print(","); port.print(rpm, 0);
  port.print(","); port.print(voltage, 2);
  port.print(","); port.print(filteredCurrent, 2);
  port.print(","); port.print(thrust_g, 1);
  port.print(","); port.print(torque_Nm, 4);
  const bool airspeedFresh = airspeedI2cEnabled && airspeedHealthy &&
      (millis() - lastAirspeedGoodMs <= AIRSPEED_FRESH_MAX_MS);
  port.print(","); port.print(airspeedFresh ? airspeed_ms : 0.0f, 2);
  port.print(","); port.print(rawVolt);
  port.print(","); port.print(rawCurr);
  if (usbFreshness) {
    port.print(","); port.print(thrustSequence ? millis()-lastThrustReadyMs : 999999UL);
    port.print(","); port.print(thrustSequence);
    port.print(","); port.println((adcCurrentHealthy ? 1 : 0) | (adcVoltageHealthy ? 2 : 0) | (airspeedFresh ? 4 : 0));
  } else {
    port.println();
  }
}

// USB-only live values for the dedicated calibration page.
// This is intentionally separate from DATA: so the normal motor-test / FC telemetry format is unchanged.
void sendCalibrationData(Stream &port) {
  port.print(F("CALDATA:"));
  port.print(thrust_g, 1);
  port.print(","); port.print(torque_l_g, 1);
  port.print(","); port.println(torque_r_g, 1);
}

void keepLinkAlive() {
  const unsigned long now = millis();
  if (now - lastUsbSend >= USB_SEND_INTERVAL_MS) {
    lastUsbSend = now;
    sendData(Serial, true);
  }
}

void setup() {
  Serial.begin(USB_BAUD);
  Serial1.begin(TELEMETRY_BAUD);
  Serial.setTimeout(5);
  Serial1.setTimeout(5);
  Wire.begin();
  Wire.setClock(100000UL);  // Conservative 100-kHz I2C clock for long/noisy cables.
  Wire.setWireTimeout(10000, true);

  sendStatus(F("STATUS:CONTROLLER_BOOT_COMPLETE"));

  pwmFrequency = loadEscFrequency();  // 50 Hz if no validated saved choice
  escSignalOn = false;
  initPWM();
  sendStatus(F("STATUS:SAFE_BOOT_ESC_SIGNAL_OFF_UNTIL_ARM"));
  sendStatusInt(F("STATUS:PWM_FREQ_RESTORED_"), pwmFrequency);
  sendStatusInt(F("STATUS:PWM_FREQ_SET_"), pwmFrequency);
  writePWM(ESC_DISARM_US);
  delay(3000);

  escArmed = false;
  currentPWM = 1000;
  currentPWMUs = 1000.0;
  targetPWM = 1000;
  lastRampTime = millis();

  if (!ads.begin()) sendStatus(F("STATUS:ADS1115_NOT_DETECTED_CHECK_I2C"));
  else sendStatus(F("STATUS:ADS1115_ACK_OK_FRESH_READY_MODE"));
  ads.setGain(GAIN_ONE);
  ads.setDataRate(RATE_ADS1115_128SPS);

  pinMode(RPM_PIN, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(RPM_PIN), handleRPM, FALLING);
  sendStatusFloat(F("STATUS:HOBBYWING_RPM_PPR_"), rpmPulsesPerRev, 2);

  loadLoadCellCalibration();

  thrust_scale.begin(THRUST_DT, THRUST_SCK);
  thrust_scale.set_scale(cal_thrust);
  thrust_scale.tare();

  torque_l_scale.begin(TORQUE_L_DT, TORQUE_L_SCK);
  torque_l_scale.set_scale(cal_torque_l);
  torque_l_scale.tare();

  torque_r_scale.begin(TORQUE_R_DT, TORQUE_R_SCK);
  torque_r_scale.set_scale(cal_torque_r);
  torque_r_scale.tare();

  reportLoadCellCalibration();

  // Default OFF: current/voltage can be validated even with the airspeed
  // sensor physically connected. Enable it on the AIRSPEED tab after checks.
  disableAirspeedBus(F("STATUS:AIRSPEED_I2C_OFF_ENABLE_FROM_GUI_AFTER_ADC_CHECK"));

  sendStatus(F("STATUS:SYSTEM_READY_DISARMED"));
}

void loop() {
  updateTimedAction();
  updateEscSignal();
  updateMotor();
  updateArduinoAutoTest();
  updateArduinoSweepTest();
  handleSerial();
  checkHostLink();
  updateRPM();
  updateSensors();

  unsigned long now = millis();
  if (now - lastUsbSend >= USB_SEND_INTERVAL_MS) {
    lastUsbSend = now;
    sendData(Serial, true);
    sendCalibrationData(Serial);
  }

  if (now - lastTelemetrySend >= TELEMETRY_SEND_INTERVAL_MS) {
    lastTelemetrySend = now;
    sendData(Serial1, false);
  }
}
