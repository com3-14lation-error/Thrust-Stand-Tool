// ESC arming bench test for the Pushpak stand (Arduino Mega 2560).
// PROPELLER REMOVED. Upload, open Serial Monitor at 115200 baud, line ending
// "Newline". Re-upload the main Pushpak firmware when finished.
//
// The ESC signal is generated exactly like the main firmware: Timer1, pin 11
// (OC1A), 0.5 us resolution. Nothing is written to EEPROM.
//
// Commands:
//   off      signal pin released (high impedance) = what the ESC sees when the
//            Arduino is unpowered. This is the state after reset.
//   low      signal pin held at 0 V, no pulses
//   1000     send 1000 us pulses (any value 900..1000 is allowed directly)
//   !1100    pulses above 1000 us need a leading '!' (motor may spin)
//   f50      PWM frequency in Hz (50..490); f400 etc.
//   s        print the current state

const uint8_t SIGNAL_PIN = 11;   // OC1A on the Mega, same as the main firmware
int pulseUs = 1000;
int freqHz = 50;
enum Mode { MODE_OFF, MODE_LOW, MODE_PULSE };
Mode mode = MODE_OFF;
String line;

void stopTimer() {
  TCCR1A = 0;
  TCCR1B = 0;
}

void applyMode() {
  stopTimer();
  if (mode == MODE_OFF) {
    pinMode(SIGNAL_PIN, INPUT);          // floating, like an unpowered Arduino
  } else if (mode == MODE_LOW) {
    pinMode(SIGNAL_PIN, OUTPUT);
    digitalWrite(SIGNAL_PIN, LOW);
  } else {
    pinMode(SIGNAL_PIN, OUTPUT);
    ICR1 = (16000000L / (8L * freqHz)) - 1;   // period, 0.5 us per tick
    OCR1A = (uint16_t)pulseUs * 2;
    TCNT1 = 0;
    TCCR1A = _BV(COM1A1) | _BV(WGM11);
    TCCR1B = _BV(WGM13) | _BV(WGM12) | _BV(CS11);
  }
}

void printState() {
  Serial.print(F("STATE: "));
  if (mode == MODE_OFF) Serial.println(F("OFF (pin floating, no signal)"));
  else if (mode == MODE_LOW) Serial.println(F("LOW (pin at 0 V, no pulses)"));
  else {
    Serial.print(F("PULSES "));
    Serial.print(pulseUs);
    Serial.print(F(" us at "));
    Serial.print(freqHz);
    Serial.println(F(" Hz"));
  }
}

void handle(String cmd) {
  cmd.trim();
  if (cmd.length() == 0) return;
  if (cmd == "off") {
    mode = MODE_OFF;
  } else if (cmd == "low") {
    mode = MODE_LOW;
  } else if (cmd == "s") {
    // state only
  } else if (cmd[0] == 'f') {
    int f = cmd.substring(1).toInt();
    if (f < 50 || f > 490) { Serial.println(F("REJECTED: frequency must be 50..490 Hz")); return; }
    if (mode == MODE_PULSE && pulseUs * (long)f > 900000L) {
      Serial.println(F("REJECTED: pulse would not fit in the period")); return;
    }
    freqHz = f;
  } else {
    bool forced = cmd[0] == '!';
    int us = (forced ? cmd.substring(1) : cmd).toInt();
    if (us < 900 || us > 2000) { Serial.println(F("REJECTED: pulse must be 900..2000 us")); return; }
    if (us > 1000 && !forced) {
      Serial.println(F("REJECTED: above 1000 us type it with '!' (e.g. !1100). Propeller off!"));
      return;
    }
    if (us * (long)freqHz > 900000L) { Serial.println(F("REJECTED: lower the frequency first")); return; }
    pulseUs = us;
    mode = MODE_PULSE;
  }
  applyMode();
  printState();
}

void setup() {
  Serial.begin(115200);
  mode = MODE_OFF;
  applyMode();
  Serial.println(F("ESC ARM TEST - propeller removed. Signal starts OFF."));
  Serial.println(F("Commands: off | low | 1000 | !1100 | f50 | s"));
  printState();
}

void loop() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') {
      handle(line);
      line = "";
    } else if (line.length() < 20) {
      line += c;
    }
  }
}
