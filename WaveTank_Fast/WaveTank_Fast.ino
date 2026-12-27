// Wave tank experiment - SERIAL MONITOR ONLY - 115200 baud.
// s = start; c = center for 0.5 s then stop pulses; x = stop pulses without centering.
// t = raw sensor test with pulses off; r = last result in RAM.
// No pulses at startup. Removing the AA supply is the only power cutoff.
// Some servos keep holding after signal loss. Support the paddle before releasing.
// P1=A0, P3=A2, servo=D9. Keep the electronics dry.
// Water depth 6 cm, paddle-to-corner distance 74 cm.
// Fast continuous sweep: 90 +/- 25 degrees, 1-second full cycle, no endpoint dwell.
// 2 s quiet calibration, 1 s wave travel delay, 8 s energy measurement.
#include <Arduino.h>
#include <Servo.h>
#include <math.h>

Servo motor;
const int MOTOR_PIN = 9;
const int PINS[2] = {A0, A2};
const int CENTER = 90;
const int AMPLITUDE = 25;
const uint32_t PERIOD_US = 1000000UL;
const uint32_t CAL_US = 2000000UL;
const uint32_t WAIT_US = 1000000UL;
const uint32_t MEASURE_US = 8000000UL;
const uint32_t SAMPLE_US = 2000UL;
const uint32_t SERVO_US = 20000UL;
const uint32_t DISPLAY_US = 100000UL;
const uint32_t TEST_US = 200000UL;

const float ADC_V = 5.0f / 1024.0f;
const float BIAS_OHM = 50000.0f;  // two 100k bias resistors in parallel
// Change these only if the actual series resistors are different.
const float SERIES_OHM[2] = {1000000.0f, 1000000.0f};

enum Mode { IDLE, TESTING, SETTLING, CALIBRATING, RUNNING };
uint32_t centerStart;
bool releasePending = false;
const uint32_t CENTER_US = 500000UL;
const uint32_t SETTLE_US = 1000000UL;
Mode mode = IDLE;
uint32_t calStart, runStart, lastSample, lastServo, lastDisplay;
uint32_t calN, sampleN;
float baseline[2], calM2[2], noiseVar[2], sumSq[2], peak[2], displayPeak[2];
int raw[2];
uint32_t clipped[2];

struct Result {
  uint32_t samples, number, clipping[2];
  float baseline[2], noiseRms[2], peak[2], index[2], energy[2];
};
Result lastResult;
bool hasResult = false;
uint32_t completed = 0;

int readPiezo(int pin) {
  analogRead(pin);   // discard first conversion after changing channels
  return analogRead(pin);
}

// Set the next target before attaching so an old angle isn't replayed.
void holdCenter() {
  releasePending = false;
  motor.write(CENTER);
  if (!motor.attached()) motor.attach(MOTOR_PIN);
}

void centerMotor() {
  holdCenter();
  mode = IDLE;
  centerStart = micros();
  releasePending = true;
}

// Finish any pulse already in progress, then leave D9 low.
// Called from loop(), never from an ISR. On the Uno, interrupts drive the pulses.
void stopSignal() {
  mode = IDLE;
  releasePending = false;
  if (motor.attached()) {
    uint32_t since = micros();
    while (true) {
      bool timeout = micros() - since >= 3000UL;
      noInterrupts();
      if (digitalRead(MOTOR_PIN) == LOW || timeout) {
        motor.detach();
        digitalWrite(MOTOR_PIN, LOW);
        interrupts();
        break;
      }
      interrupts();
    }
  }
  digitalWrite(MOTOR_PIN, LOW);
  pinMode(MOTOR_PIN, OUTPUT);
}

void printHelp() {
  Serial.println(F("READY - Serial Monitor 115200 baud"));
  Serial.println(F("6 cm water, 74 cm distance"));
  Serial.println(F("Paddle: 65 to 115 deg, 1.0 s/cycle, continuous triangle sweep."));
  Serial.println(F("s=start | c=center then release | x=stop signal now | t=sensor test | r=last result"));
}

void printResult() {
  if (!hasResult) {
    Serial.println(F("No completed trial yet. Send s first."));
    return;
  }
  Serial.println(F("\n===== LAST COMPLETED TRIAL ====="));
  Serial.print(F("Trial number: "));
  Serial.println(lastResult.number);
  Serial.print(F("Samples per sensor: "));
  Serial.println(lastResult.samples);
  Serial.print(F("Effective samples/sec: "));
  Serial.println(lastResult.samples / 8.0f, 1);
  float total = 0;
  for (int i = 0; i < 2; i++) {
    Serial.println(i == 0 ? F("P1 (A0)") : F("P3 (A2)"));
    Serial.print(F("  Baseline ADC: "));
    Serial.println(lastResult.baseline[i], 2);
    Serial.print(F("  Baseline RMS noise (counts): "));
    Serial.println(lastResult.noiseRms[i], 3);
    Serial.print(F("  Peak deviation (counts): "));
    Serial.println(lastResult.peak[i], 2);
    Serial.print(F("  Noise-corrected signal index (V^2 s): "));
    Serial.println(lastResult.index[i], 9);
    Serial.print(F("  Estimated AC resistor-load energy (uJ): "));
    Serial.println(lastResult.energy[i], 6);
    Serial.print(F("  Clipped samples: "));
    Serial.println(lastResult.clipping[i]);
    if (lastResult.clipping[i] > 0)
      Serial.println(F("  WARNING: clipped data; energy may be underestimated."));
    total += lastResult.energy[i];
  }
  Serial.print(F("TOTAL estimated AC resistor-load energy (uJ): "));
  Serial.println(total, 6);
  Serial.println(F("Record the result now. Wait until the water is still."));
  Serial.println(F("s=new trial | r=result | t=test | c=center then release | x=stop signal"));
}

void startTrial() {
  holdCenter();
  centerStart = micros();
  mode = SETTLING;
  Serial.println(F("Centering for 1 s before calibration. x stops the signal."));
}

void beginCalibration() {
  for (int i = 0; i < 2; i++) {
    baseline[i] = calM2[i] = noiseVar[i] = sumSq[i] = 0;
    peak[i] = displayPeak[i] = 0;
    raw[i] = 0;
    clipped[i] = 0;
  }
  calN = sampleN = 0;
  Serial.println(F("\nCALIBRATING: keep the water still for 2 seconds."));
  Serial.flush();
  calStart = lastSample = micros();
  mode = CALIBRATING;
}

void beginWaves() {
  if (calN < 2) {
    stopSignal();
    Serial.println(F("ERROR: no calibration samples. Send t to test sensors."));
    return;
  }
  bool valid = true;
  for (int i = 0; i < 2; i++) {
    noiseVar[i] = calM2[i] / (calN - 1);
    Serial.print(i == 0 ? F("P1 baseline=") : F("P3 baseline="));
    Serial.print(baseline[i], 2);
    Serial.print(F("  noise RMS="));
    Serial.println(sqrt(noiseVar[i]), 3);
    if (baseline[i] < 400 || baseline[i] > 625) valid = false;
  }
  if (!valid) {
    stopSignal();
    Serial.println(F("ERROR: bias should be near 512 on both sensors."));
    Serial.println(F("Paddle has NOT started. Check 5V/GND and A0/A2 connections."));
    Serial.println(F("Use t for raw sensor readings, x to stop test."));
    return;
  }

  Serial.println(F("PADDLE START: 1 s waiting, then 8 s measuring."));
  Serial.println(F("Live values: signed 100 ms peaks in ADC counts."));
  Serial.flush();
  runStart = lastSample = lastServo = lastDisplay = micros();
  mode = RUNNING;
}

void finishTrial() {
  centerMotor();
  if (!sampleN) {
    Serial.println(F("ERROR: no energy samples; trial discarded."));
    return;
  }
  // E = integral(i_ac^2 * (R_series + R_bias)) dt,
  // i_ac = voltage deviation / R_bias. Estimate from all samples.
  // Baseline noise is subtracted in mean square, not signed voltage.
  lastResult.samples = sampleN;
  lastResult.number = ++completed;
  for (int i = 0; i < 2; i++) {
    float excess = sumSq[i] / sampleN - noiseVar[i];
    if (excess < 0) excess = 0;
    float index = excess * ADC_V * ADC_V * (MEASURE_US / 1000000.0f);
    lastResult.index[i] = index;
    lastResult.energy[i] = index / BIAS_OHM *
                          (1.0f + SERIES_OHM[i] / BIAS_OHM) * 1000000.0f;
    lastResult.baseline[i] = baseline[i];
    lastResult.noiseRms[i] = sqrt(noiseVar[i]);
    lastResult.peak[i] = peak[i];
    lastResult.clipping[i] = clipped[i];
  }
  hasResult = true;
  Serial.println(F("Trial done. Center requested, then D9 pulses will stop."));
  printResult();
}

void setup() {
  Serial.begin(115200);
  stopSignal();
  printHelp();
}

void loop() {
  while (Serial.available()) {
    char command = Serial.read();
    if (command == 'x' || command == 'X') {
      stopSignal();
      Serial.println(F("D9 pulses OFF. Servo still has battery power. Trial stopped."));
    } else if (command == 'c' || command == 'C') {
      centerMotor();
      Serial.println(F("STOPPED. Center requested for 0.5 s, then pulses off."));
    } else if (command == 's' || command == 'S') {
      if (mode == IDLE || mode == TESTING) startTrial();
      else Serial.println(F("Trial already running. Send c to stop."));
    } else if (command == 't' || command == 'T') {
      if (mode == IDLE || mode == TESTING) {
        stopSignal();
        mode = TESTING;
        lastDisplay = micros() - TEST_US;
        Serial.println(F("SENSOR TEST: D9 pulses off. Raw ADC values. Send x to stop."));
      } else Serial.println(F("Finish the trial or send c first."));
    } else if (command == 'r' || command == 'R') {
      if (mode == IDLE || mode == TESTING) {
        if (mode == TESTING) mode = IDLE;
        printResult();
      } else Serial.println(F("Wait until the trial finishes."));
    } else if (command != '\r' && command != '\n' && command != ' ') {
      printHelp();
    }
  }

  uint32_t now = micros();
  if (releasePending && now - centerStart >= CENTER_US) {
    stopSignal();
    Serial.println(F("D9 pulses OFF. Servo still has battery power."));
  }
  if (mode == SETTLING) {
    if (now - centerStart >= SETTLE_US) beginCalibration();
    return;
  }
  if (mode == TESTING) {
    if (now - lastDisplay >= TEST_US) {
      lastDisplay = now;
      Serial.print(F("RAW P1="));
      Serial.print(readPiezo(PINS[0]));
      Serial.print(F("   P3="));
      Serial.println(readPiezo(PINS[1]));
    }
    return;
  }

  if (mode == CALIBRATING) {
    if (now - calStart >= CAL_US) beginWaves();
    else if (now - lastSample >= SAMPLE_US) {
      lastSample = now;
      ++calN;
      for (int i = 0; i < 2; i++) {
        float x = readPiezo(PINS[i]);
        float d = x - baseline[i];
        baseline[i] += d / calN;
        calM2[i] += d * (x - baseline[i]);
      }
    }
    return;
  }

  if (mode != RUNNING) return;
  uint32_t elapsed = now - runStart;
  if (elapsed >= WAIT_US + MEASURE_US) {
    finishTrial();
    return;
  }

  if (now - lastServo >= SERVO_US) {
    lastServo = now;
    // Triangle wave: constant commanded angular speed and immediate reversal.
    // Start at center, move toward +25 deg, then sweep back to -25 deg.
    float phase = (float)(elapsed % PERIOD_US) / (float)PERIOD_US;
    float offset;
    if (phase < 0.25f) {
      offset = 4.0f * AMPLITUDE * phase;
    } else if (phase < 0.75f) {
      offset = AMPLITUDE * (2.0f - 4.0f * phase);
    } else {
      offset = AMPLITUDE * (4.0f * phase - 4.0f);
    }
    motor.write(CENTER + (int)round(offset));
  }

  if (now - lastSample >= SAMPLE_US) {
    lastSample = now;
    for (int i = 0; i < 2; i++) {
      raw[i] = readPiezo(PINS[i]);
      float v = raw[i] - baseline[i];
      float mag = fabs(v);
      if (mag > fabs(displayPeak[i])) displayPeak[i] = v;
      if (elapsed >= WAIT_US) {
        sumSq[i] += v * v;
        if (mag > peak[i]) peak[i] = mag;
        if (raw[i] == 0 || raw[i] == 1023) ++clipped[i];
      }
    }
    if (elapsed >= WAIT_US) ++sampleN;
  }

  if (now - lastDisplay >= DISPLAY_US) {
    lastDisplay = now;
    Serial.print(elapsed / 1000000.0f, 2);
    Serial.print(elapsed < WAIT_US ? F(" s WAIT   ") : F(" s MEASURE   "));
    Serial.print(F("P1="));
    Serial.print(displayPeak[0], 2);
    Serial.print(F("  P3="));
    Serial.println(displayPeak[1], 2);
    displayPeak[0] = displayPeak[1] = 0;
  }
}
