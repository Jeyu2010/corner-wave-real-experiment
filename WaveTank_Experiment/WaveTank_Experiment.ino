// Wave tank experiment - SERIAL MONITOR ONLY - 115200 baud.
// s = start; c = stop and center; t = dry/raw sensor test; r = last result.
// P1=A0, P3=A2, servo=D9. Keep the electronics dry.
// Water depth 6 cm, paddle-to-corner distance 74 cm.
// 2 s quiet calibration, 1 s wave travel delay, 8 s energy measurement.
#include <Arduino.h>
#include <Servo.h>
#include <math.h>

Servo motor;
const int MOTOR_PIN = 9;
const int PINS[2] = {A0, A2};
const int CENTER = 90;
const int AMPLITUDE = 20;
const uint32_t PERIOD_US = 2000000UL;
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

enum Mode { IDLE, TESTING, CALIBRATING, RUNNING };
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

void centerMotor() {
  motor.write(CENTER);
  mode = IDLE;
}

void printHelp() {
  Serial.println(F("READY - Serial Monitor 115200 baud"));
  Serial.println(F("6 cm water, 74 cm distance"));
  Serial.println(F("s=start | c=stop/center | t=sensor test | r=last result"));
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
  Serial.println(F("s=new trial | r=repeat result | t=sensor test | c=center"));
}

void startTrial() {
  centerMotor();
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
    centerMotor();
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
    centerMotor();
    Serial.println(F("ERROR: bias should be near 512 on both sensors."));
    Serial.println(F("Paddle has NOT started. Check 5V/GND and A0/A2 connections."));
    Serial.println(F("Use t to view raw sensor readings; c to stop test."));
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
  Serial.println(F("PADDLE STOPPED AND CENTERED."));
  printResult();
}

void setup() {
  Serial.begin(115200);
  motor.attach(MOTOR_PIN);
  centerMotor();
  printHelp();
}

void loop() {
  while (Serial.available()) {
    char command = Serial.read();
    if (command == 'c' || command == 'C') {
      centerMotor();
      Serial.println(F("STOPPED. Motor centered. Any unfinished trial discarded."));
    } else if (command == 's' || command == 'S') {
      if (mode == IDLE || mode == TESTING) startTrial();
      else Serial.println(F("Trial already running. Send c to stop."));
    } else if (command == 't' || command == 'T') {
      if (mode == IDLE || mode == TESTING) {
        centerMotor();
        mode = TESTING;
        lastDisplay = micros() - TEST_US;
        Serial.println(F("SENSOR TEST: motor centered; raw ADC values. Send c to stop."));
      } else Serial.println(F("Finish the trial or send c first."));
    } else if (command == 'r' || command == 'R') {
      if (mode == IDLE || mode == TESTING) {
        centerMotor();
        printResult();
      } else Serial.println(F("Wait until the trial finishes."));
    } else if (command != '\r' && command != '\n' && command != ' ') {
      printHelp();
    }
  }

  uint32_t now = micros();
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
    float phase = TWO_PI * (elapsed % PERIOD_US) / PERIOD_US;
    motor.write(CENTER + (int)round(AMPLITUDE * sin(phase)));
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
