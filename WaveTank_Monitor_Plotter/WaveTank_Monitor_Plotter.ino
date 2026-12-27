// Serial Monitor or Serial Plotter, 115200 baud.
// Monitor: s starts; c aborts/centers; r shows last completed trial.
// Plotter: send p, then s; P1/P3 show signed deviations in ADC counts.
// After the graph stops, open Serial Monitor and send r for the saved result.
// The last completed trial survives reset. Aborted trials never overwrite it.
#include <Arduino.h>
#include <Servo.h>
#include <EEPROM.h>
#include <math.h>

Servo motor;
const int MOTOR_PIN = 9;
const int PINS[2] = {A0, A2};  // P1, P3

const float DEPTH_M = 0.08;
const float DISTANCE_M = 0.74;
const int CENTER = 90;
const int AMPLITUDE = 20;           // degrees on each side
const uint32_t PERIOD_MS = 2000;
const uint32_t MEASURE_MS = 8000;
const uint32_t ARRIVAL_OVERRIDE_MS = 1000; // fixed 1-second delay
const uint32_t CALIBRATION_US = 2000000UL;
const uint32_t SAMPLE_US = 2000UL;   // target: 500 pairs/sec
const uint32_t SERVO_US = 20000UL;
const uint32_t PLOT_US = 50000UL;  // 20 plotted points per second
const float ADC_V = 5.0 / 1024.0;   // nominal 5 V Uno reference
const float BIAS_OHM = 50000.0;      // 100k to 5V || 100k to GND
// Match the actual series resistor for each piezo to your wiring.
const float SERIES_OHM[2] = {1000000.0, 1000000.0}; // P1, P3 (1M each)

enum State { IDLE, CALIBRATING, RUNNING };
State state = IDLE;
uint32_t delayMs, calStart, runStart, lastSample, lastServo;
float predictedArrival, baseline[2], calM2[2], noiseVar[2];
float threshold[2], sumSq[2], peak[2];
uint32_t calN, sampleN, candidateMs[2], clipping[2], earlyNoise[2];

bool plotMode = false;
uint32_t lastPlot;
float plotPeak[2];
bool plotHasSample = false;

// Store the data and circuit parameters for the last completed trial.
// EEPROM survives an Uno reset when changing Serial windows.
struct SavedTrial {
  uint32_t sampleN, delayMs, measureMs;
  uint32_t candidateMs[2], clipping[2], earlyNoise[2];
  float baseline[2], noiseVar[2], sumSq[2], peak[2];
  float adcV, biasOhm, seriesOhm[2];
};
SavedTrial saved;
bool haveResult = false;
const uint8_t EEPROM_VALID = 0xA7;

void restoreResult() {
  if (EEPROM.read(0) == EEPROM_VALID) {
    EEPROM.get(1, saved);
    haveResult = saved.sampleN > 0 && saved.sampleN <= 1000000UL;
  }
}

void emitPlot() {
  if (!plotMode || !plotHasSample) return;
  Serial.print(F("P1:"));
  Serial.print(plotPeak[0], 2);
  Serial.print(F("\tP3:"));
  Serial.println(plotPeak[1], 2);
  plotPeak[0] = plotPeak[1] = 0;
  plotHasSample = false;
}

int readPiezo(int pin) {
  analogRead(pin); // discard first reading after switching channels
  return analogRead(pin);
}

float waveTravelSeconds() {
  // Solve omega^2 = g*k*tanh(k*h) by bisection.
  const float g = 9.81;
  float omega = TWO_PI / (PERIOD_MS / 1000.0);
  float lo = 0.0, hi = 1.0;
  while (g * hi * tanh(hi * DEPTH_M) < omega * omega) hi *= 2;
  for (int i = 0; i < 30; i++) {
    float k = (lo + hi) / 2;
    if (g * k * tanh(k * DEPTH_M) < omega * omega) lo = k;
    else hi = k;
  }
  float k = (lo + hi) / 2;
  float kh2 = 2 * k * DEPTH_M;
  float c = omega / k;
  float cg = 0.5 * c * (1 + kh2 / sinh(kh2));
  return DISTANCE_M / cg;
}

void centerMotor() {
  motor.write(CENTER);
  state = IDLE;
}

void startTrial() {
  motor.write(CENTER);
  calN = sampleN = 0;
  for (int i = 0; i < 2; i++) {
    baseline[i] = calM2[i] = noiseVar[i] = 0;
    sumSq[i] = peak[i] = 0;
    candidateMs[i] = clipping[i] = earlyNoise[i] = 0;
  }
  if (!plotMode) {
    Serial.println(F("Calibrating for 2 s. Keep water still."));
    Serial.flush();
  }
  calStart = lastSample = micros();
  state = CALIBRATING;
}

void beginWaves() {
  if (calN < 2) {
    centerMotor();
    if (!plotMode) Serial.println(F("Calibration failed."));
    return;
  }
  for (int i = 0; i < 2; i++) {
    noiseVar[i] = calM2[i] / (calN - 1);
    threshold[i] = max(4.0f, 5.0f * sqrt(noiseVar[i]));
    if (!plotMode) {
      Serial.print(i == 0 ? F("P1 baseline: ") : F("P3 baseline: "));
      Serial.println(baseline[i], 2);
    }
    if (baseline[i] < 400 || baseline[i] > 625) {
      centerMotor();
      if (!plotMode) Serial.println(F("Check bias wiring; baseline should be near 512."));
      return;
    }
  }
  if (!plotMode) {
    Serial.print(F("Calculated arrival (s): "));
    Serial.println(predictedArrival, 3);
    Serial.print(F("Measurement delay (ms): "));
    Serial.println(delayMs);
    Serial.println(F("Starting paddle now."));
    Serial.flush();
  }
  plotPeak[0] = plotPeak[1] = 0;
  plotHasSample = false;
  runStart = lastServo = lastSample = lastPlot = micros();
  state = RUNNING;
}

void printResult() {
  if (!haveResult) {
    Serial.println(F("No completed trial saved yet."));
    return;
  }
  const float seconds = saved.measureMs / 1000.0;
  float totalIndex = 0, totalBiasMicroJ = 0, totalLoadMicroJ = 0;
  Serial.println(F("\n--- LAST COMPLETED TRIAL ---"));
  Serial.print(F("Measurement delay (ms): "));
  Serial.println(saved.delayMs);
  Serial.print(F("Measurement duration (ms): "));
  Serial.println(saved.measureMs);
  Serial.print(F("Samples per sensor: "));
  Serial.println(saved.sampleN);
  for (int i = 0; i < 2; i++) {
    float meanSq = saved.sumSq[i] / saved.sampleN;
    // Estimate excess mean-square signal above the quiet baseline.
    float excess = max(0.0f, meanSq - saved.noiseVar[i]);
    float index = excess * saved.adcV * saved.adcV * seconds; // V^2 s
    float biasMicroJ = index / saved.biasOhm * 1000000.0;
    // AC resistor dissipation: i_ac = v_ac / saved.biasOhm.
    // This is electrical energy in the measurement load, not mechanical wave energy.
    float loadMicroJ = biasMicroJ * (1.0 + saved.seriesOhm[i] / saved.biasOhm);
    totalIndex += index;
    totalBiasMicroJ += biasMicroJ;
    totalLoadMicroJ += loadMicroJ;
    Serial.println(i == 0 ? F("P1") : F("P3"));
    Serial.print(F("  Baseline (ADC counts): "));
    Serial.println(saved.baseline[i], 2);
    Serial.print(F("  First candidate arrival (ms): "));
    if (saved.candidateMs[i]) Serial.println(saved.candidateMs[i]);
    else Serial.println(F("not detected"));
    Serial.print(F("  Pre-arrival threshold crossings: "));
    Serial.println(saved.earlyNoise[i]);
    Serial.print(F("  Peak deviation (ADC counts): "));
    Serial.println(saved.peak[i], 2);
    Serial.print(F("  Baseline RMS noise (ADC counts): "));
    Serial.println(sqrt(saved.noiseVar[i]), 3);
    Serial.print(F("  Raw signal index (V^2 s): "));
    Serial.println(meanSq * saved.adcV * saved.adcV * seconds, 9);
    Serial.print(F("  Noise-corrected signal index (V^2 s): "));
    Serial.println(index, 9);
    Serial.print(F("  Est. AC bias-resistor energy (uJ): "));
    Serial.println(biasMicroJ, 6);
    Serial.print(F("  Est. total AC resistor-load energy (uJ): "));
    Serial.println(loadMicroJ, 6);
    Serial.print(F("  Clipped samples: "));
    Serial.println(saved.clipping[i]);
  }
  Serial.print(F("TOTAL signal index (V^2 s): "));
  Serial.println(totalIndex, 9);
  Serial.print(F("TOTAL estimated AC bias-resistor energy (uJ): "));
  Serial.println(totalBiasMicroJ, 6);
  Serial.print(F("TOTAL estimated AC resistor-load energy (uJ): "));
  Serial.println(totalLoadMicroJ, 6);
  Serial.println(F("Trial done. Wait for still water before sending s."));
}

void finishTrial() {
  centerMotor();
  emitPlot();
  if (sampleN == 0) {
    if (!plotMode) Serial.println(F("No measurement samples collected."));
    return;
  }
  saved.sampleN = sampleN;
  saved.delayMs = delayMs;
  saved.measureMs = MEASURE_MS;
  saved.adcV = ADC_V;
  saved.biasOhm = BIAS_OHM;
  for (int i = 0; i < 2; i++) {
    saved.candidateMs[i] = candidateMs[i];
    saved.clipping[i] = clipping[i];
    saved.earlyNoise[i] = earlyNoise[i];
    saved.baseline[i] = baseline[i];
    saved.noiseVar[i] = noiseVar[i];
    saved.sumSq[i] = sumSq[i];
    saved.peak[i] = peak[i];
    saved.seriesOhm[i] = SERIES_OHM[i];
  }
  EEPROM.update(0, 0);
  EEPROM.put(1, saved);
  EEPROM.update(0, EEPROM_VALID);
  haveResult = true;
  if (!plotMode) printResult();
}

void setup() {
  Serial.begin(115200);
  motor.attach(MOTOR_PIN);
  centerMotor();
  predictedArrival = waveTravelSeconds();
  delayMs = ARRIVAL_OVERRIDE_MS ? ARRIVAL_OVERRIDE_MS
                                : (uint32_t)(1000 * predictedArrival + 0.5);
  restoreResult();
  Serial.println(F("Ready: s=start, c=center/abort, p=plot mode, r=last result/monitor mode."));
}

void loop() {
  while (Serial.available()) {
    char command = Serial.read();
    if (command == 'c') {
      centerMotor();
      if (!plotMode) Serial.println(F("Stopped and centered. Current trial discarded."));
    } else if (command == 's' && state == IDLE) {
      startTrial();
    } else if (command == 'p' && state == IDLE) {
      plotMode = true;
    } else if (command == 'r' && state == IDLE) {
      plotMode = false;
      printResult();
    }
  }
  uint32_t now = micros();
  if (state == CALIBRATING) {
    if (now - calStart >= CALIBRATION_US) {
      beginWaves();
    } else if (now - lastSample >= SAMPLE_US) {
      lastSample = now;
      calN++;
      for (int i = 0; i < 2; i++) {
        float x = readPiezo(PINS[i]);
        float delta = x - baseline[i];
        baseline[i] += delta / calN;
        calM2[i] += delta * (x - baseline[i]);
      }
    }
    return;
  }
  if (state != RUNNING) return;

  uint32_t elapsedUs = now - runStart;
  uint32_t waitUs = delayMs * 1000UL;
  uint32_t endUs = waitUs + MEASURE_MS * 1000UL;
  if (elapsedUs >= endUs) {
    finishTrial();
    return;
  }
  if (now - lastServo >= SERVO_US) {
    lastServo = now;
    uint32_t periodUs = PERIOD_MS * 1000UL;
    float phase = TWO_PI * (elapsedUs % periodUs) / periodUs;
    motor.write(CENTER + (int)round(AMPLITUDE * sin(phase)));
  }

  if (now - lastSample >= SAMPLE_US) {
    lastSample = now;
    // Candidate only: motor vibration can produce false detections.
    uint32_t gateUs = (uint32_t)(0.60 * predictedArrival * 1000000.0);
    for (int i = 0; i < 2; i++) {
      int raw = readPiezo(PINS[i]);
      float v = raw - baseline[i];
      float mag = fabs(v);
      // Display the strongest signed excursion in each 50ms window.
      // EVERY full-rate sample is still used for energy.
      if (plotMode && mag > fabs(plotPeak[i])) plotPeak[i] = v;
      if (mag >= threshold[i]) {
        if (elapsedUs < gateUs) earlyNoise[i]++;
        else if (!candidateMs[i]) candidateMs[i] = elapsedUs / 1000UL;
      }
      if (elapsedUs >= waitUs) {
        sumSq[i] += v * v;
        peak[i] = max(peak[i], mag);
        if (raw == 0 || raw == 1023) clipping[i]++;
      }
    }
    if (elapsedUs >= waitUs) sampleN++;
    if (plotMode) {
      plotHasSample = true;
      if (now - lastPlot >= PLOT_US) {
        lastPlot = now;
        emitPlot();
      }
    }
  }
}
