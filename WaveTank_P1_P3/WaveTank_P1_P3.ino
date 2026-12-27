#include <Servo.h>
#include <math.h>

Servo motor;

const int motorPin = 9;
const int piezo1Pin = A0;
const int piezo3Pin = A2;

// Wave settings
const int center = 90;
const int amplitude = 20;
const unsigned long periodMs = 2000;

// true = peak vibration magnitude; false = signed signal
const bool plotPeaks = true;

int baseline1, baseline3;
int peak1 = 0, peak3 = 0;
unsigned long startTime, lastMotor, lastPlot;

int readPiezo(int pin) {
  analogRead(pin);  // Discard first reading after switching pins
  return analogRead(pin);
}

void setup() {
  Serial.begin(115200);
  motor.attach(motorPin);
  motor.write(center);
  delay(1500);

  // Keep water and sensors still while measuring the baseline.
  long sum1 = 0, sum3 = 0;
  for (int i = 0; i < 300; i++) {
    sum1 += readPiezo(piezo1Pin);
    sum3 += readPiezo(piezo3Pin);
    delay(2);
  }

  baseline1 = sum1 / 300;
  baseline3 = sum3 / 300;

  startTime = millis();
  lastMotor = startTime;
  lastPlot = startTime;
}

void loop() {
  unsigned long now = millis();

  // Smooth, repeating servo movement
  if (now - lastMotor >= 20) {
    lastMotor = now;
    float phase = TWO_PI * ((now - startTime) % periodMs)
                  / periodMs;
    motor.write(center + (int)round(amplitude * sin(phase)));
  }

  // Read both piezos continuously, even while the motor moves.
  int p1 = readPiezo(piezo1Pin) - baseline1;
  int p3 = readPiezo(piezo3Pin) - baseline3;

  peak1 = max(peak1, abs(p1));
  peak3 = max(peak3, abs(p3));

  // Plot two channels every 40 milliseconds.
  if (now - lastPlot >= 40) {
    lastPlot = now;

    Serial.print("P1:");
    Serial.print(plotPeaks ? peak1 : p1);
    Serial.print("\tP3:");
    Serial.println(plotPeaks ? peak3 : p3);

    peak1 = 0;
    peak3 = 0;
  }
}
