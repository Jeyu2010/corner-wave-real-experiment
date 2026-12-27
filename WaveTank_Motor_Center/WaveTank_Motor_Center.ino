#include <Servo.h>
#include <math.h>

Servo motor;

const int motorPin = 9;
const int center = 90;
const int amplitude = 20;
const unsigned long periodMs = 2000;

bool running = false;
unsigned long startTime = 0;

void setup() {
  Serial.begin(115200);
  motor.attach(motorPin);
  motor.write(center);

  Serial.println("Centered at 90 degrees.");
  Serial.println("Send s to start, c to stop and center.");
}

void loop() {
  while (Serial.available() > 0) {
    char command = Serial.read();

    if (command == 's' && !running) {
      startTime = millis();
      running = true;
      Serial.println("Wave motion started.");
    }

    if (command == 'c') {
      running = false;
      motor.write(center);
      Serial.println("Centered.");
    }
  }

  if (running) {
    unsigned long elapsed = (millis() - startTime) % periodMs;
    float phase = TWO_PI * elapsed / periodMs;
    int angle = center + (int)round(amplitude * sin(phase));
    motor.write(angle);
  }

  delay(20);
}
