// Uno R3, first piezo on A0. Open Serial Plotter at 115200 baud.
// If needed, set testWave to true and upload again. This draws a
// repeating triangle without using the sensor. Restore false for real data.
const bool testWave = false;

void setup() {
  Serial.begin(115200);
  analogReference(DEFAULT);
  analogRead(A0);
}

void loop() {
  if (testWave) {
    static int step = 0;
    Serial.println(492 + 2 * (step <= 20 ? step : 40 - step));
    step = (step + 1) % 40;
    delay(40);
    return;
  }

  // Capture both extremes so short pulses between plot updates are visible.
  // The two successive points represent the range, not their time order.
  int low = 1023;
  int high = 0;
  unsigned long start = millis();
  do {
    int sample = analogRead(A0);
    if (sample < low) low = sample;
    if (sample > high) high = sample;
  } while (millis() - start < 80UL);
  Serial.println(low);
  Serial.println(high);
}
