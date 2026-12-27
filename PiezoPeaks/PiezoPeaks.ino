// Uno R3, resistor-only board, first piezo on A0.
// Serial Monitor at 115200 baud. Leave the servo disconnected.
// Compare the span while still with the span on gentle press and release.
void setup() {
  Serial.begin(115200);
  analogReference(DEFAULT);
  for (int i = 0; i < 10; ++i) analogRead(A0);
}

void loop() {
  int lo = 1023;
  int hi = 0;
  const unsigned long start = millis();
  do {
    const int value = analogRead(A0);
    if (value < lo) lo = value;
    if (value > hi) hi = value;
  } while (millis() - start < 250UL);
  Serial.print("Min:");
  Serial.print(lo);
  Serial.print("\tMax:");
  Serial.print(hi);
  Serial.print("\tSpan:");
  Serial.println(hi - lo);
}
