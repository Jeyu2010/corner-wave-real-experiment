// For the 5 V Uno R3 and the midpoint circuit in Piezo-Breadboard.png.
// Leave the discs and servo disconnected for the first check.
// Open Serial Monitor at 115200 baud. Expect roughly 512 on all four inputs.
// This checks baseline readings only. It cannot verify battery polarity,
// diode direction, transient protection, or absolute voltage.
const byte inputs[] = {A0, A1, A2, A3};

void setup() {
  Serial.begin(115200);
  analogReference(DEFAULT);
}

void loop() {
  for (byte channel = 0; channel < 4; ++channel) {
    // Allow settling after switching channels on this high-impedance circuit.
    for (byte i = 0; i < 8; ++i) {
      analogRead(inputs[channel]);
      delayMicroseconds(100);
    }
    unsigned long sum = 0;
    for (byte i = 0; i < 16; ++i) {
      sum += analogRead(inputs[channel]);
      delayMicroseconds(100);
    }
    if (channel > 0) Serial.print('\t');
    Serial.print('A');
    Serial.print(channel);
    Serial.print('=');
    Serial.print((sum + 8) / 16);
  }
  Serial.println();
  delay(250);
}
