#include <Servo.h>

const int NUM_SERVOS = 4;
const int PINS[NUM_SERVOS] = {3, 5, 6, 9};   // change to your pins
Servo servos[NUM_SERVOS];

void setup() {
  Serial.begin(115200);
  for (int i = 0; i < NUM_SERVOS; i++) {
    servos[i].attach(PINS[i]);
    servos[i].write(90);
  }
}

void loop() {
  if (Serial.available()) {
    String line = Serial.readStringUntil('\n');
    line.trim();

    int angles[NUM_SERVOS];
    int count = 0;
    int start = 0;

    while (count < NUM_SERVOS) {
      int comma = line.indexOf(',', start);
      String token = (comma == -1) ? line.substring(start) : line.substring(start, comma);
      angles[count++] = constrain(token.toInt(), 0, 180);
      if (comma == -1) break;
      start = comma + 1;
    }

    if (count == NUM_SERVOS) {
      for (int i = 0; i < NUM_SERVOS; i++) servos[i].write(angles[i]);
    }
  }
}