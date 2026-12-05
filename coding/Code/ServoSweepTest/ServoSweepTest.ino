#include <Servo.h>

// Standalone test: all four servos sweep together through 45 degrees.
// Use external 5V servo power and connect its GND to Arduino GND.
// Check linkage clearance first; these angles ignore saved arm limits.
// The initial move to START_ANGLE may be fast (no position feedback).
const byte SERVO_PINS[] = {6, 9, 10, 11};
const byte SERVO_COUNT = sizeof(SERVO_PINS) / sizeof(SERVO_PINS[0]);
const int START_ANGLE = 90;
const int END_ANGLE = 135;
const unsigned long STEP_MS = 30;  // 1 degree / 30 ms, ~1.35 s each way.
const unsigned long PAUSE_MS = 500;

Servo servos[SERVO_COUNT];

void writeAll(int angle) {
  for (byte i = 0; i < SERVO_COUNT; ++i) {
    servos[i].write(angle);
  }
}

void setup() {
  // Keep the project's belt motor driver disabled during the servo test.
  digitalWrite(5, LOW);
  digitalWrite(4, LOW);
  digitalWrite(7, LOW);
  pinMode(5, OUTPUT);
  pinMode(4, OUTPUT);
  pinMode(7, OUTPUT);

  for (byte i = 0; i < SERVO_COUNT; ++i) {
    servos[i].write(START_ANGLE);
    servos[i].attach(SERVO_PINS[i]);
  }
  delay(1000);
}

void loop() {
  for (int angle = START_ANGLE + 1; angle <= END_ANGLE; ++angle) {
    writeAll(angle);
    delay(STEP_MS);
  }
  delay(PAUSE_MS);

  for (int angle = END_ANGLE - 1; angle >= START_ANGLE; --angle) {
    writeAll(angle);
    delay(STEP_MS);
  }
  delay(PAUSE_MS);
}
