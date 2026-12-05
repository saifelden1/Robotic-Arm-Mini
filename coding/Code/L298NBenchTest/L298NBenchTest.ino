/*
 * Standalone L298N channel-A test. Original arm firmware is separate.
 * Diagram: Arduino D5 -> ENA, D4 -> IN1, D7 -> IN2.
 * Remove the ENA jumper and connect Arduino GND to driver GND.
 *
 * On power-up: ENA HIGH, IN1 HIGH, IN2 LOW continuously (one direction).
 * No PWM, Serial, servo, encoder, EEPROM or automatic direction changes.
 * If connected, the DC motor will start immediately and run until power is cut.
 *
 * First resolve the reported 12V on the module's 5V terminal. Do not connect
 * Arduino or motor until the module's logic supply/wiring is verified healthy.
 * Arduino uses USB power; never connect the suspect module 5V to Arduino 5V.
 * Measure DC volts across OUT1/OUT2; do not put an ammeter across the outputs.
 */
#include <Arduino.h>

const uint8_t ENA = 5;
const uint8_t IN1 = 4;
const uint8_t IN2 = 7;

void setup() {
  digitalWrite(ENA, LOW);
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, LOW);
  pinMode(ENA, OUTPUT);
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);

  digitalWrite(IN1, HIGH);
  digitalWrite(IN2, LOW);
  digitalWrite(ENA, HIGH);
}

void loop() {
  // Hold the three outputs steady for a DC voltmeter or motor test.
}
