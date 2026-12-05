#ifndef ROBOTIC_ARM_CONFIG_H
#define ROBOTIC_ARM_CONFIG_H

#include <Arduino.h>

// ============================================================================
// Serial Communication
// ============================================================================
#define SERIAL_BAUD 115200

// ============================================================================
// Pin Mapping (Arduino Uno — Confirmed Hardware Wiring)
// ============================================================================
// L298N DC Motor Driver (12V motor power, REMOVE ENA jumper cap!)
#define PIN_L298_ENA 5  // Timer0 PWM — safe with Servo.h (which uses Timer1)
#define PIN_L298_IN1 4
#define PIN_L298_IN2 7

// Hall-Effect Quadrature Encoder (5V buck rail, Uno hardware interrupts)
#define PIN_ENC_A 2  // INT0
#define PIN_ENC_B 3  // INT1

// Left home switch: NO -> D8, COM -> GND (internal pull-up, pressed = LOW)
#define USE_LIMIT_SWITCH 1
#define PIN_LIMIT_HOME 8

// 4x MG90S Servos (5V >= 3A buck converter rail + shared GND with Uno)
#define PIN_SERVO_BASE 6
#define PIN_SERVO_LINK1 9
#define PIN_SERVO_LINK2 10
#define PIN_SERVO_GRIPPER 11

// ============================================================================
// Direction Polarity (set to 1 if belt moves opposite to positive X / ticks)
// ============================================================================
// Reverse manual movement and encoder sign together; preserve closed-loop polarity.
// GUI still translates controller coordinates to right-positive X.
#define INVERT_MOTOR 0
#define INVERT_ENCODER 0

// ============================================================================
// Factory Servo Limits & Home Pose (used if no valid EEPROM record exists)
// Order: 0 = Base, 1 = Link 1, 2 = Link 2, 3 = Gripper
// ============================================================================
static const uint8_t SERVO_COUNT = 4;
static const uint8_t SERVO_PINS[SERVO_COUNT] = {
    PIN_SERVO_BASE,
    PIN_SERVO_LINK1,
    PIN_SERVO_LINK2,
    PIN_SERVO_GRIPPER,
};
static const int SERVO_MIN[SERVO_COUNT] = {0, 0, 0, 0};
static const int SERVO_MAX[SERVO_COUNT] = {180, 180, 180, 180};
static const int SERVO_HOME[SERVO_COUNT] = {90, 90, 90, 40};

// ============================================================================
// Motion Smoothness & PID Defaults (all tunable live from the GUI)
// ============================================================================
#define DEFAULT_SERVO_MS_PER_DEG 15  // Higher = lower speed cap (1..60 ms/deg)
#define SERVO_UPDATE_MS 15           // ~67 Hz joint speed/acceleration update
#define PID_INTERVAL_MS 20           // 50 Hz belt PID update
#define TELEMETRY_INTERVAL_MS 100    // 10 Hz POS telemetry while moving

#define DEFAULT_KP 1.2f
#define DEFAULT_KI 0.05f
#define DEFAULT_KD 0.15f

#define DEFAULT_BELT_MIN_PWM 85     // Deadband boost so L298N doesn't stall near target
#define DEFAULT_BELT_MAX_PWM 180    // Speed cap (0..255) for smoother travel
#define DEFAULT_BELT_TOL_TICKS 5    // Arrival tolerance (+/- ticks)
#define DEFAULT_BELT_RAMP_STEP 18   // Max PWM change per 20 ms tick (accel/decel ramp)
#define HOME_SEEK_PWM 200           // Default search speed; configurable and saved in EEPROM
#define HOME_SEEK_DIRECTION 1       // Compensate motor reversal: physical search direction unchanged
#define LEFT_LIMIT_DIRECTION 1     // Preserve existing manual/PID limit protection
#define HOME_TIMEOUT_MS 60000UL
#define HOME_DEBOUNCE_CHECKS 3      // Three 20 ms checks with motor off at contact

#endif  // ROBOTIC_ARM_CONFIG_H
