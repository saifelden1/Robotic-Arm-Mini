#ifndef ROBOTIC_ARM_SERVOS_H
#define ROBOTIC_ARM_SERVOS_H

#include <Arduino.h>
#include <Servo.h>
#include <math.h>
#include "config.h"

/**
 * Controls the 4 MG90S arm servos with bounded joint speed and acceleration.
 * Retargeting preserves velocity; changing one joint does not restart the others.
 */
class ArmServos {
 public:
  void begin() {
    for (uint8_t i = 0; i < SERVO_COUNT; ++i) {
      int home = clampAngle(i, home_[i]);
      velocity_[i] = 0.0f;
      currDeg_[i] = (float)home;
      targetDeg_[i] = home;
      // Do not emit an initial default-center pulse before the saved Home pulse.
      noInterrupts();
      servos_[i].attach(SERVO_PINS[i]);
      servos_[i].write(home);
      interrupts();
    }
    lastUpdateMs_ = millis();
    moving_ = false;
    doneFlag_ = false;
  }

  int clampAngle(uint8_t idx, int deg) const {
    if (idx >= SERVO_COUNT) return deg;
    if (calibrating_) return constrain(deg, 0, 180);
    if (deg < min_[idx]) return min_[idx];
    if (deg > max_[idx]) return max_[idx];
    return deg;
  }

  // Updating calibration never initiates a move. The next target uses the limits.
  bool setLimits(uint8_t idx, int lo, int hi) {
    if (idx >= SERVO_COUNT || lo < 0 || hi > 180 || lo > hi) return false;
    min_[idx] = lo;
    max_[idx] = hi;
    return true;
  }

  bool setHome(const int angles[SERVO_COUNT]) {
    for (uint8_t i = 0; i < SERVO_COUNT; ++i) {
      if (angles[i] < min_[i] || angles[i] > max_[i]) return false;
    }
    for (uint8_t i = 0; i < SERVO_COUNT; ++i) home_[i] = angles[i];
    return true;
  }

  void setCalibrating(bool enabled) { calibrating_ = enabled; }
  bool isCalibrating() const { return calibrating_; }
  int getMin(uint8_t i) const { return min_[i]; }
  int getMax(uint8_t i) const { return max_[i]; }
  int getHome(uint8_t i) const { return home_[i]; }

  void setSmoothMsPerDeg(int ms) {
    if (ms < 1) ms = 1;
    if (ms > 60) ms = 60;
    msPerDeg_ = ms;
  }

  int getSmoothMsPerDeg() const { return msPerDeg_; }

  void setTargets(int baseDeg, int link1Deg, int link2Deg, int gripperDeg) {
    int next[SERVO_COUNT] = {
        clampAngle(0, baseDeg),
        clampAngle(1, link1Deg),
        clampAngle(2, link2Deg),
        clampAngle(3, gripperDeg),
    };
    startMove(next);
  }

  bool setSingleTarget(uint8_t idx, int deg) {
    if (idx >= SERVO_COUNT) return false;
    int next[SERVO_COUNT];
    for (uint8_t i = 0; i < SERVO_COUNT; ++i) {
      next[i] = clampAngle(i, targetDeg_[i]);
    }
    next[idx] = clampAngle(idx, deg);
    startMove(next);
    return true;
  }

  void moveHome() {
    setTargets(home_[0], home_[1], home_[2], home_[3]);
  }

  void stop() {
    for (uint8_t i = 0; i < SERVO_COUNT; ++i) {
      int rounded = constrain((int)(currDeg_[i] + 0.5f), 0, 180);
      currDeg_[i] = (float)rounded;
      velocity_[i] = 0.0f;
      targetDeg_[i] = rounded;
      servos_[i].write(rounded);
    }
    moving_ = false;
    doneFlag_ = false;
  }

  void update() {
    if (!moving_) return;
    unsigned long now = millis();
    if ((unsigned long)(now - lastUpdateMs_) < SERVO_UPDATE_MS) return;
    lastUpdateMs_ = now;

    // Fixed integration step avoids a position jump after a delayed loop iteration.
    const float dt = (float)SERVO_UPDATE_MS / 1000.0f;
    const float maxSpeed = 1000.0f / (float)msPerDeg_;
    const float acceleration = maxSpeed * 4.0f;  // 250 ms to reach full speed
    bool anyMoving = false;
    for (uint8_t i = 0; i < SERVO_COUNT; ++i) {
      float error = (float)targetDeg_[i] - currDeg_[i];
      // Brake as the remaining distance shrinks, instead of resetting an easing curve.
      // The discrete-time bound also accounts for the next integration step.
      float brakingSpeed = sqrtf(acceleration * acceleration * dt * dt +
                                 2.0f * acceleration * fabsf(error)) - acceleration * dt;
      float wanted = fminf(maxSpeed, brakingSpeed);
      if (error < 0.0f) wanted = -wanted;
      float change = constrain(wanted - velocity_[i], -acceleration * dt, acceleration * dt);
      float nextVelocity = velocity_[i] + change;
      float step = nextVelocity * dt;
      if (fabsf(error) < 0.01f && fabsf(nextVelocity) <= acceleration * dt) {
        currDeg_[i] = (float)targetDeg_[i];
        nextVelocity = 0.0f;
      } else if (error * step > 0.0f && fabsf(step) >= fabsf(error)) {
        currDeg_[i] = (float)targetDeg_[i];
        nextVelocity = 0.0f;
      } else {
        currDeg_[i] += step;
      }
      float bounded = calibrating_ ? constrain(currDeg_[i], 0.0f, 180.0f) :
          constrain(currDeg_[i], (float)min_[i], (float)max_[i]);
      if (bounded != currDeg_[i]) nextVelocity = 0.0f;
      currDeg_[i] = bounded;
      velocity_[i] = nextVelocity;
      servos_[i].write((int)(currDeg_[i] + 0.5f));
      if (fabsf((float)targetDeg_[i] - currDeg_[i]) >= 0.01f ||
          fabsf(velocity_[i]) > 0.01f) anyMoving = true;
    }
    moving_ = anyMoving;
    if (!moving_) doneFlag_ = true;
  }

  int getAngle(uint8_t idx) const {
    if (idx >= SERVO_COUNT) return 0;
    return (int)(currDeg_[idx] + 0.5f);
  }

  bool isMoving() const { return moving_; }

  bool consumeDoneFlag() {
    if (!doneFlag_) return false;
    doneFlag_ = false;
    return true;
  }

 private:
  void startMove(const int next[SERVO_COUNT]) {
    bool anyMoving = false;
    for (uint8_t i = 0; i < SERVO_COUNT; ++i) {
      targetDeg_[i] = next[i];
      if (fabsf((float)next[i] - currDeg_[i]) >= 0.01f ||
          fabsf(velocity_[i]) > 0.01f) anyMoving = true;
    }
    // Keep the integration clock and current velocity on every target update.
    moving_ = anyMoving;
    doneFlag_ = !moving_;
  }

  int min_[SERVO_COUNT] = {SERVO_MIN[0], SERVO_MIN[1], SERVO_MIN[2], SERVO_MIN[3]};
  int max_[SERVO_COUNT] = {SERVO_MAX[0], SERVO_MAX[1], SERVO_MAX[2], SERVO_MAX[3]};
  int home_[SERVO_COUNT] = {SERVO_HOME[0], SERVO_HOME[1], SERVO_HOME[2], SERVO_HOME[3]};
  bool calibrating_ = false;
  Servo servos_[SERVO_COUNT];
  float velocity_[SERVO_COUNT];
  float currDeg_[SERVO_COUNT];
  int targetDeg_[SERVO_COUNT];
  int msPerDeg_ = DEFAULT_SERVO_MS_PER_DEG;
  unsigned long lastUpdateMs_ = 0;
  bool moving_ = false;
  bool doneFlag_ = false;
};

#endif  // ROBOTIC_ARM_SERVOS_H
