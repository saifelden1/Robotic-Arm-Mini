#ifndef ROBOTIC_ARM_BELT_CONTROLLER_H
#define ROBOTIC_ARM_BELT_CONTROLLER_H

#include <Arduino.h>
#include <math.h>
#include "config.h"

// 4x Quadrature state transition lookup table: index = (prev << 2) | curr
static const int8_t QEM_TABLE[16] = {
    0, -1, 1, 0,
    1, 0, 0, -1,
    -1, 0, 0, 1,
    0, 1, -1, 0,
};

static volatile long g_encTicks = 0;
static volatile uint8_t g_encPrevState = 0;

inline uint8_t readEncoderAB() {
#if defined(__AVR_ATmega328P__)
  uint8_t p = PIND;  // D2 = PD2 (Enc A), D3 = PD3 (Enc B)
  uint8_t a = (p >> 2) & 0x01;
  uint8_t b = (p >> 3) & 0x01;
  return (uint8_t)((a << 1) | b);
#else
  uint8_t a = (uint8_t)(digitalRead(PIN_ENC_A) ? 1 : 0);
  uint8_t b = (uint8_t)(digitalRead(PIN_ENC_B) ? 1 : 0);
  return (uint8_t)((a << 1) | b);
#endif
}

inline void handleEncoderISR() {
  uint8_t curr = readEncoderAB();
  int8_t delta = QEM_TABLE[(g_encPrevState << 2) | curr];
#if INVERT_ENCODER
  delta = -delta;
#endif
  g_encTicks += delta;
  g_encPrevState = curr;
}

/**
 * Closed-loop belt DC motor controller using D2/D3 quadrature interrupts,
 * L298N PWM deadband boost, acceleration ramping, and anti-windup PID.
 */
class BeltController {
 public:
  enum Mode {
    MODE_IDLE = 0,
    MODE_JOG = 1,
    MODE_PID = 2,
    MODE_HOMING = 3,
  };

  void begin() {
    pinMode(PIN_L298_ENA, OUTPUT);
    pinMode(PIN_L298_IN1, OUTPUT);
    pinMode(PIN_L298_IN2, OUTPUT);
    driveRawPWM(0);

    pinMode(PIN_ENC_A, INPUT_PULLUP);
    pinMode(PIN_ENC_B, INPUT_PULLUP);
    g_encPrevState = readEncoderAB();
    attachInterrupt(digitalPinToInterrupt(PIN_ENC_A), handleEncoderISR, CHANGE);
    attachInterrupt(digitalPinToInterrupt(PIN_ENC_B), handleEncoderISR, CHANGE);

#if USE_LIMIT_SWITCH
    pinMode(PIN_LIMIT_HOME, INPUT_PULLUP);
#endif

    lastPidMs_ = millis();
  }

  long getTicks() const {
    noInterrupts();
    long val = g_encTicks;
    interrupts();
    return val;
  }

  void zeroTicks() {
    noInterrupts();
    g_encTicks = 0;
    interrupts();
    lastPos_ = 0;
  }

  bool isLimitTriggered() const {
#if USE_LIMIT_SWITCH
    return digitalRead(PIN_LIMIT_HOME) == LOW;
#else
    return getTicks() <= 0;
#endif
  }

  void setPID(float kp, float ki, float kd) {
    kp_ = (kp < 0.0f) ? 0.0f : kp;
    ki_ = (ki < 0.0f) ? 0.0f : ki;
    kd_ = (kd < 0.0f) ? 0.0f : kd;
  }

  void setMotionConfig(int minPwm, int maxPwm, int tolTicks, int rampStep) {
    if (minPwm < 0) minPwm = 0;
    if (minPwm > 200) minPwm = 200;
    if (maxPwm < 60) maxPwm = 60;
    if (maxPwm > 255) maxPwm = 255;
    if (minPwm > maxPwm) minPwm = maxPwm;
    if (tolTicks < 1) tolTicks = 1;
    if (rampStep < 2) rampStep = 2;
    if (rampStep > 100) rampStep = 100;

    minPwm_ = minPwm;
    maxPwm_ = maxPwm;
    tolTicks_ = tolTicks;
    rampStep_ = rampStep;
  }

  float getKp() const { return kp_; }
  float getKi() const { return ki_; }
  float getKd() const { return kd_; }
  int getMinPwm() const { return minPwm_; }
  int getMaxPwm() const { return maxPwm_; }
  int getTolerance() const { return tolTicks_; }
  int getRampStep() const { return rampStep_; }
  int getHomePwm() const { return homePwm_; }
  void setHomePwm(int pwm) { homePwm_ = constrain(pwm, 1, 255); }
  long getHomePosition() const { return homePosition_; }
  void setHomePosition(long ticks) { homePosition_ = ticks; }

  void stop() {
    homePositioning_ = false;
    homeDoneFlag_ = false;
    zeroFoundFlag_ = false;
    mode_ = MODE_IDLE;
    jogTargetPwm_ = 0;
    currentPwm_ = 0;
    integral_ = 0.0f;
    settleCount_ = 0;
    arrivedFlag_ = false;
    driveRawPWM(0);
  }

  void jog(int pwm) {
    if (pwm == 0) {
      stop();
      return;
    }
    if (pwm > maxPwm_) pwm = maxPwm_;
    if (pwm < -maxPwm_) pwm = -maxPwm_;
    mode_ = MODE_JOG;
    jogTargetPwm_ = pwm;
    arrivedFlag_ = false;
  }

  void moveTo(long ticks) {
    targetTicks_ = ticks;
    mode_ = MODE_PID;
    integral_ = 0.0f;
    lastPos_ = getTicks();
    settleCount_ = 0;
    arrivedFlag_ = false;
  }

  void moveRelative(long delta) { moveTo(getTicks() + delta); }

  void startHome() {
#if USE_LIMIT_SWITCH
    stop();
    homed_ = false;
    homeDoneFlag_ = false;
    homeError_ = 0;
    homeStartedMs_ = millis();
    mode_ = MODE_HOMING;
    settleCount_ = 0;
    arrivedFlag_ = false;
#else
    moveTo(0);
#endif
  }

  void startManualCalibration() {
    stop();
    homed_ = false;
    homeError_ = 0;
    switchLatched_ = false;
    switchPressCount_ = switchReleaseCount_ = 0;
  }

  void update() {
    unsigned long now = millis();
    if ((unsigned long)(now - lastPidMs_) < PID_INTERVAL_MS) return;
    lastPidMs_ = now;

#if USE_LIMIT_SWITCH
    if (!isHoming()) {
      if (isLimitTriggered()) {
        switchReleaseCount_ = 0;
        bool leftPID = mode_ == MODE_PID && (targetTicks_ - getTicks()) * LEFT_LIMIT_DIRECTION > 0;
        bool leftJog = mode_ == MODE_JOG && jogTargetPwm_ * LEFT_LIMIT_DIRECTION > 0;
        if (leftPID || leftJog) {
          stop();
          if (leftPID) homeError_ = 2;
        }
        if (switchPressCount_ < HOME_DEBOUNCE_CHECKS) ++switchPressCount_;
        if (switchPressCount_ >= HOME_DEBOUNCE_CHECKS && !switchLatched_) {
          bool interruptedPID = mode_ == MODE_PID;
          stop();
          zeroTicks();
          homed_ = true;
          switchLatched_ = true;
          switchZeroFlag_ = true;
          if (interruptedPID) homeError_ = 2;
        }
      } else {
        switchPressCount_ = 0;
        if (switchReleaseCount_ < HOME_DEBOUNCE_CHECKS) ++switchReleaseCount_;
        if (switchReleaseCount_ >= HOME_DEBOUNCE_CHECKS) switchLatched_ = false;
      }
    }
#endif

    if (homePositioning_ && (unsigned long)(now - homeStartedMs_) >= HOME_TIMEOUT_MS) {
      stop();
      homeError_ = 3;
      return;
    }

    if (mode_ == MODE_IDLE) {
      if (currentPwm_ != 0) {
        currentPwm_ = 0;
        driveRawPWM(0);
      }
      return;
    }

    if (mode_ == MODE_HOMING) {
#if USE_LIMIT_SWITCH
      if (isLimitTriggered()) {
        currentPwm_ = 0;
        driveRawPWM(0);
        if (++settleCount_ >= HOME_DEBOUNCE_CHECKS) {
          stop();
          zeroTicks();
          homed_ = true;
          switchLatched_ = true;
          switchPressCount_ = HOME_DEBOUNCE_CHECKS;
          switchReleaseCount_ = 0;
          zeroFoundFlag_ = true;
          if (homePosition_ != 0) {
            moveTo(homePosition_);
            homePositioning_ = true;
            homeStartedMs_ = now;
          } else {
            homeDoneFlag_ = true;
          }
        }
        return;
      }
      settleCount_ = 0;
      if ((unsigned long)(now - homeStartedMs_) >= HOME_TIMEOUT_MS) {
        stop();
        homeError_ = 1;
        return;
      }
      rampPwmToward(HOME_SEEK_DIRECTION * homePwm_);
#else
      mode_ = MODE_IDLE;
#endif
      return;
    }

    if (mode_ == MODE_JOG) {
      rampPwmToward(jogTargetPwm_);
      return;
    }

    // MODE_PID
    long pos = getTicks();
    long error = targetTicks_ - pos;

    if (labs(error) <= tolTicks_) {
      currentPwm_ = 0;
      driveRawPWM(0);
      integral_ = 0.0f;
      settleCount_++;
      if (settleCount_ >= 3) {
        mode_ = MODE_IDLE;
        if (homePositioning_) {
          homePositioning_ = false;
          homeDoneFlag_ = true;
        } else {
          arrivedFlag_ = true;
        }
      }
      lastPos_ = pos;
      return;
    }

    settleCount_ = 0;
    const float dtSec = (float)PID_INTERVAL_MS / 1000.0f;
    float pTerm = kp_ * (float)error;
    // Derivative on measurement avoids output spikes on new XGO target steps
    float dTerm = -kd_ * (((float)(pos - lastPos_)) / dtSec);

    integral_ += ki_ * (float)error * dtSec;
    if (integral_ > (float)maxPwm_) integral_ = (float)maxPwm_;
    if (integral_ < -(float)maxPwm_) integral_ = -(float)maxPwm_;

    float rawOut = pTerm + integral_ + dTerm;
    int sign = (rawOut >= 0.0f) ? 1 : -1;
    if (fabsf(rawOut) < 1.0f) {
      sign = (error >= 0) ? 1 : -1;
    }

    int mag = (int)(fabsf(rawOut) + 0.5f);
    if (mag < minPwm_) mag = minPwm_;
    if (mag > maxPwm_) mag = maxPwm_;

    rampPwmToward(sign * mag);
    lastPos_ = pos;
  }

  bool isMoving() const { return mode_ != MODE_IDLE; }
  bool isHoming() const { return mode_ == MODE_HOMING || homePositioning_; }
  bool consumeZeroFoundFlag() { bool flag = zeroFoundFlag_; zeroFoundFlag_ = false; return flag; }
  bool consumeSwitchZeroFlag() { bool flag = switchZeroFlag_; switchZeroFlag_ = false; return flag; }
  bool isHomed() const { return homed_; }
  bool consumeHomeDoneFlag() { bool flag = homeDoneFlag_; homeDoneFlag_ = false; return flag; }
  uint8_t consumeHomeError() { uint8_t error = homeError_; homeError_ = 0; return error; }

  bool consumeArrivedFlag() {
    if (!arrivedFlag_) return false;
    arrivedFlag_ = false;
    return true;
  }

 private:
  void rampPwmToward(int targetPwm) {
    if ((currentPwm_ > 0 && targetPwm < 0) || (currentPwm_ < 0 && targetPwm > 0)) {
      // Decelerate to 0 before reversing H-bridge polarity
      targetPwm = 0;
    }
    int diff = targetPwm - currentPwm_;
    if (diff > rampStep_) {
      currentPwm_ += rampStep_;
    } else if (diff < -rampStep_) {
      currentPwm_ -= rampStep_;
    } else {
      currentPwm_ = targetPwm;
    }
    driveRawPWM(currentPwm_);
  }

  void driveRawPWM(int pwm) {
#if USE_LIMIT_SWITCH
    if (isLimitTriggered() && (mode_ == MODE_HOMING || pwm * LEFT_LIMIT_DIRECTION > 0)) pwm = 0;
#endif
    if (pwm == 0) {
      analogWrite(PIN_L298_ENA, 0);
      digitalWrite(PIN_L298_IN1, LOW);
      digitalWrite(PIN_L298_IN2, LOW);
      return;
    }
#if INVERT_MOTOR
    pwm = -pwm;
#endif
    int mag = abs(pwm);
    if (mag > 255) mag = 255;
    if (pwm > 0) {
      digitalWrite(PIN_L298_IN1, HIGH);
      digitalWrite(PIN_L298_IN2, LOW);
    } else {
      digitalWrite(PIN_L298_IN1, LOW);
      digitalWrite(PIN_L298_IN2, HIGH);
    }
    analogWrite(PIN_L298_ENA, mag);
  }

  Mode mode_ = MODE_IDLE;
  long targetTicks_ = 0;
  long lastPos_ = 0;
  int currentPwm_ = 0;
  int jogTargetPwm_ = 0;

  float kp_ = DEFAULT_KP;
  float ki_ = DEFAULT_KI;
  float kd_ = DEFAULT_KD;
  float integral_ = 0.0f;

  int minPwm_ = DEFAULT_BELT_MIN_PWM;
  int maxPwm_ = DEFAULT_BELT_MAX_PWM;
  int tolTicks_ = DEFAULT_BELT_TOL_TICKS;
  int homePwm_ = HOME_SEEK_PWM;
  int rampStep_ = DEFAULT_BELT_RAMP_STEP;

  uint8_t settleCount_ = 0;
  unsigned long lastPidMs_ = 0;
  bool arrivedFlag_ = false;
  bool homed_ = false;
  bool homeDoneFlag_ = false;
  uint8_t homeError_ = 0;
  unsigned long homeStartedMs_ = 0;
  long homePosition_ = 0;
  bool homePositioning_ = false;
  bool zeroFoundFlag_ = false;
  bool switchZeroFlag_ = false;
  bool switchLatched_ = false;
  uint8_t switchPressCount_ = 0;
  uint8_t switchReleaseCount_ = 0;
};

#endif  // ROBOTIC_ARM_BELT_CONTROLLER_H
