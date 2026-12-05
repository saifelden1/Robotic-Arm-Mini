/**
 * RoboticArmController.ino
 *
 * Firmware for 4-DOF Acrylic Robotic Arm (4x MG90S) + Belt Linear Rail
 * (DC motor via L298N + Hall quadrature encoder on D2/D3).
 *
 * Implements the 115200-baud ASCII Serial protocol for gui/arm_gui.py.
 */

#include <ctype.h>
#include <stdlib.h>
#include <string.h>

#include "config.h"
#include "arm_servos.h"
#include "belt_controller.h"
#include "saved_config.h"

ArmServos arm;
BeltController belt;

static const uint8_t RX_BUF_SIZE = 72;
char rxBuf[RX_BUF_SIZE];
uint8_t rxLen = 0;
bool rxOverflow = false;
unsigned long lastTelemetryMs = 0;

void sendStatus() {
  Serial.print(F("POS X:"));
  Serial.print(belt.getTicks());
  Serial.print(F(" S:"));
  Serial.print(arm.getAngle(0));
  Serial.print(',');
  Serial.print(arm.getAngle(1));
  Serial.print(',');
  Serial.print(arm.getAngle(2));
  Serial.print(',');
  Serial.print(arm.getAngle(3));
  Serial.print(F(" LIM:"));
  Serial.print(belt.isLimitTriggered() ? 1 : 0);
  Serial.print(F(" HOMED:"));
  Serial.println(belt.isHomed() ? 1 : 0);
}

void toUpperAscii(char* s) {
  for (; *s; ++s) {
    *s = (char)toupper((unsigned char)*s);
  }
}

bool readInteger(int& value) {
  char* token = strtok(NULL, " \t");
  if (!token) return false;
  char* end;
  long parsed = strtol(token, &end, 10);
  if (*end || parsed < -32768L || parsed > 32767L) return false;
  value = (int)parsed;
  return true;
}

void handleCommand(char* line) {
  char* op = strtok(line, " \t\r\n");
  if (!op) return;
  toUpperAscii(op);

  if (strcmp(op, "PING") == 0) {
    Serial.println(F("PONG"));
    return;
  }

  if (strcmp(op, "STOP") == 0) {
    bool wasHoming = belt.isHoming();
    belt.stop();
    arm.stop();
    Serial.println(F("OK STOPPED"));
    if (wasHoming) Serial.println(F("ERR HOME_CANCELLED"));
    sendStatus();
    return;
  }

  if (strcmp(op, "STATUS") == 0) {
    sendStatus();
    return;
  }

  if (strcmp(op, "XHOME") == 0) {
    belt.startHome();
    Serial.println(F("OK HOMING_X"));
    return;
  }
  if (strcmp(op, "XMANUAL") == 0) {
    belt.startManualCalibration();
    arm.stop();
    Serial.println(F("OK XMANUAL"));
    Serial.println(F("OK READY"));
    sendStatus();
    return;
  }
  if (belt.isHoming()) {
    Serial.println(F("ERR HOMING_IN_PROGRESS"));
    return;
  }

  if (strcmp(op, "XHOMEPWM") == 0) {
    int pwm;
    if (!readInteger(pwm) || pwm < 1 || pwm > 255) {
      Serial.println(F("ERR BAD_HOME_PWM")); return;
    }
    belt.setHomePwm(pwm);
    Serial.println(F("OK XHOMEPWM"));
    return;
  }

  if (strcmp(op, "XHOMESET") == 0) {
    char* token = strtok(NULL, " \t");
    char* end = NULL;
    long ticks = token ? strtol(token, &end, 10) : 1;
    if (!token || *end || ticks > 0) { Serial.println(F("ERR BAD_XHOME")); return; }
    belt.setHomePosition(ticks);
    Serial.println(F("OK XHOMESET"));
    return;
  }

  if (strcmp(op, "CALIB") == 0) {
    int enabled;
    if (!readInteger(enabled) || (enabled != 0 && enabled != 1)) {
      Serial.println(F("ERR BAD_CALIB")); return;
    }
    belt.stop(); arm.stop();
    arm.setCalibrating(enabled == 1);
    Serial.print(F("OK CALIB ")); Serial.println(enabled);
    return;
  }

  if (strcmp(op, "LIMITS") == 0) {
    int idx, lo, hi;
    if (!readInteger(idx) || !readInteger(lo) || !readInteger(hi) ||
        idx < 0 || idx >= SERVO_COUNT || !arm.setLimits(idx, lo, hi)) {
      Serial.println(F("ERR BAD_LIMITS")); return;
    }
    arm.stop();
    Serial.println(F("OK LIMITS")); return;
  }

  if (strcmp(op, "SETHOME") == 0) {
    int angles[4];
    for (uint8_t i = 0; i < 4; ++i) {
      if (!readInteger(angles[i])) {
        Serial.println(F("ERR BAD_HOME")); return;
      }
    }
    if (!arm.setHome(angles)) { Serial.println(F("ERR HOME_LIMITS")); return; }
    Serial.println(F("OK SETHOME")); return;
  }

  if (strcmp(op, "SAVECFG") == 0) {
    if (belt.isMoving() || arm.isMoving()) {
      Serial.println(F("ERR BUSY")); return;
    }
    Serial.println(saveConfig(arm, belt) ? F("OK SAVECFG") : F("ERR SAVE_CONFIG"));
    return;
  }

  if (strcmp(op, "RESETCFG") == 0) {
    belt.stop(); arm.stop(); arm.setCalibrating(false);
    int home[4];
    for (uint8_t i = 0; i < 4; ++i) {
      arm.setLimits(i, SERVO_MIN[i], SERVO_MAX[i]); home[i] = SERVO_HOME[i];
    }
    arm.setHome(home); arm.setSmoothMsPerDeg(DEFAULT_SERVO_MS_PER_DEG);
    belt.setPID(DEFAULT_KP, DEFAULT_KI, DEFAULT_KD);
    belt.setMotionConfig(DEFAULT_BELT_MIN_PWM, DEFAULT_BELT_MAX_PWM,
                         DEFAULT_BELT_TOL_TICKS, DEFAULT_BELT_RAMP_STEP);
    belt.setHomePosition(0);
    belt.setHomePwm(HOME_SEEK_PWM);
    Serial.println(saveConfig(arm, belt) ? F("OK RESETCFG") : F("ERR SAVE_CONFIG"));
    return;
  }

  if (strcmp(op, "S") == 0) {
    char* a0 = strtok(NULL, " \t");
    char* a1 = strtok(NULL, " \t");
    char* a2 = strtok(NULL, " \t");
    char* a3 = strtok(NULL, " \t");
    if (!a0 || !a1 || !a2 || !a3) {
      Serial.println(F("ERR BAD_SERVO_ARGS"));
      return;
    }
    arm.setTargets(atoi(a0), atoi(a1), atoi(a2), atoi(a3));
    Serial.println(F("OK SERVOS"));
    return;
  }

  if (strcmp(op, "J") == 0) {
    char* a0 = strtok(NULL, " \t");
    char* a1 = strtok(NULL, " \t");
    if (!a0 || !a1) {
      Serial.println(F("ERR BAD_J_ARGS"));
      return;
    }
    int idx = atoi(a0);
    int deg = atoi(a1);
    if (idx < 0 || idx >= SERVO_COUNT) {
      Serial.println(F("ERR SERVO_INDEX"));
      return;
    }
    arm.setSingleTarget((uint8_t)idx, deg);
    Serial.print(F("OK J "));
    Serial.print(idx);
    Serial.print(' ');
    Serial.println(arm.clampAngle((uint8_t)idx, deg));
    return;
  }

  if (strcmp(op, "JOG") == 0) {
    char* a0 = strtok(NULL, " \t");
    if (!a0) {
      Serial.println(F("ERR BAD_PWM"));
      return;
    }
    int pwm = atoi(a0);
    belt.jog(pwm);
    Serial.print(F("OK JOG "));
    Serial.println(pwm);
    if (pwm == 0) sendStatus();
    return;
  }

  if (strcmp(op, "XGO") == 0) {
    char* a0 = strtok(NULL, " \t");
    if (!a0) {
      Serial.println(F("ERR BAD_XGO"));
      return;
    }
    long target = atol(a0);
    belt.moveTo(target);
    Serial.print(F("OK XGO "));
    Serial.println(target);
    return;
  }

  if (strcmp(op, "XSTEP") == 0) {
    char* a0 = strtok(NULL, " \t");
    if (!a0) {
      Serial.println(F("ERR BAD_XSTEP"));
      return;
    }
    long delta = atol(a0);
    belt.moveRelative(delta);
    Serial.print(F("OK XSTEP "));
    Serial.println(delta);
    return;
  }

  if (strcmp(op, "XZERO") == 0) {
    belt.stop();
    belt.zeroTicks();
    Serial.println(F("OK XZERO"));
    sendStatus();
    return;
  }

  if (strcmp(op, "HOME") == 0) {
    belt.startHome();
    arm.moveHome();
    Serial.println(F("OK HOMING_X"));
    return;
  }

  if (strcmp(op, "PID") == 0) {
    char* a0 = strtok(NULL, " \t");
    char* a1 = strtok(NULL, " \t");
    char* a2 = strtok(NULL, " \t");
    if (!a0 || !a1 || !a2) {
      Serial.println(F("ERR BAD_PID"));
      return;
    }
    float kp = (float)atof(a0);
    float ki = (float)atof(a1);
    float kd = (float)atof(a2);
    belt.setPID(kp, ki, kd);
    Serial.print(F("OK PID "));
    Serial.print(kp, 3);
    Serial.print(' ');
    Serial.print(ki, 3);
    Serial.print(' ');
    Serial.println(kd, 3);
    return;
  }

  if (strcmp(op, "BELTCFG") == 0) {
    char* a0 = strtok(NULL, " \t");
    char* a1 = strtok(NULL, " \t");
    char* a2 = strtok(NULL, " \t");
    char* a3 = strtok(NULL, " \t");
    if (!a0 || !a1 || !a2 || !a3) {
      Serial.println(F("ERR BAD_BELTCFG"));
      return;
    }
    int minPwm = atoi(a0);
    int maxPwm = atoi(a1);
    int tol = atoi(a2);
    int ramp = atoi(a3);
    belt.setMotionConfig(minPwm, maxPwm, tol, ramp);
    Serial.print(F("OK BELTCFG "));
    Serial.print(minPwm);
    Serial.print(' ');
    Serial.print(maxPwm);
    Serial.print(' ');
    Serial.print(tol);
    Serial.print(' ');
    Serial.println(ramp);
    return;
  }

  if (strcmp(op, "SMOOTH") == 0) {
    char* a0 = strtok(NULL, " \t");
    if (!a0) {
      Serial.println(F("ERR BAD_SMOOTH"));
      return;
    }
    arm.setSmoothMsPerDeg(atoi(a0));
    Serial.print(F("OK SMOOTH "));
    Serial.println(arm.getSmoothMsPerDeg());
    return;
  }

  Serial.print(F("ERR UNKNOWN_CMD "));
  Serial.println(op);
}

void pollSerial() {
  while (Serial.available() > 0) {
    char ch = (char)Serial.read();
    if (ch == '\r') continue;
    if (ch == '\n') {
      if (rxOverflow) {
        rxOverflow = false; rxLen = 0;
        Serial.println(F("ERR LINE_TOO_LONG")); continue;
      }
      rxBuf[rxLen] = '\0';
      if (rxLen > 0) {
        handleCommand(rxBuf);
      }
      rxLen = 0;
    } else if (rxOverflow) {
      continue;
    } else if (rxLen < RX_BUF_SIZE - 1) {
      rxBuf[rxLen++] = ch;
    } else {
      // Ignore the rest of this line, never execute a truncated suffix.
      rxOverflow = true;
    }
  }
}

void setup() {
  Serial.begin(SERIAL_BAUD);
  bool restored = loadConfig(arm, belt);
  loadXHome(belt);
  loadHomePwm(belt);
  belt.begin();
  arm.begin();
  Serial.println(restored ? F("OK CONFIG_LOADED") : F("OK CONFIG_DEFAULTS"));
  // Stay idle until the GUI connects and explicitly requests XHOME.
  Serial.println(F("OK READY"));
  sendStatus();
}

void loop() {
  pollSerial();
  belt.update();
  arm.update();

  if (belt.consumeSwitchZeroFlag()) {
    Serial.println(F("OK XLIMIT_ZERO"));
    sendStatus();
  }

  if (belt.consumeZeroFoundFlag()) {
    Serial.print(F("OK XZERO_FOUND "));
    Serial.println(belt.getHomePosition());
    sendStatus();
  }

  if (belt.consumeHomeDoneFlag()) {
    Serial.println(F("OK XHOMED"));
    Serial.println(F("OK READY"));
    sendStatus();
  }
  uint8_t homeError = belt.consumeHomeError();
  if (homeError) {
    if (homeError == 1) Serial.println(F("ERR HOME_TIMEOUT"));
    else if (homeError == 3) Serial.println(F("ERR HOME_POSITION_TIMEOUT"));
    else Serial.println(F("ERR LEFT_LIMIT"));
    sendStatus();
  }

  if (belt.consumeArrivedFlag()) {
    Serial.print(F("OK ARRIVED "));
    Serial.println(belt.getTicks());
    sendStatus();
  }

  if (arm.consumeDoneFlag()) {
    Serial.println(F("OK SERVOS_DONE"));
    sendStatus();
  }

  unsigned long now = millis();
  if ((belt.isMoving() || arm.isMoving()) &&
      (unsigned long)(now - lastTelemetryMs) >= TELEMETRY_INTERVAL_MS) {
    lastTelemetryMs = now;
    sendStatus();
  }
}
