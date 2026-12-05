#ifndef ROBOTIC_ARM_SAVED_CONFIG_H
#define ROBOTIC_ARM_SAVED_CONFIG_H

#include <EEPROM.h>
#include "arm_servos.h"
#include "belt_controller.h"

// Versioned, checksummed record. No encoder position is persisted: it is relative.
struct SavedConfig {
  uint16_t version;
  int16_t minimum[4], maximum[4], home[4];
  int16_t smooth, minPwm, maxPwm, tolerance, ramp;
  float kp, ki, kd;
  uint16_t checksum;
};

inline uint16_t configChecksum(const SavedConfig& cfg) {
  const uint8_t* bytes = reinterpret_cast<const uint8_t*>(&cfg);
  uint16_t crc = 0xffff;
  for (size_t i = 0; i < offsetof(SavedConfig, checksum); ++i) {
    crc ^= bytes[i];
    for (uint8_t bit = 0; bit < 8; ++bit)
      crc = (crc >> 1) ^ ((crc & 1) ? 0xa001 : 0);
  }
  return crc;
}

inline bool validConfig(const SavedConfig& cfg) {
  if (cfg.version != 1 || cfg.checksum != configChecksum(cfg)) return false;
  for (uint8_t i = 0; i < 4; ++i) {
    if (cfg.minimum[i] < 0 || cfg.maximum[i] > 180 ||
        cfg.minimum[i] > cfg.maximum[i] || cfg.home[i] < cfg.minimum[i] ||
        cfg.home[i] > cfg.maximum[i]) return false;
  }
  return cfg.smooth >= 1 && cfg.smooth <= 60 && cfg.minPwm >= 0 &&
      cfg.minPwm <= 200 && cfg.maxPwm >= 60 && cfg.maxPwm <= 255 &&
      cfg.minPwm <= cfg.maxPwm && cfg.tolerance >= 1 &&
      cfg.ramp >= 2 && cfg.ramp <= 100 &&
      isfinite(cfg.kp) && isfinite(cfg.ki) && isfinite(cfg.kd) &&
      cfg.kp >= 0 && cfg.ki >= 0 && cfg.kd >= 0;
}

// Separate record preserves the existing servo/limits EEPROM format.
struct SavedXHome { uint32_t magic; int32_t ticks; uint32_t checksum; };
static const int X_HOME_ADDRESS = 256;
static const uint32_t X_HOME_MAGIC = 0x58484f4dUL;
inline bool validXHome(const SavedXHome& cfg) {
  return cfg.magic == X_HOME_MAGIC && cfg.ticks <= 0 &&
      cfg.checksum == (cfg.magic ^ (uint32_t)cfg.ticks ^ 0xa5c35a3cUL);
}
inline bool saveXHome(const BeltController& belt) {
  SavedXHome cfg = {X_HOME_MAGIC, (int32_t)belt.getHomePosition(), 0};
  cfg.checksum = cfg.magic ^ (uint32_t)cfg.ticks ^ 0xa5c35a3cUL;
  if (!validXHome(cfg)) return false;
  const uint8_t* bytes = reinterpret_cast<const uint8_t*>(&cfg);
  EEPROM.update(X_HOME_ADDRESS, 0);
  for (size_t i = 1; i < sizeof(cfg); ++i) EEPROM.update(X_HOME_ADDRESS + i, bytes[i]);
  EEPROM.update(X_HOME_ADDRESS, bytes[0]);
  SavedXHome stored; EEPROM.get(X_HOME_ADDRESS, stored);
  return validXHome(stored);
}
inline void loadXHome(BeltController& belt) {
  SavedXHome cfg; EEPROM.get(X_HOME_ADDRESS, cfg);
  belt.setHomePosition(validXHome(cfg) ? cfg.ticks : 0);
}

// Separate slot keeps existing servo and X Home records compatible.
struct SavedHomePwm { uint16_t magic, pwm, checksum; };
inline bool validHomePwm(const SavedHomePwm& cfg) {
  return cfg.magic == 0x4850 && cfg.pwm >= 1 && cfg.pwm <= 255 &&
      cfg.checksum == (uint16_t)(cfg.magic ^ cfg.pwm ^ 0xa53c);
}
inline bool saveHomePwm(const BeltController& belt) {
  SavedHomePwm cfg = {0x4850, (uint16_t)belt.getHomePwm(), 0};
  cfg.checksum = cfg.magic ^ cfg.pwm ^ 0xa53c;
  const uint8_t* bytes = reinterpret_cast<const uint8_t*>(&cfg);
  EEPROM.update(280, 0);
  for (size_t i = 1; i < sizeof(cfg); ++i) EEPROM.update(280 + i, bytes[i]);
  EEPROM.update(280, bytes[0]);
  SavedHomePwm stored; EEPROM.get(280, stored);
  return validHomePwm(stored);
}
inline void loadHomePwm(BeltController& belt) {
  SavedHomePwm cfg; EEPROM.get(280, cfg);
  belt.setHomePwm(validHomePwm(cfg) ? cfg.pwm : HOME_SEEK_PWM);
}

inline bool saveConfig(const ArmServos& arm, const BeltController& belt) {
  SavedConfig cfg = {};
  cfg.version = 1;
  for (uint8_t i = 0; i < 4; ++i) {
    cfg.minimum[i] = arm.getMin(i);
    cfg.maximum[i] = arm.getMax(i);
    cfg.home[i] = arm.getHome(i);
  }
  cfg.smooth = arm.getSmoothMsPerDeg();
  cfg.minPwm = belt.getMinPwm(); cfg.maxPwm = belt.getMaxPwm();
  cfg.tolerance = belt.getTolerance(); cfg.ramp = belt.getRampStep();
  cfg.kp = belt.getKp(); cfg.ki = belt.getKi(); cfg.kd = belt.getKd();
  cfg.checksum = configChecksum(cfg);
  if (!validConfig(cfg) || arm.isCalibrating()) return false;
  // EEPROM.put only writes changed bytes. Invalidate first for interrupted saves.
  EEPROM.update(0, 0);
  EEPROM.update(1, 0);
  const uint8_t* bytes = reinterpret_cast<const uint8_t*>(&cfg);
  for (size_t i = 2; i < sizeof(cfg); ++i) EEPROM.update(i, bytes[i]);
  EEPROM.update(1, bytes[1]);
  EEPROM.update(0, bytes[0]);
  SavedConfig stored;
  EEPROM.get(0, stored);
  return validConfig(stored) && saveXHome(belt) && saveHomePwm(belt);
}

inline bool loadConfig(ArmServos& arm, BeltController& belt) {
  SavedConfig cfg;
  EEPROM.get(0, cfg);
  if (!validConfig(cfg)) return false;
  int home[4];
  for (uint8_t i = 0; i < 4; ++i) {
    arm.setLimits(i, cfg.minimum[i], cfg.maximum[i]);
    home[i] = cfg.home[i];
  }
  arm.setHome(home);
  arm.setSmoothMsPerDeg(cfg.smooth);
  belt.setPID(cfg.kp, cfg.ki, cfg.kd);
  belt.setMotionConfig(cfg.minPwm, cfg.maxPwm, cfg.tolerance, cfg.ramp);
  return true;
}

#endif
