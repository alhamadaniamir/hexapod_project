#pragma once

#include <math.h>
#include <stdint.h>

#include "Config.h"
#include "PwmMath.h"

#ifdef ARDUINO
#include <Adafruit_PWMServoDriver.h>
#endif

namespace hexapod {

// Minimal hardware interface for a 16-channel PCA9685 PWM driver.
class IPwmDriver {
 public:
  virtual ~IPwmDriver() = default;
  virtual bool begin() = 0;
  virtual void setOscillatorFrequency(uint32_t freqHz) = 0;
  virtual void setPWMFreq(float freqHz) = 0;
  virtual uint8_t readPrescale() = 0;
  virtual uint8_t setPWM(uint8_t channel, uint16_t onTick,
                         uint16_t offTick) = 0;
  virtual void sleep() = 0;
  virtual void wakeup() = 0;
};

#ifdef ARDUINO
class AdafruitPca9685Adapter : public IPwmDriver {
 public:
  explicit AdafruitPca9685Adapter(Adafruit_PWMServoDriver& driver)
      : driver_(driver) {}

  bool begin() override { return driver_.begin(); }
  void setOscillatorFrequency(uint32_t freqHz) override {
    driver_.setOscillatorFrequency(freqHz);
  }
  void setPWMFreq(float freqHz) override { driver_.setPWMFreq(freqHz); }
  uint8_t readPrescale() override { return driver_.readPrescale(); }
  uint8_t setPWM(uint8_t channel, uint16_t onTick, uint16_t offTick) override {
    return driver_.setPWM(channel, onTick, offTick);
  }
  void sleep() override { driver_.sleep(); }
  void wakeup() override { driver_.wakeup(); }

 private:
  Adafruit_PWMServoDriver& driver_;
};
#endif

using OutputEnableCallback = void (*)(bool enabled);

struct DriverHealth {
  bool ready = false;
  uint8_t prescale = 0;
  float usPerTick = 0.0f;
};

class ServoController {
 public:
  static constexpr uint8_t MAX_DRIVERS = 2;

  ServoController(const ServoConfig (&configs)[TOTAL_SERVOS],
                  IPwmDriver* driver0, IPwmDriver* driver1 = nullptr,
                  OutputEnableCallback oeCallback = nullptr)
      : configs_(configs), oeCallback_(oeCallback) {
    drivers_[0] = driver0;
    drivers_[1] = driver1;
    for (uint8_t i = 0; i < TOTAL_SERVOS; ++i) {
      float neutral = clampServoDeg(configs_[i].neutralDeg, configs_[i]);
      currentDeg_[i] = neutral;
      targetDeg_[i] = neutral;
      lastPulseTicks_[i] = 0;
      hasWritten_[i] = false;
    }
  }

  // Initializes required PCA9685 driver(s), sets calibrated oscillator & 50 Hz
  // PWM frequency, and caches usPerTick once (avoiding repeated I2C reads).
  bool begin(bool enableSecondDriver, uint32_t oscFreqHz, float pwmFreqHz) {
    initialized_ = false;
    emergencyStopped_ = false;
    secondDriverEnabled_ = enableSecondDriver;
    setOutputEnabled(false);

    if (!initDriver(0, oscFreqHz, pwmFreqHz)) {
      return false;
    }

    if (secondDriverEnabled_) {
      if (!initDriver(1, oscFreqHz, pwmFreqHz)) {
        // Put driver 0 safely back to sleep if driver 1 failed
        if (drivers_[0] != nullptr) {
          drivers_[0]->sleep();
        }
        health_[0].ready = false;
        return false;
      }
    } else {
      health_[1] = DriverHealth{};
    }

    initialized_ = true;
    forceRewrite_ = true;
    setAllNeutral();
    for (uint8_t i = 0; i < TOTAL_SERVOS; ++i) {
      currentDeg_[i] = targetDeg_[i];
    }

    // Write initial neutral pulses before enabling hardware OE pin
    writeAllActiveServos();
    setOutputEnabled(true);
    return true;
  }

  bool isInitialized() const { return initialized_; }
  bool isEmergencyStopped() const { return emergencyStopped_; }
  bool isSecondDriverEnabled() const { return secondDriverEnabled_; }

  bool isServoActive(uint8_t idx) const {
    if (idx >= TOTAL_SERVOS) return false;
    uint8_t d = configs_[idx].driverIndex;
    if (d >= MAX_DRIVERS) return false;
    if (d == 1 && !secondDriverEnabled_) return false;
    return health_[d].ready && drivers_[d] != nullptr;
  }

  uint8_t activeServoCount() const {
    uint8_t count = 0;
    for (uint8_t i = 0; i < TOTAL_SERVOS; ++i) {
      if (isServoActive(i)) {
        ++count;
      }
    }
    return count;
  }

  DriverHealth driverHealth(uint8_t driverIndex) const {
    if (driverIndex >= MAX_DRIVERS) return DriverHealth{};
    return health_[driverIndex];
  }

  void setMaxSlewDegPerSec(float degPerSec) {
    if (degPerSec > 0.0f) {
      maxSlewDegPerSec_ = degPerSec;
    }
  }

  float maxSlewDegPerSec() const { return maxSlewDegPerSec_; }

  // Command a single servo using kinematic joint angle (0 deg = neutral).
  bool setTargetJointDeg(uint8_t idx, float jointDeg) {
    if (idx >= TOTAL_SERVOS) return false;
    targetDeg_[idx] = jointDegToServoDeg(jointDeg, configs_[idx]);
    return true;
  }

  // Command a single servo directly in physical servo degrees (clamped).
  bool setTargetServoDeg(uint8_t idx, float servoDeg) {
    if (idx >= TOTAL_SERVOS) return false;
    targetDeg_[idx] = clampServoDeg(servoDeg, configs_[idx]);
    return true;
  }

  void setAllTargetsServoDeg(float servoDeg) {
    for (uint8_t i = 0; i < TOTAL_SERVOS; ++i) {
      if (isServoActive(i)) {
        targetDeg_[i] = clampServoDeg(servoDeg, configs_[i]);
      }
    }
  }

  void setAllNeutral() {
    for (uint8_t i = 0; i < TOTAL_SERVOS; ++i) {
      targetDeg_[i] = clampServoDeg(configs_[i].neutralDeg, configs_[i]);
    }
  }

  float currentServoDeg(uint8_t idx) const {
    return idx < TOTAL_SERVOS ? currentDeg_[idx] : 0.0f;
  }

  float targetServoDeg(uint8_t idx) const {
    return idx < TOTAL_SERVOS ? targetDeg_[idx] : 0.0f;
  }

  bool allTargetsReached(float toleranceDeg = 0.5f) const {
    for (uint8_t i = 0; i < TOTAL_SERVOS; ++i) {
      if (!isServoActive(i)) continue;
      if (fabsf(targetDeg_[i] - currentDeg_[i]) > toleranceDeg) {
        return false;
      }
    }
    return true;
  }

  // Non-blocking periodic update: smoothly ramps toward targets and writes
  // staggered PWM ticks directly via setPWM() without redundant I2C reads.
  void update(float dtSec) {
    if (!initialized_ || emergencyStopped_ || dtSec <= 0.0f) {
      return;
    }

    float maxStep = maxSlewDegPerSec_ * dtSec;
    for (uint8_t i = 0; i < TOTAL_SERVOS; ++i) {
      if (!isServoActive(i)) continue;
      currentDeg_[i] = slewToward(currentDeg_[i], targetDeg_[i], maxStep);
    }

    writeAllActiveServos();
  }

  // Immediately cuts torque: disables OE pin, forces all channels full-off,
  // and puts PCA9685 driver(s) into sleep mode.
  void emergencyStop() {
    emergencyStopped_ = true;
    setOutputEnabled(false);

    for (uint8_t d = 0; d < MAX_DRIVERS; ++d) {
      if (!health_[d].ready || drivers_[d] == nullptr) continue;
      for (uint8_t ch = 0; ch < 16; ++ch) {
        drivers_[d]->setPWM(ch, 0U, PCA9685_FULL_OFF);
      }
      drivers_[d]->sleep();
    }

    for (uint8_t i = 0; i < TOTAL_SERVOS; ++i) {
      hasWritten_[i] = false;
    }
  }

  // Safely wakes drivers and holds the last known pose (cancelling stale
  // targets so the robot will not lurch on resume).
  bool resume() {
    if (!initialized_) return false;
    if (!emergencyStopped_) return true;

    for (uint8_t d = 0; d < MAX_DRIVERS; ++d) {
      if (!health_[d].ready || drivers_[d] == nullptr) continue;
      drivers_[d]->wakeup();
    }

    for (uint8_t i = 0; i < TOTAL_SERVOS; ++i) {
      targetDeg_[i] = currentDeg_[i];
      hasWritten_[i] = false;
    }

    emergencyStopped_ = false;
    forceRewrite_ = true;
    writeAllActiveServos();
    setOutputEnabled(true);
    return true;
  }

 private:
  bool initDriver(uint8_t d, uint32_t oscFreqHz, float pwmFreqHz) {
    health_[d] = DriverHealth{};
    if (drivers_[d] == nullptr) {
      return false;
    }
    if (!drivers_[d]->begin()) {
      return false;
    }

    // Must set calibrated oscillator AFTER begin() and BEFORE setPWMFreq().
    drivers_[d]->setOscillatorFrequency(oscFreqHz);
    drivers_[d]->setPWMFreq(pwmFreqHz);

    // Read prescaler ONCE and cache usPerTick for all future channel updates.
    uint8_t prescale = drivers_[d]->readPrescale();
    if (prescale < PCA9685_PRESCALE_MIN_VAL) {
      return false;
    }

    health_[d].ready = true;
    health_[d].prescale = prescale;
    health_[d].usPerTick = computeUsPerTick(oscFreqHz, prescale);
    return true;
  }

  void writeAllActiveServos() {
    for (uint8_t i = 0; i < TOTAL_SERVOS; ++i) {
      if (!isServoActive(i)) continue;
      const ServoConfig& cfg = configs_[i];
      const uint8_t d = cfg.driverIndex;
      const float pulseUs = servoDegToMicroseconds(currentDeg_[i], cfg);
      const uint16_t pulseTicks =
          microsecondsToTicks(pulseUs, health_[d].usPerTick);

      if (!forceRewrite_ && hasWritten_[i] &&
          pulseTicks == lastPulseTicks_[i]) {
        continue;
      }

      uint16_t onTick = 0;
      uint16_t offTick = 0;
      computeStaggeredOnOff(cfg.channel, pulseTicks, PWM_STAGGER_TICKS, onTick,
                            offTick);
      drivers_[d]->setPWM(cfg.channel, onTick, offTick);
      lastPulseTicks_[i] = pulseTicks;
      hasWritten_[i] = true;
    }
    forceRewrite_ = false;
  }

  void setOutputEnabled(bool enabled) {
    if (oeCallback_ != nullptr) {
      oeCallback_(enabled);
    }
  }

  const ServoConfig (&configs_)[TOTAL_SERVOS];
  IPwmDriver* drivers_[MAX_DRIVERS] = {nullptr, nullptr};
  OutputEnableCallback oeCallback_ = nullptr;
  DriverHealth health_[MAX_DRIVERS];

  bool initialized_ = false;
  bool emergencyStopped_ = false;
  bool secondDriverEnabled_ = false;
  bool forceRewrite_ = true;

  float maxSlewDegPerSec_ = DEFAULT_MAX_SLEW_DEG_PER_SEC;
  float currentDeg_[TOTAL_SERVOS];
  float targetDeg_[TOTAL_SERVOS];
  uint16_t lastPulseTicks_[TOTAL_SERVOS];
  bool hasWritten_[TOTAL_SERVOS];
};

}  // namespace hexapod
