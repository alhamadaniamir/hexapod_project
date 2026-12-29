#pragma once

#include <math.h>
#include <stdint.h>

#include "Config.h"

namespace hexapod {

constexpr uint16_t PCA9685_RESOLUTION = 4096U;
constexpr uint16_t PCA9685_FULL_OFF = 4096U;
constexpr uint8_t PCA9685_PRESCALE_MIN_VAL = 3U;
constexpr uint8_t PCA9685_PRESCALE_MAX_VAL = 255U;

inline float clampFloat(float v, float lo, float hi) {
  if (!isfinite(v)) return lo;
  if (v < lo) return lo;
  if (v > hi) return hi;
  return v;
}

// PCA9685 datasheet section 7.3.5 prescale calculation.
inline uint8_t computePrescale(uint32_t oscFreqHz, float pwmFreqHz) {
  float clampedFreq = clampFloat(pwmFreqHz, 1.0f, 3500.0f);
  float raw = (static_cast<float>(oscFreqHz) / (clampedFreq * 4096.0f)) + 0.5f - 1.0f;
  if (raw < static_cast<float>(PCA9685_PRESCALE_MIN_VAL)) {
    return PCA9685_PRESCALE_MIN_VAL;
  }
  if (raw > static_cast<float>(PCA9685_PRESCALE_MAX_VAL)) {
    return PCA9685_PRESCALE_MAX_VAL;
  }
  return static_cast<uint8_t>(raw);
}

// Microseconds per 12-bit PCA9685 tick given oscillator frequency and prescaler.
inline float computeUsPerTick(uint32_t oscFreqHz, uint8_t prescale) {
  if (oscFreqHz == 0U) {
    return 4.8828125f;  // Safe fallback for 25 MHz @ prescale 121
  }
  return (1000000.0f * (static_cast<float>(prescale) + 1.0f)) /
         static_cast<float>(oscFreqHz);
}

// Converts a kinematic joint angle (relative to 0 deg neutral) into clamped
// physical servo degrees using per-servo neutral, direction, and limits.
inline float jointDegToServoDeg(float jointDeg, const ServoConfig& cfg) {
  float rawServoDeg =
      cfg.neutralDeg + static_cast<float>(cfg.direction) * jointDeg;
  return clampFloat(rawServoDeg, cfg.minDeg, cfg.maxDeg);
}

// Clamps a direct servo-space angle command against per-servo safety limits.
inline float clampServoDeg(float servoDeg, const ServoConfig& cfg) {
  return clampFloat(servoDeg, cfg.minDeg, cfg.maxDeg);
}

// Floating-point conversion from servo angle [0..180] to microseconds, adding
// per-servo trim offset and enforcing global pulse-width guardrails.
inline float servoDegToMicroseconds(float servoDeg, const ServoConfig& cfg) {
  float clampedDeg = clampFloat(servoDeg, 0.0f, 180.0f);
  float us = cfg.minUs + (clampedDeg / 180.0f) * (cfg.maxUs - cfg.minUs) +
             cfg.offsetUs;
  return clampFloat(us, SERVO_ABS_MIN_US, SERVO_ABS_MAX_US);
}

// Rounds pulse width in microseconds to a 12-bit PCA9685 tick count [1..4095].
inline uint16_t microsecondsToTicks(float pulseUs, float usPerTick) {
  if (usPerTick <= 0.0f) {
    return 0U;
  }
  float ticks = (pulseUs / usPerTick) + 0.5f;
  if (ticks < 1.0f) {
    return 1U;
  }
  if (ticks > static_cast<float>(PCA9685_RESOLUTION - 1U)) {
    return PCA9685_RESOLUTION - 1U;
  }
  return static_cast<uint16_t>(ticks);
}

// Computes staggered ON/OFF ticks for a channel so rising edges are spread across
// the 20 ms PWM period instead of firing simultaneously at tick 0.
inline void computeStaggeredOnOff(uint8_t channel, uint16_t pulseTicks,
                                  uint16_t staggerStep, uint16_t& onTick,
                                  uint16_t& offTick) {
  uint16_t clampedPulse = pulseTicks;
  if (clampedPulse < 1U) {
    clampedPulse = 1U;
  } else if (clampedPulse >= PCA9685_RESOLUTION) {
    clampedPulse = PCA9685_RESOLUTION - 1U;
  }

  onTick = static_cast<uint16_t>(
      (static_cast<uint32_t>(channel) * staggerStep) % PCA9685_RESOLUTION);
  offTick = static_cast<uint16_t>((static_cast<uint32_t>(onTick) + clampedPulse) %
                                  PCA9685_RESOLUTION);
}

// Moves `current` toward `target` by at most `maxStep` (smooth slew limiter).
inline float slewToward(float current, float target, float maxStep) {
  if (maxStep <= 0.0f) {
    return current;
  }
  float delta = target - current;
  if (fabsf(delta) <= maxStep) {
    return target;
  }
  return current + (delta > 0.0f ? maxStep : -maxStep);
}

}  // namespace hexapod
