#pragma once

#include <stdint.h>

namespace hexapod {

// =============================================================================
// 1. HARDWARE BUS & PCA9685 CONFIGURATION
// =============================================================================

// ESP32 I2C pins & Fast Mode bus clock
constexpr int SDA_PIN = 21;
constexpr int SCL_PIN = 22;
constexpr uint32_t I2C_CLOCK_HZ = 400000UL;

// Optional hardware Output Enable pin on PCA9685 (active-LOW).
// Set to a valid ESP32 GPIO if wired, or -1 if OE is tied directly to GND.
constexpr int8_t PCA_OE_PIN = -1;

// PCA9685 7-bit I2C addresses
constexpr uint8_t PCA0_ADDR = 0x40;
constexpr uint8_t PCA1_ADDR = 0x41;

// Set to true once a second PCA9685 (0x41) is wired for all 18 servos (6x3 DOF).
// When false, only driver 0 (16 channels on 0x40) is required and driven.
constexpr bool ENABLE_SECOND_PCA9685 = false;

// Calibrated internal oscillator frequency of the PCA9685 (nominal 25 MHz).
// Measure actual PWM frequency with a scope/logic analyzer and adjust if needed.
constexpr uint32_t PCA9685_OSC_FREQ_HZ = 25000000UL;

// Standard hobby servo refresh rate & aligned non-blocking control tick (50 Hz)
constexpr float SERVO_PWM_FREQ_HZ = 50.0f;
constexpr uint32_t CONTROL_PERIOD_MS = 20UL;

// Stagger rising PWM edges across channels (200 ticks ~ 0.98 ms at 50 Hz).
// 15 * 200 + 512 (max 2500 us pulse) = 3512 < 4096, avoiding wraparound while
// spreading simultaneous servo inrush current across the 20 ms frame.
constexpr uint16_t PWM_STAGGER_TICKS = 200U;

// =============================================================================
// 2. STARTUP, SAFETY & BENCH SWEEP SETTINGS
// =============================================================================

// Keep false when servos are mounted in the hexapod frame so booting does not
// immediately sweep joints. Set true only for unloaded bench testing.
constexpr bool AUTO_START_SWEEP = false;

// Absolute pulse-width safety guardrails (microseconds)
constexpr float SERVO_ABS_MIN_US = 500.0f;
constexpr float SERVO_ABS_MAX_US = 2500.0f;

// Default conservative pulse range for 0..180 deg mapping.
// Widen toward 500..2500 us only after verifying your servo model's end-stops.
constexpr float DEFAULT_SERVO_MIN_US = 1000.0f;
constexpr float DEFAULT_SERVO_MAX_US = 2000.0f;

// Smooth motion speed limit (deg/s) applied by the servo slew-rate limiter
constexpr float DEFAULT_MAX_SLEW_DEG_PER_SEC = 180.0f;

// Smooth bench-sweep endpoints (servo degrees) and hold time between reversals
constexpr float SWEEP_LEFT_DEG = 30.0f;
constexpr float SWEEP_RIGHT_DEG = 150.0f;
constexpr uint32_t SWEEP_HOLD_MS = 500UL;

// =============================================================================
// 3. HEXAPOD TOPOLOGY & SERVO MAP (6 LEGS x 3 DOF = 18 SERVOS)
// =============================================================================

constexpr uint8_t NUM_LEGS = 6;
constexpr uint8_t JOINTS_PER_LEG = 3;
constexpr uint8_t TOTAL_SERVOS = NUM_LEGS * JOINTS_PER_LEG;  // 18

enum LegId : uint8_t {
  LEG_FL = 0,  // Front-Left
  LEG_ML = 1,  // Mid-Left
  LEG_RL = 2,  // Rear-Left
  LEG_FR = 3,  // Front-Right
  LEG_MR = 4,  // Mid-Right
  LEG_RR = 5   // Rear-Right
};

enum JointId : uint8_t {
  JOINT_COXA = 0,
  JOINT_FEMUR = 1,
  JOINT_TIBIA = 2
};

inline constexpr uint8_t servoIndex(uint8_t leg, uint8_t joint) {
  return static_cast<uint8_t>(leg * JOINTS_PER_LEG + joint);
}

struct ServoConfig {
  uint8_t driverIndex;  // 0 = PCA9685 @ 0x40, 1 = PCA9685 @ 0x41
  uint8_t channel;      // 0..15 on that PCA9685
  float neutralDeg;     // Servo angle corresponding to 0 deg kinematic joint angle
  int8_t direction;     // +1 or -1 to match physical horn/mirror orientation
  float minDeg;         // Hard safety lower bound in servo space (deg)
  float maxDeg;         // Hard safety upper bound in servo space (deg)
  float minUs;          // Pulse width at 0 deg (us)
  float maxUs;          // Pulse width at 180 deg (us)
  float offsetUs;       // Fine mechanical trim offset (us)
};

// Per-servo calibration & safety table.
// Channels 0..15 map to driver 0 (0x40); remaining 2 channels (RR femur/tibia)
// map to driver 1 (0x41, ch 0..1). Reassign driver/channel/direction/limits to
// match your physical wiring and frame clearances before running assembled.
constexpr ServoConfig kServoConfigs[TOTAL_SERVOS] = {
    // Leg 0: Front-Left (FL)
    {0, 0,  90.0f,  1, 30.0f, 150.0f, DEFAULT_SERVO_MIN_US, DEFAULT_SERVO_MAX_US, 0.0f},  // Coxa
    {0, 1,  90.0f,  1, 25.0f, 155.0f, DEFAULT_SERVO_MIN_US, DEFAULT_SERVO_MAX_US, 0.0f},  // Femur
    {0, 2,  90.0f,  1, 20.0f, 160.0f, DEFAULT_SERVO_MIN_US, DEFAULT_SERVO_MAX_US, 0.0f},  // Tibia

    // Leg 1: Mid-Left (ML)
    {0, 3,  90.0f,  1, 30.0f, 150.0f, DEFAULT_SERVO_MIN_US, DEFAULT_SERVO_MAX_US, 0.0f},  // Coxa
    {0, 4,  90.0f,  1, 25.0f, 155.0f, DEFAULT_SERVO_MIN_US, DEFAULT_SERVO_MAX_US, 0.0f},  // Femur
    {0, 5,  90.0f,  1, 20.0f, 160.0f, DEFAULT_SERVO_MIN_US, DEFAULT_SERVO_MAX_US, 0.0f},  // Tibia

    // Leg 2: Rear-Left (RL)
    {0, 6,  90.0f,  1, 30.0f, 150.0f, DEFAULT_SERVO_MIN_US, DEFAULT_SERVO_MAX_US, 0.0f},  // Coxa
    {0, 7,  90.0f,  1, 25.0f, 155.0f, DEFAULT_SERVO_MIN_US, DEFAULT_SERVO_MAX_US, 0.0f},  // Femur
    {0, 8,  90.0f,  1, 20.0f, 160.0f, DEFAULT_SERVO_MIN_US, DEFAULT_SERVO_MAX_US, 0.0f},  // Tibia

    // Leg 3: Front-Right (FR) - mirrored femur/tibia direction by default
    {0, 9,  90.0f,  1, 30.0f, 150.0f, DEFAULT_SERVO_MIN_US, DEFAULT_SERVO_MAX_US, 0.0f},  // Coxa
    {0, 10, 90.0f, -1, 25.0f, 155.0f, DEFAULT_SERVO_MIN_US, DEFAULT_SERVO_MAX_US, 0.0f},  // Femur
    {0, 11, 90.0f, -1, 20.0f, 160.0f, DEFAULT_SERVO_MIN_US, DEFAULT_SERVO_MAX_US, 0.0f},  // Tibia

    // Leg 4: Mid-Right (MR)
    {0, 12, 90.0f,  1, 30.0f, 150.0f, DEFAULT_SERVO_MIN_US, DEFAULT_SERVO_MAX_US, 0.0f},  // Coxa
    {0, 13, 90.0f, -1, 25.0f, 155.0f, DEFAULT_SERVO_MIN_US, DEFAULT_SERVO_MAX_US, 0.0f},  // Femur
    {0, 14, 90.0f, -1, 20.0f, 160.0f, DEFAULT_SERVO_MIN_US, DEFAULT_SERVO_MAX_US, 0.0f},  // Tibia

    // Leg 5: Rear-Right (RR) - femur & tibia live on PCA9685 #2 (0x41)
    {0, 15, 90.0f,  1, 30.0f, 150.0f, DEFAULT_SERVO_MIN_US, DEFAULT_SERVO_MAX_US, 0.0f},  // Coxa
    {1, 0,  90.0f, -1, 25.0f, 155.0f, DEFAULT_SERVO_MIN_US, DEFAULT_SERVO_MAX_US, 0.0f},  // Femur
    {1, 1,  90.0f, -1, 20.0f, 160.0f, DEFAULT_SERVO_MIN_US, DEFAULT_SERVO_MAX_US, 0.0f},  // Tibia
};

// =============================================================================
// 4. MECHANICAL GEOMETRY (PLACEHOLDER MILLIMETERS - MEASURE YOUR FRAME)
// =============================================================================
// Body frame convention (right-handed): +X forward, +Y left, +Z up.

constexpr float L_COXA_MM = 35.0f;
constexpr float L_FEMUR_MM = 65.0f;
constexpr float L_TIBIA_MM = 100.0f;

// Default neutral foot radius from coxa pivot and standing body height
constexpr float STANCE_RADIUS_MM = 100.0f;  // L_COXA_MM + L_FEMUR_MM
constexpr float STANCE_HEIGHT_MM = 85.0f;   // Feet sit at z = -STANCE_HEIGHT_MM

struct LegGeometry {
  float mountX;         // Coxa pivot X in body frame (mm)
  float mountY;         // Coxa pivot Y in body frame (mm)
  float mountZ;         // Coxa pivot Z in body frame (mm)
  float mountAngleDeg;  // Neutral outward direction CCW from +X (deg)
  float coxaLen;        // mm
  float femurLen;       // mm
  float tibiaLen;       // mm
};

constexpr LegGeometry kLegGeometries[NUM_LEGS] = {
    { 70.0f,  50.0f, 0.0f,   45.0f, L_COXA_MM, L_FEMUR_MM, L_TIBIA_MM},  // FL
    {  0.0f,  65.0f, 0.0f,   90.0f, L_COXA_MM, L_FEMUR_MM, L_TIBIA_MM},  // ML
    {-70.0f,  50.0f, 0.0f,  135.0f, L_COXA_MM, L_FEMUR_MM, L_TIBIA_MM},  // RL
    { 70.0f, -50.0f, 0.0f,  -45.0f, L_COXA_MM, L_FEMUR_MM, L_TIBIA_MM},  // FR
    {  0.0f, -65.0f, 0.0f,  -90.0f, L_COXA_MM, L_FEMUR_MM, L_TIBIA_MM},  // MR
    {-70.0f, -50.0f, 0.0f, -135.0f, L_COXA_MM, L_FEMUR_MM, L_TIBIA_MM},  // RR
};

// =============================================================================
// 5. GAIT & POSE SAFETY LIMITS
// =============================================================================

constexpr float DEFAULT_GAIT_CYCLE_SEC = 1.2f;
constexpr float DEFAULT_STEP_HEIGHT_MM = 25.0f;
constexpr float MAX_STRIDE_XY_MM = 35.0f;     // Max half-stride per axis (mm)
constexpr float MAX_STRIDE_YAW_DEG = 15.0f;   // Max half-stride yaw rotation (deg)

constexpr float MAX_BODY_SHIFT_XY_MM = 25.0f;
constexpr float MAX_BODY_SHIFT_Z_MM = 25.0f;
constexpr float MAX_BODY_TILT_DEG = 15.0f;

}  // namespace hexapod
