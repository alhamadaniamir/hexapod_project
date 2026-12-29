#pragma once

#include <math.h>
#include <stdint.h>

#include "Config.h"
#include "Kinematics.h"
#include "PwmMath.h"

namespace hexapod {

enum GaitType : uint8_t {
  GAIT_TRIPOD = 0,  // 3 legs swing, 3 stance (fastest, classic hexapod gait)
  GAIT_WAVE = 1,    // 1 leg swings, 5 stance (slowest, highest static stability)
  GAIT_RIPPLE = 2   // 2 opposite-side legs swing, 4 stance (balanced)
};

struct VelocityCmd {
  float vxMmPerSec = 0.0f;    // Forward (+X) speed in mm/s
  float vyMmPerSec = 0.0f;    // Strafe left (+Y) speed in mm/s
  float yawDegPerSec = 0.0f;  // Turn CCW (+Z) rate in deg/s
};

struct GaitProfile {
  float swingFraction;
  float phaseOffsets[NUM_LEGS];  // Order: FL, ML, RL, FR, MR, RR
};

inline GaitProfile getGaitProfile(GaitType type) {
  switch (type) {
    case GAIT_WAVE:
      return {1.0f / 6.0f,
              {0.0f / 6.0f, 1.0f / 6.0f, 2.0f / 6.0f, 3.0f / 6.0f,
               4.0f / 6.0f, 5.0f / 6.0f}};
    case GAIT_RIPPLE:
      // Sequence ensures 2 non-adjacent, opposite-side legs swing at every slice
      return {1.0f / 3.0f,
              {0.0f / 6.0f, 4.0f / 6.0f, 2.0f / 6.0f, 3.0f / 6.0f,
               1.0f / 6.0f, 5.0f / 6.0f}};
    case GAIT_TRIPOD:
    default:
      // Tripod A = FL(0), RL(2), MR(4); Tripod B = ML(1), FR(3), RR(5)
      return {0.5f, {0.0f, 0.5f, 0.0f, 0.5f, 0.0f, 0.5f}};
  }
}

inline const char* gaitTypeName(GaitType type) {
  switch (type) {
    case GAIT_WAVE:
      return "WAVE";
    case GAIT_RIPPLE:
      return "RIPPLE";
    case GAIT_TRIPOD:
    default:
      return "TRIPOD";
  }
}

class GaitScheduler {
 public:
  void setGait(GaitType type) { gait_ = type; }
  GaitType gait() const { return gait_; }

  void setCycleSec(float sec) {
    if (sec >= 0.2f && sec <= 10.0f) {
      cycleSec_ = sec;
    }
  }
  float cycleSec() const { return cycleSec_; }

  void setStepHeightMm(float heightMm) {
    stepHeightMm_ = clampFloat(heightMm, 0.0f, 60.0f);
  }
  float stepHeightMm() const { return stepHeightMm_; }

  void setVelocity(const VelocityCmd& cmd) { cmd_ = cmd; }
  VelocityCmd velocity() const { return cmd_; }

  void resetPhase() { phase_ = 0.0f; }
  float phase() const { return phase_; }

  bool isMoving() const {
    return fabsf(cmd_.vxMmPerSec) >= 0.5f || fabsf(cmd_.vyMmPerSec) >= 0.5f ||
           fabsf(cmd_.yawDegPerSec) >= 0.5f;
  }

  // Advances gait phase and fills world-frame target foot positions for all 6 legs.
  void update(float dtSec, const LegGeometry (&geoms)[NUM_LEGS],
              Vec3 (&outFeetWorld)[NUM_LEGS], bool (&outInSwing)[NUM_LEGS],
              float stanceRadiusMm = STANCE_RADIUS_MM,
              float stanceHeightMm = STANCE_HEIGHT_MM) {
    const GaitProfile profile = getGaitProfile(gait_);

    if (!isMoving()) {
      for (uint8_t leg = 0; leg < NUM_LEGS; ++leg) {
        outFeetWorld[leg] =
            neutralFootPosition(geoms[leg], stanceRadiusMm, stanceHeightMm);
        outInSwing[leg] = false;
      }
      return;
    }

    if (dtSec > 0.0f && cycleSec_ > 0.0f) {
      phase_ += dtSec / cycleSec_;
      phase_ = fmodf(phase_, 1.0f);
      if (phase_ < 0.0f) {
        phase_ += 1.0f;
      }
    }

    const float stanceDuration = (1.0f - profile.swingFraction) * cycleSec_;
    const float halfStrideX = clampFloat(
        0.5f * cmd_.vxMmPerSec * stanceDuration, -MAX_STRIDE_XY_MM,
        MAX_STRIDE_XY_MM);
    const float halfStrideY = clampFloat(
        0.5f * cmd_.vyMmPerSec * stanceDuration, -MAX_STRIDE_XY_MM,
        MAX_STRIDE_XY_MM);
    const float halfStrideYawDeg = clampFloat(
        0.5f * cmd_.yawDegPerSec * stanceDuration, -MAX_STRIDE_YAW_DEG,
        MAX_STRIDE_YAW_DEG);

    for (uint8_t leg = 0; leg < NUM_LEGS; ++leg) {
      const Vec3 neutral =
          neutralFootPosition(geoms[leg], stanceRadiusMm, stanceHeightMm);

      float localPhase = phase_ - profile.phaseOffsets[leg];
      if (localPhase < 0.0f) {
        localPhase += 1.0f;
        // If float32 rounding turns (-eps + 1.0f) into 1.0f, keep the leg at
        // the end of stance instead of wrapping early into swing.
      } else if (localPhase >= 1.0f) {
        localPhase = fmodf(localPhase, 1.0f);
      }

      float progress = 0.0f;  // -1 (rear) .. +1 (front)
      float lift = 0.0f;      // 0 (ground) .. 1 (apex)

      if (localPhase < profile.swingFraction) {
        const float s = localPhase / profile.swingFraction;
        progress = -cosf(kPi * s);
        // Smooth bell curve: zero vertical velocity at liftoff and touchdown
        lift = 0.5f * (1.0f - cosf(2.0f * kPi * s));
        outInSwing[leg] = true;
      } else {
        const float s =
            (localPhase - profile.swingFraction) / (1.0f - profile.swingFraction);
        progress = 1.0f - 2.0f * s;
        lift = 0.0f;
        outInSwing[leg] = false;
      }

      const float yawRad = (progress * halfStrideYawDeg) * kDegToRad;
      const float cy = cosf(yawRad);
      const float sy = sinf(yawRad);

      const float rotX = neutral.x * cy - neutral.y * sy;
      const float rotY = neutral.x * sy + neutral.y * cy;

      outFeetWorld[leg] = {rotX + progress * halfStrideX,
                           rotY + progress * halfStrideY,
                           neutral.z + lift * stepHeightMm_};
    }
  }

 private:
  GaitType gait_ = GAIT_TRIPOD;
  float cycleSec_ = DEFAULT_GAIT_CYCLE_SEC;
  float stepHeightMm_ = DEFAULT_STEP_HEIGHT_MM;
  float phase_ = 0.0f;
  VelocityCmd cmd_{};
};

}  // namespace hexapod
