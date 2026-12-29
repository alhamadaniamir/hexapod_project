#pragma once

#include <math.h>
#include <stdint.h>

#include "Config.h"
#include "PwmMath.h"

namespace hexapod {

constexpr float kPi = 3.14159265358979323846f;
constexpr float kDegToRad = kPi / 180.0f;
constexpr float kRadToDeg = 180.0f / kPi;

struct Vec3 {
  float x = 0.0f;
  float y = 0.0f;
  float z = 0.0f;
};

struct BodyPose {
  float x = 0.0f;         // Forward shift (mm)
  float y = 0.0f;         // Left shift (mm)
  float z = 0.0f;         // Upward height shift (mm)
  float rollDeg = 0.0f;   // Roll around +X (deg)
  float pitchDeg = 0.0f;  // Pitch around +Y (deg)
  float yawDeg = 0.0f;    // Yaw around +Z (deg)
};

// Kinematic joint angles relative to neutral standing pose:
//   coxaDeg  = 0 -> pointing radially along leg mountAngleDeg (+ is CCW)
//   femurDeg = 0 -> horizontal outward (+ tilts knee upward)
//   tibiaDeg = 0 -> hanging straight down, 90 deg from femur (+ extends out)
struct LegAngles {
  float coxaDeg = 0.0f;
  float femurDeg = 0.0f;
  float tibiaDeg = 0.0f;
  bool reachable = true;
};

inline BodyPose clampBodyPose(const BodyPose& pose) {
  BodyPose out;
  out.x = clampFloat(pose.x, -MAX_BODY_SHIFT_XY_MM, MAX_BODY_SHIFT_XY_MM);
  out.y = clampFloat(pose.y, -MAX_BODY_SHIFT_XY_MM, MAX_BODY_SHIFT_XY_MM);
  out.z = clampFloat(pose.z, -MAX_BODY_SHIFT_Z_MM, MAX_BODY_SHIFT_Z_MM);
  out.rollDeg = clampFloat(pose.rollDeg, -MAX_BODY_TILT_DEG, MAX_BODY_TILT_DEG);
  out.pitchDeg =
      clampFloat(pose.pitchDeg, -MAX_BODY_TILT_DEG, MAX_BODY_TILT_DEG);
  out.yawDeg = clampFloat(pose.yawDeg, -MAX_BODY_TILT_DEG, MAX_BODY_TILT_DEG);
  return out;
}

// Default foot coordinates in neutral ground/world frame for a leg.
inline Vec3 neutralFootPosition(const LegGeometry& geom,
                                float stanceRadiusMm = STANCE_RADIUS_MM,
                                float stanceHeightMm = STANCE_HEIGHT_MM) {
  float rad = geom.mountAngleDeg * kDegToRad;
  return {geom.mountX + stanceRadiusMm * cosf(rad),
          geom.mountY + stanceRadiusMm * sinf(rad),
          geom.mountZ - stanceHeightMm};
}

// Transforms a world/ground-frame foot position into the shifted & rotated
// body frame: footBody = Rz(-yaw) * Ry(-pitch) * Rx(-roll) applied as
// R^T * (footWorld - T) where R = Rz(yaw) * Ry(pitch) * Rx(roll).
inline Vec3 worldFootToBodyFrame(const Vec3& footWorld, const BodyPose& pose) {
  const float px = footWorld.x - pose.x;
  const float py = footWorld.y - pose.y;
  const float pz = footWorld.z - pose.z;

  const float yaw = pose.yawDeg * kDegToRad;
  const float pitch = pose.pitchDeg * kDegToRad;
  const float roll = pose.rollDeg * kDegToRad;

  const float cy = cosf(yaw), sy = sinf(yaw);
  const float cp = cosf(pitch), sp = sinf(pitch);
  const float cr = cosf(roll), sr = sinf(roll);

  // 1. Rz(-yaw)
  const float x1 = px * cy + py * sy;
  const float y1 = -px * sy + py * cy;
  const float z1 = pz;

  // 2. Ry(-pitch)
  const float x2 = x1 * cp - z1 * sp;
  const float y2 = y1;
  const float z2 = x1 * sp + z1 * cp;

  // 3. Rx(-roll)
  return {x2, y2 * cr + z2 * sr, -y2 * sr + z2 * cr};
}

// Analytical 3-DOF knee-up inverse kinematics for a single hexapod leg.
// Clamps gracefully to the reachable shell instead of producing NaN.
inline LegAngles solveLegIK(const Vec3& footBody, const LegGeometry& geom) {
  LegAngles out;

  const float dx = footBody.x - geom.mountX;
  const float dy = footBody.y - geom.mountY;
  const float dz = footBody.z - geom.mountZ;

  const float mountRad = geom.mountAngleDeg * kDegToRad;
  const float ca = cosf(mountRad);
  const float sa = sinf(mountRad);

  // Foot expressed in leg's local coxa frame (+lx radially outward)
  const float lx = dx * ca + dy * sa;
  const float ly = -dx * sa + dy * ca;
  const float lz = dz;

  const float r = hypotf(lx, ly);
  const float coxaRad = (r > 1e-6f) ? atan2f(ly, lx) : 0.0f;

  const float horiz = r - geom.coxaLen;
  const float vert = lz;
  const float d = hypotf(horiz, vert);

  const float dMin = fabsf(geom.femurLen - geom.tibiaLen) + 1e-3f;
  const float dMax = (geom.femurLen + geom.tibiaLen) - 1e-3f;

  out.reachable = (r > 1e-3f) && (d >= dMin) && (d <= dMax);

  const float dClamped = clampFloat(d, dMin, dMax);
  const float denom = 2.0f * geom.femurLen * geom.tibiaLen;
  const float cosTibia =
      (denom > 1e-6f)
          ? clampFloat((dClamped * dClamped - geom.femurLen * geom.femurLen -
                        geom.tibiaLen * geom.tibiaLen) /
                           denom,
                       -1.0f, 1.0f)
          : 0.0f;

  // Negative bend puts the knee UP and tibia pointing downward
  const float tibiaBendRad = -acosf(cosTibia);
  const float alpha = (d > 1e-6f) ? atan2f(vert, horiz) : (-0.5f * kPi);
  const float beta =
      atan2f(geom.tibiaLen * sinf(-tibiaBendRad),
             geom.femurLen + geom.tibiaLen * cosf(tibiaBendRad));
  const float femurRad = alpha + beta;

  out.coxaDeg = coxaRad * kRadToDeg;
  out.femurDeg = femurRad * kRadToDeg;
  out.tibiaDeg = (tibiaBendRad * kRadToDeg) + 90.0f;
  return out;
}

// Forward kinematics matching solveLegIK() for validation and telemetry.
inline Vec3 solveLegFK(const LegAngles& angles, const LegGeometry& geom) {
  const float coxaRad = angles.coxaDeg * kDegToRad;
  const float femurRad = angles.femurDeg * kDegToRad;
  const float tibiaBendRad = (angles.tibiaDeg - 90.0f) * kDegToRad;

  const float horiz = geom.femurLen * cosf(femurRad) +
                      geom.tibiaLen * cosf(femurRad + tibiaBendRad);
  const float vert = geom.femurLen * sinf(femurRad) +
                     geom.tibiaLen * sinf(femurRad + tibiaBendRad);
  const float r = geom.coxaLen + horiz;

  const float lx = r * cosf(coxaRad);
  const float ly = r * sinf(coxaRad);
  const float lz = vert;

  const float mountRad = geom.mountAngleDeg * kDegToRad;
  const float ca = cosf(mountRad);
  const float sa = sinf(mountRad);

  return {geom.mountX + (lx * ca - ly * sa),
          geom.mountY + (lx * sa + ly * ca),
          geom.mountZ + lz};
}

}  // namespace hexapod
