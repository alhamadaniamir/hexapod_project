#pragma once

#include <ctype.h>
#include <math.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#include "Config.h"
#include "Gait.h"
#include "Kinematics.h"

namespace hexapod {

enum CommandKind : uint8_t {
  CMD_NONE = 0,
  CMD_INVALID,
  CMD_ESTOP,
  CMD_RESUME,
  CMD_CENTER,
  CMD_SWEEP,
  CMD_STAND,
  CMD_SET_SERVO,
  CMD_WALK,
  CMD_GAIT,
  CMD_POSE,
  CMD_SLEW,
  CMD_STATUS,
  CMD_HELP
};

struct ParsedCommand {
  CommandKind kind = CMD_NONE;
  uint8_t servoIdx = 0;
  float angleDeg = 0.0f;
  VelocityCmd velocity{};
  GaitType gait = GAIT_TRIPOD;
  BodyPose pose{};
  float slewDegPerSec = DEFAULT_MAX_SLEW_DEG_PER_SEC;
};

namespace detail {

inline bool equalsIgnoreCase(const char* a, const char* b) {
  if (a == nullptr || b == nullptr) return false;
  while (*a != '\0' && *b != '\0') {
    if (toupper(static_cast<unsigned char>(*a)) !=
        toupper(static_cast<unsigned char>(*b))) {
      return false;
    }
    ++a;
    ++b;
  }
  return *a == '\0' && *b == '\0';
}

inline bool parseFloatToken(const char* tok, float& out) {
  if (tok == nullptr || *tok == '\0') return false;
  char* endPtr = nullptr;
  float val = strtof(tok, &endPtr);
  if (endPtr == tok || *endPtr != '\0' || !isfinite(val)) return false;
  out = val;
  return true;
}

inline bool parseUint8Token(const char* tok, uint8_t& out) {
  if (tok == nullptr || *tok == '\0') return false;
  char* endPtr = nullptr;
  long val = strtol(tok, &endPtr, 10);
  if (endPtr == tok || *endPtr != '\0' || val < 0 || val > 255) return false;
  out = static_cast<uint8_t>(val);
  return true;
}

inline const char* nextToken(char*& cursor) {
  if (cursor == nullptr) return nullptr;
  while (*cursor != '\0' && isspace(static_cast<unsigned char>(*cursor))) {
    ++cursor;
  }
  if (*cursor == '\0') return nullptr;
  char* start = cursor;
  while (*cursor != '\0' && !isspace(static_cast<unsigned char>(*cursor))) {
    ++cursor;
  }
  if (*cursor != '\0') {
    *cursor = '\0';
    ++cursor;
  }
  return start;
}

}  // namespace detail

// Allocation-free serial command parser for real-time embedded control.
inline ParsedCommand parseCommandLine(const char* line) {
  ParsedCommand cmd;
  if (line == nullptr) return cmd;

  char buf[96];
  size_t len = strlen(line);
  if (len >= sizeof(buf)) {
    cmd.kind = CMD_INVALID;
    return cmd;
  }
  memcpy(buf, line, len + 1);

  char* cursor = buf;
  const char* verb = detail::nextToken(cursor);
  if (verb == nullptr) {
    cmd.kind = CMD_NONE;
    return cmd;
  }

  if (detail::equalsIgnoreCase(verb, "STOP") ||
      detail::equalsIgnoreCase(verb, "ESTOP") ||
      detail::equalsIgnoreCase(verb, "E") || strcmp(verb, "!") == 0) {
    cmd.kind = CMD_ESTOP;
    return cmd;
  }

  if (detail::equalsIgnoreCase(verb, "RESUME") ||
      detail::equalsIgnoreCase(verb, "ENABLE")) {
    cmd.kind = CMD_RESUME;
    return cmd;
  }

  if (detail::equalsIgnoreCase(verb, "CENTER")) {
    cmd.kind = CMD_CENTER;
    return cmd;
  }

  if (detail::equalsIgnoreCase(verb, "SWEEP")) {
    cmd.kind = CMD_SWEEP;
    return cmd;
  }

  if (detail::equalsIgnoreCase(verb, "STAND")) {
    cmd.kind = CMD_STAND;
    return cmd;
  }

  if (detail::equalsIgnoreCase(verb, "STATUS")) {
    cmd.kind = CMD_STATUS;
    return cmd;
  }

  if (detail::equalsIgnoreCase(verb, "HELP") || strcmp(verb, "?") == 0) {
    cmd.kind = CMD_HELP;
    return cmd;
  }

  if (detail::equalsIgnoreCase(verb, "SET")) {
    uint8_t idx = 0;
    float deg = 0.0f;
    if (detail::parseUint8Token(detail::nextToken(cursor), idx) &&
        detail::parseFloatToken(detail::nextToken(cursor), deg) &&
        idx < TOTAL_SERVOS && detail::nextToken(cursor) == nullptr) {
      cmd.kind = CMD_SET_SERVO;
      cmd.servoIdx = idx;
      cmd.angleDeg = deg;
      return cmd;
    }
    cmd.kind = CMD_INVALID;
    return cmd;
  }

  if (detail::equalsIgnoreCase(verb, "WALK")) {
    float vx = 0.0f, vy = 0.0f, yaw = 0.0f;
    if (detail::parseFloatToken(detail::nextToken(cursor), vx) &&
        detail::parseFloatToken(detail::nextToken(cursor), vy) &&
        detail::parseFloatToken(detail::nextToken(cursor), yaw) &&
        detail::nextToken(cursor) == nullptr) {
      cmd.kind = CMD_WALK;
      cmd.velocity = {vx, vy, yaw};
      return cmd;
    }
    cmd.kind = CMD_INVALID;
    return cmd;
  }

  if (detail::equalsIgnoreCase(verb, "GAIT")) {
    const char* name = detail::nextToken(cursor);
    if (name == nullptr || detail::nextToken(cursor) != nullptr) {
      cmd.kind = CMD_INVALID;
      return cmd;
    }
    if (detail::equalsIgnoreCase(name, "TRIPOD")) {
      cmd.kind = CMD_GAIT;
      cmd.gait = GAIT_TRIPOD;
      return cmd;
    }
    if (detail::equalsIgnoreCase(name, "WAVE")) {
      cmd.kind = CMD_GAIT;
      cmd.gait = GAIT_WAVE;
      return cmd;
    }
    if (detail::equalsIgnoreCase(name, "RIPPLE")) {
      cmd.kind = CMD_GAIT;
      cmd.gait = GAIT_RIPPLE;
      return cmd;
    }
    cmd.kind = CMD_INVALID;
    return cmd;
  }

  if (detail::equalsIgnoreCase(verb, "POSE")) {
    BodyPose p;
    if (detail::parseFloatToken(detail::nextToken(cursor), p.x) &&
        detail::parseFloatToken(detail::nextToken(cursor), p.y) &&
        detail::parseFloatToken(detail::nextToken(cursor), p.z) &&
        detail::parseFloatToken(detail::nextToken(cursor), p.rollDeg) &&
        detail::parseFloatToken(detail::nextToken(cursor), p.pitchDeg) &&
        detail::parseFloatToken(detail::nextToken(cursor), p.yawDeg) &&
        detail::nextToken(cursor) == nullptr) {
      cmd.kind = CMD_POSE;
      cmd.pose = clampBodyPose(p);
      return cmd;
    }
    cmd.kind = CMD_INVALID;
    return cmd;
  }

  if (detail::equalsIgnoreCase(verb, "SLEW")) {
    float slew = 0.0f;
    if (detail::parseFloatToken(detail::nextToken(cursor), slew) &&
        slew >= 10.0f && slew <= 720.0f &&
        detail::nextToken(cursor) == nullptr) {
      cmd.kind = CMD_SLEW;
      cmd.slewDegPerSec = slew;
      return cmd;
    }
    cmd.kind = CMD_INVALID;
    return cmd;
  }

  cmd.kind = CMD_INVALID;
  return cmd;
}

}  // namespace hexapod
