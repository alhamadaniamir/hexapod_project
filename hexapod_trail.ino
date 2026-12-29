#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>

#include "Config.h"
#include "PwmMath.h"
#include "ServoController.h"
#include "Kinematics.h"
#include "Gait.h"
#include "CommandParser.h"

using namespace hexapod;

// =============================================================================
// HARDWARE DRIVERS & CONTROLLERS
// =============================================================================

static Adafruit_PWMServoDriver rawPca0(PCA0_ADDR);
static Adafruit_PWMServoDriver rawPca1(PCA1_ADDR);
static AdafruitPca9685Adapter pca0Adapter(rawPca0);
static AdafruitPca9685Adapter pca1Adapter(rawPca1);

static void setHardwareOutputEnable(bool enabled) {
  if (PCA_OE_PIN >= 0) {
    // PCA9685 OE pin is active-LOW
    digitalWrite(PCA_OE_PIN, enabled ? LOW : HIGH);
  }
}

static ServoController servos(
    kServoConfigs,
    &pca0Adapter,
    ENABLE_SECOND_PCA9685 ? &pca1Adapter : nullptr,
    setHardwareOutputEnable);

static GaitScheduler gait;

// =============================================================================
// RUNTIME STATE
// =============================================================================

enum OperatingMode : uint8_t {
  MODE_FAULT = 0,
  MODE_ESTOP,
  MODE_IDLE,
  MODE_SWEEP,
  MODE_STAND,
  MODE_WALK,
  MODE_MANUAL
};

static OperatingMode mode = MODE_FAULT;
static BodyPose bodyPose{};

static bool sweepGoingRight = false;
static bool sweepHolding = false;
static uint32_t sweepHoldStartMs = 0;

static uint32_t lastControlTickMs = 0;
static char serialLineBuf[96];
static size_t serialLineLen = 0;
static bool serialLineOverflow = false;

// =============================================================================
// HELPERS
// =============================================================================

static const char* modeName(OperatingMode m) {
  switch (m) {
    case MODE_FAULT:  return "FAULT";
    case MODE_ESTOP:  return "ESTOP";
    case MODE_IDLE:   return "IDLE";
    case MODE_SWEEP:  return "SWEEP";
    case MODE_STAND:  return "STAND";
    case MODE_WALK:   return "WALK";
    case MODE_MANUAL: return "MANUAL";
    default:          return "UNKNOWN";
  }
}

static void printHelp() {
  Serial.println(F("Commands:"));
  Serial.println(F("  STOP | !                      - Emergency stop (cut PWM & sleep PCA9685)"));
  Serial.println(F("  RESUME                        - Wake PCA9685 & hold current pose"));
  Serial.println(F("  CENTER                        - Ramp all active servos to neutral (90 deg)"));
  Serial.println(F("  SWEEP                         - Smooth staggered bench sweep (unloaded only)"));
  Serial.println(F("  SET <0..17> <deg>             - Move single servo to clamped angle"));
  Serial.println(F("  STAND                         - Hold IK neutral standing stance"));
  Serial.println(F("  WALK <vx> <vy> <yaw>          - Walk (mm/s, mm/s, deg/s); 0 0 0 stops"));
  Serial.println(F("  GAIT <tripod|wave|ripple>     - Select gait pattern"));
  Serial.println(F("  POSE <x> <y> <z> <r> <p> <y>  - Shift/tilt body (mm, deg)"));
  Serial.println(F("  SLEW <10..720>                - Set servo slew-rate limit (deg/s)"));
  Serial.println(F("  STATUS                        - Print driver health & runtime state"));
  Serial.println(F("  HELP                          - Show this help"));
}

static void printStatus() {
  Serial.print(F("Mode: "));
  Serial.print(modeName(mode));
  Serial.print(F(" | Active servos: "));
  Serial.print(servos.activeServoCount());
  Serial.print('/');
  Serial.print(TOTAL_SERVOS);
  Serial.print(F(" | Slew: "));
  Serial.print(servos.maxSlewDegPerSec(), 1);
  Serial.print(F(" deg/s | Gait: "));
  Serial.println(gaitTypeName(gait.gait()));

  for (uint8_t d = 0; d < ServoController::MAX_DRIVERS; ++d) {
    DriverHealth h = servos.driverHealth(d);
    Serial.print(F("  PCA"));
    Serial.print(d);
    Serial.print(F(" (0x"));
    Serial.print(d == 0 ? PCA0_ADDR : PCA1_ADDR, HEX);
    Serial.print(F("): "));
    if (h.ready) {
      Serial.print(F("OK | prescale="));
      Serial.print(h.prescale);
      Serial.print(F(" | us/tick="));
      Serial.println(h.usPerTick, 4);
    } else if (d == 1 && !ENABLE_SECOND_PCA9685) {
      Serial.println(F("DISABLED (16-ch single-board mode)"));
    } else {
      Serial.println(F("NOT DETECTED / FAULT"));
    }
  }
}

static void triggerEmergencyStop() {
  servos.emergencyStop();
  gait.setVelocity({0.0f, 0.0f, 0.0f});
  mode = MODE_ESTOP;
  Serial.println(F("[ESTOP] Outputs disabled and PCA9685 put to sleep. Send RESUME to recover."));
}

static void applyFeetViaIK(const Vec3 (&feetWorld)[NUM_LEGS]) {
  bool anyUnreachable = false;
  for (uint8_t leg = 0; leg < NUM_LEGS; ++leg) {
    Vec3 footBody = worldFootToBodyFrame(feetWorld[leg], bodyPose);
    LegAngles angles = solveLegIK(footBody, kLegGeometries[leg]);
    if (!angles.reachable) {
      anyUnreachable = true;
    }
    servos.setTargetJointDeg(servoIndex(leg, JOINT_COXA), angles.coxaDeg);
    servos.setTargetJointDeg(servoIndex(leg, JOINT_FEMUR), angles.femurDeg);
    servos.setTargetJointDeg(servoIndex(leg, JOINT_TIBIA), angles.tibiaDeg);
  }
  (void)anyUnreachable;
}

static void warnIfSingleBoardForWalking() {
  if (!ENABLE_SECOND_PCA9685) {
    Serial.println(F("[WARN] ENABLE_SECOND_PCA9685 is false: only 16/18 servos are driven (RR femur/tibia skipped)."));
  }
}

static void startSweepMode(uint32_t nowMs) {
  mode = MODE_SWEEP;
  sweepGoingRight = false;
  sweepHolding = false;
  sweepHoldStartMs = nowMs;
  servos.setAllTargetsServoDeg(SWEEP_LEFT_DEG);
  Serial.println(F("[SWEEP] Ramping to LEFT"));
}

static void handleCommand(const ParsedCommand& cmd, uint32_t nowMs) {
  if (cmd.kind == CMD_NONE) return;

  if (cmd.kind == CMD_HELP) {
    printHelp();
    return;
  }
  if (cmd.kind == CMD_STATUS) {
    printStatus();
    return;
  }
  if (cmd.kind == CMD_ESTOP) {
    triggerEmergencyStop();
    return;
  }

  if (mode == MODE_FAULT) {
    Serial.println(F("[FAULT] PCA9685 not initialized. Fix wiring/address and reboot."));
    return;
  }

  if (cmd.kind == CMD_RESUME) {
    if (servos.resume()) {
      mode = MODE_IDLE;
      Serial.println(F("[RESUME] PCA9685 awake, holding current pose."));
    }
    return;
  }

  if (servos.isEmergencyStopped()) {
    Serial.println(F("[ESTOP] Ignored while stopped. Send RESUME first."));
    return;
  }

  switch (cmd.kind) {
    case CMD_CENTER:
      mode = MODE_IDLE;
      gait.setVelocity({0.0f, 0.0f, 0.0f});
      servos.setAllNeutral();
      Serial.println(F("[CENTER] Ramping all active servos to neutral."));
      break;

    case CMD_SWEEP:
      startSweepMode(nowMs);
      break;

    case CMD_SET_SERVO:
      if (!servos.isServoActive(cmd.servoIdx)) {
        Serial.println(F("[WARN] Servo channel inactive (enable second PCA9685 for servos 16-17)."));
        break;
      }
      mode = MODE_MANUAL;
      servos.setTargetServoDeg(cmd.servoIdx, cmd.angleDeg);
      Serial.print(F("[SET] Servo "));
      Serial.print(cmd.servoIdx);
      Serial.print(F(" -> "));
      Serial.print(servos.targetServoDeg(cmd.servoIdx), 1);
      Serial.println(F(" deg"));
      break;

    case CMD_STAND:
      warnIfSingleBoardForWalking();
      gait.setVelocity({0.0f, 0.0f, 0.0f});
      mode = MODE_STAND;
      Serial.println(F("[STAND] Moving to IK standing stance."));
      break;

    case CMD_WALK:
      warnIfSingleBoardForWalking();
      gait.setVelocity(cmd.velocity);
      mode = gait.isMoving() ? MODE_WALK : MODE_STAND;
      Serial.print(F("[WALK] vx="));
      Serial.print(cmd.velocity.vxMmPerSec, 1);
      Serial.print(F(" vy="));
      Serial.print(cmd.velocity.vyMmPerSec, 1);
      Serial.print(F(" yaw="));
      Serial.println(cmd.velocity.yawDegPerSec, 1);
      break;

    case CMD_GAIT:
      gait.setGait(cmd.gait);
      Serial.print(F("[GAIT] Switched to "));
      Serial.println(gaitTypeName(cmd.gait));
      break;

    case CMD_POSE:
      bodyPose = cmd.pose;
      if (mode != MODE_WALK) {
        mode = MODE_STAND;
      }
      Serial.println(F("[POSE] Updated body pose."));
      break;

    case CMD_SLEW:
      servos.setMaxSlewDegPerSec(cmd.slewDegPerSec);
      Serial.print(F("[SLEW] Max speed set to "));
      Serial.print(servos.maxSlewDegPerSec(), 1);
      Serial.println(F(" deg/s"));
      break;

    case CMD_INVALID:
    default:
      Serial.println(F("[ERR] Invalid command. Send HELP for usage."));
      break;
  }
}

static void pollSerialCommands(uint32_t nowMs) {
  while (Serial.available() > 0) {
    char c = static_cast<char>(Serial.read());

    // Immediate single-key emergency stop without waiting for newline
    if (c == '!') {
      serialLineLen = 0;
      serialLineOverflow = false;
      triggerEmergencyStop();
      continue;
    }

    if (c == '\r' || c == '\n') {
      if (serialLineOverflow) {
        Serial.println(F("[ERR] Command line too long."));
        serialLineLen = 0;
        serialLineOverflow = false;
      } else if (serialLineLen > 0) {
        serialLineBuf[serialLineLen] = '\0';
        ParsedCommand cmd = parseCommandLine(serialLineBuf);
        handleCommand(cmd, nowMs);
        serialLineLen = 0;
      }
    } else if (serialLineLen < sizeof(serialLineBuf) - 1) {
      serialLineBuf[serialLineLen++] = c;
    } else {
      serialLineOverflow = true;
    }
  }
}

static void stepControlLoop(uint32_t nowMs, float dtSec) {
  if (mode == MODE_FAULT || mode == MODE_ESTOP) {
    return;
  }

  switch (mode) {
    case MODE_SWEEP:
      if (!sweepHolding) {
        if (servos.allTargetsReached(0.5f)) {
          sweepHolding = true;
          sweepHoldStartMs = nowMs;
        }
      } else if (nowMs - sweepHoldStartMs >= SWEEP_HOLD_MS) {
        sweepHolding = false;
        sweepGoingRight = !sweepGoingRight;
        float nextDeg = sweepGoingRight ? SWEEP_RIGHT_DEG : SWEEP_LEFT_DEG;
        servos.setAllTargetsServoDeg(nextDeg);
        Serial.println(sweepGoingRight ? F("[SWEEP] Ramping to RIGHT")
                                       : F("[SWEEP] Ramping to LEFT"));
      }
      break;

    case MODE_STAND: {
      Vec3 feet[NUM_LEGS];
      for (uint8_t leg = 0; leg < NUM_LEGS; ++leg) {
        feet[leg] = neutralFootPosition(kLegGeometries[leg]);
      }
      applyFeetViaIK(feet);
      break;
    }

    case MODE_WALK: {
      Vec3 feet[NUM_LEGS];
      bool inSwing[NUM_LEGS];
      gait.update(dtSec, kLegGeometries, feet, inSwing);
      applyFeetViaIK(feet);
      break;
    }

    case MODE_IDLE:
    case MODE_MANUAL:
    default:
      break;
  }

  servos.update(dtSec);
}

// =============================================================================
// ARDUINO ENTRYPOINTS
// =============================================================================

void setup() {
  Serial.begin(115200);

  if (PCA_OE_PIN >= 0) {
    pinMode(PCA_OE_PIN, OUTPUT);
    setHardwareOutputEnable(false);  // Keep PWM outputs disabled during init
  }

  Wire.begin(SDA_PIN, SCL_PIN);

  if (!servos.begin(ENABLE_SECOND_PCA9685, PCA9685_OSC_FREQ_HZ,
                    SERVO_PWM_FREQ_HZ)) {
    mode = MODE_FAULT;
    Serial.println(F("[FATAL] PCA9685 initialization failed!"));
    Serial.print(F("  Check I2C wiring (SDA="));
    Serial.print(SDA_PIN);
    Serial.print(F(", SCL="));
    Serial.print(SCL_PIN);
    Serial.print(F("), power, and address 0x"));
    Serial.print(PCA0_ADDR, HEX);
    if (ENABLE_SECOND_PCA9685) {
      Serial.print(F(" / 0x"));
      Serial.print(PCA1_ADDR, HEX);
    }
    Serial.println('.');
    return;
  }

  // Set Fast Mode I2C (400 kHz) AFTER Adafruit_I2CDevice::begin() finishes
  // so internal Wire.begin() calls cannot reset the clock back to 100 kHz.
  Wire.setClock(I2C_CLOCK_HZ);

  lastControlTickMs = millis();
  mode = MODE_IDLE;

  Serial.println(F("HEXAPOD CONTROLLER READY"));
  printStatus();
  printHelp();

  if (AUTO_START_SWEEP) {
    startSweepMode(lastControlTickMs);
  } else {
    Serial.println(F("Booting in SAFE IDLE (centered). Send SWEEP, STAND, or WALK to begin."));
  }
}

void loop() {
  uint32_t nowMs = millis();
  pollSerialCommands(nowMs);

  uint32_t elapsedMs = nowMs - lastControlTickMs;
  if (elapsedMs >= CONTROL_PERIOD_MS) {
    lastControlTickMs = nowMs;
    // Clamp dtSec so long pauses never create huge jumps in gait or slew
    float dtSec = clampFloat(static_cast<float>(elapsedMs) / 1000.0f, 0.001f, 0.1f);
    stepControlLoop(nowMs, dtSec);
  }
}
