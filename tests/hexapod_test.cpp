#include <assert.h>
#include <math.h>
#include <stdint.h>
#include <stdio.h>

#include "../CommandParser.h"
#include "../Config.h"
#include "../Gait.h"
#include "../Kinematics.h"
#include "../PwmMath.h"
#include "../ServoController.h"

using namespace hexapod;

namespace {

bool approxEq(float a, float b, float eps = 1e-3f) {
  return fabsf(a - b) <= eps;
}

class MockPwmDriver : public IPwmDriver {
 public:
  bool beginResult = true;
  uint32_t oscFreq = 25000000UL;
  float pwmFreq = 0.0f;
  uint8_t prescale = 121;
  bool forceInvalidPrescale = false;
  bool sleeping = false;

  int beginCalls = 0;
  int readPrescaleCalls = 0;
  int setPwmCalls = 0;
  int sleepCalls = 0;
  int wakeupCalls = 0;

  uint16_t lastOn[16] = {};
  uint16_t lastOff[16] = {};

  bool begin() override {
    ++beginCalls;
    return beginResult;
  }

  void setOscillatorFrequency(uint32_t freqHz) override { oscFreq = freqHz; }

  void setPWMFreq(float freqHz) override {
    pwmFreq = freqHz;
    if (!forceInvalidPrescale) {
      prescale = computePrescale(oscFreq, freqHz);
    }
  }

  uint8_t readPrescale() override {
    ++readPrescaleCalls;
    return prescale;
  }

  uint8_t setPWM(uint8_t channel, uint16_t onTick, uint16_t offTick) override {
    ++setPwmCalls;
    if (channel < 16) {
      lastOn[channel] = onTick;
      lastOff[channel] = offTick;
    }
    return 0;
  }

  void sleep() override {
    ++sleepCalls;
    sleeping = true;
  }

  void wakeup() override {
    ++wakeupCalls;
    sleeping = false;
  }
};

bool gLastOeState = false;
int gOeCallCount = 0;
void mockOeCallback(bool enabled) {
  gLastOeState = enabled;
  ++gOeCallCount;
}

void testPwmMath() {
  uint8_t ps = computePrescale(25000000UL, 50.0f);
  assert(ps == 121U);

  float usPerTick = computeUsPerTick(25000000UL, ps);
  assert(approxEq(usPerTick, 4.88f, 0.01f));

  // Floating-point angle -> us conversion with offset and clamping
  ServoConfig cfg{0, 0, 90.0f, -1, 30.0f, 150.0f, 1000.0f, 2000.0f, 15.0f};
  assert(approxEq(jointDegToServoDeg(0.0f, cfg), 90.0f));
  assert(approxEq(jointDegToServoDeg(20.0f, cfg), 70.0f));   // inverted
  assert(approxEq(jointDegToServoDeg(-200.0f, cfg), 150.0f));  // clamped high
  assert(approxEq(jointDegToServoDeg(200.0f, cfg), 30.0f));    // clamped low
  assert(approxEq(servoDegToMicroseconds(90.0f, cfg), 1515.0f));

  // NaN / Inf safety
  float nanVal = 0.0f / 0.0f;
  assert(isfinite(clampFloat(nanVal, 30.0f, 150.0f)));
  assert(approxEq(clampFloat(nanVal, 30.0f, 150.0f), 30.0f));

  // Staggered ticks stay within [0..4095] with distinct rising edges
  uint16_t pulseTicks = microsecondsToTicks(1500.0f, usPerTick);
  assert(pulseTicks == 307U);
  for (uint8_t ch = 0; ch < 16; ++ch) {
    uint16_t onTick = 0, offTick = 0;
    computeStaggeredOnOff(ch, pulseTicks, PWM_STAGGER_TICKS, onTick, offTick);
    assert(onTick == static_cast<uint16_t>(ch * PWM_STAGGER_TICKS));
    assert(offTick == static_cast<uint16_t>(onTick + pulseTicks));
    assert(offTick < PCA9685_RESOLUTION);
  }

  // Slew-rate limiter
  assert(approxEq(slewToward(90.0f, 150.0f, 10.0f), 100.0f));
  assert(approxEq(slewToward(90.0f, 95.0f, 10.0f), 95.0f));
  assert(approxEq(slewToward(90.0f, 30.0f, 10.0f), 80.0f));
}

void testServoControllerSingleAndDualBoard() {
  // 1. Missing primary PCA9685 must fail cleanly
  {
    MockPwmDriver d0;
    d0.beginResult = false;
    gLastOeState = true;
    ServoController ctrl(kServoConfigs, &d0, nullptr, mockOeCallback);
    assert(!ctrl.begin(false, PCA9685_OSC_FREQ_HZ, SERVO_PWM_FREQ_HZ));
    assert(!ctrl.isInitialized());
    assert(!gLastOeState);
  }

  // 2. Dual-board init puts driver 0 to sleep if driver 1 fails
  {
    MockPwmDriver d0, d1;
    d1.beginResult = false;
    ServoController ctrl(kServoConfigs, &d0, &d1, mockOeCallback);
    assert(!ctrl.begin(true, PCA9685_OSC_FREQ_HZ, SERVO_PWM_FREQ_HZ));
    assert(d0.sleeping);
    assert(!ctrl.isInitialized());
  }

  // 3. Single-board mode: 16 active servos, single prescale read, staggered PWM,
  //    smooth ramping, zero redundant writes when steady, and safe E-stop/resume
  {
    MockPwmDriver d0;
    ServoController ctrl(kServoConfigs, &d0, nullptr, mockOeCallback);
    assert(ctrl.begin(false, PCA9685_OSC_FREQ_HZ, SERVO_PWM_FREQ_HZ));
    assert(ctrl.isInitialized());
    assert(ctrl.activeServoCount() == 16);
    assert(d0.readPrescaleCalls == 1);  // Cached once!
    assert(d0.setPwmCalls == 16);       // Initial neutral write
    assert(gLastOeState == true);

    // Verify staggered ON ticks were written
    for (uint8_t ch = 0; ch < 16; ++ch) {
      assert(d0.lastOn[ch] == static_cast<uint16_t>(ch * PWM_STAGGER_TICKS));
      assert(d0.lastOff[ch] == static_cast<uint16_t>(d0.lastOn[ch] + 307U));
    }

    // Holding steady produces zero extra I2C writes or prescale reads
    ctrl.update(0.02f);
    ctrl.update(0.02f);
    assert(d0.readPrescaleCalls == 1);
    assert(d0.setPwmCalls == 16);

    // Smooth slew ramping: 180 deg/s * 0.02 s = 3.6 deg per step
    ctrl.setMaxSlewDegPerSec(180.0f);
    ctrl.setAllTargetsServoDeg(150.0f);
    assert(!ctrl.allTargetsReached());
    ctrl.update(0.02f);
    assert(approxEq(ctrl.currentServoDeg(0), 93.6f, 0.05f));
    assert(d0.readPrescaleCalls == 1);  // Still never re-read prescale!

    // Emergency stop mid-ramp cuts OE, writes full-off to all 16 ch, sleeps
    ctrl.emergencyStop();
    assert(ctrl.isEmergencyStopped());
    assert(gLastOeState == false);
    assert(d0.sleeping == true);
    for (uint8_t ch = 0; ch < 16; ++ch) {
      assert(d0.lastOn[ch] == 0U);
      assert(d0.lastOff[ch] == PCA9685_FULL_OFF);
    }

    // Updates while stopped do nothing
    int callsAfterStop = d0.setPwmCalls;
    float degAtStop = ctrl.currentServoDeg(0);
    ctrl.update(0.02f);
    assert(d0.setPwmCalls == callsAfterStop);
    assert(approxEq(ctrl.currentServoDeg(0), degAtStop));

    // Resume wakes chip, cancels stale 150 deg target (holds degAtStop), re-enables OE
    assert(ctrl.resume());
    assert(!ctrl.isEmergencyStopped());
    assert(!d0.sleeping);
    assert(gLastOeState == true);
    assert(approxEq(ctrl.targetServoDeg(0), degAtStop));
    assert(ctrl.allTargetsReached());
  }

  // 4. Dual-board mode activates all 18 servos
  {
    MockPwmDriver d0, d1;
    ServoController ctrl(kServoConfigs, &d0, &d1, mockOeCallback);
    assert(ctrl.begin(true, PCA9685_OSC_FREQ_HZ, SERVO_PWM_FREQ_HZ));
    assert(ctrl.activeServoCount() == TOTAL_SERVOS);
    assert(d0.readPrescaleCalls == 1);
    assert(d1.readPrescaleCalls == 1);
    assert(d0.setPwmCalls == 16);
    assert(d1.setPwmCalls == 2);
  }
}

void testKinematicsRoundTrip() {
  // Neutral kinematic pose (0,0,0) places foot at r = L_coxa + L_femur, z = -L_tibia
  for (uint8_t leg = 0; leg < NUM_LEGS; ++leg) {
    const LegGeometry& g = kLegGeometries[leg];
    LegAngles zero{0.0f, 0.0f, 0.0f, true};
    Vec3 foot = solveLegFK(zero, g);
    Vec3 expected = neutralFootPosition(g, g.coxaLen + g.femurLen, g.tibiaLen);
    assert(approxEq(foot.x, expected.x, 1e-2f));
    assert(approxEq(foot.y, expected.y, 1e-2f));
    assert(approxEq(foot.z, expected.z, 1e-2f));

    LegAngles solved = solveLegIK(foot, g);
    assert(solved.reachable);
    assert(approxEq(solved.coxaDeg, 0.0f, 1e-2f));
    assert(approxEq(solved.femurDeg, 0.0f, 1e-2f));
    assert(approxEq(solved.tibiaDeg, 0.0f, 1e-2f));
  }

  // Test IK -> FK round-trip across shifted/tilted body poses for all 6 legs
  BodyPose poses[] = {
      {0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f},
      {15.0f, -10.0f, 15.0f, 8.0f, -6.0f, 10.0f},
      {-12.0f, 12.0f, -15.0f, -10.0f, 9.0f, -8.0f},
  };

  for (const BodyPose& pose : poses) {
    for (uint8_t leg = 0; leg < NUM_LEGS; ++leg) {
      const LegGeometry& g = kLegGeometries[leg];
      Vec3 footWorld = neutralFootPosition(g);
      Vec3 footBody = worldFootToBodyFrame(footWorld, pose);
      LegAngles ang = solveLegIK(footBody, g);
      assert(ang.reachable);
      Vec3 recon = solveLegFK(ang, g);
      assert(approxEq(recon.x, footBody.x, 0.05f));
      assert(approxEq(recon.y, footBody.y, 0.05f));
      assert(approxEq(recon.z, footBody.z, 0.05f));
    }
  }

  // Out-of-reach target flags reachable = false without producing NaN
  Vec3 farFoot{1000.0f, 1000.0f, -500.0f};
  LegAngles farAng = solveLegIK(farFoot, kLegGeometries[LEG_FL]);
  assert(!farAng.reachable);
  assert(isfinite(farAng.coxaDeg) && isfinite(farAng.femurDeg) &&
         isfinite(farAng.tibiaDeg));
}

void testGaitScheduler() {
  GaitScheduler g;
  Vec3 feet[NUM_LEGS];
  bool inSwing[NUM_LEGS];

  // Stationary command holds neutral feet with zero swing
  g.setVelocity({0.0f, 0.0f, 0.0f});
  g.update(0.02f, kLegGeometries, feet, inSwing);
  for (uint8_t leg = 0; leg < NUM_LEGS; ++leg) {
    assert(!inSwing[leg]);
    Vec3 n = neutralFootPosition(kLegGeometries[leg]);
    assert(approxEq(feet[leg].x, n.x, 1e-3f));
    assert(approxEq(feet[leg].y, n.y, 1e-3f));
    assert(approxEq(feet[leg].z, n.z, 1e-3f));
  }

  auto verifyGaitSwingCounts = [&](GaitType type, int expectedSwinging) {
    g.setGait(type);
    g.setCycleSec(1.2f);
    g.setStepHeightMm(25.0f);
    g.setVelocity({40.0f, 0.0f, 10.0f});
    g.resetPhase();

    float maxLiftSeen = 0.0f;
    int exactMatches = 0;
    // Step through full cycle at 50 Hz
    for (int step = 0; step < 60; ++step) {
      g.update(0.02f, kLegGeometries, feet, inSwing);
      int swinging = 0;
      for (uint8_t leg = 0; leg < NUM_LEGS; ++leg) {
        if (inSwing[leg]) ++swinging;
        Vec3 n = neutralFootPosition(kLegGeometries[leg]);
        float lift = feet[leg].z - n.z;
        assert(lift >= -1e-3f && lift <= 25.01f);
        if (lift > maxLiftSeen) maxLiftSeen = lift;

        // Every generated gait target must remain IK-reachable
        LegAngles ang = solveLegIK(feet[leg], kLegGeometries[leg]);
        assert(ang.reachable);
      }
      // Never lift more legs than the gait allows (preserves static stability)
      assert(swinging <= expectedSwinging);
      float fracToSixth = fabsf(g.phase() * 6.0f - roundf(g.phase() * 6.0f));
      if (fracToSixth > 1e-4f) {
        assert(swinging == expectedSwinging);
        ++exactMatches;
      }
    }
    assert(exactMatches >= 54);
    assert(maxLiftSeen > 22.0f);
  };

  verifyGaitSwingCounts(GAIT_TRIPOD, 3);
  verifyGaitSwingCounts(GAIT_WAVE, 1);
  verifyGaitSwingCounts(GAIT_RIPPLE, 2);
}

void testCommandParser() {
  assert(parseCommandLine("").kind == CMD_NONE);
  assert(parseCommandLine("   ").kind == CMD_NONE);
  assert(parseCommandLine("stop").kind == CMD_ESTOP);
  assert(parseCommandLine("!").kind == CMD_ESTOP);
  assert(parseCommandLine("RESUME").kind == CMD_RESUME);
  assert(parseCommandLine("center").kind == CMD_CENTER);
  assert(parseCommandLine("sweep").kind == CMD_SWEEP);
  assert(parseCommandLine("stand").kind == CMD_STAND);
  assert(parseCommandLine("status").kind == CMD_STATUS);
  assert(parseCommandLine("help").kind == CMD_HELP);

  ParsedCommand setCmd = parseCommandLine("SET 5 123.5");
  assert(setCmd.kind == CMD_SET_SERVO);
  assert(setCmd.servoIdx == 5);
  assert(approxEq(setCmd.angleDeg, 123.5f));

  ParsedCommand walkCmd = parseCommandLine("walk 40 -15 12");
  assert(walkCmd.kind == CMD_WALK);
  assert(approxEq(walkCmd.velocity.vxMmPerSec, 40.0f));
  assert(approxEq(walkCmd.velocity.vyMmPerSec, -15.0f));
  assert(approxEq(walkCmd.velocity.yawDegPerSec, 12.0f));

  ParsedCommand gaitCmd = parseCommandLine("GAIT ripple");
  assert(gaitCmd.kind == CMD_GAIT);
  assert(gaitCmd.gait == GAIT_RIPPLE);

  ParsedCommand poseCmd = parseCommandLine("POSE 50 -50 100 40 -40 40");
  assert(poseCmd.kind == CMD_POSE);
  assert(approxEq(poseCmd.pose.x, MAX_BODY_SHIFT_XY_MM));
  assert(approxEq(poseCmd.pose.y, -MAX_BODY_SHIFT_XY_MM));
  assert(approxEq(poseCmd.pose.z, MAX_BODY_SHIFT_Z_MM));
  assert(approxEq(poseCmd.pose.rollDeg, MAX_BODY_TILT_DEG));
  assert(approxEq(poseCmd.pose.pitchDeg, -MAX_BODY_TILT_DEG));
  assert(approxEq(poseCmd.pose.yawDeg, MAX_BODY_TILT_DEG));

  // Malformed / NaN / out-of-range inputs rejected
  assert(parseCommandLine("SET 18 90").kind == CMD_INVALID);
  assert(parseCommandLine("SET 0 nan").kind == CMD_INVALID);
  assert(parseCommandLine("WALK inf 0 0").kind == CMD_INVALID);
  assert(parseCommandLine("GAIT gallop").kind == CMD_INVALID);
  assert(parseCommandLine("SLEW 5").kind == CMD_INVALID);
  assert(parseCommandLine("SET 0 90 extra").kind == CMD_INVALID);
}

}  // namespace

int main() {
  testPwmMath();
  testServoControllerSingleAndDualBoard();
  testKinematicsRoundTrip();
  testGaitScheduler();
  testCommandParser();
  printf("ALL HEXAPOD TESTS PASSED\n");
  return 0;
}
