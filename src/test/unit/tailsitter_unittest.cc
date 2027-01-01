/*
 * This file is part of Betaflight.
 *
 * Betaflight is free software. You can redistribute this software
 * and/or modify this software under the terms of the GNU General
 * Public License as published by the Free Software Foundation,
 * either version 3 of the License, or (at your option) any later
 * version.
 *
 * Betaflight is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.
 *
 * See the GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public
 * License along with this software.
 *
 * If not, see <http://www.gnu.org/licenses/>.
 */

extern "C" {
#include "platform.h"

#include "build/debug.h"
#include "fc/core.h"
#include "fc/rc.h"
#include "fc/runtime_config.h"
#include "flight/failsafe.h"
#include "flight/imu.h"
#include "flight/pid.h"
#include "flight/tailsitter.h"
#include "pg/pg_ids.h"
#include "pg/tailsitter.h"
#include "sensors/acceleration.h"
#include "sensors/gyro.h"
#include "rx/rx.h"

acc_t acc;
gyro_t gyro;
matrix33_t rMat;
attitudeEulerAngles_t attitude;
imuConfig_t imuConfig_System;
int16_t debug[DEBUG16_VALUE_COUNT];
uint8_t debugMode;
uint16_t flightModeFlags;
uint8_t armingFlags;
static bool boxes[CHECKBOX_ITEM_COUNT];
static bool receiver, failsafe, fixedWing, validImu;
static float stick[3], rates[3], ff[3];
static uint8_t throttle;

bool IS_RC_MODE_ACTIVE(boxId_e box) { return boxes[box]; }
timeUs_t micros(void) { return acc.lastSampleUs; }
bool imuAttitudeIsFresh(timeUs_t) { return validImu; }
bool accIsCalibrationComplete(void) { return true; }
bool rxAreFlightChannelsValid(void) { return receiver; }
bool failsafeIsActive(void) { return failsafe; }
bool isFixedWing(void) { return fixedWing; }
bool featureIsEnabled(const uint32_t) { return false; }
bool sensors(uint32_t mask) { return mask == SENSOR_ACC; }
float getRcDeflection(int axis) { return stick[axis]; }
float getRcDeflectionAbs(int axis) { return fabsf(stick[axis]); }
float getMaxRcRate(int) { return 500.0f; }
float getSetpointRate(int axis) { return rates[axis]; }
float getFeedforward(int axis) { return ff[axis]; }
uint8_t calculateThrottlePercentAbs(void) { return throttle; }
}

#include "gtest/gtest.h"

class TailsitterTest : public ::testing::Test {
protected:
    timeUs_t now = 200000;
    pidProfile_t profile{};
    tailsitterCommand_t command{};

    void orient(float tilt) {
        rMat.m[NWU_U][X] = sinf(DEGREES_TO_RADIANS(tilt));
        rMat.m[NWU_U][Y] = 0.0f;
        rMat.m[NWU_U][Z] = cosf(DEGREES_TO_RADIANS(tilt));
    }

    void step() {
        now += 10000;
        acc.lastSampleUs = now;
        tailsitterUpdate(now, &profile, 5.0f, &command);
    }

    void SetUp() override {
        pgResetAll();
        tailsitterSetSwitchAssigned(true);
        imuConfigMutable()->small_angle = 25;
        fixedWing = validImu = receiver = true;
        failsafe = false;
        armingFlags = flightModeFlags = 0;
        memset(boxes, 0, sizeof(boxes));
        memset(stick, 0, sizeof(stick));
        memset(rates, 0, sizeof(rates));
        memset(ff, 0, sizeof(ff));
        memset(&gyro, 0, sizeof(gyro));
        debugMode = DEBUG_TAILSITTER;
        throttle = 45;
        acc.isAccelUpdatedAtLeastOnce = true;
        orient(0);
        step();
    }

    void armHover() {
        boxes[BOXTAILSITTERHOVER] = true;
        orient(90);
        armingFlags = ARMED;
        step();
        ASSERT_TRUE(tailsitterActive());
    }

    void followReference(int n) {
        for (int i = 0; i < n; i++) {
            orient(debug[1] * 0.1f);
            step();
        }
    }
};

TEST_F(TailsitterTest, LevelWingCanArmAndRearmDirectlyIntoAngleHover)
{
    boxes[BOXTAILSITTERHOVER] = true;
    flightModeFlags = ANGLE_MODE;
    for (int attempt = 0; attempt < 2; ++attempt) {
        ASSERT_EQ(0, tailsitterArmingBlocker(now));
        armingFlags = ARMED;
        step();
        EXPECT_TRUE(tailsitterInHover());
        EXPECT_FLOAT_EQ(90.0f, tailsitterReferenceAngleDeg());
        EXPECT_FLOAT_EQ(1.0f, command.weight);
        EXPECT_LT(command.rate.y, 0.0f);
        armingFlags = 0;
        step();
    }
}

TEST_F(TailsitterTest, TailArmingSeparatesModeAndReceiverErrorsFromTilt)
{
    boxes[BOXTAILSITTERHOVER] = true;
    orient(35);
    EXPECT_EQ(ARMING_DISABLED_ANGLE, tailsitterArmingBlocker(now));
    orient(90);
    EXPECT_EQ(0, tailsitterArmingBlocker(now));
    EXPECT_EQ(ARMING_DISABLED_TAIL_MODE, tailsitterArmingBlocker(now + 150000));
    boxes[BOXLAUNCH] = true;
    EXPECT_EQ(ARMING_DISABLED_TAIL_MODE, tailsitterArmingBlocker(now));
    boxes[BOXLAUNCH] = false;
    orient(-90);
    EXPECT_EQ(ARMING_DISABLED_ANGLE, tailsitterArmingBlocker(now));
    orient(90);
    validImu = false;
    EXPECT_EQ(ARMING_DISABLED_TAIL_MODE, tailsitterArmingBlocker(now));
    validImu = true;
    boxes[BOXFAILSAFE] = true;
    EXPECT_TRUE(tailsitterHoverRequested());
    flightModeFlags = FAILSAFE_MODE;
    EXPECT_EQ(ARMING_DISABLED_BOXFAILSAFE, tailsitterArmingBlocker(now));
    flightModeFlags = 0;
    boxes[BOXFAILSAFE] = false;
    failsafe = true;
    EXPECT_EQ(ARMING_DISABLED_FAILSAFE, tailsitterArmingBlocker(now));
    fixedWing = false;
    EXPECT_FALSE(tailsitterHoverRequested());
    fixedWing = true;
    boxes[BOXTAILSITTERHOVER] = false;
    EXPECT_FALSE(tailsitterHoverRequested());
}

TEST_F(TailsitterTest, NeutralAcroAtFlightPowerCommandsZeroRateDespiteTiltAndDrift)
{
    tailsitterConfigMutable()->thrustTrimDeg = 7;
    armHover();
    throttle = 60;
    gyro.gyroADCf[FD_PITCH] = -4.0f;
    gyro.gyroADCf[FD_YAW] = 2.0f;
    for (float pitch : {83.0f, 72.0f, 56.0f, 40.0f, 89.0f, 92.0f, 110.0f}) {
        orient(pitch);
        for (int i = 0; i < 100; ++i) {
            step();
            ASSERT_TRUE(tailsitterInHover());
            EXPECT_FLOAT_EQ(1.0f, command.weight);
            EXPECT_FLOAT_EQ(0.0f, vector3NormSq(&command.rate));
            EXPECT_FLOAT_EQ(0.0f, vector3NormSq(&command.feedforward));
        }
    }
}

TEST_F(TailsitterTest, AcroThroughVerticalUsesBodyRatesAndFeedforward)
{
    armHover();
    rates[0] = 35;
    rates[1] = -24;
    rates[2] = 89;
    ff[0] = 3;
    ff[1] = -2;
    ff[2] = 4;
    for (float pitch : {75.0f, 89.0f, 90.0f, 91.0f, 105.0f}) {
        orient(pitch);
        step();
        EXPECT_FLOAT_EQ(1.0f, command.weight);
        EXPECT_NEAR(35, command.rate.x, 0.01);
        EXPECT_NEAR(-24, command.rate.y, 0.01);
        EXPECT_NEAR(89, command.rate.z, 0.01);
        EXPECT_NEAR(3, command.feedforward.x, 0.01);
        EXPECT_NEAR(-2, command.feedforward.y, 0.01);
        EXPECT_NEAR(4, command.feedforward.z, 0.01);
    }
}

TEST_F(TailsitterTest, AngleRestoresOnBothSidesOfVerticalAndHonorsSticks)
{
    flightModeFlags = ANGLE_MODE;
    armHover();
    orient(80);
    step();
    EXPECT_LT(command.rate.y, -40);
    orient(100);
    step();
    EXPECT_GT(command.rate.y, 40);
    orient(90);
    stick[FD_ROLL] = 0.5f;
    rates[FD_ROLL] = stick[FD_ROLL] * getMaxRcRate(FD_ROLL);
    step();
    EXPECT_LT(command.rate.z, -30);
    stick[FD_ROLL] = 0;
    rates[FD_ROLL] = stick[FD_ROLL] * getMaxRcRate(FD_ROLL);
    stick[FD_PITCH] = -0.5f;
    rates[FD_PITCH] = stick[FD_PITCH] * getMaxRcRate(FD_PITCH);
    step();
    EXPECT_LT(command.rate.y, -30);
    stick[FD_PITCH] = 0;
    rates[FD_PITCH] = stick[FD_PITCH] * getMaxRcRate(FD_PITCH);
    rates[FD_YAW] = 50;
    step();
    EXPECT_NEAR(command.rate.x, 50, 0.01);
}

TEST_F(TailsitterTest, AssistWaitsForMeasuredAttitudeAndReverses)
{
    flightModeFlags = ANGLE_MODE;
    armingFlags = ARMED;
    step();
    boxes[BOXTAILSITTERHOVER] = true;
    step();
    for (int i = 0; i < 100; i++) step();
    EXPECT_LT(debug[1], 115); // Stalled at the 10-degree tracking gate.
    EXPECT_EQ(debug[0], 1);
    followReference(130);
    EXPECT_GT(debug[1], 400);
    const int before = debug[1];
    boxes[BOXTAILSITTERHOVER] = false;
    step();
    EXPECT_NEAR(before, debug[1], 4);
    EXPECT_EQ(debug[0], 3);
    followReference(230);
    EXPECT_FALSE(tailsitterActive());
    EXPECT_FLOAT_EQ(0, command.weight);
    EXPECT_FLOAT_EQ(tailsitterForwardFlightWeight(), 1);
}

TEST_F(TailsitterTest, ReachesHoverAndReturnsAfterDwell)
{
    flightModeFlags = ANGLE_MODE;
    armingFlags = ARMED;
    step();
    boxes[BOXTAILSITTERHOVER] = true;
    step();
    followReference(420);
    EXPECT_EQ(debug[0], 2);
    EXPECT_NEAR(tailsitterForwardFlightWeight(), 0, 0.001f);
    EXPECT_FLOAT_EQ(1, command.weight);
    boxes[BOXTAILSITTERHOVER] = false;
    step();
    followReference(350);
    EXPECT_FALSE(tailsitterActive());
}

TEST_F(TailsitterTest, InterruptedCruiseHandoverBlendsFromCurrentWeightAndRestartsDwell)
{
    flightModeFlags = ANGLE_MODE;
    armHover();
    boxes[BOXTAILSITTERHOVER] = false;
    for (int i = 0; i < 400 && command.weight > 0.1f; ++i) {
        followReference(1);
    }
    ASSERT_LE(command.weight, 0.1f);
    ASSERT_GT(command.weight, 0.0f);

    orient(15);
    step();
    orient(0);
    step();
    // Each 10 ms sample can transfer at most 1/25 of full authority.
    for (int i = 0; i < 25; ++i) {
        ASSERT_FALSE(tailsitterInCruise());
        const float previous = command.weight;
        step();
        ASSERT_NEAR(command.weight, previous, 0.04001f);
    }
    EXPECT_TRUE(tailsitterInCruise());
    EXPECT_FLOAT_EQ(0.0f, command.weight);
}

TEST_F(TailsitterTest, CruiseHandoverWaitsForTiltRateToSettle)
{
    flightModeFlags = ANGLE_MODE;
    armHover();
    boxes[BOXTAILSITTERHOVER] = false;
    gyro.gyroADCf[FD_PITCH] = 40;
    stick[FD_ROLL] = 1;
    rates[FD_ROLL] = getMaxRcRate(FD_ROLL);
    followReference(350);
    ASSERT_EQ(TS_TO_CRUISE, tailsitterState());
    EXPECT_GT(command.rate.x, 100);
    gyro.gyroADCf[FD_PITCH] = 0;
    followReference(30);
    EXPECT_TRUE(tailsitterInCruise());
}

TEST_F(TailsitterTest, DisarmedFrameSelectionAndArmingDoNotCommandRotation)
{
    tailsitterConfigMutable()->thrustTrimDeg = 7;
    flightModeFlags = ANGLE_MODE;
    for (bool hover : {true, false, true, false}) {
        boxes[BOXTAILSITTERHOVER] = hover;
        step();
        EXPECT_FLOAT_EQ(hover ? 83 : 0, tailsitterReferenceAngleDeg());
        EXPECT_FLOAT_EQ(0, command.weight);
        EXPECT_EQ(0, debug[5]);
    }
    boxes[BOXTAILSITTERHOVER] = true;
    orient(83);
    armingFlags = ARMED;
    step();
    EXPECT_TRUE(tailsitterInHover());
    EXPECT_NEAR(0, command.rate.y, 0.01f);
    EXPECT_EQ(0, debug[5]);
    boxes[BOXTAILSITTERHOVER] = false;
    step();
    followReference(90);
    armingFlags = 0;
    step();
    EXPECT_FLOAT_EQ(0, tailsitterReferenceAngleDeg());
    orient(0);
    armingFlags = ARMED;
    step();
    EXPECT_TRUE(tailsitterInCruise());
    EXPECT_EQ(0, debug[5]);
}

TEST_F(TailsitterTest, VerticalArmUsesSmallAngleAboutTheTrimmedAxis)
{
    boxes[BOXTAILSITTERHOVER] = true;
    tailsitterConfigMutable()->thrustTrimDeg = 7;
    orient(62);
    EXPECT_EQ(0, tailsitterArmingBlocker(now));
    imuConfigMutable()->small_angle = 5;
    EXPECT_EQ(ARMING_DISABLED_ANGLE, tailsitterArmingBlocker(now));
    orient(79);
    EXPECT_EQ(0, tailsitterArmingBlocker(now));
    imuConfigMutable()->small_angle = IMU_SMALL_ANGLE_MAX;
    orient(-97);
    EXPECT_EQ(0, tailsitterArmingBlocker(now));
    receiver = false;
    EXPECT_EQ(ARMING_DISABLED_RX_FAILSAFE, tailsitterArmingBlocker(now));
}

TEST_F(TailsitterTest, AcroSwitchActsAtIdleWithoutLevelingOrWaitingForTheAttitudeLoop)
{
    armingFlags = ARMED;
    orient(180);
    throttle = 0;
    step();
    for (bool hover : {true, false, true}) {
        boxes[BOXTAILSITTERHOVER] = hover;
        now += 125;
        tailsitterUpdate(now, &profile, 5, &command);
        EXPECT_EQ(hover, tailsitterInHover());
        EXPECT_EQ(!hover, tailsitterInCruise());
        EXPECT_EQ(0, debug[5]);
        EXPECT_FLOAT_EQ(0, vector3NormSq(&command.rate));
    }
    rates[FD_YAW] = -200;
    stick[FD_ROLL] = 1;
    step();
    EXPECT_FLOAT_EQ(-200, command.rate.z);
    boxes[BOXTAILSITTERHOVER] = false;
    step();
    EXPECT_TRUE(tailsitterInCruise());
}

TEST_F(TailsitterTest, AcroToAngleLevelsImmediatelyAndUsesTheRateCurve)
{
    armHover();
    orient(65);
    step();
    EXPECT_FLOAT_EQ(0, vector3NormSq(&command.rate));
    flightModeFlags = ANGLE_MODE;
    step();
    EXPECT_TRUE(tailsitterInHover());
    EXPECT_NEAR(-121, command.rate.y, 1);
    EXPECT_EQ(0, debug[5]);
    orient(90);
    stick[FD_PITCH] = 0.5f;
    rates[FD_PITCH] = 100;
    step();
    EXPECT_NEAR(25, command.rate.y, .1);
}

TEST_F(TailsitterTest, AngleKeepsLevelingAfterOvershoot)
{
    flightModeFlags = ANGLE_MODE;
    armingFlags = ARMED;
    step();
    boxes[BOXTAILSITTERHOVER] = true;
    followReference(365);
    ASSERT_TRUE(tailsitterInHover());
    for (float pitch : {71.0f, 115.0f, 205.0f, 270.0f, 78.0f, 62.0f}) {
        orient(pitch);
        for (int i = 0; i < 350; i++) step();
        EXPECT_TRUE(tailsitterInHover());
        const float error = constrainf(pitch - 90, -90, 90);
        EXPECT_NEAR(5 * RADIANS_TO_DEGREES(sinf(DEGREES_TO_RADIANS(error))), command.rate.y, .1f);
        EXPECT_EQ(0, debug[5]);
    }
    flightModeFlags = 0;
    step();
    EXPECT_FLOAT_EQ(0, vector3NormSq(&command.rate));
}

TEST_F(TailsitterTest, ZeroThrottleNeverDelaysOrCancelsAssistance)
{
    flightModeFlags = ANGLE_MODE;
    armingFlags = ARMED;
    throttle = 0;
    step();
    boxes[BOXTAILSITTERHOVER] = true;
    followReference(120);
    EXPECT_EQ(debug[0], 1);
    EXPECT_GT(debug[1], 280);
    throttle = 50;
    followReference(80);
    throttle = 0;
    followReference(220);
    EXPECT_TRUE(tailsitterInHover());
    boxes[BOXTAILSITTERHOVER] = false;
    followReference(100);
    EXPECT_EQ(debug[0], 3);
    EXPECT_NEAR(600, debug[1], 4);
    throttle = 45;
    followReference(250);
    EXPECT_TRUE(tailsitterInCruise());
}

TEST_F(TailsitterTest, SlowTrackedTransitionOutlastsNominalTimeout)
{
    tailsitterConfigMutable()->rateToHoverDps = 10;
    flightModeFlags = ANGLE_MODE;
    armingFlags = ARMED;
    step();
    boxes[BOXTAILSITTERHOVER] = true;
    followReference(850);
    EXPECT_EQ(debug[0], 1);
    EXPECT_NEAR(850, debug[1], 2);
    followReference(100);
    EXPECT_TRUE(tailsitterInHover());
}

TEST_F(TailsitterTest, PitchRateUsesOnlyAcceptedMotionAndRestartsAfterGap)
{
    flightModeFlags = ANGLE_MODE;
    tailsitterConfigMutable()->rateToCruiseDps = 180;
    tailsitterConfigMutable()->rateToHoverDps = 180;
    armHover();
    boxes[BOXTAILSITTERHOVER] = false;
    step();
    EXPECT_NEAR(180, debug[5] * .1f, 0.1);
    EXPECT_NEAR(189, command.rate.y, .1);
    now += 17000;
    acc.lastSampleUs = now;
    tailsitterUpdate(now, &profile, 5, &command);
    EXPECT_NEAR(851, debug[1], 1);
    EXPECT_EQ(1800, debug[5]);
    now += 60000;
    step();
    EXPECT_NEAR(851, debug[1], 1);
    EXPECT_EQ(0, debug[5]);
    EXPECT_NEAR(24.3f, command.rate.y, 0.1);
    boxes[BOXTAILSITTERHOVER] = true;
    followReference(2);
    EXPECT_EQ(-1800, debug[5]);
    followReference(1);
    EXPECT_NEAR(-1260, debug[5], 1);
    followReference(1);
    EXPECT_EQ(0, debug[5]);
    boxes[BOXTAILSITTERHOVER] = false;
    for (int i = 0; i < 12; ++i) step();
    EXPECT_EQ(0, debug[5]);
    EXPECT_GT(command.rate.y, 45);
    EXPECT_LT(command.rate.y, 60);
}

TEST_F(TailsitterTest, OrientationChangesOnlyPilotTilt)
{
    flightModeFlags = ANGLE_MODE;
    armHover();
    stick[FD_PITCH] = 1;
    rates[FD_PITCH] = stick[FD_PITCH] * getMaxRcRate(FD_PITCH);
    for (auto orientation : {TAILSITTER_BELLY, TAILSITTER_LEFT_WING, TAILSITTER_RIGHT_WING}) {
        tailsitterConfigMutable()->pilotOrientation = orientation;
        step();
        const float strength = RADIANS_TO_DEGREES(5.0f * sinf(DEGREES_TO_RADIANS(25)));
        EXPECT_NEAR(command.rate.y, orientation == TAILSITTER_BELLY ? strength : 0, .01);
        EXPECT_NEAR(command.rate.z, orientation == TAILSITTER_BELLY ? 0 : orientation == TAILSITTER_LEFT_WING ? strength : -strength, .01);
        EXPECT_FLOAT_EQ(90, tailsitterReferenceAngleDeg());
    }
    stick[FD_ROLL] = 1;
    rates[FD_ROLL] = stick[FD_ROLL] * getMaxRcRate(FD_ROLL);
    step();
    EXPECT_LE(vector3Norm(&command.rate), 125.0f);
}

TEST_F(TailsitterTest, PilotRotationWaitsForTrackingAndContinuesWithoutASwitchEdge)
{
    flightModeFlags = ANGLE_MODE;
    armingFlags = ARMED;
    step();
    boxes[BOXTAILSITTERHOVER] = true;
    throttle = 0;
    for (int i = 0; i < 400; ++i) step();
    ASSERT_EQ(TS_TO_HOVER, tailsitterState());
    EXPECT_TRUE(tailsitterHoverRequested());
    EXPECT_EQ(0, debug[5]);
    const float paused = tailsitterReferenceAngleDeg();
    EXPECT_NEAR(10, paused, .3f);
    throttle = 65;
    followReference(100);
    EXPECT_NEAR(paused + 25, tailsitterReferenceAngleDeg(), .1f);
    stick[FD_PITCH] = 1;
    rates[FD_PITCH] = getMaxRcRate(FD_PITCH);
    followReference(1);
    EXPECT_GT(command.rate.y, 0);
    EXPECT_LE(vector3Norm(&command.rate), 1.5f * tailsitterConfig()->rateToHoverDps + .01f);
    boxes[BOXTAILSITTERHOVER] = false;
    followReference(1);
    EXPECT_EQ(TS_TO_CRUISE, tailsitterState());
    EXPECT_EQ(300, debug[5]);
    boxes[BOXTAILSITTERHOVER] = true;
    rates[FD_PITCH] = stick[FD_PITCH] = 0;
    followReference(300);
    EXPECT_TRUE(tailsitterInHover());
}

TEST_F(TailsitterTest, HeldReferenceLevelsEvenWhenInverted)
{
    flightModeFlags = ANGLE_MODE;
    armHover();
    boxes[BOXTAILSITTERHOVER] = false;
    followReference(50);
    const float held = tailsitterReferenceAngleDeg();
    orient(held + 180);
    for (int i = 0; i < 350; ++i) step();
    ASSERT_EQ(TS_TO_CRUISE, tailsitterState());
    EXPECT_FLOAT_EQ(held, tailsitterReferenceAngleDeg());
    EXPECT_EQ(0, debug[5]);
    EXPECT_GT(vector3Norm(&command.rate), 250);
    orient(held - 25);
    step();
    EXPECT_LT(command.rate.y, -100);
    followReference(320);
    EXPECT_TRUE(tailsitterInCruise());
}

TEST_F(TailsitterTest, FreshAttitudeResumesSelectedHoverEvenWhenTumbled)
{
    flightModeFlags = ANGLE_MODE;
    armHover();
    validImu = false;
    step();
    validImu = true;
    orient(-80);
    step();
    EXPECT_TRUE(tailsitterInHover());
    EXPECT_TRUE(tailsitterHoverRequested());
    EXPECT_GT(vector3Norm(&command.rate), 250);
}

TEST_F(TailsitterTest, BankAloneCannotInitiateHoverOnWingHandback)
{
    flightModeFlags = ANGLE_MODE;
    armHover();
    flightModeFlags |= LAUNCH_MODE;
    step();
    ASSERT_EQ(TS_ABORTED, tailsitterState());
    flightModeFlags = ANGLE_MODE;
    orient(0);
    rMat.m[NWU_U][Y] = sinf(DEGREES_TO_RADIANS(60));
    rMat.m[NWU_U][Z] = .5f;
    EXPECT_FALSE(tailsitterHoverRequested());
    step();
    EXPECT_TRUE(tailsitterInCruise());
    EXPECT_FLOAT_EQ(0, command.weight);
    boxes[BOXTAILSITTERHOVER] = false;
    step();
    boxes[BOXTAILSITTERHOVER] = true;
    step();
    EXPECT_EQ(TS_TO_HOVER, tailsitterState());
}

TEST_F(TailsitterTest, SensorLossUsesGyroRatesAndFailsafeStillTakesPriority)
{
    flightModeFlags = ANGLE_MODE;
    armHover();
    boxes[BOXTAILSITTERHOVER] = false;
    followReference(20);
    validImu = false;
    rates[FD_PITCH] = -30;
    step();
    EXPECT_EQ(debug[0], 5);
    EXPECT_EQ(debug[3], 1);
    EXPECT_FLOAT_EQ(1, command.weight);
    EXPECT_FLOAT_EQ(0, command.rate.y);
    EXPECT_FLOAT_EQ(0, vector3NormSq(&command.feedforward));
    step();
    EXPECT_FLOAT_EQ(-30, command.rate.y);
    // The FC can rotate after the fault, or report a non-finite attitude.
    rMat.m[NWU_U][X] = NAN;
    boxes[BOXTAILSITTERHOVER] = true;
    validImu = true;
    step();
    EXPECT_FLOAT_EQ(-30, command.rate.y);
    orient(90);
    step();
    EXPECT_TRUE(tailsitterInHover());
    receiver = false;
    step();
    EXPECT_EQ(TAILSITTER_RC_ASSISTED, tailsitterRcFrame());
    EXPECT_EQ(0, debug[5]);
    failsafe = true;
    step();
    EXPECT_FALSE(tailsitterActive());
    EXPECT_EQ(debug[3], 3);
    EXPECT_FLOAT_EQ(0, command.weight);
}

TEST_F(TailsitterTest, ReceiverLossAndRescueReleaseOnTheNextPidTick)
{
    armHover();
    now += 125;  // The 100 Hz outer loop is not due.
    failsafe = true;
    tailsitterUpdate(now, &profile, 5.0f, &command);
    EXPECT_FLOAT_EQ(0, command.weight);
    EXPECT_FALSE(tailsitterActive());
    EXPECT_EQ(debug[3], 3);

    armingFlags = 0;
    step();
    failsafe = false;
    armHover();
    now += 125;
    flightModeFlags = GPS_RESCUE_MODE;
    tailsitterUpdate(now, &profile, 5.0f, &command);
    EXPECT_FLOAT_EQ(0, command.weight);
    EXPECT_EQ(debug[3], 2);
}

TEST_F(TailsitterTest, AngleResumesUprightAfterConflictWithoutASwitchEdge)
{
    flightModeFlags = ANGLE_MODE;
    armHover();
    flightModeFlags |= LAUNCH_MODE;
    step();
    ASSERT_FALSE(tailsitterActive());
    flightModeFlags = ANGLE_MODE;
    orient(86);
    step();
    EXPECT_TRUE(tailsitterInHover());
    EXPECT_FLOAT_EQ(1, command.weight);
    EXPECT_LT(command.rate.y, 0);
}

TEST_F(TailsitterTest, InvalidAttitudeKeepsPhysicalRatesAfterConflict)
{
    flightModeFlags = ANGLE_MODE;
    armHover();
    flightModeFlags |= LAUNCH_MODE;
    step();
    flightModeFlags = 0;
    validImu = false; // Last known attitude was hover.
    EXPECT_EQ(TAILSITTER_RC_NORMAL, tailsitterRcFrame());
    flightModeFlags = ANGLE_MODE;
    orient(0);
    EXPECT_TRUE(tailsitterHoverRequested());
    validImu = true;
    rMat.m[NWU_U][Z] = 0; // Uninitialised up vector.
    step();
    EXPECT_EQ(TAILSITTER_RC_RECOVERY, tailsitterRcFrame());
}

TEST_F(TailsitterTest, ReceiverRecoveryLevelsFromAWingtip)
{
    flightModeFlags = ANGLE_MODE;
    armHover();
    receiver = false;
    failsafe = true;
    step();
    ASSERT_FALSE(tailsitterActive());
    rMat.m[NWU_U][X] = 0;
    rMat.m[NWU_U][Y] = 1;
    rMat.m[NWU_U][Z] = 0;
    receiver = true;
    failsafe = false;
    step();
    EXPECT_EQ(TAILSITTER_RC_ASSISTED, tailsitterRcFrame());
    EXPECT_GT(vector3Norm(&command.rate), 200);
    orient(75);
    step();
    EXPECT_TRUE(tailsitterInHover());
    EXPECT_LT(command.rate.y, -60);
}

TEST_F(TailsitterTest, SubstitutedHoldDoesNotLatchAnAbort)
{
    flightModeFlags = ANGLE_MODE;
    armHover();
    receiver = false;
    boxes[BOXALTHOLD] = true;
    step();
    EXPECT_TRUE(tailsitterInHover());
    receiver = true;
    boxes[BOXALTHOLD] = false;
    step();
    EXPECT_TRUE(tailsitterInHover());
}

TEST_F(TailsitterTest, LinkGapBeforeStageTwoKeepsHoverFrame)
{
    flightModeFlags = ANGLE_MODE;
    armHover();
    followReference(30);
    receiver = false;
    boxes[BOXTAILSITTERHOVER] = false;  // rxfail may substitute the aux channel.
    boxes[BOXALTHOLD] = true;
    orient(75);
    step();
    EXPECT_TRUE(tailsitterInHover());
    EXPECT_EQ(debug[0], 2);
    EXPECT_FLOAT_EQ(1, command.weight);
    EXPECT_LT(command.rate.y, -1);  // Raise the nose back to the hover axis.
    for (int i = 0; i < 20; i++) step();
    EXPECT_EQ(debug[0], 2);
    failsafe = true;
    step();
    EXPECT_FALSE(tailsitterActive());
    EXPECT_EQ(debug[3], 3);
    EXPECT_FLOAT_EQ(0, command.weight);
}

TEST_F(TailsitterTest, LinkRecoveryAfterGapUsesLiveSwitch)
{
    armHover();
    receiver = false;
    boxes[BOXTAILSITTERHOVER] = false;
    for (int i = 0; i < 10; i++) step();
    EXPECT_EQ(debug[0], 2);
    receiver = true;
    step();
    EXPECT_TRUE(tailsitterInCruise());
}

TEST_F(TailsitterTest, OldAccelerometerSampleDoesNotSupplyAnyAngleRate)
{
    flightModeFlags = ANGLE_MODE;
    armHover();
    orient(70);
    step();
    ASSERT_LT(command.rate.y, -20);
    now += 100001;  // Keep the last accelerometer sample timestamp.
    tailsitterUpdate(now, &profile, 5.0f, &command);
    EXPECT_FLOAT_EQ(1, command.weight);
    EXPECT_FLOAT_EQ(0, command.rate.y);
    EXPECT_EQ(debug[3], 1);
    step();
    EXPECT_TRUE(tailsitterInHover());
    EXPECT_LT(command.rate.y, -90);
}

TEST_F(TailsitterTest, MovingRampIsLimitedAndDisarmClearsRecovery)
{
    flightModeFlags = ANGLE_MODE;
    armHover();
    boxes[BOXTAILSITTERHOVER] = false;
    step();
    orient(99);
    step();
    EXPECT_NEAR(1.5f * tailsitterConfig()->rateToCruiseDps, command.rate.y, .01f);
    EXPECT_EQ(300, debug[5]);
    validImu = false;
    step();
    EXPECT_EQ(debug[0], 5);
    armingFlags = 0;
    step();
    EXPECT_FALSE(tailsitterActive());
    EXPECT_FLOAT_EQ(0, command.weight);
}

TEST_F(TailsitterTest, LaunchHoldAndRescueTakePriority)
{
    for (auto mode : {LAUNCH_MODE, ALT_HOLD_MODE, POS_HOLD_MODE, AUTOPILOT_MODE, GPS_RESCUE_MODE}) {
        armingFlags = 0;
        flightModeFlags = 0;
        step();
        armHover();
        flightModeFlags = mode;
        step();
        EXPECT_FALSE(tailsitterActive());
        EXPECT_EQ(debug[3], 2);
    }
}

TEST_F(TailsitterTest, ConfigResetAndBounds)
{
    pgResetAll();
    auto *cfg = tailsitterConfigMutable();
    cfg->thrustTrimDeg = -110;
    cfg->rateToHoverDps = 0;
    cfg->rateToCruiseDps = 255;
    cfg->pilotOrientation = 255;
    cfg->knifeEdgeAngleDeg = 255;
    validateTailsitterConfig();
    EXPECT_EQ(cfg->thrustTrimDeg, -15);
    EXPECT_EQ(cfg->rateToHoverDps, 10);
    EXPECT_EQ(cfg->rateToCruiseDps, 180);
    EXPECT_EQ(cfg->pilotOrientation, TAILSITTER_BELLY);
    EXPECT_EQ(cfg->knifeEdgeAngleDeg, 75);
}

TEST_F(TailsitterTest, PreviousLayoutResetsAndOrientationRoundTrips)
{
    const pgRegistry_t *group = pgFind(PG_TAILSITTER_CONFIG);
    ASSERT_NE(nullptr, group);
    ASSERT_EQ(2, pgVersion(group));
    EXPECT_EQ(18u, offsetof(tailsitterConfig_t, knifeEdgeAngleDeg));
    const uint8_t old[] = {1, 7, 25, 25, 30, 12, TAILSITTER_LEFT_WING};
    EXPECT_FALSE(pgLoad(group, old, sizeof(old), 1));
    EXPECT_EQ(tailsitterConfig()->knifeEdgeAngleDeg, 45);
    EXPECT_EQ(tailsitterConfig()->thrustTrimDeg, 0);
    uint8_t saved[sizeof(tailsitterConfig_t)];
    EXPECT_EQ(tailsitterConfig()->pilotOrientation, TAILSITTER_BELLY);
    for (auto orientation : {TAILSITTER_BELLY, TAILSITTER_LEFT_WING, TAILSITTER_RIGHT_WING}) {
        tailsitterConfigMutable()->pilotOrientation = orientation;
        ASSERT_EQ(sizeof(saved), pgStore(group, saved, sizeof(saved)));
        pgResetAll();
        ASSERT_TRUE(pgLoad(group, saved, sizeof(saved), pgVersion(group)));
        validateTailsitterConfig();
        EXPECT_EQ(orientation, tailsitterConfig()->pilotOrientation);
    }
}

TEST_F(TailsitterTest, PilotHeadingFollowsTheSelectedWing)
{
    armHover();
    rMat = {{{0, 0, -1}, {0, 1, 0}, {1, 0, 0}}};
    EXPECT_EQ(0, imuPilotAttitude().values.yaw);
    tailsitterConfigMutable()->pilotOrientation = TAILSITTER_LEFT_WING;
    EXPECT_EQ(2700, imuPilotAttitude().values.yaw);
    tailsitterConfigMutable()->pilotOrientation = TAILSITTER_RIGHT_WING;
    EXPECT_EQ(900, imuPilotAttitude().values.yaw);
    boxes[BOXTAILSITTERHOVER] = false;
    step();
    attitude.values.yaw = 317;
    EXPECT_EQ(317, imuPilotAttitude().values.yaw);
}

TEST_F(TailsitterTest, ManualOrientationTracksReferenceThroughPauseAndReversal)
{
    tailsitterConfigMutable()->pilotOrientation = TAILSITTER_LEFT_WING;
    flightModeFlags = ANGLE_MODE;
    armingFlags = ARMED;
    step();
    boxes[BOXTAILSITTERHOVER] = true;
    followReference(181);
    orient(tailsitterReferenceAngleDeg() + 12);
    stick[FD_ROLL] = .1f;
    rates[FD_ROLL] = 50;
    step();
    const float paused = tailsitterReferenceAngleDeg();
    EXPECT_NEAR(45, paused, .3);
    const vector3_t correction = command.rate;
    EXPECT_GT(correction.y, 7);
    EXPECT_LT(correction.z, -5);
    for (int i = 0; i < 8; ++i) step();
    EXPECT_EQ(paused, tailsitterReferenceAngleDeg());
    EXPECT_EQ(0, debug[5]);
    for (int i = 0; i < 3; ++i) EXPECT_FLOAT_EQ(correction.v[i], command.rate.v[i]);
    boxes[BOXTAILSITTERHOVER] = false;
    followReference(100);
    orient(tailsitterReferenceAngleDeg() + 12);
    step();
    EXPECT_LT(command.rate.y, correction.y);
    EXPECT_GT(command.rate.y, 0);
}

TEST_F(TailsitterTest, GravityCorrectionIsContinuousAcrossVerticalWithTrimAndBank)
{
    for (int trim : {0, 7}) {
        armingFlags = 0;
        step();
        tailsitterConfigMutable()->thrustTrimDeg = trim;
        flightModeFlags = ANGLE_MODE;
        armHover();
        for (float bank : {-12.0f, 0.0f, 12.0f}) {
            vector3_t previous{};
            bool first = true;
            for (float pitch : {89.0f, 90.0f, 91.0f, 90.0f, 89.0f}) {
                orient(pitch);
                const float vertical = rMat.m[NWU_U][Z];
                rMat.m[NWU_U][Y] = vertical * sinf(DEGREES_TO_RADIANS(bank));
                rMat.m[NWU_U][Z] = vertical * cosf(DEGREES_TO_RADIANS(bank));
                step();
                EXPECT_NEAR(command.rate.y, (pitch - 90 + trim) * 5, 1);
                if (!first) {
                    for (int i = 0; i < 3; ++i) EXPECT_LT(fabsf(previous.v[i] - command.rate.v[i]), 6);
                }
                previous = command.rate;
                first = false;
            }
        }
    }
}

TEST_F(TailsitterTest, RejectedNavigationRequestsDoNotChangePilotAxes)
{
    for (const auto box : {BOXAUTOPILOT, BOXPOSHOLD, BOXALTHOLD, BOXGPSRESCUE}) {
        armHover();
        boxes[box] = true;
        EXPECT_EQ(TAILSITTER_RC_HOVER, tailsitterRcFrame());
        step();
        EXPECT_TRUE(tailsitterInHover());
        flightModeFlags = ANGLE_MODE;
        step();
        EXPECT_TRUE(tailsitterInHover());
        EXPECT_FLOAT_EQ(1, command.weight);
        boxes[box] = false;
        flightModeFlags = 0;
        armingFlags = 0;
        step();
    }
}

TEST_F(TailsitterTest, WingtipDepartureTracksTheSelectedSideAndReversesOnTheSamePath)
{
    for (const auto side : {TAILSITTER_LEFT_WING, TAILSITTER_RIGHT_WING}) {
        SetUp();
        tailsitterConfigMutable()->pilotOrientation = side;
        const float sign = side == TAILSITTER_LEFT_WING ? 1.0f : -1.0f;
        flightModeFlags = ANGLE_MODE;
        armHover();
        // Pilot forward points north. No absolute heading is required.
        rMat = {{{0, sign, 0}, {0, 0, sign}, {1, 0, 0}}};
        boxes[BOXTAILSITTERHOVER] = false;
        step();
        EXPECT_GT(sign * command.rate.z, 29);
        EXPECT_NEAR(command.rate.x, 0, .01f);
        EXPECT_NEAR(command.rate.y, 0, .01f);
        const auto follow = [&]() {
            vector3_t forward, left, up;
            ASSERT_TRUE(tailsitterKnifeFrame(&forward, &left, &up));
            for (int i = 0; i < 3; i++) {
                rMat.m[NWU_N][i] = forward.v[i];
                rMat.m[NWU_W][i] = left.v[i];
                rMat.m[NWU_U][i] = up.v[i];
            }
            const auto hud = imuPilotAttitude();
            EXPECT_NEAR(hud.values.roll, 0, 1);
            EXPECT_NEAR(hud.values.pitch, 0, 1);
            EXPECT_TRUE(hud.values.yaw <= 1 || hud.values.yaw >= 3599);
            step();
        };
        for (int i = 0; i < 200; i++) {
            follow();
            if (rMat.m[NWU_U][X] > sqrtf(0.5f)) {
                EXPECT_NEAR(command.rate.x, 0, .1f);
            }
        }
        EXPECT_GT(sign * command.rate.x, 0);
        EXPECT_GT(command.rate.y, 0);
        // A held stick keeps the same body axes through sensor loss mid-roll.
        vector3_t forward, left, up;
        ASSERT_TRUE(tailsitterKnifeFrame(&forward, &left, &up));
        validImu = false;
        step();
        ASSERT_EQ(TAILSITTER_RC_RECOVERY, tailsitterRcFrame());
        const vector3_t held = {{0.6f, -0.3f, 0.2f}};
        const auto body = tailsitterMapSticks(tailsitterRcFrame(), held);
        for (int i = 0; i < 3; i++) {
            EXPECT_NEAR(body.v[i], .6f * forward.v[i] - .3f * left.v[i] + .2f * up.v[i], .001f);
        }
        validImu = true;
        step();
        ASSERT_EQ(TS_TO_CRUISE, tailsitterState());
        const float before = tailsitterReferenceAngleDeg();
        boxes[BOXTAILSITTERHOVER] = true;
        follow();
        EXPECT_GT(tailsitterReferenceAngleDeg(), before);
        EXPECT_LT(sign * command.rate.x, 0);
        validImu = false;
        step();
        ASSERT_EQ(TS_RATE_RECOVERY, tailsitterState());
        validImu = true;
        step();
        ASSERT_EQ(TS_TO_HOVER, tailsitterState());
        for (int i = 0; i < 360 && !tailsitterInHover(); i++) {
            follow();
        }
        EXPECT_TRUE(tailsitterInHover());
        boxes[BOXTAILSITTERHOVER] = false;
        step();
        for (int i = 0; i < 650 && !tailsitterInCruise(); i++) {
            follow();
        }
        EXPECT_TRUE(tailsitterInCruise());
        EXPECT_NEAR(rMat.m[NWU_N][X], 1.0f, 0.001f);
    }
}

TEST_F(TailsitterTest, KnifeDepartureAfterStaleSampleCanRollAtCruiseElevation)
{
    for (const int offset : {-450, -150, 450}) {
        SetUp();
        profile.angle_pitch_offset = offset;
        tailsitterConfigMutable()->pilotOrientation = TAILSITTER_RIGHT_WING;
        tailsitterConfigMutable()->knifeEdgeAngleDeg = 15;
        flightModeFlags = ANGLE_MODE;
        armHover();
        rMat = {{{0, -1, 0}, {0, 0, -1}, {1, 0, 0}}};
        boxes[BOXTAILSITTERHOVER] = false;
        validImu = false;
        step();
        EXPECT_EQ(TS_RATE_RECOVERY, tailsitterState());
        validImu = true;
        step();
        ASSERT_EQ(TS_TO_CRUISE, tailsitterState());
        bool interrupted = false;
        for (int i = 0; i < 920 && !tailsitterInCruise(); ++i) {
            vector3_t forward, left, up;
            ASSERT_TRUE(tailsitterKnifeFrame(&forward, &left, &up));
            for (int axis = 0; axis < 3; ++axis) {
                rMat.m[NWU_N][axis] = forward.v[axis];
                rMat.m[NWU_W][axis] = left.v[axis];
                rMat.m[NWU_U][axis] = up.v[axis];
            }
            // The fade reduces authority, not the geometry of the stick frame.
            if (!interrupted && command.weight > 0 && command.weight < 0.5f) {
                validImu = false;
                step();
                ASSERT_EQ(TS_RATE_RECOVERY, tailsitterState());
                EXPECT_NEAR(tailsitterReferenceAngleDeg(), -offset * .1f, .01f);
                const auto body = tailsitterMapSticks(TAILSITTER_RC_RECOVERY, {{1, 0, 0}});
                EXPECT_NEAR(body.z, forward.z, .001f);
                validImu = true;
                interrupted = true;
            }
            step();
        }
        EXPECT_TRUE(interrupted);
        EXPECT_TRUE(tailsitterInCruise());
        EXPECT_NEAR(rMat.m[NWU_U][X], sinf(DEGREES_TO_RADIANS(-offset * .1f)), .001f);
        EXPECT_NEAR(rMat.m[NWU_U][Y], 0.0f, .001f);
    }
}

TEST_F(TailsitterTest, TippedDepartureStartsAtMeasuredAttitudeOnTheSelectedBearing)
{
    for (const auto side : {TAILSITTER_LEFT_WING, TAILSITTER_RIGHT_WING}) {
        for (float pitch : {30.0f, 79.9f, 80.1f}) {
            SetUp();
            tailsitterConfigMutable()->pilotOrientation = side;
            const float sign = side == TAILSITTER_LEFT_WING ? 1.0f : -1.0f;
            if (pitch == 30.0f) {
                tailsitterConfigMutable()->thrustTrimDeg = side == TAILSITTER_LEFT_WING ? 7 : -7;
            }
            flightModeFlags = ANGLE_MODE;
            armHover();
            // Wings level, nose north. The selected wing points west or east.
            const float s = sinf(DEGREES_TO_RADIANS(pitch));
            const float c = cosf(DEGREES_TO_RADIANS(pitch));
            rMat = {{{c, 0, -s}, {0, 1, 0}, {s, 0, c}}};
            boxes[BOXTAILSITTERHOVER] = false;
            step();
            ASSERT_EQ(TS_TO_CRUISE, tailsitterState());
            EXPECT_LE(vector3Norm(&command.rate), 32);
            vector3_t forward, left, up;
            ASSERT_TRUE(tailsitterKnifeFrame(&forward, &left, &up));
            EXPECT_NEAR(up.x, s, .006f);
            EXPECT_NEAR(up.y, 0, .006f);
            EXPECT_NEAR(up.z, c, .006f);
            EXPECT_NEAR(forward.y, sign, .006f);
            for (int i = 0; i < 650 && !tailsitterInCruise(); ++i) {
                ASSERT_TRUE(tailsitterKnifeFrame(&forward, &left, &up));
                for (int axis = 0; axis < 3; ++axis) {
                    rMat.m[NWU_N][axis] = -sign * left.v[axis];
                    rMat.m[NWU_W][axis] = sign * forward.v[axis];
                    rMat.m[NWU_U][axis] = up.v[axis];
                }
                step();
            }
            EXPECT_TRUE(tailsitterInCruise());
            EXPECT_NEAR(rMat.m[NWU_W][X], sign, .001f);
            EXPECT_NEAR(rMat.m[NWU_U][Y], 0.0f, .001f);
        }
    }
}
