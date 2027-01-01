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
#include "flight/flight_plan_nav.h"
#include "flight/imu.h"
#include "flight/pid.h"
#include "flight/tailsitter.h"
#include "flight/tailsitter_heading.h"
#include "pg/pg_ids.h"
#include "pg/autopilot.h"
#include "pg/tailsitter.h"
#include "sensors/acceleration.h"
#include "sensors/gyro.h"
#include "rx/rx.h"

acc_t acc;
gyro_t gyro;
matrix33_t rMat;
imuConfig_t imuConfig_System;
int16_t debug[DEBUG16_VALUE_COUNT];
uint8_t debugMode;
uint16_t flightModeFlags;
uint8_t armingFlags;
float rcData[MAX_SUPPORTED_RC_CHANNEL_COUNT];
static bool boxes[CHECKBOX_ITEM_COUNT];
static bool receiver, failsafe, fixedWing, validImu;
static bool vtolPlan, verticalTakeoff;
bool flightPlanNavUsesVtol(void) { return vtolPlan; }
bool flightPlanNavStartsVertical(void) { return verticalTakeoff; }
#if ENABLE_RESCUE_PLAN
static failsafePhase_e phase;
failsafePhase_e failsafePhase(void) { return phase; }
#endif
static float stick[3], rates[3], ff[3];
static uint8_t throttle;

bool IS_RC_MODE_ACTIVE(boxId_e box) { return boxes[box]; }
timeUs_t micros(void) { return acc.lastSampleUs; }
bool imuAttitudeIsFresh(timeUs_t) { return validImu; }
static bool aligned;
bool imuIsHeadingValid(void) { return validImu && aligned; }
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
#if ENABLE_RESCUE_PLAN
        phase = FAILSAFE_IDLE;
#endif
        vtolPlan = verticalTakeoff = false;
        tailsitterSetSwitchAssigned(true);
        imuConfigMutable()->small_angle = 25;
        aligned = fixedWing = validImu = receiver = true;
        failsafe = false;
        armingFlags = flightModeFlags = 0;
        memset(boxes, 0, sizeof(boxes));
        memset(rcData, 0, sizeof(rcData));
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

TEST_F(TailsitterTest, MissionOnlyTakeoffKeepsItsFrameUntilAFlightCommand)
{
    vtolPlan = verticalTakeoff = true;
    EXPECT_FALSE(tailsitterHoverRequested()); // The assigned switch is off.
    tailsitterSetSwitchAssigned(false);
    EXPECT_EQ(ARMING_DISABLED_ANGLE, tailsitterArmingBlocker(now));
    orient(90);
    step();
    ASSERT_TRUE(tailsitterHoverRequested());
    EXPECT_EQ(0, tailsitterArmingBlocker(now));
    armingFlags = ARMED;
    step();
    ASSERT_TRUE(tailsitterInHover());
    vtolPlan = verticalTakeoff = false;
    step();
    EXPECT_TRUE(tailsitterInHover());

    armingFlags = 0;
    orient(0);
    step();
    EXPECT_FALSE(tailsitterConfigured());
    armingFlags = ARMED;
    step();
    vtolPlan = verticalTakeoff = true;
    step();
    EXPECT_TRUE(tailsitterInCruise());
    EXPECT_FALSE(tailsitterHoverRequested());
}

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
            EXPECT_FALSE(command.navigation);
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
    flightModeFlags = POS_HOLD_MODE;
    tailsitterSetNav(now, true, 10, 5, 0, .5f);
    step();
    const auto expected = command.rate;
    EXPECT_LT(expected.z, -30);
    for (auto orientation : {TAILSITTER_BELLY, TAILSITTER_LEFT_WING, TAILSITTER_RIGHT_WING}) {
        tailsitterConfigMutable()->pilotOrientation = orientation;
        step();
        EXPECT_TRUE(command.navigation);
        for (int i = 0; i < 3; ++i) EXPECT_FLOAT_EQ(expected.v[i], command.rate.v[i]);
    }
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

TEST_F(TailsitterTest, LinkGapStopsPilotRotationAndPreservesTheHoldFrame)
{
    flightModeFlags = ANGLE_MODE;
    armHover();
    boxes[BOXTAILSITTERHOVER] = false;
    step();
    ASSERT_EQ(debug[0], 3);
    const float tilt = tailsitterReferenceAngleDeg();
    receiver = false;
    step();
    EXPECT_TRUE(tailsitterActive());
    EXPECT_FLOAT_EQ(tilt, tailsitterReferenceAngleDeg());
    EXPECT_EQ(debug[5], 0);

    armingFlags = 0;
    step();
    receiver = true;
    armHover();
    flightModeFlags = ALT_HOLD_MODE | POS_HOLD_MODE | ANGLE_MODE;
    tailsitterSetNav(now, true, 10, 10, 50, 0.5f);
    step();
    ASSERT_TRUE(command.navigation);
    orient(75);
    rates[FD_YAW] = 200;
    rates[FD_ROLL] = 200;
    receiver = false;
    step();
    EXPECT_FALSE(command.navigation);
    EXPECT_TRUE(tailsitterInHover());
    EXPECT_FALSE(tailsitterNavFailed());
    EXPECT_FLOAT_EQ(1, command.weight);
    EXPECT_LT(command.rate.y, -60);
    EXPECT_NEAR(0, command.rate.x, .01f);
    EXPECT_NEAR(0, command.rate.z, .01f);
    phase = FAILSAFE_LANDING;
    failsafe = true;
    flightModeFlags = FAILSAFE_MODE;
    step();
    EXPECT_TRUE(tailsitterInHover());
    EXPECT_LT(command.rate.y, -60);
    EXPECT_FALSE(command.navigation);
    flightModeFlags = ALT_HOLD_MODE | FAILSAFE_MODE;
    tailsitterSetNav(now, true, 0, 0, 0, 0.4f);
    step();
    EXPECT_TRUE(command.navigation);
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

TEST_F(TailsitterTest, PilotHoldReacquiresAfterAttitudeOutage)
{
    armHover();
    flightModeFlags = ANGLE_MODE | ALT_HOLD_MODE;
    tailsitterSetNav(now, true, 0, 0, 0, .55f);
    step();
    ASSERT_TRUE(command.navigation);
    validImu = false;
    for (int i = 0; i < 25; ++i) {
        step();
        EXPECT_FLOAT_EQ(0, vector3NormSq(&command.rate));
    }
    ASSERT_TRUE(tailsitterRateRecovery());
    validImu = true;
    orient(70);
    step();
    EXPECT_TRUE(tailsitterInHover());
    EXPECT_FALSE(command.navigation);
    tailsitterSetNav(now, true, 0, 0, 0, .55f);
    step();
    EXPECT_TRUE(command.navigation);
    EXPECT_LT(command.rate.y, -90);
}

TEST_F(TailsitterTest, HoldLosesAccelerometerThenReacquiresOnWingtip)
{
    armHover();
    flightModeFlags = ANGLE_MODE | ALT_HOLD_MODE;
    for (int i = 0; i < 25; i++) {
        now += 10000;
        tailsitterSetNav(now, true, 0, 0, 0, .55f);
        tailsitterUpdate(now, &profile, 5, &command);
    }
    EXPECT_TRUE(tailsitterRateRecovery());
    EXPECT_FALSE(command.navigation);
    rMat.m[NWU_U][X] = 0;
    rMat.m[NWU_U][Y] = 1;
    rMat.m[NWU_U][Z] = 0;
    step();
    EXPECT_TRUE(tailsitterInHover());
    EXPECT_GT(vector3Norm(&command.rate), 200);
    orient(70);
    tailsitterSetNav(now, true, 0, 0, 0, .55f);
    step();
    EXPECT_TRUE(command.navigation);
    EXPECT_LT(command.rate.y, -90);
    for (int i = 0; i < 20; i++) step();
    EXPECT_TRUE(tailsitterHoldUnavailable());
    EXPECT_LT(command.rate.y, -90);
    tailsitterSetNav(now, true, 0, 0, 0, .55f);
    step();
    EXPECT_TRUE(command.navigation);
}

TEST_F(TailsitterTest, BothHoldsKeepPilotSticksAndReverseOnTheLiveSwitch)
{
    armHover();
    for (int mode : {int(ALT_HOLD_MODE), ALT_HOLD_MODE | POS_HOLD_MODE}) {
        flightModeFlags = mode | ANGLE_MODE;
        boxes[BOXTAILSITTERHOVER] = false;
        stick[FD_ROLL] = 1;
        rates[FD_ROLL] = getMaxRcRate(FD_ROLL);
        rates[FD_YAW] = 70;
        for (int i = 0; i < 350; ++i) {
            tailsitterSetNav(now, false, 0, 0, 0, .55f);
            step();
        }
        EXPECT_TRUE(command.navigation);
        EXPECT_EQ(TS_TO_CRUISE, tailsitterState());
        EXPECT_LT(command.rate.z, -100);
        EXPECT_NEAR(70, command.rate.x, .1f);
        rates[FD_ROLL] = rates[FD_YAW] = stick[FD_ROLL] = 0;
        followReference(3);
        EXPECT_EQ(300, debug[5]);
        boxes[BOXTAILSITTERHOVER] = true; // Navigation still has the previous request.
        step();
        EXPECT_EQ(TS_TO_HOVER, tailsitterState());
        EXPECT_EQ(-250, debug[5]);
        followReference(55);
        ASSERT_TRUE(tailsitterInHover());
    }
}

TEST_F(TailsitterTest, StalledAutomaticTurnKeepsLevelingAndResumesWhenTracking)
{
    armHover();
    flightModeFlags = AUTOPILOT_MODE | ALT_HOLD_MODE;
    for (int i = 0; i < 350; ++i) {
        tailsitterSetNav(now, false, 0, 0, 0, .55f);
        step();
    }
    EXPECT_FALSE(tailsitterRateRecovery());
    EXPECT_FALSE(tailsitterNavFailed());
    EXPECT_TRUE(tailsitterHoldUnavailable());
    orient(-90);
    step();
    EXPECT_GT(fabsf(command.rate.y), 200);
    const float paused = tailsitterReferenceAngleDeg();
    EXPECT_NEAR(80, paused, .4f);
    orient(paused - 15);
    step();
    EXPECT_LT(command.rate.y, -10);
    orient(paused);
    step();
    EXPECT_FALSE(tailsitterHoldUnavailable());
    EXPECT_LT(tailsitterReferenceAngleDeg(), paused);
}

TEST_F(TailsitterTest, ReleaseOfHoldInATumblingTransitionKeepsAngle)
{
    armHover();
    flightModeFlags = ALT_HOLD_MODE | ANGLE_MODE;
    boxes[BOXTAILSITTERHOVER] = false;
    tailsitterSetNav(now, false, 0, 0, 0, .55f);
    step();
    ASSERT_EQ(TS_TO_CRUISE, tailsitterState());
    orient(200);
    flightModeFlags = ANGLE_MODE;
    step();
    EXPECT_EQ(TS_TO_CRUISE, tailsitterState());
    for (int i = 0; i < 400; ++i) step();
    EXPECT_GT(command.rate.y, 200);
    EXPECT_FALSE(tailsitterRateRecovery());
    flightModeFlags = 0;
    step();
    EXPECT_FALSE(tailsitterActive());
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
        if (mode & (ALT_HOLD_MODE | POS_HOLD_MODE | AUTOPILOT_MODE)) {
            EXPECT_TRUE(tailsitterInHover());
            EXPECT_FALSE(command.navigation);
            now += 150000;
            step();
            EXPECT_TRUE(tailsitterInHover());
            EXPECT_FALSE(tailsitterRateRecovery());
            EXPECT_FALSE(tailsitterNavFailed());
            if (mode != POS_HOLD_MODE) {
                EXPECT_TRUE(tailsitterHoldUnavailable());
            }
            EXPECT_FALSE(command.navigation);
            continue;
        }
        EXPECT_FALSE(tailsitterActive());
        EXPECT_EQ(debug[3], 2);
    }
}

TEST_F(TailsitterTest, LaunchBearingIsSingleUseAndCancelledByPilotOrAge)
{
    rMat.m[NWU_N][Z] = -1;
    rMat.m[NWU_W][Z] = 0;
    vector2_t bearing{};
    armHover();
    ASSERT_TRUE(tailsitterTakeLaunchBearing(now + 500000, &bearing));
    EXPECT_NEAR(bearing.v[ENU_N], 1, 0.001f);
    EXPECT_FALSE(tailsitterTakeLaunchBearing(now + 500000, &bearing));
    armingFlags = 0;
    step();
    armHover();
    stick[FD_YAW] = 0.5f;
    step();
    EXPECT_FALSE(tailsitterTakeLaunchBearing(now, &bearing));
    armingFlags = 0;
    stick[FD_YAW] = 0;
    step();
    armHover();
    EXPECT_FALSE(tailsitterTakeLaunchBearing(now + 2100000, &bearing));
}

TEST_F(TailsitterTest, NavigationBearingTurnsAboutEarthVerticalOnlyInHover)
{
    armHover();
    flightModeFlags = POS_HOLD_MODE;
    orient(83);
    tailsitterConfigMutable()->thrustTrimDeg = 7;
    tailsitterSetNav(now, true, 0, 0, 12, 0.4f);
    step();
    ASSERT_TRUE(command.navigation);
    EXPECT_NEAR(command.rate.x, 12 * sinf(DEGREES_TO_RADIANS(83)), 0.01f);
    EXPECT_NEAR(command.rate.z, 12 * cosf(DEGREES_TO_RADIANS(83)), 0.01f);
    tailsitterSetNav(now, true, 0, 0, -170, 0.4f);
    step();
    EXPECT_NEAR(command.rate.x, -170 * sinf(DEGREES_TO_RADIANS(83)), 0.01f);
    tailsitterSetNav(now, false, 0, 0, 12, 0.4f);
    step();
    ASSERT_TRUE(command.navigation);
    EXPECT_NEAR(command.rate.x, 0, 0.01f);
    EXPECT_NEAR(command.rate.z, 0, 0.01f);
}

TEST_F(TailsitterTest, NavigationHoverCommandsHavePhysicalSignsAndIgnoreRcRates)
{
    armHover();
    flightModeFlags = POS_HOLD_MODE;
    boxes[BOXTAILSITTERHOVER] = false;
    stick[FD_PITCH] = 0.35f;
    rates[FD_PITCH] = 190.0f;
    rates[FD_YAW] = 100.0f;
    ff[FD_PITCH] = 100.0f;
    tailsitterSetNav(now, true, 10.0f, 12.0f, 0, 0.4f);
    step();
    EXPECT_TRUE(tailsitterInHover());
    EXPECT_TRUE(command.navigation);
    EXPECT_GT(-command.rate.y, 40);  // Positive nav pitch raises the nose.
    EXPECT_GT(-command.rate.z, 35);  // Positive virtual roll commands negative body yaw.
    EXPECT_NEAR(command.rate.x, 0, 0.001);
    EXPECT_FLOAT_EQ(vector3NormSq(&command.feedforward), 0);
    for (int i = 0; i < 16; i++) step();
    EXPECT_FALSE(tailsitterNavFailed());
    EXPECT_FALSE(command.navigation);
    EXPECT_FLOAT_EQ(command.weight, 1);
    EXPECT_FALSE(tailsitterRateRecovery());
    EXPECT_NEAR(vector3NormSq(&command.rate), 0, .001f);
    tailsitterSetNav(now, true, 0, 0, 0, 0.6f);
    step();
    EXPECT_TRUE(command.navigation);
}

TEST_F(TailsitterTest, TiltGapFreezesTheAutomaticReferenceUntilAttitudeReturns)
{
    armHover();
    flightModeFlags = AUTOPILOT_MODE | ALT_HOLD_MODE;
    rates[FD_YAW] = 190;
    for (int i = 0; i < 40; i++) {
        tailsitterSetNav(now, false, 0, 0, 0, .55f);
        orient(tailsitterReferenceAngleDeg());
        step();
    }
    ASSERT_EQ(TS_TO_CRUISE, tailsitterState());
    tailsitterClearNav();
    const float tilt = tailsitterReferenceAngleDeg();
    orient(tilt - 4);
    for (int i = 0; i < 20; ++i) {
        step();
        EXPECT_FLOAT_EQ(tilt, tailsitterReferenceAngleDeg());
        EXPECT_TRUE(tailsitterHoldUnavailable());
        EXPECT_LT(command.rate.y, -10);
        EXPECT_NEAR(command.rate.x, 0, .01f);
    }
    validImu = false;
    step();
    EXPECT_TRUE(tailsitterRateRecovery());
    EXPECT_FLOAT_EQ(0, vector3NormSq(&command.rate));
    validImu = true;
    tailsitterSetNav(now, false, 0, 0, 0, .55f);
    step();
    ASSERT_TRUE(command.navigation);
    EXPECT_EQ(TS_TO_CRUISE, tailsitterState());
    EXPECT_FALSE(tailsitterHoldUnavailable());
    EXPECT_NEAR(tilt, tailsitterReferenceAngleDeg(), .5f);
}

TEST_F(TailsitterTest, TiltUsesTrimAndLimitedCommandWithoutYawOrExtraStick)
{
    ASSERT_EQ(70, tailsitterConfig()->crashAngleDeg);
    tailsitterConfigMutable()->thrustTrimDeg = 7;
    tailsitterConfigMutable()->hoverAngleDeg = 15;
    armHover();
    flightModeFlags = ALT_HOLD_MODE | AUTOPILOT_MODE;
    stick[FD_PITCH] = rcData[FD_PITCH] = 0.6f;
    tailsitterSetNav(now, true, 0, 30, 180, 0.5f);
    step();
    ASSERT_TRUE(command.navigation);
    orient(98); // 83 degrees plus the limited 15 degree pitch command.
    EXPECT_FALSE(tailsitterTiltExceeded(now, 1));
    orient(53.01f);
    EXPECT_FALSE(tailsitterTiltExceeded(now, 45));
    orient(53);
    EXPECT_FALSE(tailsitterTiltExceeded(now, 45));
    orient(52.99f);
    EXPECT_TRUE(tailsitterTiltExceeded(now, 45));
    orient(38);
    EXPECT_FALSE(tailsitterTiltExceeded(now, 60));
    orient(37.99f);
    EXPECT_TRUE(tailsitterTiltExceeded(now, 60));
    orient(28);
    EXPECT_FALSE(tailsitterTiltExceeded(now, tailsitterConfig()->crashAngleDeg));
    orient(27.99f);
    EXPECT_TRUE(tailsitterTiltExceeded(now, tailsitterConfig()->crashAngleDeg));
    validImu = false;
    EXPECT_FALSE(tailsitterTiltExceeded(now, 45));
    validImu = true;
    rMat.m[NWU_U][X] = NAN;
    EXPECT_FALSE(tailsitterTiltExceeded(now, 45));
}

TEST_F(TailsitterTest, MissionIgnoresStickExcursionsAndLevelsThroughMissingGuidance)
{
    armHover();
    flightModeFlags = AUTOPILOT_MODE | ALT_HOLD_MODE | POS_HOLD_MODE;
    tailsitterSetNav(now, true, 10, 0, 25, .55f);
    step();
    ASSERT_TRUE(tailsitterHoverControlled(now));
    rcData[FD_YAW] = 1;
    rates[FD_YAW] = 200;
    step();
    EXPECT_TRUE(tailsitterHoverControlled(now));
    EXPECT_NEAR(command.rate.x, 25, .01f);
    EXPECT_FALSE(tailsitterHoverControlled(now + 150000));
    boxes[BOXTAILSITTERHOVER] = false;
    orient(85);
    now += 150000;
    step();
    EXPECT_FALSE(command.navigation);
    EXPECT_TRUE(tailsitterInHover());
    EXPECT_TRUE(tailsitterHoldUnavailable());
    EXPECT_FALSE(tailsitterHoverControlled(now));
    EXPECT_NEAR(command.rate.x, 0, .01f);
    EXPECT_NEAR(command.rate.z, 0, .01f);
    EXPECT_LT(command.rate.y, -10);
    tailsitterSetNav(now, true, 0, 0, 0, .5f);
    step();
    EXPECT_TRUE(tailsitterHoverControlled(now));
    EXPECT_FALSE(tailsitterHoldUnavailable());
    validImu = false;
    EXPECT_FALSE(tailsitterHoverControlled(now));
    validImu = true;
    flightModeFlags = 0;
    step();
    EXPECT_FALSE(command.navigation);
    EXPECT_TRUE(tailsitterInCruise());
}

TEST_F(TailsitterTest, FullSticksInEitherHoverHoldKeepPowerAndPilotYaw)
{
    armHover();
    throttle = 0;
    for (const unsigned mode : {int(ALT_HOLD_MODE), int(ALT_HOLD_MODE | POS_HOLD_MODE)}) {
        flightModeFlags = mode;
        for (int axis = FD_ROLL; axis <= FD_YAW; axis++) {
            rcData[axis] = 1;
            rates[FD_YAW] = 200;
            tailsitterSetNav(now, true, 0, 0, 0, .5f);
            step();
            EXPECT_TRUE(command.navigation);
            EXPECT_TRUE(tailsitterInHover());
            EXPECT_FALSE(tailsitterNavFailed());
            EXPECT_NEAR(200, command.rate.x, .01);
            EXPECT_FLOAT_EQ(0, vector3NormSq(&command.feedforward));
        }
    }
}

TEST_F(TailsitterTest, NavigationRejectsBadCommandsAndRealModeConflicts)
{
    armHover();
    flightModeFlags = POS_HOLD_MODE;
    tailsitterSetNav(now, true, NAN, 0, 0, 0.4f);
    step();
    EXPECT_TRUE(tailsitterNavFailed());
    EXPECT_FALSE(command.navigation);
    tailsitterSetNav(now, true, 0, 0, 0, 0.4f);
    step();
    EXPECT_TRUE(command.navigation);
    EXPECT_FALSE(tailsitterNavFailed());
    flightModeFlags = POS_HOLD_MODE | LAUNCH_MODE;
    tailsitterSetNav(now, true, 0, 0, 0, 0.4f);
    step();
    EXPECT_TRUE(tailsitterNavFailed());
    EXPECT_FALSE(command.navigation);
}

TEST_F(TailsitterTest, MissionSurvivesStageOneAndOnlyTheSelectedStageTwoPolicy)
{
    armHover();
    flightModeFlags = AUTOPILOT_MODE | POS_HOLD_MODE | ALT_HOLD_MODE | ANGLE_MODE;
    tailsitterSetNav(now, true, 0, 0, 0, 0.55f);
    step();
    ASSERT_TRUE(command.navigation);
    receiver = false;
    rcData[FD_YAW] = 1;
    boxes[BOXFAILSAFE] = true;
    step();
    EXPECT_TRUE(command.navigation);
    EXPECT_FALSE(tailsitterNavFailed());
    receiver = true;
    rcData[FD_YAW] = 0;
    boxes[BOXFAILSAFE] = false;
    tailsitterSetNav(now, false, 0, 0, 0, 0.55f);
    step();
    ASSERT_TRUE(command.navigation);
    receiver = false;
    failsafe = true;
    phase = FAILSAFE_AUTOPILOT;
    flightModeFlags |= FAILSAFE_MODE;
    for (int i = 0; i < 30; ++i) {
        tailsitterSetNav(now, i > 15, 0, 0, 0, 0.55f);
        step();
        EXPECT_TRUE(command.navigation);
    }
    phase = FAILSAFE_LANDING;
    step();
    EXPECT_FALSE(command.navigation);
    EXPECT_TRUE(tailsitterActive());
    EXPECT_FALSE(tailsitterNavFailed());
    flightModeFlags = FAILSAFE_MODE | ALT_HOLD_MODE;
    tailsitterSetNav(now, true, 0, 0, 0, 0.45f);
    step();
    EXPECT_TRUE(command.navigation);
}

TEST_F(TailsitterTest, HoldKeepsHoverUntilFirstSampleAndUsesFullClimbStick)
{
    flightModeFlags = ANGLE_MODE;
    armHover();
    flightModeFlags |= ALT_HOLD_MODE;
    for (int i = 0; i < 2; ++i) {
        step();
        EXPECT_TRUE(tailsitterInHover());
        EXPECT_FLOAT_EQ(1, command.weight);
        EXPECT_NEAR(0, vector3NormSq(&command.rate), 1e-8f);
        EXPECT_FLOAT_EQ(0, vector3NormSq(&command.feedforward));
    }
    tailsitterSetNav(now, true, 0, 0, 0, 0.55f);
    step();
    ASSERT_TRUE(command.navigation);
    stick[FD_PITCH] = rcData[FD_PITCH] = 0.9f;
    step();
    EXPECT_TRUE(command.navigation);
    stick[FD_PITCH] = rcData[FD_PITCH] = 0;
    flightModeFlags = ANGLE_MODE;
    tailsitterClearNav();
    followReference(100);
    EXPECT_TRUE(tailsitterInHover());
}

TEST_F(TailsitterTest, ReceiverLossCannotRunAnOrdinaryMission)
{
    armHover();
    flightModeFlags = AUTOPILOT_MODE | FAILSAFE_MODE;
    receiver = false;
    tailsitterSetNav(now, true, 0, 0, 0, 0.4f);
    step();
    EXPECT_TRUE(tailsitterNavFailed());
    EXPECT_FALSE(command.navigation);
    EXPECT_FLOAT_EQ(command.weight, 0);
}

TEST_F(TailsitterTest, LegacyRescueModeAloneCannotBypassInvalidReceiver)
{
    armHover();
    receiver = false;
    flightModeFlags = GPS_RESCUE_MODE | FAILSAFE_MODE;
    tailsitterSetNav(now, true, 0, 0, 0, 0.5f);
    step();
    EXPECT_FALSE(command.navigation);
    EXPECT_TRUE(tailsitterNavFailed());
}

#if ENABLE_RESCUE_PLAN
TEST_F(TailsitterTest, RescueTakesOverEitherRotationAndKeepsTheCruiseFrame)
{
    for (bool loss : {false, true}) {
        for (bool hover : {false, true}) {
            SetUp();
            flightModeFlags = ANGLE_MODE;
            if (hover) {
                armingFlags = ARMED;
                step();
            } else {
                armHover();
            }
            boxes[BOXTAILSITTERHOVER] = hover;
            followReference(140);
            bool destination;
            ASSERT_TRUE(tailsitterTransitionTarget(&destination));
            EXPECT_EQ(destination, hover);
            receiver = !loss;
            failsafe = loss;
            phase = loss ? FAILSAFE_AUTOPILOT : FAILSAFE_IDLE;
            flightModeFlags = AUTOPILOT_MODE | (loss ? FAILSAFE_MODE : 0);
            boxes[BOXTAILSITTERHOVER] = true;
            for (int i = 0; i < 300 && tailsitterActive(); i++) {
                tailsitterSetNav(now, hover, 0, 0, 0, 0.55f);
                followReference(1);
                ASSERT_FALSE(tailsitterNavFailed());
            }
            EXPECT_EQ(tailsitterInHover(), hover);
            if (!hover) {
                tailsitterClearNav();
                step();
                EXPECT_TRUE(tailsitterInCruise());
            }
        }
    }
}

TEST_F(TailsitterTest, StageTwoKeepsHoverUntilTheFirstAutopilotCommand)
{
    flightModeFlags = ANGLE_MODE;
    armHover();
    receiver = false;
    boxes[BOXTAILSITTERHOVER] = false;
    step();
    ASSERT_TRUE(tailsitterInHover());

    // Failsafe stages the plan before the next mode update.
    failsafe = true;
    phase = FAILSAFE_AUTOPILOT;
    flightModeFlags = FAILSAFE_MODE | ANGLE_MODE;
    rates[FD_YAW] = 200;
    orient(75);
    for (int i = 0; i < 5; i++) {
        step();
        ASSERT_TRUE(tailsitterInHover());
        EXPECT_FALSE(command.navigation);
        EXPECT_LT(command.rate.y, -60);
        EXPECT_NEAR(0, command.rate.x, .01f);
        EXPECT_NEAR(0, command.rate.z, .01f);
    }
    flightModeFlags |= AUTOPILOT_MODE;
    step();
    EXPECT_TRUE(tailsitterInHover());
    EXPECT_FALSE(command.navigation);
    tailsitterSetNav(now, true, 0, 0, 0, 0.55f);
    step();
    EXPECT_TRUE(command.navigation);
    EXPECT_TRUE(tailsitterInHover());
}

TEST_F(TailsitterTest, PendingRescueCannotStartHoverInCruise)
{
    armingFlags = ARMED;
    step();
    ASSERT_TRUE(tailsitterInCruise());
    receiver = false;
    failsafe = true;
    phase = FAILSAFE_AUTOPILOT;
    flightModeFlags = FAILSAFE_MODE;
    boxes[BOXTAILSITTERHOVER] = true;
    step();
    EXPECT_TRUE(tailsitterInCruise());
    EXPECT_FALSE(command.navigation);
}

TEST_F(TailsitterTest, AutopilotFailsafePhaseCanUseFreshCommandsDuringRxLoss)
{
    armHover();
    phase = FAILSAFE_AUTOPILOT;
    receiver = false;
    failsafe = true;
    rcData[FD_YAW] = 1.0f;  // Failsafe substitutes must not steer the aircraft.
    rates[FD_YAW] = 200;
    flightModeFlags = AUTOPILOT_MODE | FAILSAFE_MODE;
    tailsitterSetNav(now, true, 0, 0, 0, 0.4f);
    step();
    EXPECT_TRUE(command.navigation);
    EXPECT_NEAR(vector3NormSq(&command.rate), 0, 0.001);
    EXPECT_FALSE(tailsitterNavFailed());
    phase = FAILSAFE_IDLE;
    now += 125;
    tailsitterUpdate(now, &profile, 5.0f, &command);
    EXPECT_FALSE(command.navigation);
    EXPECT_TRUE(tailsitterNavFailed());
}

TEST_F(TailsitterTest, ReleasingFailsafeLandingWithHoverOffReturnsToCruise)
{
    for (bool toHover : {false, true}) {
        SetUp();
        flightModeFlags = ANGLE_MODE;
        if (toHover) {
            armingFlags = ARMED;
            step();
        } else {
            armHover();
        }
        boxes[BOXTAILSITTERHOVER] = toHover;
        step();
        followReference(toHover ? 189 : 139);
        ASSERT_EQ(toHover ? TS_TO_HOVER : TS_TO_CRUISE, tailsitterState());
        ASSERT_NEAR(47, tailsitterReferenceAngleDeg(), 1);

        receiver = false;
        failsafe = true;
        phase = FAILSAFE_LANDING;
        flightModeFlags = FAILSAFE_MODE | ALT_HOLD_MODE;
        boxes[BOXTAILSITTERHOVER] = false;
        for (int i = 0; i < 110; i++) {
            tailsitterSetNav(now, true, 0, 0, 0, 0.5f);
            followReference(1);
        }
        ASSERT_TRUE(command.navigation);
        ASSERT_EQ(TS_TO_HOVER, tailsitterState());
        const float before = tailsitterReferenceAngleDeg();
        ASSERT_NEAR(75, before, 1);

        receiver = true;
        failsafe = false;
        phase = FAILSAFE_IDLE;
        flightModeFlags = ANGLE_MODE;
        followReference(1);
        EXPECT_FALSE(command.navigation);
        EXPECT_EQ(TS_TO_CRUISE, tailsitterState());
        EXPECT_NEAR(before, tailsitterReferenceAngleDeg(), 0.31f);
        followReference(340);
        EXPECT_TRUE(tailsitterInCruise());
    }
}
#endif

TEST_F(TailsitterTest, CancellingMissionWithHoverOffFliesTheRemainingArcToCruise)
{
    for (bool toHover : {false, true}) {
        for (int frames : {100, 240}) {
            SetUp();
            flightModeFlags = ANGLE_MODE;
            if (toHover) {
                armingFlags = ARMED;
                step();
            } else {
                armHover();
            }
            boxes[BOXTAILSITTERHOVER] = false;
            flightModeFlags = AUTOPILOT_MODE;
            for (int i = 0; i < frames; i++) {
                orient(tailsitterReferenceAngleDeg());
                tailsitterSetNav(now, toHover, 0, 0, 0, 0.5f);
                step();
            }
            ASSERT_EQ(toHover ? TS_TO_HOVER : TS_TO_CRUISE, tailsitterState());
            const float before = tailsitterReferenceAngleDeg();
            flightModeFlags = ANGLE_MODE;
            tailsitterClearNav();
            orient(before);
            step();
            EXPECT_FALSE(command.navigation);
            EXPECT_EQ(TS_TO_CRUISE, tailsitterState());
            EXPECT_NEAR(before, tailsitterReferenceAngleDeg(), 0.31f);
            followReference(340);
            EXPECT_TRUE(tailsitterInCruise());
        }
    }
}

TEST_F(TailsitterTest, CancellingMissionDoesNotPullAWingBackToALostReference)
{
    for (bool toHover : {false, true}) {
        SetUp();
        flightModeFlags = ANGLE_MODE;
        armHover();
        flightModeFlags = AUTOPILOT_MODE;
        for (int i = 0; i < 100; i++) {
            tailsitterSetNav(now, false, 0, 0, 0, 0.5f);
            orient(tailsitterReferenceAngleDeg());
            step();
        }
        tailsitterSetNav(now, toHover, 0, 0, 0, 0.5f);
        step();
        ASSERT_NEAR(tailsitterReferenceAngleDeg(), 60, 1);
        orient(15);
        boxes[BOXTAILSITTERHOVER] = false;
        flightModeFlags = ANGLE_MODE;
        step();
        EXPECT_TRUE(tailsitterInCruise());
        EXPECT_FLOAT_EQ(command.weight, 0);
    }
}

TEST_F(TailsitterTest, AutomaticDepartureStartsAtTheActualHoverLean)
{
    armHover();
    flightModeFlags = AUTOPILOT_MODE;
    orient(70);
    tailsitterSetNav(now, false, 0, 0, 0, 0.5f);
    step();
    EXPECT_NEAR(70, tailsitterReferenceAngleDeg(), 0.5);
    EXPECT_GE(command.rate.y, -0.1);
}

TEST_F(TailsitterTest, LateCruiseCommandReacquiresMeasuredHoverBeforeHandoff)
{
    armHover();
    flightModeFlags = POS_HOLD_MODE;
    step();  // The mode arrived before the first navigation target.
    EXPECT_FALSE(command.navigation);
    tailsitterSetNav(now, false, 0, 0, 0, 0.5f);
    step();
    EXPECT_FALSE(tailsitterInCruise());
    EXPECT_TRUE(command.navigation);
    EXPECT_EQ(debug[0], 3);
    EXPECT_LT(fabsf(command.rate.y), 50);
}

TEST_F(TailsitterTest, HoldReleaseInEstablishedHoverRestoresPilotMode)
{
    armHover();
    flightModeFlags = POS_HOLD_MODE;
    tailsitterSetNav(now, true, 0, 0, 0, 0.5f);
    step();
    ASSERT_TRUE(command.navigation);
    tailsitterClearNav();
    flightModeFlags = ANGLE_MODE;
    orient(80);
    step();
    ASSERT_TRUE(tailsitterInHover());
    EXPECT_FALSE(command.navigation);
    EXPECT_NEAR(debug[0], 2, 0);
    EXPECT_GT(fabsf(command.rate.y), 0.1f);
    flightModeFlags = 0;
    for (int i = 0; i < 35; i++) {
        step();
    }
    EXPECT_TRUE(tailsitterInHover());
    EXPECT_FLOAT_EQ(command.rate.y, 0);
}

TEST_F(TailsitterTest, AcroTakeoverImmediatelyRestoresSelectedFrame)
{
    armHover();
    flightModeFlags = POS_HOLD_MODE;
    tailsitterSetNav(now, false, 0, 0, 0, 0.5f);
    step();
    ASSERT_TRUE(command.navigation);
    tailsitterClearNav();
    flightModeFlags = 0;
    step();
    EXPECT_FALSE(command.navigation);
    EXPECT_FALSE(tailsitterNavFailed());
    EXPECT_TRUE(tailsitterInHover());
    EXPECT_FLOAT_EQ(command.weight, 1);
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

TEST_F(TailsitterTest, CrashAngleResetAndSavedValues)
{
    const pgRegistry_t *group = pgFind(PG_TAILSITTER_CONFIG);
    ASSERT_NE(nullptr, group);
    tailsitterConfigMutable()->crashAngleDeg = 0;
    pgReset(group);
    EXPECT_EQ(tailsitterConfig()->crashAngleDeg, 70);
    uint8_t saved[sizeof(tailsitterConfig_t)];
    for (int value : {0, 45, 60, 70, 90}) {
        tailsitterConfigMutable()->crashAngleDeg = value;
        ASSERT_EQ(sizeof(saved), pgStore(group, saved, sizeof(saved)));
        pgReset(group);
        ASSERT_TRUE(pgLoad(group, saved, sizeof(saved), pgVersion(group)));
        validateTailsitterConfig();
        EXPECT_EQ(tailsitterConfig()->crashAngleDeg, value);
    }
}

TEST_F(TailsitterTest, ManualConfigLoadsWithDefaultNavigationSettings)
{
    const uint8_t saved[] = {7, 25, 25, 30, 12, TAILSITTER_LEFT_WING};
    const pgRegistry_t *group = pgFind(PG_TAILSITTER_CONFIG);
    ASSERT_NE(nullptr, group);
    ASSERT_TRUE(pgLoad(group, saved, sizeof(saved), 2));
    EXPECT_EQ(tailsitterConfig()->pilotOrientation, TAILSITTER_LEFT_WING);
    EXPECT_EQ(tailsitterConfig()->crashAngleDeg, 70);
    EXPECT_EQ(tailsitterConfig()->gpsRescueVtolLand, 0);
    EXPECT_EQ(tailsitterConfig()->legacyMinThrottlePercent, 65);
    EXPECT_EQ(tailsitterConfig()->throttleFloorPercent, 15);
    EXPECT_EQ(tailsitterConfig()->maxSinkRate, 20);
    EXPECT_EQ(tailsitterConfig()->vtolTransitionDistanceM, 30);
}

TEST_F(TailsitterTest, V2RecordKeepsTuneWithoutOptingIntoVerticalLanding)
{
    const uint8_t saved[] = {7, 25, 25, 30, 12, TAILSITTER_LEFT_WING, 1, 55, 60, 10, 20, 30, 40, 50, 60, 23};
    for (int size : {9, 16}) {
        ASSERT_TRUE(pgLoad(pgFind(PG_TAILSITTER_CONFIG), saved, size, 2));
        EXPECT_EQ(tailsitterConfig()->thrustTrimDeg, 7);
        EXPECT_EQ(tailsitterConfig()->pilotOrientation, TAILSITTER_LEFT_WING);
        EXPECT_EQ(tailsitterConfig()->gpsRescueVtolLand, 0);
        EXPECT_EQ(tailsitterConfig()->legacyMinThrottlePercent, 55);
        EXPECT_EQ(tailsitterConfig()->throttleFloorPercent, 15);
        EXPECT_EQ(tailsitterConfig()->maxSinkRate, 20);
        EXPECT_EQ(tailsitterConfig()->crashAngleDeg, 60);
        EXPECT_EQ(tailsitterConfig()->vtolTransitionDistanceM, 30);
    }
}

TEST_F(TailsitterTest, LegacyFloorIsNeverAnAbsoluteThrottle)
{
    const pgRegistry_t *group = pgFind(PG_TAILSITTER_CONFIG);
    uint8_t saved[] = {7, 25, 25, 30, 12, TAILSITTER_LEFT_WING, 1, 65, 60, 10, 20, 30, 40, 50, 60, 23, 17, 1};
    for (int old : {0, 55, 65, 100}) {
        saved[7] = old;
        ASSERT_TRUE(pgLoad(group, saved, sizeof(saved), 2));
        EXPECT_EQ(tailsitterConfig()->vtolTransitionDistanceM, 17);
        EXPECT_EQ(tailsitterConfig()->gpsRescueVtolLand, 1);
        EXPECT_EQ(tailsitterConfig()->throttleFloorPercent, 15);
        EXPECT_EQ(tailsitterConfig()->maxSinkRate, 20);
        EXPECT_EQ(tailsitterConfig()->knifeEdgeAngleDeg, 45);
    }
    tailsitterConfigMutable()->throttleFloorPercent = 0;
    tailsitterConfigMutable()->maxSinkRate = 0;
    uint8_t current[sizeof(tailsitterConfig_t)];
    ASSERT_EQ(sizeof(current), pgStore(group, current, sizeof(current)));
    ASSERT_TRUE(pgLoad(group, current, sizeof(current), 2));
    EXPECT_EQ(tailsitterConfig()->throttleFloorPercent, 0);
    EXPECT_EQ(tailsitterConfig()->maxSinkRate, 0);
}

TEST_F(TailsitterTest, ExplicitRescueOptInSurvivesReloadWithoutRequestingManualHover)
{
    tailsitterSetSwitchAssigned(false);
    EXPECT_FALSE(tailsitterConfigured());
    tailsitterConfig_t saved = *tailsitterConfig();
    saved.gpsRescueVtolLand = 1;
    saved.vtolTransitionDistanceM = 0;
    ASSERT_TRUE(pgLoad(pgFind(PG_TAILSITTER_CONFIG), reinterpret_cast<const uint8_t *>(&saved), sizeof(saved), 2));
    EXPECT_EQ(tailsitterConfig()->vtolTransitionDistanceM, 0);
    EXPECT_TRUE(tailsitterConfigured());
    EXPECT_FALSE(tailsitterHoverRequested());
    fixedWing = false;
    EXPECT_FALSE(tailsitterConfigured());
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

TEST_F(TailsitterTest, ColdTakeoffResistsPhysicalYawOnlyDuringAutomaticHover)
{
    aligned = false;
    rMat.m[NWU_N][Z] = -1;
    rMat.m[NWU_W][Z] = 0;
    armHover();
    gyro.gyroADCf[X] = 12;
    step();
    EXPECT_FLOAT_EQ(command.rate.x, 0);
    flightModeFlags = AUTOPILOT_MODE;
    tailsitterSetNav(now, true, 0, 0, 0, 0.5f);
    step();
    step();
    EXPECT_NEAR(command.rate.x, -0.6f, 0.01f);
    // Rotate estimated north by 90 degrees without a physical turn.
    rMat.m[NWU_N][Z] = 0;
    rMat.m[NWU_W][Z] = 1;
    gyro.gyroADCf[X] = 0;
    step();
    EXPECT_NEAR(command.rate.x, -0.6f, 0.01f);
    aligned = true;
    vector2_t bearing{};
    ASSERT_TRUE(tailsitterTakeLaunchBearing(now, &bearing));
    EXPECT_NEAR(bearing.v[ENU_E], 1, 0.001f);
    EXPECT_FALSE(tailsitterTakeLaunchBearing(now, &bearing));
    step();
    EXPECT_NEAR(command.rate.x, 0, 0.001f);
}

TEST_F(TailsitterTest, PilotFrameCannotRotateGuidanceOrRetainItAfterHandoff)
{
    const uint16_t modes[] = {POS_HOLD_MODE | ALT_HOLD_MODE, AUTOPILOT_MODE,
        AUTOPILOT_MODE | GPS_RESCUE_MODE, AUTOPILOT_MODE | FAILSAFE_MODE};
    for (uint16_t mode : modes) {
        tailsitterCommand_t reference[4]{};
        for (auto frame : {TAILSITTER_BELLY, TAILSITTER_LEFT_WING, TAILSITTER_RIGHT_WING}) {
            SetUp();
            tailsitterConfigMutable()->pilotOrientation = frame;
            armHover();
            flightModeFlags = mode;
            phase = mode & (GPS_RESCUE_MODE | FAILSAFE_MODE) ? FAILSAFE_AUTOPILOT : FAILSAFE_IDLE;
            failsafe = mode & FAILSAFE_MODE;
            receiver = !failsafe;
            // Delivered rates and FF can still reflect an earlier pilot input.
            stick[FD_PITCH] = .16f;
            ff[FD_ROLL] = 92;
            ff[FD_YAW] = -76;
            rates[FD_YAW] = 140;
            for (int i = 0; i < 4; i++) {
                orient(82 + i);
                const float side = i % 2 ? -1.0f : 1.0f;
                tailsitterSetNav(now, true, side * 8, -4, 7 * side, .55f);
                step();
                ASSERT_TRUE(command.navigation);
                if (frame == TAILSITTER_BELLY) {
                    reference[i] = command;
                }
                EXPECT_EQ(reference[i].weight, command.weight);
                for (int axis = 0; axis < 3; axis++) {
                    EXPECT_EQ(reference[i].rate.v[axis], command.rate.v[axis]);
                    EXPECT_EQ(0.0f, command.feedforward.v[axis]);
                }
            }
            receiver = true;
            failsafe = false;
            phase = FAILSAFE_IDLE;
            flightModeFlags = ANGLE_MODE;
            orient(90);
            rates[FD_YAW] = 0;
            stick[FD_ROLL] = frame == TAILSITTER_BELLY ? .3f : 0;
            rates[FD_ROLL] = stick[FD_ROLL] * getMaxRcRate(FD_ROLL);
            stick[FD_PITCH] = frame == TAILSITTER_BELLY ? 0 : frame == TAILSITTER_LEFT_WING ? -.3f : .3f;
            rates[FD_PITCH] = stick[FD_PITCH] * getMaxRcRate(FD_PITCH);
            step();
            EXPECT_FALSE(command.navigation);
            EXPECT_LT(command.rate.z, -10);
            EXPECT_NEAR(command.rate.x, 0, .001);
            EXPECT_EQ(0.0f, vector3NormSq(&command.feedforward));
            stick[FD_PITCH] = stick[FD_ROLL] = 0;
            rates[FD_PITCH] = rates[FD_ROLL] = 0;
            step();
            EXPECT_NEAR(vector3NormSq(&command.rate), 0, .001);
            flightModeFlags = POS_HOLD_MODE;
            step();
            EXPECT_FALSE(command.navigation);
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
