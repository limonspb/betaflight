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
#include "flight/imu.h"
#include "flight/pid.h"
#include "flight/tailsitter.h"
#include "pg/tailsitter.h"
#include "sensors/acceleration.h"
#include "sensors/gyro.h"
#include "sensors/pitot.h"
#include "rx/rx.h"

acc_t acc;
gyro_t gyro;
pitot_t pitot;
matrix33_t rMat;
imuConfig_t imuConfig_System;
int16_t debug[DEBUG16_VALUE_COUNT];
uint8_t debugMode;
uint16_t flightModeFlags;
uint8_t armingFlags;
float rcData[MAX_SUPPORTED_RC_CHANNEL_COUNT];
static bool boxes[CHECKBOX_ITEM_COUNT];
static bool receiver, failsafe, fixedWing, validImu, validPitot;
#if ENABLE_RESCUE_PLAN
static bool rescuePlan;
bool flightPlanNavIsRescuePlanActive(void) { return rescuePlan; }
#endif
static float stick[3], rates[3], ff[3], mixRange;
static uint8_t throttle;

bool IS_RC_MODE_ACTIVE(boxId_e box) { return boxes[box]; }
bool imuAttitudeIsFresh(timeUs_t) { return validImu; }
bool accIsCalibrationComplete(void) { return true; }
bool rxAreFlightChannelsValid(void) { return receiver; }
bool failsafeIsActive(void) { return failsafe; }
bool isFixedWing(void) { return fixedWing; }
bool featureIsEnabled(const uint32_t) { return false; }
bool sensors(uint32_t mask) { return mask == SENSOR_ACC || (mask == SENSOR_PITOT && validPitot); }
bool pitotIsCalibrated(void) { return validPitot; }
float getRcDeflection(int axis) { return stick[axis]; }
float getRcDeflectionAbs(int axis) { return fabsf(stick[axis]); }
float getSetpointRate(int axis) { return rates[axis]; }
float getFeedforward(int axis) { return ff[axis]; }
float getMotorMixRange(void) { return mixRange; }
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
        rescuePlan = false;
#endif
        tailsitterConfigMutable()->enabled = 1;
        imuConfigMutable()->small_angle = 25;
        fixedWing = validImu = receiver = true;
        failsafe = validPitot = false;
        armingFlags = flightModeFlags = 0;
        memset(boxes, 0, sizeof(boxes));
        memset(rcData, 0, sizeof(rcData));
        memset(stick, 0, sizeof(stick));
        memset(rates, 0, sizeof(rates));
        memset(ff, 0, sizeof(ff));
        memset(&gyro, 0, sizeof(gyro));
        debugMode = DEBUG_TAILSITTER;
        mixRange = 0;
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

TEST_F(TailsitterTest, TailArmingNeedsVerifiedThrustAxisAndRequest)
{
    boxes[BOXTAILSITTERHOVER] = true;
    EXPECT_FALSE(tailsitterCanArm(now));
    orient(90);
    EXPECT_TRUE(tailsitterCanArm(now));
    EXPECT_FALSE(tailsitterCanArm(now + 150000));
    boxes[BOXLAUNCH] = true;
    EXPECT_FALSE(tailsitterCanArm(now));
    boxes[BOXLAUNCH] = false;
    orient(-90);
    EXPECT_FALSE(tailsitterCanArm(now));
    orient(90);
    validImu = false;
    EXPECT_FALSE(tailsitterCanArm(now));
    validImu = true;
    fixedWing = false;
    EXPECT_FALSE(tailsitterCanArm(now));
    fixedWing = true;
    boxes[BOXTAILSITTERHOVER] = false;
    EXPECT_FALSE(tailsitterCanArm(now));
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
        EXPECT_NEAR(89, command.rate.x, 0.01);
        EXPECT_NEAR(-24, command.rate.y, 0.01);
        EXPECT_NEAR(-35, command.rate.z, 0.01);
        EXPECT_NEAR(4, command.feedforward.x, 0.01);
        EXPECT_NEAR(-2, command.feedforward.y, 0.01);
        EXPECT_NEAR(-3, command.feedforward.z, 0.01);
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
    step();
    EXPECT_LT(command.rate.z, -30);
    stick[FD_ROLL] = 0;
    stick[FD_PITCH] = -0.5f;
    step();
    EXPECT_LT(command.rate.y, -30);
    stick[FD_PITCH] = 0;
    rates[FD_YAW] = 50;
    step();
    EXPECT_NEAR(command.rate.x, 50, 0.01);
}

TEST_F(TailsitterTest, AssistWaitsForMeasuredAttitudeAndReverses)
{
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

TEST_F(TailsitterTest, ReachesHoverWithoutPitotAndReturnsAfterDwell)
{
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

TEST_F(TailsitterTest, OptionalPitotGateWaitsForValidSpeed)
{
    tailsitterConfigMutable()->minAirspeedMs = 12;
    armHover();
    boxes[BOXTAILSITTERHOVER] = false;
    followReference(350);
    EXPECT_EQ(debug[0], 3);
    validPitot = true;
    pitot.airspeed = 900;
    followReference(30);
    EXPECT_EQ(debug[0], 3);
    pitot.airspeed = 1210;
    followReference(30);
    EXPECT_FALSE(tailsitterActive());
}

TEST_F(TailsitterTest, UnderpoweredOffEdgeRetainsHoverEvenAfterThrottleRecovers)
{
    flightModeFlags = ANGLE_MODE;
    armHover();
    throttle = 5;
    boxes[BOXTAILSITTERHOVER] = false;
    step();
    EXPECT_EQ(debug[0], 6);
    EXPECT_EQ(debug[3], 5);
    EXPECT_FLOAT_EQ(1, command.weight);
    EXPECT_NEAR(0, command.rate.y, 0.01);
    throttle = 50;
    for (int i = 0; i < 50; i++) step();
    EXPECT_EQ(debug[0], 6);
    boxes[BOXTAILSITTERHOVER] = true;
    step();
    EXPECT_EQ(debug[0], 2);
    boxes[BOXTAILSITTERHOVER] = false;
    step();
    EXPECT_EQ(debug[0], 3);
}

TEST_F(TailsitterTest, MidTransitionPowerLossDecaysAutomaticRateWithFullPilotControl)
{
    flightModeFlags = ANGLE_MODE;
    armHover();
    boxes[BOXTAILSITTERHOVER] = false;
    followReference(100);
    const float lastTilt = debug[1] * 0.1f;
    throttle = 2;
    step();
    EXPECT_EQ(debug[0], 5);
    EXPECT_EQ(debug[3], 5);
    EXPECT_FLOAT_EQ(command.weight, 1);
    EXPECT_LE(fabsf(command.rate.y), 30.01f);
    for (int i = 0; i < 27; i++) step();
    EXPECT_NEAR(0, command.rate.y, 0.01);
    rates[FD_ROLL] = 100;
    step();
    EXPECT_NEAR(command.rate.z, -100.0f * sinf(DEGREES_TO_RADIANS(lastTilt)), 0.2f);
    EXPECT_NEAR(command.rate.x, 100.0f * cosf(DEGREES_TO_RADIANS(lastTilt)), 0.2f);
}

TEST_F(TailsitterTest, TimeoutConsumesUnusableEdgesWithoutAutomaticRestart)
{
    flightModeFlags = ANGLE_MODE;
    armHover();
    boxes[BOXTAILSITTERHOVER] = false;
    tailsitterConfigMutable()->timeoutSeconds = 3;
    mixRange = 1.1f;
    for (int i = 0; i < 310; i++) step();
    EXPECT_EQ(debug[0], 5);
    EXPECT_EQ(debug[3], 6);
    EXPECT_FLOAT_EQ(1, command.weight);
    // A switch edge with saturated motors is consumed.
    boxes[BOXTAILSITTERHOVER] = true;
    step();
    mixRange = 0;
    step();
    EXPECT_EQ(debug[0], 5);
    // A switch edge while banked 90 degrees is also consumed.
    rMat.m[NWU_U][X] = 0;
    rMat.m[NWU_U][Y] = 1;
    boxes[BOXTAILSITTERHOVER] = false;
    step();
    orient(90);
    step();
    EXPECT_EQ(debug[0], 5);
    boxes[BOXTAILSITTERHOVER] = true;
    step();
    EXPECT_EQ(debug[0], 1);
}

TEST_F(TailsitterTest, StickAbortImmediatelyProvidesFullPilotRates)
{
    flightModeFlags = ANGLE_MODE;
    armHover();
    boxes[BOXTAILSITTERHOVER] = false;
    followReference(20);
    stick[FD_PITCH] = 0.9f;
    rates[FD_PITCH] = 175;
    step();
    EXPECT_EQ(debug[0], 5);
    EXPECT_EQ(debug[3], 4);
    EXPECT_FLOAT_EQ(1, command.weight);
    EXPECT_FLOAT_EQ(175, command.rate.y);
    rates[FD_PITCH] = 0;
    stick[FD_PITCH] = 0;
    step();
    EXPECT_FLOAT_EQ(0, command.rate.y);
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
    EXPECT_FLOAT_EQ(-30, command.rate.y);
    // The FC can rotate after the fault, or report a non-finite attitude.
    rMat.m[NWU_U][X] = NAN;
    boxes[BOXTAILSITTERHOVER] = true;
    validImu = true;
    step();
    EXPECT_FLOAT_EQ(-30, command.rate.y);
    orient(90);
    step();
    EXPECT_EQ(debug[0], 5);
    receiver = false;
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

TEST_F(TailsitterTest, LinkGapBeforeStageTwoKeepsHoverFrame)
{
    flightModeFlags = ANGLE_MODE;
    armHover();
    followReference(30);
    receiver = false;
    boxes[BOXTAILSITTERHOVER] = false;  // rxfail may substitute the aux channel.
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
    EXPECT_EQ(debug[0], 3);
}

TEST_F(TailsitterTest, LinkGapDoesNotHoldTransitionsOrNavigation)
{
    armHover();
    boxes[BOXTAILSITTERHOVER] = false;
    step();
    ASSERT_EQ(debug[0], 3);
    receiver = false;
    step();
    EXPECT_FALSE(tailsitterActive());
    EXPECT_EQ(debug[3], 3);

    armingFlags = 0;
    step();
    receiver = true;
    armHover();
    flightModeFlags = POS_HOLD_MODE;
    tailsitterSetNav(now, true, 0, 0, 0.5f);
    step();
    ASSERT_TRUE(command.navigation);
    receiver = false;
    step();
    EXPECT_FALSE(command.navigation);
    EXPECT_FLOAT_EQ(0, command.weight);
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
}

TEST_F(TailsitterTest, TransitionRejectsLargeAutomaticRateAndDisarmClearsRecovery)
{
    flightModeFlags = ANGLE_MODE;
    armHover();
    boxes[BOXTAILSITTERHOVER] = false;
    step();
    orient(35);
    step();
    EXPECT_LE(fabsf(command.rate.y), 1.5f * tailsitterConfig()->rateToCruise + 0.01f);
    throttle = 5;
    step();
    EXPECT_EQ(debug[0], 5);
    armingFlags = 0;
    step();
    EXPECT_FALSE(tailsitterActive());
    EXPECT_FLOAT_EQ(0, command.weight);
}

TEST_F(TailsitterTest, LaunchHoldRescueAndPassthruTakePriority)
{
    for (auto mode : {LAUNCH_MODE, ALT_HOLD_MODE, POS_HOLD_MODE, AUTOPILOT_MODE, GPS_RESCUE_MODE, PASSTHRU_MODE, HORIZON_MODE}) {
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

TEST_F(TailsitterTest, NavigationHoverCommandsHavePhysicalSignsAndIgnoreRcRates)
{
    armHover();
    flightModeFlags = POS_HOLD_MODE;
    boxes[BOXTAILSITTERHOVER] = false;
    stick[FD_PITCH] = 0.35f;
    rates[FD_PITCH] = 190.0f;
    rates[FD_YAW] = 100.0f;
    ff[FD_PITCH] = 100.0f;
    tailsitterSetNav(now, true, 10.0f, 12.0f, 0.4f);
    step();
    EXPECT_TRUE(tailsitterInHover());
    EXPECT_TRUE(command.navigation);
    EXPECT_GT(-command.rate.y, 40);  // Positive nav pitch raises the nose.
    EXPECT_GT(-command.rate.z, 35);  // Positive virtual roll commands negative body yaw.
    EXPECT_NEAR(command.rate.x, 0, 0.001);
    EXPECT_FLOAT_EQ(vector3NormSq(&command.feedforward), 0);
    for (int i = 0; i < 16; i++) step();
    EXPECT_TRUE(tailsitterNavFailed());
    EXPECT_FALSE(command.navigation);
    EXPECT_FLOAT_EQ(command.weight, 0);
    // Repeated publication cannot silently resume a failed task.
    tailsitterSetNav(now, true, 0, 0, 0.6f);
    step();
    EXPECT_FALSE(command.navigation);
}

TEST_F(TailsitterTest, NavigationPowerAndTakeoverAreIndependentOfPilotThrottle)
{
    armHover();
    flightModeFlags = ALT_HOLD_MODE;
    throttle = 0;
    tailsitterSetNav(now, false, 0, 0, 0.5f);
    step();
    EXPECT_TRUE(command.navigation);
    EXPECT_EQ(debug[0], 3);
    EXPECT_FALSE(tailsitterNavFailed());
    rcData[FD_YAW] = -0.9f;  // Autopilot yaw may have replaced the processed stick with zero.
    step();
    EXPECT_TRUE(tailsitterNavFailed());
    EXPECT_FALSE(command.navigation);
    EXPECT_FLOAT_EQ(command.weight, 0);
}

TEST_F(TailsitterTest, NavigationRejectsBadCommandsAndRealModeConflicts)
{
    armHover();
    flightModeFlags = POS_HOLD_MODE;
    tailsitterSetNav(now, true, NAN, 0, 0.4f);
    step();
    EXPECT_TRUE(tailsitterNavFailed());
    EXPECT_FALSE(command.navigation);
    tailsitterClearNav();
    flightModeFlags = POS_HOLD_MODE | LAUNCH_MODE;
    tailsitterSetNav(now, true, 0, 0, 0.4f);
    step();
    EXPECT_TRUE(tailsitterNavFailed());
    EXPECT_FALSE(command.navigation);
}

TEST_F(TailsitterTest, ReceiverLossCannotRunAnOrdinaryMission)
{
    armHover();
    flightModeFlags = AUTOPILOT_MODE | FAILSAFE_MODE;
    receiver = false;
    tailsitterSetNav(now, true, 0, 0, 0.4f);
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
    tailsitterSetNav(now, true, 0, 0, 0.5f);
    step();
    EXPECT_FALSE(command.navigation);
    EXPECT_TRUE(tailsitterNavFailed());
}

#if ENABLE_RESCUE_PLAN
TEST_F(TailsitterTest, ActiveReturnHomePlanAloneCanUseFreshCommandsDuringRxLoss)
{
    armHover();
    rescuePlan = true;
    receiver = false;
    failsafe = true;
    rcData[FD_YAW] = 1.0f;  // Failsafe substitutes must not steer the aircraft.
    rates[FD_YAW] = 200;
    flightModeFlags = AUTOPILOT_MODE | FAILSAFE_MODE;
    tailsitterSetNav(now, true, 0, 0, 0.4f);
    step();
    EXPECT_TRUE(command.navigation);
    EXPECT_NEAR(vector3NormSq(&command.rate), 0, 0.001);
    EXPECT_FALSE(tailsitterNavFailed());
    rescuePlan = false;
    now += 125;
    tailsitterUpdate(now, &profile, 5.0f, &command);
    EXPECT_FALSE(command.navigation);
    EXPECT_TRUE(tailsitterNavFailed());
}
#endif

TEST_F(TailsitterTest, LateCruiseCommandReacquiresMeasuredHoverBeforeHandoff)
{
    armHover();
    flightModeFlags = POS_HOLD_MODE;
    step();  // The mode arrived before the first navigation target.
    EXPECT_FALSE(command.navigation);
    tailsitterSetNav(now, false, 0, 0, 0.5f);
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
    tailsitterSetNav(now, true, 0, 0, 0.5f);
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

TEST_F(TailsitterTest, ClearNavigationOnPilotModeChangeCapturesRateFrame)
{
    armHover();
    flightModeFlags = POS_HOLD_MODE;
    tailsitterSetNav(now, false, 0, 0, 0.5f);
    step();
    ASSERT_TRUE(command.navigation);
    tailsitterClearNav();
    flightModeFlags = 0;
    step();
    EXPECT_FALSE(command.navigation);
    EXPECT_FALSE(tailsitterNavFailed());
    EXPECT_EQ(debug[0], 5);
    EXPECT_FLOAT_EQ(command.weight, 1);
}

TEST_F(TailsitterTest, ConfigResetAndBounds)
{
    pgResetAll();
    EXPECT_EQ(tailsitterConfig()->enabled, 0);
    auto *cfg = tailsitterConfigMutable();
    cfg->enabled = 8;
    cfg->thrustTrimDeg = -110;
    cfg->rateToHover = 0;
    cfg->timeoutSeconds = 255;
    validateTailsitterConfig();
    EXPECT_EQ(cfg->enabled, 0);
    EXPECT_EQ(cfg->thrustTrimDeg, -15);
    EXPECT_EQ(cfg->rateToHover, 10);
    EXPECT_EQ(cfg->timeoutSeconds, 30);
}
