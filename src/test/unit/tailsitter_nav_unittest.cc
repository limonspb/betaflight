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

#include <cmath>
#include <limits>

extern "C" {
#include "platform.h"

#include "build/debug.h"
#include "flight/imu.h"
#include "fc/runtime_config.h"
#include "fc/rc_controls.h"
#include "fc/rc.h"
#include "flight/autopilot.h"
#include "flight/position_nav.h"
#include "flight/flight_plan_nav.h"
#include "pg/pos_hold.h"
#include "sensors/gyro.h"
#include "io/gps.h"
gpsSolutionData_t gpsSol;
#include "drivers/time.h"
#include "flight/position.h"
#include "flight/position_estimator.h"
#include "flight/tailsitter.h"
#include "flight/tailsitter_heading.h"
#include "flight/tailsitter_nav.h"
#include "flight/tailsitter_landing.h"
#include "pg/autopilot.h"
#include "pg/autopilot_wing.h"
#include "pg/tailsitter.h"
#include "rx/rx.h"

uint8_t debugMode;
int16_t debug[DEBUG16_VALUE_COUNT];
matrix33_t rMat;
autopilotConfig_t autopilotConfig_System;
autopilotWingConfig_t autopilotWingConfig_System;
tailsitterConfig_t tailsitterConfig_System;
rxConfig_t rxConfig_System;
static positionEstimate3d_t estimate;
uint8_t armingFlags;
uint16_t flightModeFlags;
gyroConfig_t gyroConfig_System;
rcControlsConfig_t rcControlsConfig_System;
posHoldConfig_t posHoldConfig_System;
float rcCommand[4];
static timeUs_t clockUs;
static float rate, heading;
static bool emergency;
static bool climbActive;
static float climbBearing;
bool flightPlanNavIsRescuePlanActive(void) { return climbActive; }
bool flightPlanNavRescueBearing(float *bearingDeg)
{
    *bearingDeg = climbBearing;
    return climbActive;
}
static vector2_t sticks;
timeUs_t micros(void) { return clockUs; }
timeUs_t autopilotTaskIntervalUs(timeUs_t) { return 10000; }
bool tailsitterPilotHold(void) { return !FLIGHT_MODE(AUTOPILOT_MODE); }
vector2_t tailsitterPilotTilt(void) { return sticks; }
float getRcDeflectionAbs(int axis) { return fabsf(sticks.v[axis]); }
bool tailsitterLandingActive(void) { return rate > 0; }
float tailsitterLandingGroundCm(void) { return 0; }
float tailsitterLandingRateCmS(void) { return rate; }
bool tailsitterLandingIsEmergency(void) { return emergency; }
bool isBelowLandingAltitude(void) { return estimate.position.z < 700; }
float getAltitudeAccelerationControl(void) { return estimate.acceleration.z; }
attitudeEulerAngles_t imuControlAttitude(void)
{
    attitudeEulerAngles_t angles{};
    angles.values.yaw = lrintf(heading * 10);
    return angles;
}
static int pilotOffset;
attitudeEulerAngles_t imuPilotAttitude(void)
{
    auto pilot = imuControlAttitude();
    pilot.values.yaw = (pilot.values.yaw + pilotOffset + 3600) % 3600;
    return pilot;
}
static bool headingValid, attitudeFresh, failed, commandSent, commandHover;
static float wingWeight, rollDeg, pitchDeg, yawRate, throttleCmd;

const positionEstimate3d_t *positionEstimatorGetEstimate(void) { return &estimate; }
float getAltitudeCmControl(void) { return estimate.position.v[ENU_U]; }
float getAltitudeDerivativeControl(void) { return estimate.velocity.v[ENU_U]; }
bool imuIsHeadingValid(void) { return headingValid; }
bool imuAttitudeIsFresh(timeUs_t) { return attitudeFresh; }
static bool dwellPending, recovering;
static float recoveryPitch;
bool imuTailsitterHeadingRecoveryActive(void) { return recovering; }
float imuTailsitterHeadingRecoveryPitchDeg(void) { return recoveryPitch; }
bool tailsitterInHover(void) { return wingWeight == 0.0f && !dwellPending; }
float tailsitterForwardFlightWeight(void) { return wingWeight; }
bool tailsitterTakeLaunchBearing(timeUs_t, vector2_t *) { return false; }
bool tailsitterNavFailed(void) { return failed; }
void tailsitterClearNav(void) { commandSent = failed = false; }
void tailsitterSetNav(timeUs_t, bool hover, float roll, float pitch, float error, float throttle)
{
    commandSent = true;
    commandHover = hover;
    rollDeg = roll;
    pitchDeg = pitch;
    yawRate = error;
    throttleCmd = throttle;
}
}

#include "gtest/gtest.h"

class TailsitterNavTest : public ::testing::Test {
protected:
    float throttle;
    hoverTarget_t goal{};

    void orient(float bodyNoseUpDeg, float bearingDeg)
    {
        heading = bearingDeg;
        const float tilt = DEGREES_TO_RADIANS(bodyNoseUpDeg);
        const float bearing = DEGREES_TO_RADIANS(bearingDeg);
        rMat.m[NWU_N][X] = cosf(tilt) * cosf(bearing);
        rMat.m[NWU_W][X] = -cosf(tilt) * sinf(bearing);
        rMat.m[NWU_U][X] = sinf(tilt);
        rMat.m[NWU_N][Y] = sinf(bearing);
        rMat.m[NWU_W][Y] = cosf(bearing);
        rMat.m[NWU_U][Y] = 0.0f;
        rMat.m[NWU_N][Z] = -sinf(tilt) * cosf(bearing);
        rMat.m[NWU_W][Z] = sinf(tilt) * sinf(bearing);
        rMat.m[NWU_U][Z] = cosf(tilt);
    }

    bool step()
    {
        clockUs += 10000;
        if (goal.holdXY) {
            tailsitterPositionControl(clockUs);
        }
        return tailsitterNavUpdate(clockUs, 10000, &goal, &throttle);
    }

    void SetUp() override
    {
        armingFlags = ARMED;
        flightModeFlags = ALT_HOLD_MODE | POS_HOLD_MODE;
        clockUs = 1000000;
        pilotOffset = 0;
        climbActive = false;
        sticks = {};
        rate = wingWeight = 0;
        emergency = false;
        dwellPending = recovering = false;
        headingValid = attitudeFresh = true;
        estimate = {};
        estimate.position.z = 1000;
        estimate.isValidZ = estimate.isValidXY = true;
        goal.hover = goal.holdXY = goal.pilot = true;
        goal.altitudeM = 10;
        auto &cfg = autopilotConfig_System;
        cfg = {};
        cfg.hoverThrottle = 1500;
        cfg.throttleMin = 1100;
        cfg.throttleMax = 1900;
        cfg.landingDescentRate = 50;
        cfg.maxVelocity = 500;
        cfg.maxAngle = 23;
        cfg.positionP = cfg.positionD = cfg.positionI = cfg.positionA = cfg.positionF = 30;
        cfg.positionCutoff = 30;
        cfg.stopThreshold = 10;
        cfg.altitudeP = cfg.altitudeD = cfg.altitudeI = cfg.altitudeA = cfg.altitudeF = 30;
        cfg.maxYawRate = 150;
        cfg.yawP = 30;
        cfg.stickDeadband = 50;
        tailsitterConfigMutable()->thrustTrimDeg = 0;
        tailsitterConfigMutable()->hoverAngleDeg = 25;
        tailsitterConfigMutable()->throttleFloorPercent = 15;
        tailsitterConfigMutable()->maxSinkRate = 20;
        autopilotWingConfigMutable()->cruiseThrottle = 26;
        rxConfigMutable()->mincheck = 1050;
        rcCommand[FD_YAW] = 0;
        orient(90, 0);
        positionNavReset();
        hoverControlInit();
        tailsitterNavReset();
    }
};

TEST_F(TailsitterNavTest, VerticalUsesCentimetresAndMeasuredThrustAxis)
{
    ASSERT_TRUE(step());
    EXPECT_TRUE(commandSent && commandHover);
    EXPECT_NEAR(throttleCmd, 450.0f / 950, 1e-5);
    orient(60, 0);
    ASSERT_TRUE(step());
    EXPECT_NEAR(throttle, (500.0f / sinf(DEGREES_TO_RADIANS(60)) - 50) / 950, 1e-5);
    orient(90, 0);
    goal.altitudeM = 11;
    goal.climbMps = 0.5f;
    estimate.velocity.z = 20;
    estimate.acceleration.z = -50;
    ASSERT_TRUE(step());
    EXPECT_NEAR(throttle, (450 + 54 + .15f - 18 + 9 + 30) / 950, 1e-5);
}

TEST_F(TailsitterNavTest, MinPowerOnlyOnAutomaticDemandAndCruiseCarry)
{
    goal.altitudeM = -30;
    estimate.velocity.z = 1000;
    ASSERT_TRUE(step());
    EXPECT_NEAR(throttle, .15f, 1e-5);
    autopilotConfigMutable()->hoverThrottle = 1470;
    rxConfigMutable()->mincheck = 1100;
    ASSERT_TRUE(step());
    EXPECT_NEAR(throttle, .15f, 1e-5);
    tailsitterConfigMutable()->throttleFloorPercent = 0;
    ASSERT_TRUE(step());
    EXPECT_NEAR(throttle, 0, 1e-5);
    rxConfigMutable()->mincheck = 1050;
    wingWeight = 1;
    ASSERT_TRUE(step());
    EXPECT_NEAR(.26f, throttle, 1e-5);
    wingWeight = 0;
    estimate.velocity.z = -1000;
    ASSERT_TRUE(step());
    EXPECT_NEAR(850.0f / 950, throttle, 1e-5);
}

TEST_F(TailsitterNavTest, SinkLimitRestrictsPositionAndVelocityDemandOnlyOnDescent)
{
    goal.rateLimitMps = 5;
    goal.altitudeM = 0;
    goal.climbMps = -5;
    tailsitterConfigMutable()->throttleFloorPercent = 0;
    ASSERT_TRUE(step());
    // Default gains: 200 cm/s gives 180 us of P and 120 us of feedforward.
    EXPECT_NEAR(throttle, (450 - 180 - 120 - .15f) / 950, 1e-5);
    tailsitterConfigMutable()->maxSinkRate = 0;
    ASSERT_TRUE(step());
    EXPECT_NEAR(throttle, 50.0f / 950, 1e-5);
    goal.altitudeM = 10;
    goal.climbMps = 5;
    ASSERT_TRUE(step());
    const float climb = throttle;
    tailsitterConfigMutable()->maxSinkRate = 20;
    ASSERT_TRUE(step());
    EXPECT_FLOAT_EQ(throttle, climb);
}

TEST_F(TailsitterNavTest, SinkLimitCapsLandingWithoutSpeedingUpTouchdown)
{
    estimate.position.z = 6000;
    goal.altitudeM = 60;
    rate = 500;
    ASSERT_TRUE(step());
    EXPECT_FLOAT_EQ(200, autopilotLandingRateCmS());
    EXPECT_FLOAT_EQ(5998, autopilotLandingTargetAltitudeCm());
    tailsitterConfigMutable()->maxSinkRate = 0;
    ASSERT_TRUE(step());
    EXPECT_FLOAT_EQ(500, autopilotLandingRateCmS());
    EXPECT_FLOAT_EQ(5993, autopilotLandingTargetAltitudeCm());
}

TEST_F(TailsitterNavTest, HoverLegLimitsInheritedDescentAndResetsOnNextLeg)
{
    estimate.position.z = 6000;
    const vector3_t ground = {};
    positionNavSetTargetEf(&ground, 10, 1, 1, true, nullptr, nullptr);
    positionNavSetVerticalProfile(5, 60);
    ASSERT_FLOAT_EQ(-500, positionNavGetTargetVelocityCmS().z);
    positionNavSetTargetEf(&ground, 10, 1, 1, true, nullptr, nullptr);
    positionNavSetVerticalProfile(5, 60);
    positionNavSetSinkLimit(2);
    EXPECT_FLOAT_EQ(-200, positionNavGetTargetVelocityCmS().z);
    positionNavUpdate(.1f, &estimate);
    EXPECT_NEAR(5980, positionNavGetTargetAltitudeCm(), .01f);
    positionNavClearTarget();
    positionNavSetTargetEf(&ground, 10, 1, 1, true, nullptr, nullptr);
    positionNavSetVerticalProfile(5, 60);
    EXPECT_FLOAT_EQ(-500, positionNavGetTargetVelocityCmS().z);
}

TEST_F(TailsitterNavTest, LandingNeedsValidAttitudeToUpdateThrottle)
{
    rate = 200;
    ASSERT_TRUE(step());
    const float lastThrottle = throttle;
    const float lastTarget = autopilotLandingTargetAltitudeCm();
    rMat.m[NWU_U][X] = .8f;
    EXPECT_FALSE(step());
    EXPECT_FALSE(commandSent);
    EXPECT_FLOAT_EQ(lastThrottle, throttle);
    EXPECT_FLOAT_EQ(lastTarget, autopilotLandingTargetAltitudeCm());
    orient(90, 0);
    ASSERT_TRUE(step());
    EXPECT_LT(autopilotLandingTargetAltitudeCm(), lastTarget);
}

TEST_F(TailsitterNavTest, NativeLandingRampResetsAfterRelease)
{
    rate = 200;
    for (int i = 0; i < 100; i++) {
        ASSERT_TRUE(step());
    }
    EXPECT_NEAR(950, autopilotLandingTargetAltitudeCm(), .01f);
    rate = 0;
    ASSERT_TRUE(step());
    EXPECT_FALSE(autopilotIsLanding());
    goal.altitudeM = 5;
    rate = 20;
    ASSERT_TRUE(step());
    EXPECT_NEAR(499.8f, autopilotLandingTargetAltitudeCm(), .01f);
}

TEST_F(TailsitterNavTest, BrakingFollowsEarthVelocityThroughYaw)
{
    estimate.velocity.x = 300;
    ASSERT_TRUE(step());
    EXPECT_LT(rollDeg, 0);
    EXPECT_NEAR(0, pitchDeg, .01f);
    orient(83, 90);
    ASSERT_TRUE(step());
    EXPECT_NEAR(0, rollDeg, .01f);
    EXPECT_GT(pitchDeg, 0);
    EXPECT_LE(hypotf(rollDeg, pitchDeg), 23.001f);
}

TEST_F(TailsitterNavTest, FullPilotVelocityAndReleaseRetainPositionAuthority)
{
    sticks = {{1, 1}};
    for (int i = 0; i < 50; i++) {
        ASSERT_TRUE(step());
    }
    EXPECT_GT(rollDeg, 0);
    EXPECT_LT(pitchDeg, 0);
    EXPECT_NEAR(23, hypotf(rollDeg, pitchDeg), .01f);
    sticks = {};
    estimate.velocity.x = 300;
    for (int i = 0; i < 50; ++i) {
        ASSERT_TRUE(step());
    }
    EXPECT_LT(rollDeg, 0);
    estimate.velocity.x = 0;
    for (int i = 0; i < 200; ++i) {
        ASSERT_TRUE(step());
    }
    EXPECT_NEAR(0, rollDeg, .1f);
}

TEST_F(TailsitterNavTest, InvalidPositionFallsBackToPilotTiltAndReanchors)
{
    headingValid = false;
    goal.pilotTilt = {{.5f, -.5f}};
    ASSERT_TRUE(step());
    EXPECT_FLOAT_EQ(12.5f, rollDeg);
    EXPECT_FLOAT_EQ(12.5f, pitchDeg);
    headingValid = true;
    estimate.acceleration.x = NAN;
    ASSERT_TRUE(step());
    EXPECT_FLOAT_EQ(12.5f, rollDeg);
    estimate.acceleration.x = 0;
    estimate.position.x = 12000;
    ASSERT_TRUE(step());
    EXPECT_NEAR(0, rollDeg, .1f);
}

TEST_F(TailsitterNavTest, MissingOrNonfiniteInputsCannotPoisonAltitude)
{
    ASSERT_TRUE(step());
    estimate.isValidZ = false;
    EXPECT_FALSE(step());
    EXPECT_FALSE(commandSent);
    estimate.isValidZ = true;
    estimate.acceleration.z = NAN;
    EXPECT_FALSE(step());
    estimate.acceleration.z = 0;
    attitudeFresh = false;
    EXPECT_FALSE(step());
    attitudeFresh = true;
    goal.altitudeM = NAN;
    EXPECT_FALSE(step());
    goal.altitudeM = 10;
    ASSERT_TRUE(step());
    EXPECT_NEAR(throttle, 450.0f / 950, 1e-5);
    failed = true;
    EXPECT_FALSE(step());
    EXPECT_TRUE(failed);
}

TEST_F(TailsitterNavTest, MotorTiltDefinesVerticalThrust)
{
    tailsitterConfigMutable()->thrustTrimDeg = 7;
    orient(83, 0);
    ASSERT_TRUE(step());
    EXPECT_NEAR(450.0f / 950, throttle, 1e-5);
    orient(53, 0);
    ASSERT_TRUE(step());
    EXPECT_NEAR((500.0f / cosf(DEGREES_TO_RADIANS(30)) - 50) / 950, throttle, 1e-5);
    rMat.m[NWU_U][Z] = NAN;
    EXPECT_FALSE(step());
}

TEST_F(TailsitterNavTest, PowerFloorAndCruiseCarryRespectTheMaximum)
{
    autopilotConfigMutable()->throttleMax = 1400;
    autopilotConfigMutable()->hoverThrottle = 1700;
    autopilotWingConfigMutable()->cruiseThrottle = 65;
    for (float blend : {0.0f, .5f, 1.0f}) {
        wingWeight = blend;
        ASSERT_TRUE(step());
        EXPECT_NEAR(350.0f / 950, throttle, 1e-5);
    }
}

TEST_F(TailsitterNavTest, LandingWindTurnCanStartAtAnyHeightAndReleasesYawToPilot)
{
    flightModeFlags |= AUTOPILOT_MODE;
    goal.pilot = false;
    autopilotConfigMutable()->landingAltitudeM = 7;
    autopilotConfigMutable()->waypointHoldRadius = 200;
    const vector3_t pad = {{0, 0, 10}};
    positionNavSetTargetEf(&pad, 5, 2, .5f, true, nullptr, nullptr);
    ASSERT_TRUE(step());
    ASSERT_TRUE(positionNavTargetReached());
    autopilotSetNavHeadingOverride(true, -90); // Earlier launch bearing.
    rate = 50;
    ASSERT_TRUE(step());
    EXPECT_NEAR(0, yawRate, .01f);
    estimate.position.y = -900;
    estimate.velocity.y = -100;
    rate = 0;
    for (int i = 0; i < 100; i++) {
        ASSERT_TRUE(step());
    }
    ASSERT_GT(fabsf(pitchDeg), 22);
    EXPECT_FALSE(hoverWindTurnActive());
    rate = 50;
    for (int height : {1000, 700, 200}) {
        estimate.position.z = height;
        emergency = true;
        ASSERT_TRUE(step());
        EXPECT_FALSE(hoverWindTurnActive());
        EXPECT_NEAR(0, hoverYawRate(), .01f);
        emergency = false;
        ASSERT_TRUE(step());
        ASSERT_TRUE(step());
        EXPECT_TRUE(hoverWindTurnActive()) << height;
        EXPECT_GT(fabsf(yawRate), 10) << height;
    }
    flightModeFlags &= ~AUTOPILOT_MODE;
    rate = 0;
    goal.pilot = true;
    ASSERT_TRUE(step());
    EXPECT_FALSE(hoverWindTurnActive());
    EXPECT_NEAR(0, yawRate, .01f);
}

TEST_F(TailsitterNavTest, NonLandingWindTurnStillRequiresHeight)
{
    flightModeFlags |= AUTOPILOT_MODE;
    goal.pilot = false;
    autopilotConfigMutable()->landingAltitudeM = 7;
    autopilotConfigMutable()->waypointHoldRadius = 200;
    autopilotConfigMutable()->yawMode = YAW_MODE_BEARING;
    const vector3_t point = {{0, 20, 10}};
    positionNavSetTargetEf(&point, 5, 2, .5f, true, nullptr, nullptr);
    estimate.velocity.y = -100;
    for (int height : {200, 700, 701}) {
        estimate.position.z = height;
        for (int i = 0; i < 100; i++) {
            ASSERT_TRUE(step());
        }
        ASSERT_FALSE(positionNavTargetReached());
        ASSERT_GT(fabsf(pitchDeg), 22);
        EXPECT_EQ(height > 700, hoverWindTurnActive());
    }
    estimate.position.z = 200;
    ASSERT_TRUE(step());
    EXPECT_TRUE(hoverWindTurnActive());
    positionNavSetTargetEf(&point, 5, 2, .5f, true, nullptr, nullptr);
    ASSERT_TRUE(step());
    EXPECT_FALSE(hoverWindTurnActive());
    EXPECT_NEAR(0, yawRate, .01f);
}

TEST_F(TailsitterNavTest, ReachedPointCanHoldWindTrimUntilTheNextLeg)
{
    flightModeFlags = AUTOPILOT_MODE | ALT_HOLD_MODE | POS_HOLD_MODE;
    goal.pilot = false;
    const vector3_t home = {{0, 0, 10}};
    positionNavSetTargetEf(&home, 5, 2, .5f, true, nullptr, nullptr);
    for (int i = 0; i < 10; i++) {
        ASSERT_TRUE(step());
    }
    ASSERT_TRUE(positionNavTargetReached());
    // The same 2.4 m offset used to exhaust I at 10.2 degrees, leaving
    // another 7.2 degrees of P that disappeared on returning to home.
    estimate.position.x = 240;
    for (int i = 0; i < 3000; i++) {
        ASSERT_TRUE(step());
    }
    EXPECT_NEAR(-23, rollDeg, .05f);
    estimate.position.x = 0;
    ASSERT_TRUE(step());
    EXPECT_NEAR(-15.8f, rollDeg, .05f);
    estimate.position.x = -100;
    for (int i = 0; i < 100; i++) {
        ASSERT_TRUE(step());
    }
    EXPECT_NEAR(-12.29f, rollDeg, .05f);

    estimate.position.x = 0;
    const vector3_t next = {{0, 20, 10}};
    const vector2_t travel = {{0, 1}};
    positionNavSetTargetEf(&next, 5, 2, .5f, true, nullptr, nullptr);
    positionNavSetVelocityFeedforward(&travel);
    ASSERT_TRUE(step());
    EXPECT_NEAR(0, rollDeg, .01f);
}

TEST_F(TailsitterNavTest, DisabledPositionIntegralLeavesOnlyThePositionCorrection)
{
    autopilotConfigMutable()->positionI = 0;
    hoverControlInit();
    flightModeFlags = AUTOPILOT_MODE | ALT_HOLD_MODE | POS_HOLD_MODE;
    goal.pilot = false;
    const vector3_t home = {{0, 0, 10}};
    positionNavSetTargetEf(&home, 5, 2, .5f, true, nullptr, nullptr);
    ASSERT_TRUE(step());
    ASSERT_TRUE(positionNavTargetReached());
    estimate.position.x = 240;
    for (int i = 0; i < 1000; i++) {
        ASSERT_TRUE(step());
    }
    EXPECT_NEAR(-7.2f, rollDeg, .01f);
    estimate.position.x = 0;
    ASSERT_TRUE(step());
    EXPECT_NEAR(0, rollDeg, .01f);
}

TEST_F(TailsitterNavTest, HoverYawUsesPilotForwardForRescueAndMissionBearings)
{
    flightModeFlags = AUTOPILOT_MODE | ALT_HOLD_MODE | POS_HOLD_MODE;
    goal.pilot = false;
    const vector3_t north = {{0, 80, 10}};
    positionNavSetTargetEf(&north, 5, 2, .5f, true, nullptr, nullptr);
    autopilotConfigMutable()->yawMode = YAW_MODE_BEARING;
    pilotOffset = -900;
    orient(90, 90);
    ASSERT_TRUE(step());
    EXPECT_NEAR(0, yawRate, .01f);
    climbActive = true;
    climbBearing = 0;
    ASSERT_TRUE(step());
    EXPECT_NEAR(0, yawRate, .01f);
    orient(90, 0);
    ASSERT_TRUE(step());
    EXPECT_LT(yawRate, 0);
    pilotOffset = 900;
    ASSERT_TRUE(step());
    EXPECT_GT(yawRate, 0);
}

TEST_F(TailsitterNavTest, ClimbUsesTheHoverYawLawAndRecoversWithoutAStoredTurn)
{
    flightModeFlags = AUTOPILOT_MODE | ALT_HOLD_MODE | POS_HOLD_MODE;
    goal.pilot = false;
    const vector3_t climb = {{0, 0, 50}};
    positionNavSetTargetEf(&climb, 5, 2, .5f, true, nullptr, nullptr);
    climbActive = true;
    climbBearing = 180;
    for (int i = 0; i < 110; i++) {
        ASSERT_TRUE(step());
    }
    EXPECT_FLOAT_EQ(-150, yawRate);
    // An old launch or side-on bearing cannot mask the homeward turn.
    autopilotSetNavHeadingOverride(true, -90);
    ASSERT_TRUE(step());
    EXPECT_FLOAT_EQ(-150, yawRate);
    autopilotSetYawRateLimit(40);
    ASSERT_TRUE(step());
    EXPECT_FLOAT_EQ(-40, yawRate);
    orient(90, 359);
    climbBearing = 1;
    ASSERT_TRUE(step());
    EXPECT_NEAR(-3.6f, yawRate, 0.01f);
    orient(90, 1);
    climbBearing = -1;
    ASSERT_TRUE(step());
    EXPECT_NEAR(3.6f, yawRate, 0.01f);

    headingValid = false;
    ASSERT_TRUE(step());
    EXPECT_FLOAT_EQ(0, yawRate);
    climbBearing = 90;
    headingValid = true;
    ASSERT_TRUE(step());
    EXPECT_LT(yawRate, 0);
    EXPECT_GT(yawRate, -40);
    positionNavClearTarget();
    ASSERT_TRUE(step());
    EXPECT_LT(yawRate, 0);

    climbActive = false;
    goal.hover = false;
    ASSERT_TRUE(step());
    EXPECT_FLOAT_EQ(0, yawRate);
    goal.hover = goal.pilot = true;
    flightModeFlags = ALT_HOLD_MODE | POS_HOLD_MODE;
    ASSERT_TRUE(step());
    EXPECT_FLOAT_EQ(0, yawRate);
}

TEST_F(TailsitterNavTest, PositionHoldRecapturesPilotHeadingOnYawRelease)
{
    ASSERT_TRUE(step());
    orient(90, 60);
    ASSERT_TRUE(step());
    EXPECT_GT(fabsf(yawRate), 0);
    rcCommand[FD_YAW] = 1;
    orient(90, 90);
    ASSERT_TRUE(step());
    rcCommand[FD_YAW] = 0;
    ASSERT_TRUE(step());
    EXPECT_NEAR(yawRate, 0, .01f);
    orient(90, 100);
    ASSERT_TRUE(step());
    EXPECT_GT(fabsf(yawRate), 0);
    flightModeFlags = ALT_HOLD_MODE;
    ASSERT_TRUE(step());
    EXPECT_FLOAT_EQ(0, yawRate);
}

TEST_F(TailsitterNavTest, AltitudeCannotRefreshOldLeanOrCarryItAcrossLegs)
{
    estimate.velocity.x = 300;
    ASSERT_TRUE(step());
    EXPECT_LT(rollDeg, 0);
    EXPECT_TRUE(tailsitterPositionReady(clockUs + TAILSITTER_NAV_TIMEOUT_US - 1));
    clockUs += TAILSITTER_NAV_TIMEOUT_US;
    EXPECT_FALSE(tailsitterPositionReady(clockUs));
    ASSERT_TRUE(tailsitterNavUpdate(clockUs, 10000, &goal, &throttle));
    EXPECT_FLOAT_EQ(0, rollDeg);
    ASSERT_TRUE(step());
    flightModeFlags |= AUTOPILOT_MODE;
    goal.pilot = false;
    EXPECT_FALSE(tailsitterPositionReady(clockUs));
    const vector3_t point = {{3, 0, 10}};
    positionNavSetTargetEf(&point, 5, 2, .5f, true, nullptr, nullptr);
    ASSERT_TRUE(step());
    ASSERT_TRUE(tailsitterPositionReady(clockUs));
    positionNavSetTargetEf(&point, 5, 2, .5f, true, nullptr, nullptr);
    EXPECT_FALSE(tailsitterPositionReady(clockUs));
}

TEST_F(TailsitterNavTest, BlindTakeoffAdvancesOnlyTheVerticalProfile)
{
    flightModeFlags |= AUTOPILOT_MODE;
    goal.pilot = false;
    const vector3_t point = {{0, 0, 20}};
    positionNavSetTargetEf(&point, 5, 2, .5f, true, nullptr, nullptr);
    positionNavSetVerticalProfile(2, 10);
    headingValid = false;
    for (int i = 0; i < 30; ++i) {
        ASSERT_TRUE(step());
        EXPECT_FALSE(tailsitterPositionReady(clockUs));
        EXPECT_FLOAT_EQ(0, yawRate);
    }
    EXPECT_GT(positionNavGetTargetAltitudeCm(), 1000);
    EXPECT_LT(positionNavGetTargetAltitudeCm(), 1061);
    headingValid = true;
    ASSERT_TRUE(step());
    EXPECT_TRUE(tailsitterPositionReady(clockUs));
}

TEST_F(TailsitterNavTest, RejectsInvalidPointAndFeedforwardBeforeControl)
{
    flightModeFlags |= AUTOPILOT_MODE;
    goal.pilot = false;
    vector3_t point = {{NAN, 0, 10}};
    positionNavSetTargetEf(&point, 5, 2, .5f, true, nullptr, nullptr);
    ASSERT_TRUE(step());
    EXPECT_FALSE(tailsitterPositionReady(clockUs));
    point.x = 1;
    positionNavSetTargetEf(&point, 5, 2, .5f, true, nullptr, nullptr);
    vector2_t feedforward = {{0, NAN}};
    positionNavSetVelocityFeedforward(&feedforward);
    ASSERT_TRUE(step());
    EXPECT_FALSE(tailsitterPositionReady(clockUs));
    positionNavSetTargetEf(&point, 5, 2, .5f, true, nullptr, nullptr);
    ASSERT_TRUE(step());
    EXPECT_TRUE(tailsitterPositionReady(clockUs));
    EXPECT_TRUE(std::isfinite(rollDeg));
}
