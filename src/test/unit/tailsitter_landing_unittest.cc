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

extern "C" {
#include "platform.h"

#include "fc/runtime_config.h"
#include "flight/alt_hold.h"
#include "flight/autopilot.h"
#include "flight/imu.h"
#include "flight/landing_wing.h"
#include "flight/position.h"
#include "flight/position_estimator.h"
#include "flight/tailsitter.h"
#include "flight/tailsitter_landing.h"
#include "pg/tailsitter.h"
#include "sensors/acceleration.h"

autopilotConfig_t autopilotConfig_System;
bool autopilotIsLanding(void) { return tailsitterLandingRateCmS() > 0; }
float autopilotLandingRateCmS(void) { return AP_HOVER_TOUCHDOWN_CM_S; }
float autopilotLandingTargetAltitudeCm(void) { return getAltitudeCmControl() - 1; }
uint16_t flightModeFlags;
acc_t acc;
tailsitterConfig_t tailsitterConfig_System;
static bool tilted;
static timeUs_t sample;
timeUs_t imuAttitudeSampleTimeUs(void) { return sample; }
bool tailsitterTiltExceeded(timeUs_t, uint8_t) { return tilted; }
static positionEstimate3d_t estimate;
static bool controlled, fresh, headingValid;
bool positionEstimatorTakeUpdate(positionEstimatorConsumer_e consumer) { return fresh && consumer == POS_EST_CONSUMER_LANDING; }
static bool local;
float landingWingHomeGroundM(void) { return 0.0f; }
const positionEstimate3d_t *positionEstimatorGetEstimate(void) { return &estimate; }
float getAltitudeCmControl(void) { return estimate.position.z; }
float getAltitudeDerivativeControl(void) { return estimate.velocity.z; }
bool imuIsHeadingValid(void) { return headingValid; }
bool tailsitterHoverControlled(timeUs_t) { return controlled; }
bool altHoldDescending(void) { return local; }
bool isBelowLandingAltitude(void) { return estimate.position.z < 700; }
}

#include "gtest/gtest.h"

class TailContact : public ::testing::Test {
protected:
    timeUs_t now = 1000000;
    float target = 1.2f;

    void SetUp() override
    {
        tailsitterLandingReset();
        autopilotConfigMutable()->landingVelocityThreshold = 50;
        autopilotConfigMutable()->landingDetectionTime = 10;
        autopilotConfigMutable()->landingDescentRate = 50;
        flightModeFlags = ALT_HOLD_MODE | AUTOPILOT_MODE;
        fresh = true;
        controlled = true;
        headingValid = true;
        tailsitterConfigMutable()->crashAngleDeg = 0;
        tilted = true;
        local = false;
        estimate = {};
        estimate.isValidXY = estimate.isValidZ = true;
        estimate.position.z = 120;
    }

    tailsitterLandingStatus_e tick(float sink = 30.0f)
    {
        now += 20000;
        sample = acc.lastSampleUs = now;
        estimate.velocity.z = -sink;
        estimate.position.z -= sink * 0.02f;
        return tailsitterLandingUpdate(now, 0, 0.8f, &target);
    }

    void approach()
    {
        for (int i = 0; i < 25; i++) {
            ASSERT_EQ(TS_LANDING_DESCENDING, tick());
        }
    }

    void quiet(unsigned ticks)
    {
        for (unsigned i = 0; i < ticks; i++) {
            ASSERT_EQ(TS_LANDING_DESCENDING, tick(0));
        }
    }
};

TEST_F(TailContact, CapturedLandingTracksDriftAndPausesForLostGuidance)
{
    estimate.position.z = 4000;
    estimate.velocity.x = 86; // Already within the plan's capture speed.
    approach();
    ASSERT_TRUE(tailsitterLandingDescending(now));
    estimate.position.x = 240;
    estimate.velocity.x = 145;
    approach();
    EXPECT_TRUE(tailsitterLandingDescending(now));
    EXPECT_FLOAT_EQ(80, tailsitterLandingRateCmS());
    headingValid = false;
    tick();
    EXPECT_FALSE(tailsitterLandingDescending(now));
    EXPECT_FLOAT_EQ(0, tailsitterLandingRateCmS());
    headingValid = true;
    approach();
    EXPECT_TRUE(tailsitterLandingDescending(now));
    estimate.position.z = 90;
    approach();
    EXPECT_TRUE(tailsitterLandingDescending(now));
    EXPECT_FALSE(tailsitterLandingIsEmergency());
}

TEST_F(TailContact, OnlyABrakeAfterDescentCanKeepProtection)
{
    tailsitterConfigMutable()->crashAngleDeg = 45;
    estimate.position.z = 200;
    estimate.isValidXY = false;
    for (int i = 0; i < 12; ++i) {
        tick(0);
        EXPECT_FALSE(tailsitterLandingCrash(now, true)); // No descent yet.
    }
    estimate.isValidXY = true;
    approach();
    approach();
    estimate.isValidXY = false;
    quiet(65); // No quiet cutoff during a brake.
    for (int i = 0; i <= 10; ++i) {
        tick(0);
        EXPECT_FALSE(tailsitterLandingDescending(now)); // No impact cutoff either.
        EXPECT_EQ(i == 10, tailsitterLandingCrash(now, true));
    }
    tailsitterLandingPositionLost(now);
    EXPECT_FALSE(tailsitterLandingCrash(now, true));
}

TEST_F(TailContact, CrashNeedsContinuousFreshEvidence)
{
    approach();
    EXPECT_FALSE(tailsitterLandingCrash(now, true)); // Explicitly disabled.
    tailsitterConfigMutable()->crashAngleDeg = 45;
    auto almostConfirmed = [&] {
        for (int i = 0; i < 10; ++i) {
            tick();
            EXPECT_FALSE(tailsitterLandingCrash(now, true));
        }
        tick();
    };
    almostConfirmed();
    tilted = false;
    EXPECT_FALSE(tailsitterLandingCrash(now, true));
    tilted = true;
    almostConfirmed();
    controlled = false;
    EXPECT_FALSE(tailsitterLandingCrash(now, true));
    controlled = true;
    almostConfirmed();
    estimate.isValidZ = false;
    EXPECT_FALSE(tailsitterLandingCrash(now, true));
    estimate.isValidZ = true;
    almostConfirmed();
    acc.lastSampleUs -= 26000;
    EXPECT_FALSE(tailsitterLandingCrash(now, true));
    almostConfirmed();
    EXPECT_FALSE(tailsitterLandingCrash(now, false));
    almostConfirmed();
    sample -= 20000;
    EXPECT_FALSE(tailsitterLandingCrash(now, true)); // Repeated sample, then a gap.
    almostConfirmed();
    EXPECT_TRUE(tailsitterLandingCrash(now, true));
    tailsitterLandingReset();
    EXPECT_FALSE(tailsitterLandingCrash(now, true));
}

TEST_F(TailContact, ShortExcursionDoesNotCountTowardsTheNextTilt)
{
    tailsitterConfigMutable()->crashAngleDeg = 60;
    approach();
    for (int i = 0; i < 8; ++i) {
        tick();
        EXPECT_FALSE(tailsitterLandingCrash(now, true));
    }
    tilted = false;
    tick();
    EXPECT_FALSE(tailsitterLandingCrash(now, true));
    tilted = true;
    for (int i = 0; i <= 10; ++i) {
        tick();
        EXPECT_EQ(i == 10, tailsitterLandingCrash(now, true));
    }
}

TEST_F(TailContact, TiltDoesNotUseTheImpactHeightGate)
{
    estimate.position.z = 1200;
    target = 12;
    tailsitterConfigMutable()->crashAngleDeg = 45;
    approach();
    for (int i = 0; i <= 10; ++i) {
        tick();
        ASSERT_FALSE(isBelowLandingAltitude());
        EXPECT_EQ(i == 10, tailsitterLandingCrash(now, true));
    }
}

TEST_F(TailContact, StoppedSinkNeedsAContinuousSecond)
{
    approach();
    quiet(50);
    EXPECT_EQ(TS_LANDING_DESCENDING, tick(0.25f * autopilotConfig()->landingDescentRate)); // Exactly 1/4 of the final descent rate.
    quiet(50);
    EXPECT_EQ(TS_LANDING_DESCENDING, tick(-50)); // Exactly the quad velocity threshold.
    quiet(50);
    EXPECT_EQ(TS_LANDING_SUPPORTED, tick(-49));
}

TEST_F(TailContact, MissingEstimatesCannotCompleteTheQuietSecond)
{
    approach();
    quiet(40);
    fresh = false;
    quiet(60);
    fresh = true;
    quiet(40);
    approach();
    quiet(50);
    EXPECT_EQ(TS_LANDING_SUPPORTED, tick(0));
}

TEST_F(TailContact, TimeoutOnlyNearGround)
{
    estimate.position.z = 900;
    target = 9;
    quiet(310);
    estimate.position.z = 120;
    quiet(50);
    EXPECT_EQ(TS_LANDING_SUPPORTED, tick(0));
}

TEST_F(TailContact, ImpactRequiresTheCurrentDescentRequest)
{
    approach();
    EXPECT_TRUE(tailsitterLandingDescending(now + 99999));
    EXPECT_FALSE(tailsitterLandingDescending(now + 100000));
    EXPECT_FALSE(tailsitterLandingDescending(now - 1));
    flightModeFlags = ALT_HOLD_MODE;
    EXPECT_FALSE(tailsitterLandingDescending(now));
    flightModeFlags |= AUTOPILOT_MODE;
    estimate.isValidZ = false;
    EXPECT_FALSE(tailsitterLandingDescending(now)); // PID can run before the next landing update.
    EXPECT_EQ(TS_LANDING_FAILED, tick());
    EXPECT_FALSE(tailsitterLandingDescending(now));
}

TEST_F(TailContact, DescentAndQuietTimeCannotSurviveInterruption)
{
    approach();
    quiet(50);
    controlled = false;
    quiet(1);
    controlled = true;
    quiet(60);
    approach();
    quiet(50);
    tailsitterLandingPositionLost(now);
    quiet(90);
    approach();
    quiet(50);
    now += 300000;
    quiet(60);
    approach();
    quiet(50);
    estimate.position.z = 150;
    estimate.isValidXY = false;
    quiet(1);
    EXPECT_FALSE(tailsitterLandingDescending(now));
    estimate.isValidXY = true;
    quiet(90);
}

TEST_F(TailContact, LocalDescentDoesNotRequireAMission)
{
    local = true;
    flightModeFlags = ALT_HOLD_MODE;
    float altitude = 0;
    estimate.velocity.z = -30;
    EXPECT_FALSE(tailsitterLandingLocal(true, now, &altitude, 100));
    EXPECT_FLOAT_EQ(120, altitude);
    EXPECT_FALSE(tailsitterLandingLocal(true, now += 10000, &altitude, 100));
    EXPECT_TRUE(tailsitterLandingDescending(now));
    local = false;
    EXPECT_FALSE(tailsitterLandingDescending(now));
    tailsitterLandingLocal(false, now, &altitude, 100);
    EXPECT_FALSE(tailsitterLandingActive());

    // A new attempt at rest requires the full five seconds plus a second of quiet.
    local = true;
    estimate.velocity.z = 0;
    EXPECT_FALSE(tailsitterLandingLocal(true, now, &altitude, 100));
    for (unsigned i = 0; i < 600; ++i) {
        ASSERT_FALSE(tailsitterLandingLocal(true, now += 10000, &altitude, 100));
    }
    EXPECT_TRUE(tailsitterLandingLocal(true, now += 10000, &altitude, 100));
}

TEST_F(TailContact, EmergencyStillChecksGroundSpeedAboveLandingAltitude)
{
    estimate.position.z = 900;
    target = 9;
    tailsitterLandingEmergency();
    approach();
    quiet(50);
    estimate.velocity.x = 100;
    quiet(60);
    estimate.velocity.x = 99;
    quiet(50);
    EXPECT_EQ(TS_LANDING_SUPPORTED, tick(0));
}

TEST_F(TailContact, EmergencyReleasesPositionBeforeFirstLandingUpdate)
{
    EXPECT_FALSE(tailsitterLandingIsEmergency());
    tailsitterLandingEmergency();
    EXPECT_TRUE(tailsitterLandingIsEmergency());
    approach();
    EXPECT_TRUE(tailsitterLandingIsEmergency());
    tailsitterLandingReset();
    EXPECT_FALSE(tailsitterLandingIsEmergency());
}

TEST_F(TailContact, WingLoiterTimeDoesNotDelayVerticalTouchdown)
{
    autopilotConfigMutable()->landingDetectionTime = 20;
    approach();
    quiet(50);
    EXPECT_EQ(TS_LANDING_SUPPORTED, tick(0));
}

TEST_F(TailContact, FinalMetreUsesClearanceNotTheRampTarget)
{
    estimate.position.z = 1120;
    target = 10.7f;
    auto descend = [&] {
        now += 20000;
        sample = acc.lastSampleUs = now;
        estimate.velocity.z = -30;
        EXPECT_EQ(TS_LANDING_DESCENDING, tailsitterLandingUpdate(now, 10, .8f, &target));
    };
    descend();
    descend();
    estimate.isValidXY = false;
    descend();
    EXPECT_FALSE(tailsitterLandingDescending(now));
    EXPECT_FLOAT_EQ(11.2f, target);
    estimate.position.z = 1101;
    descend();
    EXPECT_FALSE(tailsitterLandingIsEmergency());
    EXPECT_FLOAT_EQ(0, tailsitterLandingRateCmS());
    estimate.position.z = 1100;
    descend();
    EXPECT_TRUE(tailsitterLandingIsEmergency());
    EXPECT_FALSE(tailsitterLandingDescending(now)); // Wait for the renewed descent request.
    descend();
    EXPECT_TRUE(tailsitterLandingIsEmergency());
    EXPECT_TRUE(tailsitterLandingDescending(now));
    EXPECT_FLOAT_EQ(80, tailsitterLandingRateCmS());
    estimate.isValidZ = false;
    EXPECT_FALSE(tailsitterLandingDescending(now));
}

TEST_F(TailContact, NearGroundFallbackNeedsCurrentDescentAndAValidEstimate)
{
    estimate.position.z = 90;
    approach();
    now += 100000;
    estimate.isValidXY = false;
    tick();
    EXPECT_FALSE(tailsitterLandingDescending(now));
    tailsitterLandingPositionLost(now);
    tick();
    EXPECT_FALSE(tailsitterLandingDescending(now));
    estimate.isValidZ = false;
    EXPECT_EQ(TS_LANDING_FAILED, tick());
}

TEST_F(TailContact, StaleClearanceCannotTriggerEmergencyDescent)
{
    estimate.position.z = 90;
    approach();
    fresh = false;
    quiet(5);
    EXPECT_FALSE(tailsitterLandingDescending(now));
    estimate.isValidXY = false;
    tick();
    EXPECT_FLOAT_EQ(0, tailsitterLandingRateCmS());
    EXPECT_FALSE(tailsitterLandingDescending(now));
}
