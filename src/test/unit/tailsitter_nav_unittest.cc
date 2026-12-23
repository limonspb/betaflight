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

#include "flight/imu.h"
#include "flight/mixer.h"
#include "flight/position.h"
#include "flight/position_estimator.h"
#include "flight/tailsitter.h"
#include "flight/tailsitter_nav.h"
#include "pg/autopilot.h"
#include "pg/autopilot_wing.h"
#include "pg/tailsitter.h"
#include "rx/rx.h"

matrix33_t rMat;
autopilotConfig_t autopilotConfig_System;
autopilotWingConfig_t autopilotWingConfig_System;
tailsitterConfig_t tailsitterConfig_System;
rxConfig_t rxConfig_System;
static positionEstimate3d_t estimate;
static bool headingRequired, headingValid, attitudeFresh, failed, commandSent, commandHover;
static float wingWeight, mixerThrottle, rollDeg, pitchDeg, throttleCmd;

const positionEstimate3d_t *positionEstimatorGetEstimate(void) { return &estimate; }
float getAltitudeCmControl(void) { return estimate.position.v[ENU_U]; }
float getAltitudeDerivativeControl(void) { return estimate.velocity.v[ENU_U]; }
bool positionEstimatorIsHeadingRequired(void) { return headingRequired; }
bool imuIsHeadingValid(void) { return headingValid; }
bool imuAttitudeIsFresh(timeUs_t) { return attitudeFresh; }
bool tailsitterInHover(void) { return wingWeight == 0.0f; }
float tailsitterForwardFlightWeight(void) { return wingWeight; }
float mixerGetThrottle(void) { return mixerThrottle; }
bool tailsitterNavFailed(void) { return failed; }
void tailsitterClearNav(void) { commandSent = failed = false; }
void tailsitterSetNav(timeUs_t, bool hover, float roll, float pitch, float throttle)
{
    commandSent = true;
    commandHover = hover;
    rollDeg = roll;
    pitchDeg = pitch;
    throttleCmd = throttle;
}
}

#include "gtest/gtest.h"

class TailsitterNavTest : public ::testing::Test {
protected:
    timeUs_t now = 10000;
    float throttle = 0;
    vector2_t target{};

    void orient(float bodyNoseUpDeg, float bearingDeg)
    {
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

    bool step(float heightM = 10.0f, float climbMps = 0.0f, bool xy = true, bool hover = true)
    {
        now += 10000;
        return tailsitterNavUpdate(now, hover, xy, 1.0f, target, heightM, climbMps, &throttle);
    }

    void SetUp() override
    {
        tailsitterNavReset();
        estimate = {};
        estimate.position.v[ENU_U] = 1000.0f;
        estimate.isValidZ = estimate.isValidXY = true;
        headingRequired = headingValid = attitudeFresh = true;
        wingWeight = 0.0f;
        autopilotConfigMutable()->hoverThrottle = 1500;
        autopilotConfigMutable()->throttleMin = 1100;
        autopilotConfigMutable()->throttleMax = 1900;
        autopilotWingConfigMutable()->cruiseThrottle = 60;
        tailsitterConfigMutable()->hoverAngleDeg = 15;
        tailsitterConfigMutable()->minThrottlePercent = 20;
        tailsitterConfigMutable()->thrustTrimDeg = 0;
        rxConfigMutable()->mincheck = 1050;
        mixerThrottle = 0.0f;
        orient(90.0f, 0.0f);
    }
};

TEST_F(TailsitterNavTest, TracksEarthPositionThroughVerticalAndAtTrim)
{
    target.v[ENU_E] = 1.5f;
    for (float trim : {-15.0f, 0.0f, 15.0f}) {
        tailsitterConfigMutable()->thrustTrimDeg = trim;
        for (float offset : {-2.0f, 0.0f, 2.0f}) {
            tailsitterNavReset();
            orient(90.0f - trim + offset, 0.0f);
            ASSERT_TRUE(step());
            EXPECT_GT(rollDeg, 5.0f);
            EXPECT_NEAR(0.0f, pitchDeg, 0.01f);
            orient(90.0f - trim + offset, 90.0f);
            ASSERT_TRUE(step());
            EXPECT_NEAR(0.0f, rollDeg, 0.01f);
            EXPECT_LT(pitchDeg, -5.0f);
        }
    }
}

TEST_F(TailsitterNavTest, BrakesDriftAndLimitsDiagonalLean)
{
    estimate.velocity.v[ENU_E] = 100.0f;
    ASSERT_TRUE(step());
    EXPECT_LT(rollDeg, -5.0f);
    EXPECT_NEAR(0.0f, pitchDeg, 0.01f);
    estimate.velocity.v[ENU_E] = -1000.0f;
    estimate.velocity.v[ENU_N] = -1000.0f;
    target.v[ENU_E] = target.v[ENU_N] = 50.0f;
    ASSERT_TRUE(step());
    EXPECT_GT(rollDeg, 0.0f);
    EXPECT_LT(pitchDeg, 0.0f);
    EXPECT_NEAR(tailsitterConfig()->hoverAngleDeg, hypotf(rollDeg, pitchDeg), 0.01f);
}

TEST_F(TailsitterNavTest, AltitudeAloneNeedsNoHorizontalEstimateOrHeading)
{
    target.v[ENU_E] = 20.0f;
    headingValid = false;
    ASSERT_TRUE(step());
    EXPECT_FLOAT_EQ(0.0f, rollDeg);
    estimate.isValidXY = false;
    ASSERT_TRUE(step(10.0f, 0.0f, false));
    EXPECT_FLOAT_EQ(0.0f, pitchDeg);
    EXPECT_FLOAT_EQ(0.0f, rollDeg);
    EXPECT_NEAR((1500.0f - 1050.0f) / 950.0f, throttle, 0.001f);
    EXPECT_FLOAT_EQ(throttle, throttleCmd);
    EXPECT_TRUE(commandSent && commandHover);

    estimate.isValidXY = true;
    headingRequired = false;
    ASSERT_TRUE(step());
    EXPECT_GT(rollDeg, 0.0f);
    target.v[ENU_E] = std::numeric_limits<float>::quiet_NaN();
    ASSERT_TRUE(step());
    EXPECT_FLOAT_EQ(0.0f, rollDeg);
    EXPECT_TRUE(std::isfinite(throttle));
}

TEST_F(TailsitterNavTest, TransitionKeepsLevelAndReactsToSink)
{
    target.v[ENU_E] = 20.0f;
    wingWeight = 1.0f;
    ASSERT_TRUE(step(10.0f, 0.0f, true, false));
    EXPECT_FALSE(commandHover);
    EXPECT_FLOAT_EQ(0.0f, rollDeg);
    EXPECT_NEAR(0.6f, throttle, 0.001f);
    estimate.velocity.v[ENU_U] = -100.0f;
    ASSERT_TRUE(step(10.0f, 0.5f, true, false));
    EXPECT_GT(throttle, 0.7f);
    ASSERT_TRUE(step(10.0f, 0.5f, true, true));
    EXPECT_FLOAT_EQ(0.0f, rollDeg);
}

TEST_F(TailsitterNavTest, VerticalFeedbackSaturatesWithoutWindingUp)
{
    const float trim = (1500.0f - 1050.0f) / 950.0f;
    for (int i = 0; i < 500; i++) {
        estimate.velocity.v[ENU_U] = -2500.0f;
        ASSERT_TRUE(step(200.0f, 10.0f));
        EXPECT_NEAR((1900.0f - 1050.0f) / 950.0f, throttle, 0.001f);
    }
    estimate.velocity.v[ENU_U] = 0.0f;
    ASSERT_TRUE(step());
    EXPECT_NEAR(trim, throttle, 0.001f);
    ASSERT_TRUE(step(10.0f, -0.5f));
    EXPECT_LT(throttle, trim);
    ASSERT_TRUE(step(10.0f, 0.5f));
    EXPECT_GT(throttle, trim);
}

TEST_F(TailsitterNavTest, ConfiguredThrottleMaxBoundsEveryPhase)
{
    const float max = (1150.0f - 1050.0f) / 950.0f;  // Below the 20 % transit floor.
    autopilotConfigMutable()->throttleMax = 1150;
    wingWeight = 1.0f;
    estimate.velocity.v[ENU_U] = -500.0f;
    ASSERT_TRUE(step(10.0f, 0.0f, true, false));
    EXPECT_NEAR(max, throttle, 0.001f);
    wingWeight = 0.0f;
    ASSERT_TRUE(step());
    EXPECT_NEAR(max, throttle, 0.001f);
}

TEST_F(TailsitterNavTest, LearnsTrimAndDropsItAfterControlGap)
{
    autopilotConfigMutable()->hoverThrottle = 0;
    mixerThrottle = 0.44f;
    ASSERT_TRUE(step());
    EXPECT_NEAR(mixerThrottle, throttle, 0.001f);
    estimate.velocity.v[ENU_U] = -50.0f;
    for (int i = 0; i < 200; i++) {
        ASSERT_TRUE(step());
    }
    estimate.velocity.v[ENU_U] = 0.0f;
    ASSERT_TRUE(step());
    EXPECT_GT(throttle, mixerThrottle + 0.05f);

    now += 1000000;
    ASSERT_TRUE(step());
    EXPECT_NEAR(mixerThrottle, throttle, 0.001f);
}

TEST_F(TailsitterNavTest, InvalidVerticalEstimateOrAttitudeReleasesCommand)
{
    ASSERT_TRUE(step());
    estimate.isValidZ = false;
    EXPECT_FALSE(step());
    EXPECT_FALSE(commandSent);
    estimate.isValidZ = true;
    ASSERT_TRUE(step());
    attitudeFresh = false;
    EXPECT_FALSE(step());
    EXPECT_FALSE(commandSent);
    attitudeFresh = true;
    EXPECT_FALSE(step(std::numeric_limits<float>::quiet_NaN()));
    EXPECT_FALSE(commandSent);
    failed = true;
    EXPECT_FALSE(step());
    EXPECT_TRUE(failed);
    tailsitterNavReset();
    EXPECT_FALSE(failed);
}
