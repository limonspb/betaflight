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

#include "drivers/time.h"
#include "flight/imu.h"
#include "flight/landing_wing.h"
#include "flight/position.h"
#include "flight/position_estimator.h"
#include "flight/tailsitter.h"
#include "flight/tailsitter_plan.h"
#include "pg/tailsitter.h"

tailsitterConfig_t tailsitterConfig_System;
static timeUs_t clockUs;
static positionEstimate3d_t estimate;
static bool hovering, cruising, navFailed, headingValid;
static float homeGroundM;
static unsigned contactChecks;

timeUs_t micros(void) { return clockUs; }
float getAltitudeCmControl(void) { return estimate.position.v[ENU_U]; }
float getAltitudeDerivativeControl(void) { return estimate.velocity.v[ENU_U]; }
const positionEstimate3d_t *positionEstimatorGetEstimate(void) { return &estimate; }
bool imuIsHeadingValid(void) { return headingValid; }
bool positionEstimatorIsHeadingRequired(void) { return true; }
bool isFixedWing(void) { return true; }
bool tailsitterInHover(void) { return hovering; }
bool tailsitterInCruise(void) { return cruising; }
bool tailsitterNavFailed(void) { return navFailed; }
float landingWingHomeGroundM(void) { return homeGroundM; }
void landingWingTouchdownReset(landingWingTouchdown_t *state) { *state = {}; }

// Model the existing detector's timed stillness signal. Its own tests cover sensors and impacts.
bool landingWingTouchdownUpdate(landingWingTouchdown_t *state, timeUs_t now, float heightM, float demandCmS)
{
    contactChecks++;
    if (fabsf(heightM) >= 1.0f || demandCmS <= 0.0f || fabsf(getAltitudeDerivativeControl()) >= 20.0f) {
        state->still = false;
        return false;
    }
    if (!state->still) {
        state->still = true;
        state->stillSinceUs = now;
    }
    return cmpTimeUs(now, state->stillSinceUs) >= 500000;
}
}

#include "gtest/gtest.h"

class TailsitterPlanTest : public ::testing::Test {
protected:
    vector3_t point{};
    bool requestHover;
    vector2_t targetM{};
    float altitudeM, climbMps, remainingM;

    static void setPosition(float east, float north, float up)
    {
        estimate.position.v[ENU_E] = east * 100.0f;
        estimate.position.v[ENU_N] = north * 100.0f;
        estimate.position.v[ENU_U] = up * 100.0f;
    }

    bool dispatch(waypointType_e type, float east, float north, float up, bool rescue = false)
    {
        waypoint_t wp{};
        wp.type = type;
        wp.vertRate = 100;
        point.v[ENU_E] = east;
        point.v[ENU_N] = north;
        point.v[ENU_U] = up;
        return tailsitterPlanDispatch(&wp, &point, rescue);
    }

    bool target()
    {
        return tailsitterPlanTarget(&requestHover, &targetM, &altitudeM, &climbMps);
    }

    tailsitterPlanEvent_e tick()
    {
        clockUs += 100000;
        return tailsitterPlanUpdate(clockUs, &remainingM);
    }

    void expectWait(int ticks)
    {
        for (int i = 0; i < ticks; i++) {
            ASSERT_EQ(TS_PLAN_WAIT, tick());
        }
    }

    void expectTarget(bool hover, float east, float north, float altitude)
    {
        ASSERT_TRUE(target());
        EXPECT_EQ(hover, requestHover);
        EXPECT_FLOAT_EQ(east, targetM.v[ENU_E]);
        EXPECT_FLOAT_EQ(north, targetM.v[ENU_N]);
        EXPECT_FLOAT_EQ(altitude, altitudeM);
    }

    // Stop on the first stationary sample that reaches the touchdown detector.
    void firstContactCheck()
    {
        contactChecks = 0;
        for (int i = 0; !contactChecks && i < 220; i++) {
            ASSERT_EQ(TS_PLAN_WAIT, tick());
        }
        ASSERT_GT(contactChecks, 0U);
    }

    void beginTouchdown()
    {
        hovering = true;
        cruising = false;
        setPosition(4, -3, 10);
        ASSERT_TRUE(dispatch(WAYPOINT_TYPE_VTOL_LAND, 4, -3, 5));
        expectWait(8);
        ASSERT_TRUE(tailsitterPlanLanding());
        estimate.velocity.v[ENU_U] = -100;
        for (int i = 1; i <= 50; i++) {
            setPosition(4, -3, 10.0f - i * 0.1f);
            ASSERT_EQ(TS_PLAN_WAIT, tick());
        }
        estimate.velocity.v[ENU_U] = 0;
        firstContactCheck();
    }

    void SetUp() override
    {
        tailsitterPlanReset();
        tailsitterConfigMutable()->enabled = true;
        clockUs = 20000;
        estimate = {};
        estimate.isValidXY = estimate.isValidZ = true;
        hovering = navFailed = false;
        cruising = headingValid = true;
        homeGroundM = -2.0f;
        contactChecks = 0;
        setPosition(14, -6, 8);
    }
};

TEST_F(TailsitterPlanTest, ExplicitTransitionsUseCurrentPositionAndWaitForAttitude)
{
    ASSERT_TRUE(dispatch(WAYPOINT_TYPE_TO_HOVER, 0, 0, 0));
    expectTarget(true, 14, -6, 8);
    EXPECT_FLOAT_EQ(14, point.v[ENU_E]);
    EXPECT_FLOAT_EQ(-6, point.v[ENU_N]);
    EXPECT_FLOAT_EQ(8, point.v[ENU_U]);
    expectWait(10);
    cruising = false;
    hovering = true;
    expectWait(7);
    EXPECT_EQ(TS_PLAN_REACHED, tick());

    ASSERT_TRUE(dispatch(WAYPOINT_TYPE_TO_CRUISE, -500, 600, 900));
    expectTarget(false, 14, -6, 8);
    expectWait(10);
    hovering = false;
    cruising = true;
    EXPECT_EQ(TS_PLAN_REACHED, tick());
    EXPECT_FALSE(target());
}

TEST_F(TailsitterPlanTest, RescueFromLowHoverClimbsBeforeReturningTheRouteToWing)
{
    hovering = true;
    cruising = false;
    ASSERT_TRUE(dispatch(WAYPOINT_TYPE_FLYOVER, -120, 30, 65, true));
    expectTarget(true, 14, -6, 18);
    EXPECT_FLOAT_EQ(-120, point.v[ENU_E]);
    EXPECT_FLOAT_EQ(30, point.v[ENU_N]);
    EXPECT_FLOAT_EQ(65, point.v[ENU_U]);
    expectWait(12);
    setPosition(14, -6, 18);
    expectWait(8);
    expectTarget(false, 14, -6, 18);
    expectWait(5);
    hovering = false;
    cruising = true;
    EXPECT_EQ(TS_PLAN_WING, tick());
    EXPECT_FALSE(target());
}

TEST_F(TailsitterPlanTest, TakeoffThenMoveAndHoldKeepTheHoverAnchor)
{
    ASSERT_TRUE(dispatch(WAYPOINT_TYPE_VTOL_TAKEOFF, 500, -400, 24));
    expectTarget(true, 14, -6, 24);
    cruising = false;
    hovering = true;
    setPosition(14, -6, 24);
    expectWait(7);
    EXPECT_EQ(TS_PLAN_REACHED, tick());

    ASSERT_TRUE(dispatch(WAYPOINT_TYPE_FLYOVER, 35, 25, 30));
    expectTarget(true, 35, 25, 30);
    expectWait(12);
    setPosition(35, 25, 30);
    expectWait(4);
    estimate.velocity.v[ENU_E] = 150;
    EXPECT_EQ(TS_PLAN_WAIT, tick());
    estimate.velocity.v[ENU_E] = 0;
    expectWait(7);
    EXPECT_EQ(TS_PLAN_REACHED, tick());

    ASSERT_TRUE(dispatch(WAYPOINT_TYPE_HOLD, 37, 27, 32));
    setPosition(37, 27, 32);
    expectWait(7);
    EXPECT_EQ(TS_PLAN_REACHED, tick());
    tailsitterPlanFinish();
    expectTarget(true, 37, 27, 32);
    tailsitterPlanReset();
    EXPECT_FALSE(target());
}

TEST_F(TailsitterPlanTest, LandingWaitsForMeasuredDescentAndAStoppedAircraft)
{
    hovering = true;
    cruising = false;
    // Rescue uses home ground even when the route supplies a different target height.
    setPosition(4, -3, homeGroundM + 5);
    ASSERT_TRUE(dispatch(WAYPOINT_TYPE_VTOL_LAND, 4, -3, 50, true));
    expectTarget(true, 4, -3, homeGroundM + 5);
    expectWait(8);
    ASSERT_TRUE(tailsitterPlanLanding());
    setPosition(4, -3, homeGroundM);
    // Even with the ramp below the aircraft, stillness alone cannot disarm it.
    expectWait(210);
    EXPECT_EQ(0U, contactChecks);
    estimate.velocity.v[ENU_U] = -60;
    expectWait(10);
    estimate.velocity.v[ENU_U] = 0;
    firstContactCheck();
    expectWait(4);
    EXPECT_EQ(TS_PLAN_LANDED, tick());
}

TEST_F(TailsitterPlanTest, ClimbingAboveTouchdownGateRestartsContactTime)
{
    beginTouchdown();
    expectWait(2);
    setPosition(4, -3, 6.4f);
    expectWait(10);
    setPosition(4, -3, 5);
    firstContactCheck();
    expectWait(4);
    EXPECT_EQ(TS_PLAN_LANDED, tick());
}

TEST_F(TailsitterPlanTest, LandingHoldsHeightWhenDisplacedFromPad)
{
    beginTouchdown();
    setPosition(7, -3, 5);
    expectWait(10);
    expectTarget(true, 4, -3, 5);
    estimate.isValidXY = false;
    setPosition(4, -3, 5);
    expectWait(10);
    expectTarget(true, 4, -3, 5);
}

TEST_F(TailsitterPlanTest, InvalidAltitudeCannotCompleteAnOtherwiseSettledLeg)
{
    hovering = true;
    cruising = false;
    ASSERT_TRUE(dispatch(WAYPOINT_TYPE_HOLD, 14, -6, 8));
    expectWait(7);
    estimate.isValidZ = false;
    EXPECT_EQ(TS_PLAN_FAILED, tick());
}

TEST_F(TailsitterPlanTest, DisabledTailsitterRejectsVerticalLegsAndPassesOrdinaryLegsToWing)
{
    tailsitterConfigMutable()->enabled = false;
    for (const auto type : {WAYPOINT_TYPE_TO_HOVER, WAYPOINT_TYPE_TO_CRUISE, WAYPOINT_TYPE_VTOL_TAKEOFF, WAYPOINT_TYPE_VTOL_LAND}) {
        ASSERT_TRUE(dispatch(type, 14, -6, 15));
        EXPECT_EQ(TS_PLAN_FAILED, tick());
        EXPECT_FALSE(target());
    }
    EXPECT_FALSE(dispatch(WAYPOINT_TYPE_FLYOVER, 30, 40, 25));
    EXPECT_EQ(TS_PLAN_WING, tick());
    EXPECT_FALSE(target());
    tailsitterConfigMutable()->enabled = true;
    ASSERT_TRUE(dispatch(WAYPOINT_TYPE_TO_HOVER, 0, 0, 0));
    navFailed = true;
    EXPECT_EQ(TS_PLAN_FAILED, tick());
}

TEST_F(TailsitterPlanTest, NoBlindVerticalTakeoffOrLanding)
{
    headingValid = false;
    for (auto type : {WAYPOINT_TYPE_VTOL_TAKEOFF, WAYPOINT_TYPE_VTOL_LAND, WAYPOINT_TYPE_TO_HOVER}) {
        ASSERT_TRUE(dispatch(type, 14, -6, 20));
        EXPECT_FALSE(target());
        EXPECT_EQ(TS_PLAN_FAILED, tick());
    }
}

TEST_F(TailsitterPlanTest, LostFixPausesDescentAndClearsTouchdownDwell)
{
    beginTouchdown();
    expectWait(3);
    clockUs += 2000000;
    tailsitterPlanPositionLost(clockUs);
    expectTarget(true, 4, -3, 5);
    firstContactCheck();
    expectWait(4);
    EXPECT_EQ(TS_PLAN_LANDED, tick());
}

TEST_F(TailsitterPlanTest, CaptureIncludesHeightStillToDescend)
{
    hovering = true;
    cruising = false;
    setPosition(0, 0, 105);
    ASSERT_TRUE(dispatch(WAYPOINT_TYPE_VTOL_LAND, 0, 0, 5));
    expectWait(8);
    EXPECT_FLOAT_EQ(100, remainingM);
    ASSERT_TRUE(tailsitterPlanLanding());
    expectWait(1);
    EXPECT_FLOAT_EQ(100, remainingM);
}

TEST_F(TailsitterPlanTest, TouchdownUnloadsOnlyAfterStoppedDescent)
{
    // The fixture goes down faster than the tapered ramp, then sits
    // still until the target catches up. That is not a commanded arrest.
    beginTouchdown();
    ASSERT_TRUE(target());
    EXPECT_FALSE(tailsitterPlanSupported());
    estimate.velocity.v[ENU_U] = -55;
    expectWait(2);
    estimate.velocity.v[ENU_U] = 0;
    expectWait(1);
    EXPECT_TRUE(tailsitterPlanSupported());
    EXPECT_FLOAT_EQ(0, tailsitterPlanLeanScale());
    estimate.velocity.v[ENU_U] = -40;
    expectWait(1);
    EXPECT_TRUE(target());
    EXPECT_FALSE(tailsitterPlanSupported());
    estimate.velocity.v[ENU_U] = 0;
    expectWait(2);
    tailsitterPlanPositionLost(clockUs);
    EXPECT_TRUE(target());
    EXPECT_FALSE(tailsitterPlanSupported());
}

TEST_F(TailsitterPlanTest, BrakingCanPrecedeTheQuietSample)
{
    beginTouchdown();
    estimate.velocity.v[ENU_U] = -60;
    expectWait(1);
    estimate.velocity.v[ENU_U] = -30;
    expectWait(1);
    EXPECT_FALSE(tailsitterPlanSupported());
    estimate.velocity.v[ENU_U] = -15;
    expectWait(1);
    EXPECT_TRUE(tailsitterPlanSupported());
    estimate.velocity.v[ENU_U] = 30;
    expectWait(1);
    EXPECT_FALSE(tailsitterPlanSupported());
    estimate.velocity.v[ENU_U] = 0;
    expectWait(1);
    EXPECT_FALSE(tailsitterPlanSupported());
}

TEST_F(TailsitterPlanTest, BrakingCanPrecedeFullSinkDemand)
{
    beginTouchdown();
    ASSERT_TRUE(target());
    setPosition(4, -3, altitudeM + 0.20f);
    // At 20 Hz the 0.3 m/s reference advances by 1.5 cm per update.
    // The feet arrest descent one sample before the 25 cm gate opens.
    const float samples[] = { -48.6f, -26.4f, -2.6f, 4.7f };
    for (float climb : samples) {
        EXPECT_FALSE(tailsitterPlanSupported());
        estimate.velocity.v[ENU_U] = climb;
        clockUs += 50000;
        ASSERT_EQ(TS_PLAN_WAIT, tailsitterPlanUpdate(clockUs, &remainingM));
    }
    EXPECT_TRUE(tailsitterPlanSupported());
}

TEST_F(TailsitterPlanTest, StaleBrakingCannotUnloadTheAircraft)
{
    beginTouchdown();
    estimate.velocity.v[ENU_U] = -60;
    expectWait(1);
    estimate.velocity.v[ENU_U] = -30;
    expectWait(3);
    estimate.velocity.v[ENU_U] = -15;
    expectWait(1);
    EXPECT_FALSE(tailsitterPlanSupported());
}

TEST_F(TailsitterPlanTest, FastRescueSlowsBeforeThePad)
{
    hovering = true;
    cruising = false;
    setPosition(0, 0, homeGroundM + 12);
    waypoint_t wp{};
    wp.type = WAYPOINT_TYPE_VTOL_LAND;
    wp.vertRate = 200;
    point = {};
    ASSERT_TRUE(tailsitterPlanDispatch(&wp, &point, true));
    expectWait(8);
    ASSERT_TRUE(tailsitterPlanLanding());
    expectWait(1);
    ASSERT_TRUE(target());
    EXPECT_NEAR(homeGroundM + 11.85f, altitudeM, 0.001f);
    for (int i = 0; i < 100 && altitudeM > homeGroundM + 5; i++) {
        setPosition(0, 0, altitudeM);
        expectWait(1);
        ASSERT_TRUE(target());
    }
    const float height = altitudeM;
    ASSERT_LE(height, homeGroundM + 5);
    setPosition(0, 0, height);
    expectWait(1);
    ASSERT_TRUE(target());
    EXPECT_NEAR(0.08f, height - altitudeM, 0.001f);
}

TEST_F(TailsitterPlanTest, StandingHomeAlreadyIncludesTheSensorHeight)
{
    hovering = true;
    cruising = false;
    homeGroundM = 0;
    setPosition(0, 0, 5);
    ASSERT_TRUE(dispatch(WAYPOINT_TYPE_VTOL_LAND, 0, 0, 0, true));
    expectWait(8);
    ASSERT_TRUE(tailsitterPlanLanding());
    setPosition(0, 0, 0.5f);
    EXPECT_FLOAT_EQ(0.5f, tailsitterPlanLeanScale());
    setPosition(0, 0, 0);
    EXPECT_FLOAT_EQ(0.0f, tailsitterPlanLeanScale());
}
