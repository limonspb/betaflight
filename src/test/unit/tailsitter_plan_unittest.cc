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
#include "fc/runtime_config.h"
#include "flight/tailsitter.h"
#include "flight/tailsitter_heading.h"
#include "flight/tailsitter_landing.h"
#include "flight/tailsitter_plan.h"
#include "pg/tailsitter.h"
#include "pg/gps_rescue.h"
#include "pg/autopilot.h"
#include "flight/position_nav.h"

gpsRescueConfig_t gpsRescueConfig_System;
autopilotConfig_t autopilotConfig_System;

static bool vtolAvailable;
uint8_t armingFlags;
uint8_t stateFlags;
static timeUs_t clockUs;
static positionEstimate3d_t estimate;
static bool hovering, cruising, navFailed, headingValid;
static float homeGroundM;
static bool acquiring, emergency, paused, landed;

timeUs_t micros(void) { return clockUs; }
float getAltitudeCmControl(void) { return estimate.position.v[ENU_U]; }
float getAltitudeDerivativeControl(void) { return estimate.velocity.v[ENU_U]; }
const positionEstimate3d_t *positionEstimatorGetEstimate(void) { return &estimate; }
bool gyroOverflowDetected(void) { return false; }
bool imuAttitudeIsFresh(timeUs_t) { return true; }
bool imuIsHeadingValid(void) { return headingValid; }
bool tailsitterHeadingValid(timeUs_t) { return imuIsHeadingValid(); }
bool positionEstimatorIsHeadingRequired(void) { return true; }
bool autopilotVtolAvailable(void) { return vtolAvailable; }
bool tailsitterHoverRequested(void) { return hovering; }
bool tailsitterInHover(void) { return hovering; }
bool tailsitterInCruise(void) { return cruising; }
bool tailsitterTransitionTarget(bool *hover) { *hover = hovering; return !hovering && !cruising; }
bool tailsitterNavFailed(void) { return navFailed; }
float landingWingHomeGroundM(void) { return homeGroundM; }
void imuSetTailsitterHeadingRecovery(bool active)
{
    // No history of steady drift in this fixture.
    acquiring = active && positionEstimateGroundspeedCmS(&estimate) <= 150;
}
bool imuTailsitterHeadingRecoveryActive(void) { return acquiring; }
void tailsitterLandingReset(void) { paused = emergency = landed = false; }
bool tailsitterLandingDescending(timeUs_t) { return false; }
void tailsitterLandingEmergency(void) { emergency = true; }
bool tailsitterLandingIsEmergency(void) { return emergency; }
void tailsitterLandingPositionLost(timeUs_t) { paused = true; }
tailsitterLandingStatus_e tailsitterLandingUpdate(timeUs_t, float, float rate, float *height)
{
    *height -= rate * 0.1f;
    return landed ? TS_LANDING_SUPPORTED : TS_LANDING_DESCENDING;
}
}

#include "gtest/gtest.h"

class TailsitterPlanTest : public ::testing::Test {
protected:
    vector3_t point{};
    hoverTarget_t goal{};
    float remainingM;

    static void setPosition(float east, float north, float up)
    {
        estimate.position.v[ENU_E] = east * 100.0f;
        estimate.position.v[ENU_N] = north * 100.0f;
        estimate.position.v[ENU_U] = up * 100.0f;
    }

    bool dispatch(waypointType_e type, float east, float north, float up, tailsitterRoute_e route = TS_ROUTE_MISSION)
    {
        waypoint_t wp{};
        wp.type = type;
        wp.vertRate = 100;
        point.v[ENU_E] = east;
        point.v[ENU_N] = north;
        point.v[ENU_U] = up;
        if (waypointIsTransition(type)) {
            tailsitterPlanStartTransition(type == WAYPOINT_TYPE_TRANSITION_TO_HOVER);
            return true;
        }
        return tailsitterPlanDispatch(&wp, &point, route);
    }

    bool target()
    {
        return tailsitterPlanTarget(&goal);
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
        EXPECT_EQ(hover, goal.hover);
        EXPECT_FLOAT_EQ(east, goal.positionM.v[ENU_E]);
        EXPECT_FLOAT_EQ(north, goal.positionM.v[ENU_N]);
        EXPECT_FLOAT_EQ(altitude, goal.altitudeM);
    }

    void SetUp() override
    {
        positionNavReset();
        autopilotConfigMutable()->waypointHoldRadius = 200;
        gpsRescueConfigMutable()->initialClimbM = 20;
        tailsitterPlanReset();
        armingFlags = ARMED;
        stateFlags = GPS_FIX_HOME | GPS_FIX;
        vtolAvailable = true;
        clockUs = 20000;
        estimate = {};
        estimate.isValidXY = estimate.isValidZ = true;
        hovering = navFailed = false;
        cruising = headingValid = true;
        homeGroundM = -2.0f;
        acquiring = false;
        setPosition(14, -6, 8);
    }
};

TEST_F(TailsitterPlanTest, ExplicitTransitionsUseCurrentPositionAndWaitForAttitude)
{
    ASSERT_TRUE(dispatch(WAYPOINT_TYPE_TRANSITION_TO_HOVER, 0, 0, 0));
    expectTarget(true, 14, -6, 8);
    expectWait(10);
    cruising = false;
    setPosition(80, -30, 30);
    estimate.velocity.v[ENU_E] = 600;
    estimate.velocity.v[ENU_U] = 500;
    expectTarget(true, 80, -30, 30);
    hovering = true;
    EXPECT_EQ(TS_PLAN_REACHED, tick());

    ASSERT_TRUE(dispatch(WAYPOINT_TYPE_TRANSITION_TO_CRUISE, -500, 600, 900));
    expectTarget(false, 80, -30, 30);
    setPosition(90, -30, 28);
    expectTarget(false, 90, -30, 30);
    setPosition(98, -30, 32);
    expectTarget(false, 98, -30, 32);
    expectWait(10);
    hovering = false;
    cruising = true;
    EXPECT_EQ(TS_PLAN_REACHED, tick());
    EXPECT_FALSE(target());
}

TEST_F(TailsitterPlanTest, BlindRescueDepartureNeedsHomeFixPositionAndAltitude)
{
    hovering = true;
    cruising = headingValid = false;
    setPosition(14, -6, 50);
    const auto requestWing = [this]() {
        tailsitterPlanReset();
        EXPECT_TRUE(dispatch(WAYPOINT_TYPE_FLYOVER, -120, 30, 50, TS_ROUTE_RESCUE_DEPARTURE));
        return tailsitterPlanTransition();
    };

    stateFlags = GPS_FIX;
    EXPECT_FALSE(requestWing());
    stateFlags = GPS_FIX_HOME;
    EXPECT_FALSE(requestWing());
    stateFlags = GPS_FIX_HOME | GPS_FIX;
    estimate.isValidXY = false;
    EXPECT_FALSE(requestWing());
    estimate.isValidXY = true;
    estimate.isValidZ = false;
    EXPECT_FALSE(requestWing());
    estimate.isValidZ = true;
    EXPECT_TRUE(requestWing());
}

TEST_F(TailsitterPlanTest, RescueFromLowHoverClimbsBeforeReturningTheRouteToWing)
{
    hovering = true;
    cruising = false;
    gpsRescueConfigMutable()->ascendRate = 500;
    ASSERT_TRUE(dispatch(WAYPOINT_TYPE_FLYOVER, -120, 30, 65, TS_ROUTE_RESCUE_DEPARTURE));
    expectTarget(true, 14, -6, 18);
    EXPECT_FLOAT_EQ(5, goal.rateLimitMps);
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
    hovering = true;
    ASSERT_TRUE(dispatch(WAYPOINT_TYPE_VTOL_TAKEOFF, 500, -400, 24));
    expectTarget(true, 14, -6, 24);
    cruising = false;
    hovering = true;
    positionNavSetTargetEf(&point, 5, 2, 1000, true, nullptr, nullptr);
    setPosition(14, -6, 22);
    positionNavUpdate(.1f, &estimate);
    EXPECT_EQ(TS_PLAN_WAIT, tick());
    headingValid = false;
    setPosition(14, -6, 24);
    positionNavUpdate(.1f, &estimate);
    ASSERT_TRUE(positionNavTargetReached());
    EXPECT_EQ(TS_PLAN_WAIT, tick());
    headingValid = true;
    setPosition(18, -6, 22);
    EXPECT_EQ(TS_PLAN_WAIT, tick());
    EXPECT_FALSE(positionNavTargetReached());
    setPosition(14, -6, 24);
    estimate.velocity.z = 100;
    positionNavUpdate(.1f, &estimate);
    EXPECT_EQ(TS_PLAN_REACHED, tick());
    estimate.velocity.z = 0;
    positionNavClearTarget();

    ASSERT_TRUE(dispatch(WAYPOINT_TYPE_HOLD, 35, 25, 30));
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

TEST_F(TailsitterPlanTest, TakeoffCapsTheVerticalRateAndResetReleasesIt)
{
    hovering = true;
    cruising = false;
    waypoint_t wp{};
    wp.type = WAYPOINT_TYPE_VTOL_TAKEOFF;
    wp.vertRate = 50;
    point.z = 10;
    ASSERT_TRUE(tailsitterPlanDispatch(&wp, &point, TS_ROUTE_MISSION));
    ASSERT_TRUE(target());
    EXPECT_FLOAT_EQ(0.5f, goal.rateLimitMps);
    tailsitterPlanReset();
    EXPECT_FALSE(target());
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
    vtolAvailable = false;
    for (const auto type : {WAYPOINT_TYPE_TRANSITION_TO_HOVER, WAYPOINT_TYPE_TRANSITION_TO_CRUISE, WAYPOINT_TYPE_VTOL_TAKEOFF, WAYPOINT_TYPE_VTOL_LAND}) {
        ASSERT_TRUE(dispatch(type, 14, -6, 15));
        EXPECT_EQ(TS_PLAN_FAILED, tick());
        EXPECT_FALSE(target());
    }
    EXPECT_FALSE(dispatch(WAYPOINT_TYPE_FLYOVER, 30, 40, 25));
    EXPECT_EQ(TS_PLAN_WING, tick());
    EXPECT_FALSE(target());
    vtolAvailable = true;
    ASSERT_TRUE(dispatch(WAYPOINT_TYPE_TRANSITION_TO_HOVER, 0, 0, 0));
    navFailed = true;
    EXPECT_EQ(TS_PLAN_FAILED, tick());
}

TEST_F(TailsitterPlanTest, VerticalLegCannotImplicitlyChangeConfiguration)
{
    for (auto type : {WAYPOINT_TYPE_VTOL_TAKEOFF, WAYPOINT_TYPE_VTOL_LAND}) {
        ASSERT_TRUE(dispatch(type, 14, -6, 20));
        EXPECT_FALSE(target());
        EXPECT_EQ(TS_PLAN_FAILED, tick());
    }
}

TEST_F(TailsitterPlanTest, OrdinaryLandPausesWithFixLossAndDelegatesTouchdown)
{
    hovering = true;
    cruising = false;
    setPosition(4, -3, 10);
    ASSERT_TRUE(dispatch(WAYPOINT_TYPE_LAND, 4, -3, 5));
    expectWait(7);
    EXPECT_EQ(TS_PLAN_CAPTURED, tick());
    tailsitterPlanDescend();
    ASSERT_TRUE(tailsitterPlanLanding());
    expectWait(3);
    setPosition(4, -3, 9);
    tailsitterPlanPositionLost(clockUs);
    EXPECT_TRUE(paused);
    expectTarget(true, 4, -3, 9);
    landed = true;
    EXPECT_EQ(TS_PLAN_LANDED, tick());
    tailsitterPlanReset();
    EXPECT_FALSE(paused);
}

TEST_F(TailsitterPlanTest, CaptureIncludesHeightStillToDescend)
{
    hovering = true;
    cruising = false;
    setPosition(0, 0, 105);
    ASSERT_TRUE(dispatch(WAYPOINT_TYPE_VTOL_LAND, 0, 0, 5));
    ASSERT_TRUE(target());
    EXPECT_FLOAT_EQ(105, goal.altitudeM);
    setPosition(2.4f, 0, 105);
    expectWait(10);
    setPosition(0, 0, 105);
    estimate.velocity.x = 100;
    expectWait(10);
    EXPECT_FALSE(tailsitterPlanLanding());
    estimate.velocity.x = 86;
    expectWait(7);
    EXPECT_EQ(TS_PLAN_CAPTURED, tick());
    tailsitterPlanDescend();
    EXPECT_FLOAT_EQ(100, remainingM);
    ASSERT_TRUE(tailsitterPlanLanding());
    ASSERT_TRUE(target());
    EXPECT_FLOAT_EQ(105, goal.altitudeM);
    expectWait(1);
    EXPECT_FLOAT_EQ(100, remainingM);
    tailsitterPlanReset();
    EXPECT_FALSE(target());
    ASSERT_TRUE(dispatch(WAYPOINT_TYPE_VTOL_LAND, 0, 0, -5));
    ASSERT_TRUE(target());
    EXPECT_FLOAT_EQ(105, goal.altitudeM);
}

TEST_F(TailsitterPlanTest, MissedFlyoverGateBrakesAndRecapturesThePoint)
{
    hovering = true;
    cruising = false;
    ASSERT_TRUE(dispatch(WAYPOINT_TYPE_FLYOVER, 30, -6, 20));
    tailsitterPlanSetPath(5, 0, 5);
    setPosition(31, -6, 12);
    EXPECT_EQ(TS_PLAN_WAIT, tick());
    ASSERT_TRUE(target());
    EXPECT_FLOAT_EQ(0, goal.velocityMps.x);
    expectTarget(true, 30, -6, 20);
    setPosition(38, -6, 20);
    EXPECT_EQ(TS_PLAN_WAIT, tick());
    setPosition(30, -6, 20);
    EXPECT_EQ(TS_PLAN_REACHED, tick());
}

TEST_F(TailsitterPlanTest, HeadingRecoveryRequiresClearanceAndBoundsSpeed)
{
    hovering = true;
    cruising = headingValid = false;
    homeGroundM = 0;
    ASSERT_TRUE(dispatch(WAYPOINT_TYPE_HOLD, 14, -6, 8));
    EXPECT_EQ(TS_PLAN_NO_HEADING, tick());
    EXPECT_FALSE(acquiring);
    ASSERT_TRUE(dispatch(WAYPOINT_TYPE_TAKEOFF, 14, -6, 10));
    setPosition(14, -6, 9.8f);
    expectWait(2);
    EXPECT_FALSE(acquiring);
    setPosition(14, -6, 10);
    estimate.velocity.v[ENU_E] = 200;
    expectWait(2);
    EXPECT_FALSE(acquiring);
    estimate.velocity.v[ENU_E] = 0;
    expectWait(1);
    EXPECT_TRUE(acquiring);
    estimate.velocity.v[ENU_E] = 810;
    EXPECT_EQ(TS_PLAN_NO_HEADING, tick());
    EXPECT_FALSE(acquiring);
}

TEST_F(TailsitterPlanTest, LeavingHoverGuidanceCancelsHeadingRecovery)
{
    hovering = true;
    cruising = headingValid = false;
    setPosition(14, -6, 20);
    ASSERT_TRUE(dispatch(WAYPOINT_TYPE_HOLD, 14, -6, 20));
    expectWait(2);
    EXPECT_TRUE(acquiring);
    tailsitterPlanPositionLost(clockUs);
    EXPECT_FALSE(acquiring);
    expectWait(1);
    EXPECT_TRUE(acquiring);
    tailsitterPlanFinish();
    EXPECT_FALSE(acquiring);
    EXPECT_FALSE(tailsitterPlanRecovering());
    expectTarget(true, 14, -6, 20);
    tailsitterPlanReset();
    EXPECT_FALSE(acquiring);
}
