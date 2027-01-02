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

#pragma once

// Additional cases for the tailsitter variant of the wing executor fixture.
extern "C" {
#include "fc/runtime_config.h"
#include "flight/tailsitter.h"
#include "flight/tailsitter_landing.h"
#include "flight/tailsitter_plan.h"
#include "pg/tailsitter.h"

tailsitterConfig_t tailsitterConfig_System;
uint8_t armingFlags;
static bool g_hover;
static bool g_hoverSwitch;
static bool g_cruiseInactive;
static bool g_fixedWing, g_switchAssigned;
static bool g_navFailed;
static bool g_fresh, g_overflow;
static int pilotOffset;
attitudeEulerAngles_t imuPilotAttitude(void)
{
    auto pilot = attitude;
    pilot.values.yaw = (pilot.values.yaw + pilotOffset + 3600) % 3600;
    return pilot;
}
bool gyroOverflowDetected(void) { return g_overflow; }
bool imuAttitudeIsFresh(timeUs_t) { return g_fresh; }
static bool g_contact;
static unsigned g_contactChecks;

bool autopilotVtolAvailable(void) { return g_fixedWing; }
void positionNavSetSinkLimit(float) {}
bool tailsitterConfigured(void) { return g_fixedWing && (g_switchAssigned || flightPlanNavUsesVtol()); }
bool tailsitterHoverRequested(void) { return g_hover || g_hoverSwitch; }
bool tailsitterActive(void) { return g_hover || g_cruiseInactive; }
bool tailsitterInHover(void) { return g_hover; }
bool tailsitterInCruise(void) { return !g_hover && !g_cruiseInactive; }
bool tailsitterTransitionTarget(bool *hover) { *hover = g_hoverSwitch; return g_cruiseInactive && !g_hover; }
bool tailsitterNavFailed(void) { return g_navFailed; }
bool tailsitterHeadingValid(timeUs_t) { return imuIsHeadingValid(); }
bool positionEstimatorIsHeadingRequired(void) { return g_hover; }
float getAltitudeDerivativeControl(void) { return g_estimate.velocity.v[ENU_U]; }
static bool g_acquiring;
static bool g_emergency;

void imuSetTailsitterHeadingRecovery(bool active) { g_acquiring = active; }
bool imuTailsitterHeadingRecoveryActive(void) { return g_acquiring; }
bool tailsitterLandingActive(void) { return tailsitterPlanLanding(); }
bool autopilotIsLanding(void) { return tailsitterPlanLanding(); }
float autopilotLandingRateCmS(void) { return 50; }
bool tailsitterLandingDescending(timeUs_t) { return false; }
void tailsitterLandingReset(void) { g_emergency = false; }
void tailsitterLandingEmergency(void) { g_emergency = true; }
bool tailsitterLandingIsEmergency(void) { return g_emergency; }
void tailsitterLandingPositionLost(timeUs_t) {}
tailsitterLandingStatus_e tailsitterLandingUpdate(timeUs_t, float, float rate, float *height)
{
    *height = g_headingValid || g_emergency ? *height - rate * 0.1f : getAltitudeCmControl() * 0.01f;
    g_contactChecks++;
    return g_contact ? TS_LANDING_SUPPORTED : TS_LANDING_DESCENDING;
}
}

class FlightPlanNavTailsitterTest : public FlightPlanNavWingTest {
protected:
    void SetUp() override
    {
        FlightPlanNavWingTest::SetUp();
        armingFlags = ARMED;
        pilotOffset = 0;
        g_switchAssigned = true;
        g_fresh = true;
        g_overflow = false;
        tailsitterConfigMutable()->vtolTransitionDistanceM = 0;
        tailsitterConfigMutable()->gpsRescueVtolLand = true;
        g_headingValid = true;
        autopilotConfigMutable()->navCornerDeltaV = 440;
        autopilotConfigMutable()->navCornerSpeed = 220;
        autopilotConfigMutable()->navDecel = 250;
        g_estimate.isValidZ = g_estimate.isValidXY = true;
        g_fixedWing = true;
        g_hover = g_contact = g_navFailed = false;
        g_hoverSwitch = g_cruiseInactive = false;
        g_contactChecks = 0;
        setVelocity(0, 0);
    }

    void TearDown() override
    {
        // The ordinary wing fixtures also run in this binary.
        g_fixedWing = g_switchAssigned = false;
        tailsitterConfigMutable()->gpsRescueVtolLand = false;
        g_hover = false;
        flightPlanNavDisengage();
    }

    static void runTicks(unsigned count)
    {
        for (unsigned i = 0; i < count; i++) {
            tick();
        }
    }

    static void expectTail(bool hover, float east, float north, float altitude)
    {
        hoverTarget_t goal{};
        ASSERT_TRUE(tailsitterPlanTarget(&goal));
        EXPECT_EQ(hover, goal.hover);
        EXPECT_NEAR(east, goal.positionM.v[ENU_E], 0.05f);
        EXPECT_NEAR(north, goal.positionM.v[ENU_N], 0.05f);
        EXPECT_NEAR(altitude, goal.altitudeM, 0.05f);
    }

    static void expectWing()
    {
        hoverTarget_t goal{};
        EXPECT_FALSE(tailsitterPlanTarget(&goal));
    }
};

TEST_F(FlightPlanNavTailsitterTest, VerticalTakeoffCruiseLegHoverHoldAndVerticalLanding)
{
    g_hover = true;
    craftAt(40, -30, 0);
    addWaypoint(0, 0, WAYPOINT_TYPE_VTOL_TAKEOFF, 0, WAYPOINT_PATTERN_NONE, WAYPOINT_YAW_DEFAULT, 12);
    addWaypoint(0, 0, WAYPOINT_TYPE_TRANSITION_TO_CRUISE);
    addWaypoint(100, 200, WAYPOINT_TYPE_FLYOVER, 0, WAYPOINT_PATTERN_NONE, WAYPOINT_YAW_DEFAULT, 12);
    addWaypoint(0, 0, WAYPOINT_TYPE_TRANSITION_TO_HOVER);
    addWaypoint(112, 205, WAYPOINT_TYPE_HOLD, 10, WAYPOINT_PATTERN_NONE, WAYPOINT_YAW_DEFAULT, 12);
    addWaypoint(112, 205, WAYPOINT_TYPE_VTOL_LAND, 0, WAYPOINT_PATTERN_NONE, WAYPOINT_YAW_DEFAULT, 0);
    flightPlanNavEngage();
    ASSERT_EQ(0, flightPlanNavGetCurrentIndex());
    expectTail(true, 40, -30, 12);

    g_hover = true;
    craftAt(40, -30, 12);
    runTicks(8);
    ASSERT_EQ(1, flightPlanNavGetCurrentIndex());
    expectTail(false, 40, -30, 12);
    runTicks(3);
    ASSERT_EQ(1, flightPlanNavGetCurrentIndex());

    g_hover = false;
    tick();
    ASSERT_EQ(2, flightPlanNavGetCurrentIndex());
    expectWing();
    EXPECT_EQ(NAV_TRACK_LINE, g_nav.track);
    EXPECT_NEAR(100, targetEastM(), 0.05f);
    EXPECT_NEAR(200, targetNorthM(), 0.05f);
    setVelocity(3, 12);
    flyRescueTo(100, 200, 12);
    ASSERT_EQ(3, flightPlanNavGetCurrentIndex());
    expectTail(true, 100, 200, 12);

    setVelocity(0, 0);
    g_hover = true;
    runTicks(8);
    ASSERT_EQ(4, flightPlanNavGetCurrentIndex());
    expectTail(true, 112, 205, 12);
    craftAt(112, 205, 12);
    tick();
    ASSERT_EQ(FP_NAV_HOLDING, flightPlanNavGetState());
    runTicks(9);
    ASSERT_EQ(4, flightPlanNavGetCurrentIndex());
    tick();
    ASSERT_EQ(5, flightPlanNavGetCurrentIndex());
    expectTail(true, 112, 205, 12);

    runTicks(8);
    ASSERT_TRUE(flightPlanNavIsLanding());
    g_estimate.velocity.v[ENU_U] = -80;
    for (int i = 1; i <= 150; i++) {
        flyRescueTo(112, 205, 12.0f - i * 0.08f);
    }
    g_estimate.velocity.v[ENU_U] = 0;
    runTicks(100);
    EXPECT_GT(g_contactChecks, 0U);
    EXPECT_EQ(0, g_disarmCalls);
    EXPECT_EQ(0, g_landingStarts);
    g_contact = true;
    tick();
    EXPECT_EQ(FP_NAV_COMPLETE, flightPlanNavGetState());
    EXPECT_EQ(1, g_disarmCalls);
    tick();
    EXPECT_EQ(1, g_disarmCalls);
}

TEST_F(FlightPlanNavTailsitterTest, PlainWingRescueWithDefaultSettingsLandsAsAWing)
{
    g_switchAssigned = false;
    tailsitterConfigMutable()->gpsRescueVtolLand = false;
    addWaypoint(0, 0, WAYPOINT_TYPE_TAKEOFF);
    addWaypoint(0, 0, WAYPOINT_TYPE_LAND);
    flightPlanNavMissionChanged();
    EXPECT_FALSE(flightPlanNavUsesVtol());
    craftAt(0, 20, 15);
    startRescue();
    expectWing();
    tick();
    EXPECT_EQ(FP_NAV_LANDING, flightPlanNavGetState());
    EXPECT_EQ(1, g_landingStarts);
}

TEST_F(FlightPlanNavTailsitterTest, ExplicitMissionSelectsVtolWithoutSwitch)
{
    g_switchAssigned = false;
    addWaypoint(0, 0, WAYPOINT_TYPE_VTOL_TAKEOFF);
    addWaypoint(0, 0, WAYPOINT_TYPE_TRANSITION_TO_CRUISE);
    flightPlanNavInit();
    EXPECT_TRUE(flightPlanNavStartsVertical());
    EXPECT_TRUE(tailsitterConfigured());
    flightPlanConfigMutable()->waypointCount = 0;
    flightPlanNavMissionChanged();
    EXPECT_FALSE(flightPlanNavStartsVertical());
    EXPECT_FALSE(tailsitterConfigured());
    addWaypoint(0, 0, WAYPOINT_TYPE_TRANSITION_TO_HOVER);
    flightPlanNavMissionChanged();
    EXPECT_TRUE(tailsitterConfigured());
    EXPECT_FALSE(flightPlanNavStartsVertical());
    flightPlanNavEngage();
    EXPECT_EQ(FP_ABORT_NONE, flightPlanNavGetAbortReason());
    EXPECT_TRUE(tailsitterPlanTransition());
}

TEST_F(FlightPlanNavTailsitterTest, VerticalRescueNeedsNeitherSwitchNorMission)
{
    g_switchAssigned = false;
    craftAt(0, 20, 15);
    startRescue();
    EXPECT_TRUE(tailsitterPlanTransition());
    g_hover = true;
    tick();
    expectTail(true, 0, 0, 15);
}

TEST_F(FlightPlanNavTailsitterTest, ConventionalRescueLeavesHoverEvenWithAVerticalMission)
{
    tailsitterConfigMutable()->gpsRescueVtolLand = false;
    addWaypoint(0, 0, WAYPOINT_TYPE_VTOL_TAKEOFF);
    flightPlanNavMissionChanged();
    g_hover = true;
    craftAt(0, 20, 50);
    startRescue();
    expectTail(false, 0, 20, 50);
    g_hover = false;
    runTicks(3);
    expectWing();
    EXPECT_EQ(1, g_landingStarts);
    EXPECT_FALSE(flightPlanNavVerticalUnavailable());
}

TEST_F(FlightPlanNavTailsitterTest, RescueWithoutVerticalOptInUsesTheWingLanding)
{
    tailsitterConfigMutable()->gpsRescueVtolLand = false;
    craftAt(0, 20, 15);
    startRescue();
    expectWing();
    tick();
    EXPECT_EQ(FP_NAV_LANDING, flightPlanNavGetState());
    EXPECT_EQ(1, g_landingStarts);
    EXPECT_EQ(0, g_disarmCalls);
}

TEST_F(FlightPlanNavTailsitterTest, RescueDescendsFromCurrentHeightWhileStillApproachingHome)
{
    craftAt(0, 20, 15);
    startRescue();
    ASSERT_TRUE(tailsitterPlanTransition());
    g_hover = true;
    tick();

    setVelocity(0, -3);
    g_estimate.velocity.v[ENU_U] = -120;
    flyRescueTo(0, 5.1f, 12);
    EXPECT_FALSE(flightPlanNavIsLanding());
    flyRescueTo(0, 4, 12);
    ASSERT_TRUE(flightPlanNavIsLanding());
    expectTail(true, 0, 0, 12);

    tick();
    hoverTarget_t goal{};
    ASSERT_TRUE(tailsitterPlanTarget(&goal));
    EXPECT_TRUE(goal.holdXY);
    EXPECT_TRUE(g_nav.active);
    EXPECT_LT(goal.altitudeM, 12.0f);
}

TEST_F(FlightPlanNavTailsitterTest, RescueDescentRadiusIsIndependentOfMissionHoldRadius)
{
    autopilotConfigMutable()->waypointHoldRadius = 1000;
    craftAt(0, 20, 15);
    startRescue();
    g_hover = true;
    tick();
    craftAt(0, 5.1f, 15);
    runTicks(9);
    EXPECT_FALSE(flightPlanNavIsLanding());
    flyRescueTo(0, 5, 15);
    EXPECT_TRUE(flightPlanNavIsLanding());
}

TEST_F(FlightPlanNavTailsitterTest, MissionReturnStillSettlesBeforeVerticalLanding)
{
    craftAt(0, 20, 15);
    stateFlags = GPS_FIX | GPS_FIX_HOME;
    addWaypoint(0, 0, WAYPOINT_TYPE_RTL);
    flightPlanNavEngage();
    ASSERT_FALSE(flightPlanNavIsRescuePlanActive());
    g_hover = true;
    tick();
    expectTail(true, 0, 0, 15);
    craftAt(0, 4, 15);
    runTicks(9);
    EXPECT_FALSE(flightPlanNavIsLanding());
    craftAt(0, 0, 15);
    tick();
    EXPECT_FALSE(flightPlanNavIsLanding());
    runTicks(7);
    EXPECT_TRUE(flightPlanNavIsLanding());
}

TEST_F(FlightPlanNavTailsitterTest, RescueWithVerticalOptInUsesHomeAndPausesDescentWhenHeadingOrFixIsLost)
{
    craftAt(0, 20, 15);
    startRescue();
    EXPECT_TRUE(tailsitterPlanTransition());
    g_hover = true;
    tick();
    float bearing;
    EXPECT_FALSE(flightPlanNavRescueBearing(&bearing));
    expectTail(true, 0, 0, 15);
    craftAt(0, 0, 15);
    runTicks(8);
    ASSERT_TRUE(flightPlanNavIsLanding());
    g_estimate.velocity.v[ENU_U] = -65;
    flyRescueTo(0, 0, 14);
    g_headingValid = false;
    runTicks(12);
    expectTail(true, 0, 0, 14);

    g_headingValid = true;
    g_estimate.isValidXY = g_validXY = false;
    flyRescueTo(0, 0, 13);
    runTicks(12);
    expectTail(true, 0, 0, 13);
    EXPECT_EQ(0, g_disarmCalls);
    ASSERT_EQ(FP_NAV_TARGETING, flightPlanNavGetState());
    g_estimate.isValidXY = g_validXY = true;
    tick();
    hoverTarget_t goal{};
    ASSERT_TRUE(tailsitterPlanTarget(&goal));
    EXPECT_LT(goal.altitudeM, 13.0f);
    EXPECT_GT(goal.altitudeM, 12.7f);
    EXPECT_EQ(0, g_landingStarts);
}

TEST_F(FlightPlanNavTailsitterTest, RescueWithSameVerticalOptInAndUntrustedHeadingUsesTheWingLanding)
{
    g_switchAssigned = false;
    g_headingValid = false;
    craftAt(0, 20, 15);
    startRescue();
    expectWing();
    EXPECT_TRUE(flightPlanNavVerticalUnavailable());
    tick();
    EXPECT_EQ(FP_NAV_LANDING, flightPlanNavGetState());
    EXPECT_EQ(1, g_landingStarts);
    EXPECT_EQ(0, g_disarmCalls);
}

TEST_F(FlightPlanNavTailsitterTest, WingRescueKeepsTheLowerOfTheWingCapAndTheRequestedClimb)
{
    gpsRescueConfigMutable()->ascendRate = 500;
    autopilotWingConfigMutable()->maxClimbRate = 70;
    craftAt(0, 460, 10);
    setVelocity(0, 15);
    startRescue();
    expectWing();
    EXPECT_FLOAT_EQ(5, g_nav.vertRateMps);
}

TEST_F(FlightPlanNavTailsitterTest, DistantRescueClimbsInHoverFliesHomeInCruiseAndThenRequestsVerticalLanding)
{
    g_hover = true;
    gpsRescueConfigMutable()->ascendRate = 500;
    craftAt(0, 460, 10);
    startRescue();
    expectTail(true, 0, 460, 50);
    EXPECT_FLOAT_EQ(5, g_nav.vertRateMps);
    EXPECT_FLOAT_EQ(.5f, g_nav.completionSpeedMps);
    EXPECT_FLOAT_EQ(3, g_nav.settleTimeoutS);
    EXPECT_TRUE(g_nav.altitudeRequired);
    craftAt(0, 460, 50);
    tick();
    ASSERT_EQ(1, flightPlanNavGetCurrentIndex());
    ASSERT_TRUE(tailsitterPlanFacingHome());
    EXPECT_FALSE(tailsitterPlanTransition());
    attitude.values.yaw = 1800;
    tick();
    expectTail(false, 0, 460, 50);
    g_hover = false;
    setVelocity(0, -15);
    tick();
    expectWing();
    EXPECT_EQ(NAV_TRACK_LINE, g_nav.track);
    EXPECT_FLOAT_EQ(3, g_nav.vertRateMps);
    flyRescueTo(0, 0, 50);
    ASSERT_EQ(2, flightPlanNavGetCurrentIndex());
    expectTail(true, 0, 0, 50);

    // The pull-up carries the aircraft above and past home.
    flyRescueTo(0, -35, 80);
    EXPECT_TRUE(tailsitterPlanTransition());
    EXPECT_FALSE(g_nav.active);
    expectTail(true, 0, -35, 80);

    g_hover = true;
    setVelocity(0, 0);
    craftAt(0, -36, 83);
    g_commandedAltCm = 5000; // the previous wing leg
    tick();
    ASSERT_EQ(2, flightPlanNavGetCurrentIndex());
    EXPECT_FALSE(flightPlanNavIsLanding());
    ASSERT_TRUE(g_nav.active);
    EXPECT_NEAR(0, targetEastM(), 0.05f);
    EXPECT_NEAR(0, targetNorthM(), 0.05f);
    expectTail(true, 0, 0, 83);
    EXPECT_FLOAT_EQ(83, g_nav.vertStartAltM);
    EXPECT_FLOAT_EQ(83, g_nav.targetEfM.z);

    craftAt(0, 0, 83);
    runTicks(8);
    EXPECT_TRUE(flightPlanNavIsLanding());
    EXPECT_TRUE(flightPlanNavIsRescuePlanActive());
    EXPECT_EQ(0, g_landingStarts);
}

TEST_F(FlightPlanNavTailsitterTest, CapturingHoverHighAbovePadKeepsFlyawayProgressContinuous)
{
    craftAt(0, 0, 450);
    addWaypoint(0, 0, WAYPOINT_TYPE_TRANSITION_TO_HOVER);
    addWaypoint(0, 0, WAYPOINT_TYPE_VTOL_LAND, 0, WAYPOINT_PATTERN_NONE, WAYPOINT_YAW_DEFAULT, 0);
    flightPlanNavEngage();
    // Sample the distance during the physical rotation, before hover is established.
    runTicks(5);
    EXPECT_EQ(FP_ABORT_NONE, flightPlanNavGetAbortReason());
    g_hover = true;
    runTicks(9);
    EXPECT_EQ(FP_ABORT_NONE, flightPlanNavGetAbortReason());
    EXPECT_EQ(FP_NAV_TARGETING, flightPlanNavGetState());
    EXPECT_TRUE(flightPlanNavIsLanding());
}

TEST_F(FlightPlanNavTailsitterTest, DisabledCapabilityRejectsEntireHybridPlanBeforeDispatch)
{
    g_fixedWing = false;
    craftAt(0, 0, 20);
    addWaypoint(100, 200, WAYPOINT_TYPE_FLYOVER);
    addWaypoint(0, 0, WAYPOINT_TYPE_TRANSITION_TO_HOVER);
    flightPlanNavEngage();
    EXPECT_EQ(FP_NAV_ABORTED, flightPlanNavGetState());
    EXPECT_EQ(FP_ABORT_UNSUPPORTED, flightPlanNavGetAbortReason());
    EXPECT_EQ(0, flightPlanNavGetCurrentIndex());
    expectWing();
}

TEST_F(FlightPlanNavTailsitterTest, RejectsOversizedStoredPlanBeforeReadingActions)
{
    craftAt(0, 0, 20);
    flightPlanConfigMutable()->waypointCount = MAX_WAYPOINTS + 1;
    flightPlanNavEngage();
    EXPECT_EQ(FP_NAV_ABORTED, flightPlanNavGetState());
    EXPECT_EQ(FP_ABORT_UNSUPPORTED, flightPlanNavGetAbortReason());
    expectWing();
}

TEST_F(FlightPlanNavTailsitterTest, InvalidStoredPlanCannotReplaceGuidedFlight)
{
    addWaypoint(0, 0, WAYPOINT_TYPE_TAKEOFF);
    addWaypoint(0, 0, WAYPOINT_TYPE_TRANSITION_TO_HOVER);
    flightPlanNavEngage();
    waypoint_t hold{};
    hold.type = WAYPOINT_TYPE_HOLD;
    hold.altitude = 14000;
    ASSERT_TRUE(flightPlanNavSetGuidedPlan(&hold, 1, 0));
    const auto calls = g_setTargetCalls;

    g_fixedWing = false;
    int32_t altitude = -1;
    EXPECT_FALSE(flightPlanNavMissionTakeoffAltitude(0, &altitude));
    EXPECT_EQ(-1, altitude);
    EXPECT_FALSE(flightPlanNavSetCurrentIndex(1));
    EXPECT_FALSE(flightPlanNavResumeMission());
    EXPECT_FALSE(flightPlanNavStartMission(0));
    EXPECT_FALSE(flightPlanNavLeaveGuided());
    EXPECT_TRUE(flightPlanNavIsGuided());
    EXPECT_EQ(calls, g_setTargetCalls);
    EXPECT_EQ(0, flightPlanNavGetMissionIndex());
}

TEST_F(FlightPlanNavTailsitterTest, IncompatibleStoredMissionCannotDiscardStagedOrActiveGuidance)
{
    craftAt(0, 0, 40);
    addWaypoint(0, 0, WAYPOINT_TYPE_VTOL_TAKEOFF);
    waypoint_t hold{};
    hold.type = WAYPOINT_TYPE_HOLD;
    hold.altitude = 14000;
    ASSERT_TRUE(flightPlanNavSetGuidedPlan(&hold, 1, 0));
    EXPECT_FALSE(flightPlanNavLeaveGuided());
    EXPECT_EQ(FP_ABORT_FRAME, flightPlanNavGetAbortReason());
    ASSERT_TRUE(flightPlanNavIsGuided());

    flightPlanNavEngage();
    ASSERT_TRUE(flightPlanNavIsGuided());
    const auto calls = g_setTargetCalls;
    EXPECT_FALSE(flightPlanNavLeaveGuided());
    EXPECT_TRUE(flightPlanNavIsGuided());
    EXPECT_EQ(calls, g_setTargetCalls);

    g_hover = true;
    EXPECT_TRUE(flightPlanNavLeaveGuided());
    EXPECT_FALSE(flightPlanNavIsGuided());
    expectTail(true, 0, 0, 40);
}

TEST_F(FlightPlanNavTailsitterTest, OversizedPlanCannotStageTakeoffOrSelectAnIndex)
{
    addWaypoint(0, 0, WAYPOINT_TYPE_VTOL_TAKEOFF);
    flightPlanConfigMutable()->waypointCount = MAX_WAYPOINTS + 1;
    int32_t altitude = -1;
    EXPECT_FALSE(flightPlanNavMissionTakeoffAltitude(0, &altitude));
    EXPECT_FALSE(flightPlanNavMissionTakeoffAltitude(MAX_WAYPOINTS, &altitude));
    EXPECT_EQ(-1, altitude);
    EXPECT_FALSE(flightPlanNavStartMission(0));
    EXPECT_FALSE(flightPlanNavSetCurrentIndex(MAX_WAYPOINTS));
    EXPECT_FALSE(flightPlanNavIsTakingOff());
}

TEST_F(FlightPlanNavTailsitterTest, UnknownActionCannotDisplaceARescue)
{
    craftAt(0, 20, 15);
    startRescue();
    addWaypoint(0, 0, WAYPOINT_TYPE_FLYOVER);
    addWaypoint(0, 0, WAYPOINT_TYPE_COUNT);
    EXPECT_FALSE(flightPlanNavStartMission(0));
    EXPECT_FALSE(flightPlanNavSetGuidedPlan(flightPlanConfig()->waypoints, 2, 0));
    EXPECT_FALSE(flightPlanNavInjectPlan(flightPlanConfig()->waypoints, 2));
    EXPECT_TRUE(flightPlanNavIsRescuePlanActive());
    EXPECT_TRUE(tailsitterPlanTransition());
    g_hover = true;
    tick();
    expectTail(true, 0, 0, 15);
}

TEST_F(FlightPlanNavTailsitterTest, VerticalActionsRequireAWingMixer)
{
    g_fixedWing = false;
    addWaypoint(0, 0, WAYPOINT_TYPE_VTOL_TAKEOFF);
    EXPECT_FALSE(flightPlanNavStartMission(0));
    flightPlanNavEngage();
    EXPECT_EQ(FP_ABORT_UNSUPPORTED, flightPlanNavGetAbortReason());
    expectWing();
}

TEST_F(FlightPlanNavTailsitterTest, TransitionBeforeTakeoffIsNotAModifier)
{
    addModifier(WAYPOINT_TYPE_DELAY, 1);
    addWaypoint(0, 0, WAYPOINT_TYPE_TRANSITION_TO_CRUISE);
    addWaypoint(0, 0, WAYPOINT_TYPE_VTOL_TAKEOFF);
    int32_t altitude = -1;
    EXPECT_FALSE(flightPlanNavMissionTakeoffAltitude(0, &altitude));
    EXPECT_FALSE(flightPlanNavMissionTakeoffAltitude(2, &altitude));
    EXPECT_EQ(-1, altitude);
}

TEST_F(FlightPlanNavTailsitterTest, RescueTransitionUsesHorizontalCircleAndKeepsHomeAsLandingTarget)
{
    tailsitterConfigMutable()->vtolTransitionDistanceM = 30;
    craftAt(0, 460, 50);
    startRescue();
    setVelocity(0, -15);
    flyRescueTo(25, 20, 50);
    expectWing();
    flyRescueTo(20, 20, 50);
    ASSERT_TRUE(tailsitterPlanTransition());
    g_hover = true;
    tick();
    expectTail(true, 0, 0, 50);
}

TEST_F(FlightPlanNavTailsitterTest, ZeroUsesTheOrdinaryWingArrivalRadius)
{
    craftAt(0, 460, 50);
    startRescue();
    flyRescueTo(0, 11, 50);
    expectWing();
    flyRescueTo(0, 9, 50);
    EXPECT_TRUE(tailsitterPlanTransition());
}

TEST_F(FlightPlanNavTailsitterTest, DelayedWingLegWaitsAtTheWaypointInsteadOfTheTransitionCircle)
{
    tailsitterConfigMutable()->vtolTransitionDistanceM = 200;
    craftAt(0, 0, 40);
    addModifier(WAYPOINT_TYPE_DELAY, 100);
    addWaypoint(0, 400, WAYPOINT_TYPE_FLYOVER);
    addWaypoint(0, 0, WAYPOINT_TYPE_TRANSITION_TO_HOVER);
    flightPlanNavEngage();
    flyTo(0, 250);
    EXPECT_EQ(FP_NAV_TARGETING, flightPlanNavGetState());
    flyTo(0, 395);
    EXPECT_EQ(FP_NAV_HOLDING, flightPlanNavGetState());
    EXPECT_NEAR(400, targetNorthM(), 0.1f);
    runTicks(100);
    EXPECT_TRUE(tailsitterPlanTransition());
}

TEST_F(FlightPlanNavTailsitterTest, TimedFlybyLoitersBeforeTheTransition)
{
    tailsitterConfigMutable()->vtolTransitionDistanceM = 200;
    craftAt(0, 0, 40);
    addWaypoint(0, 400, WAYPOINT_TYPE_FLYBY, 10);
    addWaypoint(0, 0, WAYPOINT_TYPE_TRANSITION_TO_HOVER);
    flightPlanNavEngage();
    EXPECT_EQ(NAV_TRACK_LOITER, g_nav.track);
    flyTo(0, 250);
    EXPECT_EQ(FP_NAV_TARGETING, flightPlanNavGetState());
    flyTo(0, 320);
    ASSERT_EQ(FP_NAV_HOLDING, flightPlanNavGetState());
    runTicks(9);
    EXPECT_FALSE(tailsitterPlanTransition());
    tick();
    EXPECT_TRUE(tailsitterPlanTransition());
}

TEST_F(FlightPlanNavTailsitterTest, MissedTransitionCircleFinishesAbeamTheWaypoint)
{
    tailsitterConfigMutable()->vtolTransitionDistanceM = 30;
    craftAt(0, 0, 40);
    addWaypoint(0, 200, WAYPOINT_TYPE_FLYBY);
    addWaypoint(0, 0, WAYPOINT_TYPE_TRANSITION_TO_HOVER);
    flightPlanNavEngage();
    flyRescueTo(35, 199, 40);
    expectWing();
    flyRescueTo(35, 201, 40);
    EXPECT_TRUE(tailsitterPlanTransition());
}

TEST_F(FlightPlanNavTailsitterTest, ShortTransitionRadiusReplacesOrdinaryRadiusOnlyOnTheLastWingLeg)
{
    tailsitterConfigMutable()->vtolTransitionDistanceM = 4;
    craftAt(0, 0, 40);
    addWaypoint(0, 100, WAYPOINT_TYPE_FLYOVER);
    addWaypoint(0, 200, WAYPOINT_TYPE_FLYOVER);
    addWaypoint(0, 0, WAYPOINT_TYPE_ALT_CHANGE);
    addWaypoint(0, 0, WAYPOINT_TYPE_TRANSITION_TO_HOVER);
    flightPlanNavEngage();
    flyRescueTo(0, 92, 40);
    ASSERT_EQ(1, flightPlanNavGetCurrentIndex());
    flyRescueTo(0, 192, 40);
    expectWing();
    flyRescueTo(0, 197, 40);
    EXPECT_TRUE(tailsitterPlanTransition());
}

TEST_F(FlightPlanNavTailsitterTest, RescueRechecksHeadingAtLandingDispatch)
{
    tailsitterConfigMutable()->vtolTransitionDistanceM = 30;
    craftAt(0, 460, 50);
    startRescue();
    setVelocity(0, -15);
    g_headingValid = false;
    flyRescueTo(0, 20, 50);
    EXPECT_EQ(0, flightPlanNavGetCurrentIndex());
    flyRescueTo(0, 0, 50);
    expectWing();
    tick();
    EXPECT_EQ(FP_NAV_LANDING, flightPlanNavGetState());
    EXPECT_EQ(1, g_landingStarts);
}

TEST_F(FlightPlanNavTailsitterTest, FailedControllerCannotAdvanceFromHoverHoldDuringFixLoss)
{
    g_hover = true;
    craftAt(0, 0, 40);
    addWaypoint(0, 0, WAYPOINT_TYPE_HOLD, 10);
    addWaypoint(0, 0, WAYPOINT_TYPE_TRANSITION_TO_CRUISE);
    flightPlanNavEngage();
    runTicks(8);
    ASSERT_EQ(FP_NAV_HOLDING, flightPlanNavGetState());
    g_validXY = g_estimate.isValidXY = false;
    g_navFailed = true;
    tick();
    EXPECT_EQ(FP_NAV_ABORTED, flightPlanNavGetState());
    EXPECT_EQ(0, flightPlanNavGetCurrentIndex());
    expectWing();
    EXPECT_EQ(0, g_disarmCalls);
}

TEST_F(FlightPlanNavTailsitterTest, SustainedFixLossAbortsIntoHoverAtCurrentHeight)
{
    g_hover = true;
    craftAt(3, 5, 20);
    addWaypoint(80, 90, WAYPOINT_TYPE_HOLD);
    flightPlanNavEngage();
    g_validXY = g_estimate.isValidXY = false;
    tick();
    runTicks(301);
    EXPECT_EQ(FP_NAV_ABORTED, flightPlanNavGetState());
    expectTail(true, 3, 5, 20);
    EXPECT_EQ(0, g_disarmCalls);
}

TEST_F(FlightPlanNavTailsitterTest, SavedTransitionsCompleteAtHandoffRegardlessOfMotionOrDistance)
{
    // Numeric actions are persisted in the flight plan parameter group.
    static_assert(WAYPOINT_TYPE_RTL == 8 && WAYPOINT_TYPE_VTOL_TAKEOFF == 12 && WAYPOINT_TYPE_VTOL_LAND == 9, "saved waypoint IDs changed");
    static_assert(WAYPOINT_TYPE_TRANSITION_TO_HOVER == 10 && WAYPOINT_TYPE_TRANSITION_TO_CRUISE == 11, "saved waypoint IDs changed");
    craftAt(60, -10, 30);
    addWaypoint(500, 600, 10);
    addWaypoint(120, 90, WAYPOINT_TYPE_HOLD);
    addWaypoint(0, 0, 11);
    addWaypoint(220, 110, WAYPOINT_TYPE_FLYOVER);
    flightPlanNavEngage();
    setVelocity(10, -5);
    g_estimate.velocity.v[ENU_U] = 250;
    craftAt(80, -40, 50);
    tick(12.0f);
    expectTail(true, 80, -40, 50);
    EXPECT_FALSE(positionNavHasActiveTarget());
    EXPECT_FLOAT_EQ(-1, flightPlanNavGetDistanceToWaypointM());
    EXPECT_EQ(-1, flightPlanNavGetBearingToWaypointDeciDeg());
    EXPECT_EQ(0, flightPlanNavGetEtaSeconds());
    g_hover = true;
    tick();
    ASSERT_EQ(1, flightPlanNavGetCurrentIndex());
    expectTail(true, 120, 90, 40);
    setVelocity(0, 0);
    g_estimate.velocity.v[ENU_U] = 0;
    craftAt(120, 90, 40);
    runTicks(8);
    ASSERT_TRUE(tailsitterPlanTransition());
    craftAt(170, 90, 32);
    expectTail(false, 170, 90, 40); // Keep departure height until wing handoff.
    EXPECT_FALSE(positionNavHasActiveTarget());
    EXPECT_FLOAT_EQ(-1, flightPlanNavGetDistanceToWaypointM());
    g_hover = false;
    tick();
    expectWing();
    EXPECT_EQ(NAV_TRACK_LINE, g_nav.track);
    EXPECT_NEAR(170, g_nav.trackStartEfM.x, 0.05f);
    EXPECT_NEAR(90, g_nav.trackStartEfM.y, 0.05f);
    EXPECT_NEAR(220, targetEastM(), 0.05f);
    EXPECT_NEAR(110, targetNorthM(), 0.05f);
}

TEST_F(FlightPlanNavTailsitterTest, TransitionResumesWithoutRestoringAWingTargetAndStillRequiresPosition)
{
    craftAt(170, -90, 40);
    addWaypoint(0, 0, WAYPOINT_TYPE_TRANSITION_TO_HOVER);
    addWaypoint(0, 40, WAYPOINT_TYPE_HOLD);
    flightPlanNavEngage();
    flightPlanNavDisengage();
    craftAt(220, -140, 30);
    flightPlanNavEngage();
    tick();
    expectTail(true, 220, -140, 30);
    EXPECT_FALSE(positionNavHasActiveTarget());
    g_validXY = g_estimate.isValidXY = false;
    runTicks(305);
    EXPECT_EQ(FP_ABORT_ESTIMATOR, flightPlanNavGetAbortReason());
    EXPECT_FALSE(positionNavHasActiveTarget());
}

TEST_F(FlightPlanNavTailsitterTest, OrdinaryVerticalTakeoffAndTimedFlyoverAdvanceOnArrival)
{
    g_hover = true;
    autopilotConfigMutable()->maxVelocity = 500;
    craftAt(0, 0, 0);
    addWaypoint(40, 0, WAYPOINT_TYPE_TAKEOFF);
    addWaypoint(40, 0, WAYPOINT_TYPE_FLYOVER);
    addWaypoint(80, 0, WAYPOINT_TYPE_FLYOVER, 10);
    flightPlanConfigMutable()->waypoints[2].speed = 200;
    addWaypoint(80, 0, WAYPOINT_TYPE_LAND, 0, WAYPOINT_PATTERN_NONE, WAYPOINT_YAW_DEFAULT, 0);
    flightPlanNavEngage();
    expectTail(true, 0, 0, 40);
    EXPECT_TRUE(g_nav.altitudeRequired);
    EXPECT_GT(g_nav.completionSpeedMps, 5);
    craftAt(0, 0, 40);
    g_estimate.velocity.z = 100;
    tick();
    g_estimate.velocity.z = 0;
    hoverTarget_t goal{};
    ASSERT_TRUE(tailsitterPlanTarget(&goal));
    EXPECT_FLOAT_EQ(5.0f, goal.velocityMps.x);
    EXPECT_FLOAT_EQ(0.0f, goal.velocityMps.y);
    setVelocity(5, 0);
    craftAt(25, 3, 40);
    tick();
    expectTail(true, 25, 0, 40);
    flyTo(40, 0);
    ASSERT_EQ(2, flightPlanNavGetCurrentIndex());
    ASSERT_TRUE(tailsitterPlanTarget(&goal));
    EXPECT_FLOAT_EQ(0, vector2NormSq(&goal.velocityMps));
    EXPECT_FLOAT_EQ(2, g_nav.speedMps);
    expectTail(true, 80, 0, 40);
    EXPECT_GT(g_nav.completionSpeedMps, 5);
    craftAt(80, 0, 40);
    tick();
    ASSERT_EQ(FP_NAV_HOLDING, flightPlanNavGetState());
    setVelocity(0, 0);
    runTicks(10);
    expectTail(true, 80, 0, 40);
    runTicks(8);
    EXPECT_TRUE(tailsitterPlanLanding());
    EXPECT_EQ(0, g_landingStarts);
}

TEST_F(FlightPlanNavTailsitterTest, HoverPassBrakesToCornerSpeedAtTheGateRegardlessOfHeight)
{
    g_hover = true;
    auto &cfg = *autopilotConfigMutable();
    cfg.maxVelocity = 500;
    cfg.waypointArrivalRadius = 300;
    craftAt(0, 0, 40);
    addWaypoint(50, 0, WAYPOINT_TYPE_FLYBY);
    addWaypoint(50, 50, WAYPOINT_TYPE_FLYOVER);
    flightPlanNavEngage();
    setVelocity(5, 0);
    const auto checkSpeed = [&](float east, float altitude, float speed) {
        flyTo(east, 0, altitude);
        ASSERT_EQ(0, flightPlanNavGetCurrentIndex());
        hoverTarget_t goal{};
        ASSERT_TRUE(tailsitterPlanTarget(&goal));
        EXPECT_NEAR(speed, goal.velocityMps.x, .02f);
        EXPECT_NEAR(speed, positionNavGetActiveCommand()->velocityFfEfMps.x, .02f);
    };
    const float corner = 4.4f / sqrtf(2.0f);
    const float gate = 50 - 1.5f * corner;
    checkSpeed(20, 35, 5);
    checkSpeed(gate - 4, 35, sqrtf(corner * corner + 2 * 2.5f * 1.5f));
    cfg.navDecel = 125;
    checkSpeed(gate - 4, 40, sqrtf(corner * corner + 2 * 1.25f * 1.5f));
    checkSpeed(gate - .1f, 40, corner);
    flyTo(gate + .1f, 0, 35);
    EXPECT_EQ(1, flightPlanNavGetCurrentIndex());
}

TEST_F(FlightPlanNavTailsitterTest, StraightPassKeepsCruiseAndHairpinBrakesBeforeConfiguredRadius)
{
    g_hover = true;
    auto &cfg = *autopilotConfigMutable();
    cfg.maxVelocity = 500;
    cfg.waypointArrivalRadius = 1000;
    craftAt(0, 0, 40);
    addWaypoint(50, 0, WAYPOINT_TYPE_FLYOVER);
    addWaypoint(100, 0, WAYPOINT_TYPE_FLYBY);
    addWaypoint(50, 0, WAYPOINT_TYPE_FLYOVER);
    flightPlanNavEngage();
    setVelocity(5, 0);
    flyTo(39.9f, 0, 35);
    EXPECT_NEAR(5, positionNavGetActiveCommand()->velocityFfEfMps.x, .01f);
    flyTo(40.1f, 0, 35);
    ASSERT_EQ(1, flightPlanNavGetCurrentIndex());
    flyTo(89.9f, 0, 35);
    EXPECT_NEAR(2.2f, positionNavGetActiveCommand()->velocityFfEfMps.x, .01f);
    flyTo(90.1f, 0, 35);
    EXPECT_EQ(2, flightPlanNavGetCurrentIndex());
}

TEST_F(FlightPlanNavTailsitterTest, FlybyTurnsBeforeTheGateAndDoesNotCutAcrossATransition)
{
    g_hover = true;
    autopilotConfigMutable()->maxVelocity = 300;
    autopilotConfigMutable()->waypointArrivalRadius = 300;
    craftAt(0, 0, 40);
    addWaypoint(40, 0, WAYPOINT_TYPE_FLYBY);
    addWaypoint(40, 40, WAYPOINT_TYPE_FLYBY);
    addWaypoint(0, 0, WAYPOINT_TYPE_TRANSITION_TO_CRUISE);
    addWaypoint(100, 40, WAYPOINT_TYPE_FLYOVER);
    flightPlanNavEngage();
    setVelocity(3, 0);
    flyTo(30, 0);
    EXPECT_EQ(0, flightPlanNavGetCurrentIndex());
    EXPECT_NEAR(10, flightPlanNavGetDistanceToWaypointM(), .1f);
    EXPECT_NEAR(900, flightPlanNavGetBearingToWaypointDeciDeg(), 1);
    EXPECT_EQ(3, flightPlanNavGetEtaSeconds());
    flyTo(36, 0, 38);  // 4 m short, inside the 4.5 m flyby gate.
    EXPECT_EQ(1, flightPlanNavGetCurrentIndex());
    hoverTarget_t goal{};
    ASSERT_TRUE(tailsitterPlanTarget(&goal));
    EXPECT_GT(goal.velocityMps.y, 2.9f);
    flyTo(39.4f, 35);
    EXPECT_EQ(1, flightPlanNavGetCurrentIndex());
    flyTo(40, 40);
    EXPECT_TRUE(tailsitterPlanTransition());
}

TEST_F(FlightPlanNavTailsitterTest, EmptyPlanKeepsHoverAtCurrentHeight)
{
    g_hover = true;
    craftAt(5, 7, 40);
    flightPlanNavEngage();
    EXPECT_EQ(FP_NAV_COMPLETE, flightPlanNavGetState());
    expectTail(true, 5, 7, 40);
}

TEST_F(FlightPlanNavTailsitterTest, GuidedHoldReplacesOrbit)
{
    g_hover = true;
    craftAt(5, 7, 40);
    addWaypoint(5, 7, WAYPOINT_TYPE_HOLD, 100, WAYPOINT_PATTERN_ORBIT);
    flightPlanNavEngage();
    runTicks(10);
    craftAt(0, 0, 40);
    waypoint_t hold{};
    hold.type = WAYPOINT_TYPE_HOLD;
    hold.altitude = 14000;
    hold.duration = 100;
    ASSERT_TRUE(flightPlanNavSetGuidedPlan(&hold, 1, 0));
    runTicks(15);
    ASSERT_EQ(FP_NAV_HOLDING, flightPlanNavGetState());
    expectTail(true, 0, 0, 40);
}

TEST_F(FlightPlanNavTailsitterTest, MissingAltitudeAbortsTimedHold)
{
    g_hover = true;
    craftAt(0, 0, 40);
    addWaypoint(0, 0, WAYPOINT_TYPE_HOLD, 20);
    addWaypoint(0, 15, WAYPOINT_TYPE_HOLD);
    flightPlanNavEngage();
    runTicks(19);
    ASSERT_EQ(FP_NAV_HOLDING, flightPlanNavGetState());
    g_estimate.isValidZ = false;
    tick();
    EXPECT_EQ(FP_NAV_ABORTED, flightPlanNavGetState());
    EXPECT_EQ(FP_ABORT_ESTIMATOR, flightPlanNavGetAbortReason());
}

TEST_F(FlightPlanNavTailsitterTest, OrbitAndFigureEightTraceMovingTargetsAndThenStop)
{
    g_hover = true;
    autopilotConfigMutable()->maxVelocity = 500;
    autopilotConfigMutable()->waypointHoldRadius = 1000;
    craftAt(5, 7, 40);
    addWaypoint(5, 7, WAYPOINT_TYPE_HOLD, 30, WAYPOINT_PATTERN_ORBIT);
    addWaypoint(5, 7, WAYPOINT_TYPE_HOLD, 30, WAYPOINT_PATTERN_FIGURE8);
    addWaypoint(5, 7, WAYPOINT_TYPE_HOLD);
    flightPlanNavEngage();
    runTicks(8);
    expectTail(true, 15, 7, 40);
    hoverTarget_t goal{};
    ASSERT_TRUE(tailsitterPlanTarget(&goal));
    EXPECT_NEAR(goal.velocityMps.y, 2.5f, 0.05f);
    EXPECT_LT(g_nav.acceptanceRadiusM, 0);
    EXPECT_NEAR(g_nav.velocity.y, 2.5f, 0.05f);
    runTicks(10);
    expectTail(true, 14.69f, 9.47f, 40);
    runTicks(20);
    ASSERT_TRUE(tailsitterPlanTarget(&goal));
    EXPECT_FLOAT_EQ(0, vector2NormSq(&goal.velocityMps));
    runTicks(8);
    expectTail(true, 5, 7, 40);
    runTicks(10);
    expectTail(true, 7.47f, 9.40f, 40);
    runTicks(20);
    ASSERT_TRUE(tailsitterPlanTarget(&goal));
    EXPECT_FLOAT_EQ(0, vector2NormSq(&goal.velocityMps));
    expectTail(true, 5, 7, 40);
}

TEST_F(FlightPlanNavTailsitterTest, AltitudeAndDelayModifiersApplyToDestinationPastRotation)
{
    craftAt(0, 0, 10);
    addModifier(WAYPOINT_TYPE_ALT_CHANGE, 0);
    flightPlanConfigMutable()->waypoints[0].altitude = 12200;
    addModifier(WAYPOINT_TYPE_DELAY, 50);
    addWaypoint(0, 0, WAYPOINT_TYPE_TRANSITION_TO_HOVER);
    addWaypoint(0, 30, WAYPOINT_TYPE_HOLD);
    addWaypoint(0, 60, WAYPOINT_TYPE_HOLD);
    flightPlanNavEngage();
    g_hover = true;
    tick();
    expectTail(true, 0, 30, 22);
    craftAt(0, 30, 22);
    runTicks(8);
    EXPECT_EQ(FP_NAV_HOLDING, flightPlanNavGetState());
    runTicks(41);
    expectTail(true, 0, 60, 40);
}

TEST_F(FlightPlanNavTailsitterTest, IncompleteCruiseTransitionRejectsWingCommandsUntilHandoff)
{
    g_hover = true;
    craftAt(0, 0, 40);
    addWaypoint(0, 0, WAYPOINT_TYPE_TRANSITION_TO_CRUISE);
    addWaypoint(0, 60, WAYPOINT_TYPE_HOLD);
    flightPlanNavEngage();
    ASSERT_TRUE(tailsitterPlanTransition());
    g_hover = false;
    g_cruiseInactive = true;
    const waypoint_t *hold = &flightPlanConfig()->waypoints[1];
    EXPECT_FALSE(flightPlanNavSetCurrentIndex(1));
    EXPECT_FALSE(flightPlanNavStartMission(1));
    EXPECT_FALSE(flightPlanNavSetGuidedPlan(hold, 1, 0));
    EXPECT_FALSE(flightPlanNavInjectPlan(hold, 1));
    EXPECT_TRUE(tailsitterPlanTransition());
    EXPECT_EQ(0, flightPlanNavGetCurrentIndex());

    ASSERT_TRUE(flightPlanNavStartMission(0));
    g_cruiseInactive = false;
    tick();
    EXPECT_EQ(1, flightPlanNavGetCurrentIndex());
    expectWing();
    // Once the wing owns the leg, its controller can release the vertical mode.
    g_cruiseInactive = true;
    EXPECT_TRUE(flightPlanNavSetGuidedPlan(hold, 1, 0));
}

TEST_F(FlightPlanNavTailsitterTest, FenceReturnTakesTheWingOnCruiseHandoff)
{
    g_hover = true;
    craftAt(0, 510, 40);
    autopilotConfigMutable()->maxDistanceFromHomeM = 500;
    autopilotConfigMutable()->geofenceAction = AP_GEOFENCE_RTH;
    stateFlags = GPS_FIX_HOME;
    addWaypoint(0, 0, WAYPOINT_TYPE_TRANSITION_TO_CRUISE);
    addWaypoint(0, 800, WAYPOINT_TYPE_FLYOVER);
    flightPlanNavEngage();
    g_hover = false;
    g_cruiseInactive = true;
    GPS_distanceToHome = 510;
    tick();
    EXPECT_TRUE(tailsitterPlanTransition());
    g_cruiseInactive = false;
    tick();
    EXPECT_TRUE(flightPlanNavIsInjectedPlanActive());
    EXPECT_EQ(NAV_TRACK_LINE, g_nav.track);
    EXPECT_NEAR(0, targetNorthM(), 0.1f);
}

TEST_F(FlightPlanNavTailsitterTest, CannotSkipRotationOrResumeInDifferentConfiguration)
{
    craftAt(0, 0, 40);
    addWaypoint(0, 0, WAYPOINT_TYPE_TRANSITION_TO_HOVER);
    addWaypoint(0, 60, WAYPOINT_TYPE_HOLD);
    EXPECT_FALSE(flightPlanNavStartMission(1));
    g_hover = true;
    ASSERT_TRUE(flightPlanNavStartMission(1));
    flightPlanNavEngage();
    expectTail(true, 0, 60, 40);
    flightPlanNavDisengage();
    g_hover = false;
    flightPlanNavEngage();
    EXPECT_EQ(FP_ABORT_FRAME, flightPlanNavGetAbortReason());
}

TEST_F(FlightPlanNavTailsitterTest, DirectRescueHoldsStationOnlyUntilAligned)
{
    g_hover = true;
    craftAt(0, 220, 55);
    startRescue();
    ASSERT_EQ(0, flightPlanNavGetCurrentIndex());
    EXPECT_EQ(NAV_TRACK_LINE, g_nav.track);
    expectTail(true, 0, 220, 55);
    hoverTarget_t goal{};
    ASSERT_TRUE(tailsitterPlanTarget(&goal));
    EXPECT_TRUE(goal.holdXY);
    attitude.values.yaw = 1490;
    tick();
    EXPECT_FALSE(tailsitterPlanTransition());
    attitude.values.yaw = 1510;
    tick();
    EXPECT_TRUE(tailsitterPlanTransition());
    float bearing;
    EXPECT_FALSE(flightPlanNavRescueBearing(&bearing));
}

TEST_F(FlightPlanNavTailsitterTest, AlignedAcrossNorthNeedsNoYawWait)
{
    g_hover = true;
    craftAt(-4, -220, 55);
    attitude.values.yaw = 3590;
    startRescue();
    EXPECT_TRUE(tailsitterPlanTransition());
}

TEST_F(FlightPlanNavTailsitterTest, FrozenHeadingCannotRestartTheYawTimeout)
{
    g_hover = true;
    craftAt(0, 220, 55);
    startRescue();
    tick(6);
    positionNavClearTarget();
    tick();
    tick(3.89f);
    EXPECT_FALSE(tailsitterPlanTransition());
    tick(0.02f);
    EXPECT_TRUE(tailsitterPlanTransition());
}

TEST_F(FlightPlanNavTailsitterTest, LosingHeadingDuringTurnReleasesOnlyYaw)
{
    g_hover = true;
    craftAt(0, 220, 55);
    startRescue();
    ASSERT_FALSE(tailsitterPlanTransition());
    g_headingValid = false;
    g_overflow = true;
    tick();
    EXPECT_FALSE(tailsitterPlanTransition());
    g_overflow = false;
    g_fresh = false;
    tick();
    EXPECT_FALSE(tailsitterPlanTransition());
    g_fresh = true;
    craftAt(0, 220, 5);
    tick();
    EXPECT_FALSE(tailsitterPlanTransition());
    craftAt(0, 220, 55);
    tick();
    EXPECT_TRUE(tailsitterPlanTransition());
    EXPECT_FALSE(g_acquiring);
}

TEST_F(FlightPlanNavTailsitterTest, AShortClimbLeavesTheRemainingTurnForTheTop)
{
    g_hover = true;
    craftAt(0, 220, 44);
    startRescue();
    float bearing;
    ASSERT_TRUE(flightPlanNavRescueBearing(&bearing));
    attitude.values.yaw = 900;
    craftAt(0, 220, 50);
    runTicks(8);
    ASSERT_EQ(1, flightPlanNavGetCurrentIndex());
    expectTail(true, 0, 220, 50);
    EXPECT_TRUE(flightPlanNavRescueBearing(&bearing));
    g_headingValid = false;
    tick();
    EXPECT_TRUE(tailsitterPlanTransition());
    EXPECT_FALSE(flightPlanNavRescueBearing(&bearing));
}

TEST_F(FlightPlanNavTailsitterTest, MissionReturnAtHeightDoesNotWaitForRescueYaw)
{
    g_hover = true;
    craftAt(0, 220, 55);
    stateFlags = GPS_FIX | GPS_FIX_HOME;
    addWaypoint(0, 0, WAYPOINT_TYPE_RTL);
    flightPlanNavEngage();
    EXPECT_TRUE(tailsitterPlanTransition());
    float bearing;
    EXPECT_FALSE(flightPlanNavRescueBearing(&bearing));
}

TEST_F(FlightPlanNavTailsitterTest, RescueDepartureChecksTheSideThatWillFlyForward)
{
    g_hover = true;
    craftAt(0, 220, 55);
    attitude.values.yaw = 1800;
    pilotOffset = 900;
    startRescue();
    ASSERT_TRUE(tailsitterPlanFacingHome());
    EXPECT_TRUE(flightPlanNavRescueTurnNeeded(0));
    attitude.values.yaw = 900;
    EXPECT_FALSE(flightPlanNavRescueTurnNeeded(0));
    tick();
    EXPECT_TRUE(tailsitterPlanTransition());
}

TEST_F(FlightPlanNavTailsitterTest, RescueClimbTracksTheLiveBearingAndCanDepartAligned)
{
    float bearing;
    g_hover = true;
    craftAt(0, 220, 20);
    startRescue();
    ASSERT_TRUE(flightPlanNavRescueBearing(&bearing));
    EXPECT_NEAR(180, fabsf(bearing), 0.1f);
    craftAt(220, 0, 25);
    ASSERT_TRUE(flightPlanNavRescueBearing(&bearing));
    EXPECT_NEAR(-90, bearing, 0.1f);
    craftAt(0, 1, 25);
    EXPECT_FALSE(flightPlanNavRescueBearing(&bearing));
    craftAt(0, 220, 50);
    stateFlags = GPS_FIX_HOME;
    EXPECT_FALSE(flightPlanNavRescueBearing(&bearing));
    stateFlags |= GPS_FIX;
    attitude.values.yaw = 1800;
    runTicks(8);
    ASSERT_TRUE(tailsitterPlanTransition());
    EXPECT_FALSE(flightPlanNavRescueBearing(&bearing));
}

TEST_F(FlightPlanNavTailsitterTest, CancellingRescueReleasesTheClimbBearing)
{
    float bearing;
    g_hover = true;
    craftAt(0, 220, 20);
    startRescue();
    ASSERT_TRUE(flightPlanNavRescueBearing(&bearing));
    flightPlanNavDisengage();
    EXPECT_FALSE(flightPlanNavRescueBearing(&bearing));
}

TEST_F(FlightPlanNavTailsitterTest, RescueAtHeightCanLeaveHoverWithoutHeading)
{
    g_hover = true;
    g_headingValid = false;
    craftAt(0, 460, 50);
    startRescue();
    float bearing;
    EXPECT_FALSE(flightPlanNavRescueBearing(&bearing));
    expectTail(false, 0, 460, 50);
    ASSERT_TRUE(tailsitterPlanTransition());
    tick();
    EXPECT_TRUE(tailsitterPlanTransition());
    EXPECT_FALSE(g_acquiring);
    g_hover = false;
    setVelocity(0, -15);
    tick();
    expectWing();
    EXPECT_EQ(NAV_TRACK_LINE, g_nav.track);
}

TEST_F(FlightPlanNavTailsitterTest, RescueLosingHeadingAtClimbHeightAdvancesToWing)
{
    g_hover = true;
    craftAt(0, 460, 20);
    startRescue();
    expectTail(true, 0, 460, 50);
    g_headingValid = false;
    flyRescueTo(0, 460, 50);
    EXPECT_EQ(1, flightPlanNavGetCurrentIndex());
    expectTail(false, 0, 460, 50);
    EXPECT_FALSE(g_acquiring);
}

TEST_F(FlightPlanNavTailsitterTest, BlindClimbRequiresFullHeightAndFreshAttitude)
{
    g_hover = true;
    g_headingValid = false;
    craftAt(0, 460, 20);
    startRescue();
    flyRescueTo(0, 460, 49.99f);
    ASSERT_TRUE(g_acquiring);
    g_fresh = false;
    flyRescueTo(0, 460, 50);
    EXPECT_EQ(0, flightPlanNavGetCurrentIndex());
    g_fresh = true;
    g_overflow = true;
    tick();
    EXPECT_EQ(0, flightPlanNavGetCurrentIndex());
    g_overflow = false;
    tick();
    EXPECT_FALSE(g_acquiring);
    expectTail(false, 0, 460, 50);
}

TEST_F(FlightPlanNavTailsitterTest, RecoveryTimeoutAtClimbHeightStillLandsLocally)
{
    g_hover = true;
    g_headingValid = false;
    craftAt(0, 460, 20);
    startRescue();
    flyRescueTo(0, 460, 49.99f);
    runTicks(79);
    ASSERT_TRUE(g_acquiring);
    flyRescueTo(0, 460, 50);
    ASSERT_TRUE(g_emergency);
    float bearing;
    EXPECT_FALSE(flightPlanNavRescueBearing(&bearing));
    g_headingValid = true;
    flyRescueTo(0, 460, 51);
    EXPECT_TRUE(flightPlanNavIsLanding());
    EXPECT_FALSE(tailsitterPlanTransition());
}

TEST_F(FlightPlanNavTailsitterTest, BlindConventionalReturnStillClimbsToClearanceNearHome)
{
    tailsitterConfigMutable()->gpsRescueVtolLand = false;
    g_hover = true;
    g_headingValid = false;
    craftAt(0, 20, 3);
    startRescue();
    flyRescueTo(0, 20, 9);
    expectTail(true, 0, 20, 10);
    flyRescueTo(0, 20, 10);
    expectTail(false, 0, 20, 10);
}

TEST_F(FlightPlanNavTailsitterTest, RecoveryDriftLimitStillAppliesAtClimbHeight)
{
    g_hover = true;
    g_headingValid = false;
    craftAt(0, 460, 20);
    startRescue();
    tick();
    ASSERT_TRUE(g_acquiring);
    flyRescueTo(30, 460, 50);
    EXPECT_TRUE(g_emergency);
    EXPECT_FALSE(tailsitterPlanTransition());
}

TEST_F(FlightPlanNavTailsitterTest, MissionReturnDoesNotInheritBlindRescueDeparture)
{
    g_hover = true;
    craftAt(0, 460, 20);
    stateFlags = GPS_FIX | GPS_FIX_HOME;
    addWaypoint(0, 0, WAYPOINT_TYPE_RTL);
    flightPlanNavEngage();
    float bearing;
    EXPECT_FALSE(flightPlanNavRescueBearing(&bearing));
    ASSERT_FALSE(flightPlanNavIsRescuePlanActive());
    expectTail(true, 0, 460, 50);
    g_headingValid = false;
    flyRescueTo(0, 460, 50);
    EXPECT_TRUE(g_acquiring);
    EXPECT_FALSE(tailsitterPlanTransition());
}

TEST_F(FlightPlanNavTailsitterTest, NearbyRescueClimbsThenBoundsHeadingRecoveryAndLandsLocally)
{
    g_hover = true;
    g_headingValid = false;
    craftAt(0, 20, 5);
    startRescue();
    float bearing;
    EXPECT_FALSE(flightPlanNavRescueBearing(&bearing));
    expectTail(true, 0, 20, 10);
    tick();
    EXPECT_FALSE(g_acquiring);
    craftAt(0, 20, 20);
    tick();
    ASSERT_TRUE(g_acquiring);
    EXPECT_FALSE(flightPlanNavMayReplacePlan());
    runTicks(79);
    EXPECT_TRUE(g_acquiring);
    tick();
    EXPECT_FALSE(g_acquiring);
    EXPECT_TRUE(g_emergency);
    EXPECT_TRUE(flightPlanNavIsLanding());
    expectTail(true, 0, 20, 20);
    EXPECT_EQ(0, g_disarmCalls);
}

TEST_F(FlightPlanNavTailsitterTest, ReceiverLossReplacesMissionAndBoundsDistantRescueWithoutHeading)
{
    g_hover = true;
    craftAt(0, 460, 10);
    addWaypoint(30, 460, WAYPOINT_TYPE_HOLD);
    flightPlanNavEngage();
    g_headingValid = false;
    stateFlags = GPS_FIX | GPS_FIX_HOME;
    ASSERT_TRUE(flightPlanNavStageRescuePlan());
    expectTail(true, 0, 460, 50);
    craftAt(0, 460, 25);
    tick();
    ASSERT_TRUE(g_acquiring);
    runTicks(80);
    EXPECT_FALSE(g_acquiring);
    EXPECT_TRUE(g_emergency);
    EXPECT_TRUE(flightPlanNavIsLanding());
    expectTail(true, 0, 460, 25);
    EXPECT_EQ(0, g_landingStarts);
}

TEST_F(FlightPlanNavTailsitterTest, DistantRescueReanchorsAfterAcquiringHeadingAndDeparts)
{
    g_hover = true;
    g_headingValid = false;
    craftAt(0, 460, 10);
    startRescue();
    craftAt(0, 460, 25);
    tick();
    ASSERT_TRUE(g_acquiring);
    craftAt(15, 460, 50);
    g_headingValid = true;
    tick();
    EXPECT_FALSE(g_acquiring);
    expectTail(true, 15, 460, 50);
    runTicks(8);
    ASSERT_TRUE(tailsitterPlanFacingHome());
    EXPECT_FALSE(tailsitterPlanTransition());
    attitude.values.yaw = 1800;
    tick();
    expectTail(false, 15, 460, 50);
}

TEST_F(FlightPlanNavTailsitterTest, ColdVerticalTakeoffAcquiresHeadingAfterClimbAndBeforeCruise)
{
    g_hover = true;
    g_headingValid = false;
    craftAt(0, 0, 0);
    addWaypoint(0, 0, WAYPOINT_TYPE_VTOL_TAKEOFF, 0, WAYPOINT_PATTERN_NONE, WAYPOINT_YAW_DEFAULT, 12);
    addWaypoint(0, 0, WAYPOINT_TYPE_TRANSITION_TO_CRUISE);
    flightPlanNavEngage();
    tick();
    EXPECT_EQ(FP_NAV_TARGETING, flightPlanNavGetState());
    EXPECT_FALSE(g_acquiring);
    craftAt(0, 0, 12);
    tick();
    EXPECT_TRUE(g_acquiring);
    g_headingValid = true;
    runTicks(9);
    EXPECT_FALSE(g_acquiring);
    expectTail(false, 0, 0, 12);
}

TEST_F(FlightPlanNavTailsitterTest, FailedTakeoffHeadingAcquisitionAbortsInHover)
{
    g_hover = true;
    g_headingValid = false;
    craftAt(0, 0, 0);
    addWaypoint(0, 0, WAYPOINT_TYPE_TAKEOFF, 0, WAYPOINT_PATTERN_NONE, WAYPOINT_YAW_DEFAULT, 12);
    addWaypoint(0, 0, WAYPOINT_TYPE_TRANSITION_TO_CRUISE);
    flightPlanNavEngage();
    craftAt(0, 0, 12);
    tick();
    ASSERT_TRUE(g_acquiring);
    runTicks(80);
    EXPECT_FALSE(g_acquiring);
    EXPECT_EQ(FP_ABORT_HEADING, flightPlanNavGetAbortReason());
    expectTail(true, 0, 0, 12);
    EXPECT_EQ(0, g_disarmCalls);
}

TEST_F(FlightPlanNavTailsitterTest, OrdinaryHoverMissionCannotResumeUnderWingGuidance)
{
    g_hover = true;
    craftAt(0, 0, 40);
    addWaypoint(0, 60, WAYPOINT_TYPE_HOLD);
    flightPlanNavEngage();
    expectTail(true, 0, 60, 40);
    flightPlanNavDisengage();
    g_hover = false;
    flightPlanNavEngage();
    EXPECT_EQ(FP_ABORT_FRAME, flightPlanNavGetAbortReason());
    EXPECT_EQ(FP_NAV_ABORTED, flightPlanNavGetState());
}

TEST_F(FlightPlanNavTailsitterTest, DistantRescueBoundsDriftAndContinuesLocalDescentThroughPositionLoss)
{
    g_hover = true;
    g_headingValid = false;
    craftAt(0, 460, 10);
    startRescue();
    craftAt(0, 460, 25);
    tick();
    ASSERT_TRUE(g_acquiring);
    craftAt(30, 460, 25);
    tick();
    ASSERT_TRUE(g_emergency);
    EXPECT_FALSE(g_acquiring);
    g_validXY = g_estimate.isValidXY = false;
    runTicks(10);
    expectTail(true, 30, 460, 24.5f);
    EXPECT_EQ(0, g_disarmCalls);
    g_contact = true;
    tick();
    EXPECT_EQ(1, g_disarmCalls);
}

TEST_F(FlightPlanNavTailsitterTest, TimedHoldCountsApproachAndDriftButPausesForPositionLoss)
{
    g_hover = true;
    craftAt(0, 0, 40);
    addWaypoint(0, 15, WAYPOINT_TYPE_HOLD, 20);
    addWaypoint(0, 0, WAYPOINT_TYPE_HOLD);
    flightPlanNavEngage();
    setVelocity(0, .35f);
    flyTo(0, 13.6f);
    ASSERT_EQ(FP_NAV_HOLDING, flightPlanNavGetState());
    g_estimate.isValidXY = g_validXY = false;
    runTicks(25);
    EXPECT_EQ(0, flightPlanNavGetCurrentIndex());
    g_estimate.isValidXY = g_validXY = true;
    craftAt(0, 18, 40);
    runTicks(19);
    EXPECT_EQ(0, flightPlanNavGetCurrentIndex());
    expectTail(true, 0, 15, 40);
    tick();
    EXPECT_EQ(1, flightPlanNavGetCurrentIndex());
}

TEST_F(FlightPlanNavTailsitterTest, TakeoffDwellStartsOnArrivalWhileClimbing)
{
    g_hover = true;
    craftAt(0, 0, 0);
    addWaypoint(0, 0, WAYPOINT_TYPE_VTOL_TAKEOFF, 10, WAYPOINT_PATTERN_NONE, WAYPOINT_YAW_DEFAULT, 12);
    addWaypoint(0, 30, WAYPOINT_TYPE_FLYOVER);
    flightPlanNavEngage();
    g_estimate.velocity.z = 100;
    flyTo(0, 0, 12);
    ASSERT_EQ(FP_NAV_HOLDING, flightPlanNavGetState());
    runTicks(9);
    EXPECT_EQ(0, flightPlanNavGetCurrentIndex());
    tick();
    EXPECT_EQ(1, flightPlanNavGetCurrentIndex());
}

TEST_F(FlightPlanNavTailsitterTest, HoverFlyoverUsesHorizontalGateAndBoundedOverrun)
{
    g_hover = true;
    autopilotConfigMutable()->waypointArrivalRadius = 300;
    craftAt(0, 0, 40);
    addWaypoint(0, 20, WAYPOINT_TYPE_FLYOVER);
    addWaypoint(0, 40, WAYPOINT_TYPE_FLYOVER);
    addWaypoint(0, 60, WAYPOINT_TYPE_FLYOVER);
    flightPlanNavEngage();
    flyTo(0, 16, 37);
    EXPECT_EQ(0, flightPlanNavGetCurrentIndex());
    flyTo(0, 18, 37);
    ASSERT_EQ(1, flightPlanNavGetCurrentIndex());
    flyTo(9, 41, 37);
    EXPECT_EQ(1, flightPlanNavGetCurrentIndex());
    flyTo(6, 42, 37);
    EXPECT_EQ(2, flightPlanNavGetCurrentIndex());
    flyTo(0, 60, 37);
    EXPECT_EQ(FP_NAV_TARGETING, flightPlanNavGetState());
}

TEST_F(FlightPlanNavTailsitterTest, ColdTakeoffRecoversAtClearanceWhileClimbingAndKeepsTheLaunchPoint)
{
    g_hover = true;
    g_headingValid = false;
    craftAt(4, 6, 0);
    addWaypoint(0, 0, WAYPOINT_TYPE_VTOL_TAKEOFF, 0, WAYPOINT_PATTERN_NONE, WAYPOINT_YAW_DEFAULT, 25);
    addWaypoint(0, 0, WAYPOINT_TYPE_TRANSITION_TO_CRUISE);
    flightPlanNavEngage();
    g_estimate.velocity.v[ENU_U] = 300;
    setVelocity(0, -0.6f);
    flyTo(4, 4, 9.8f);
    EXPECT_FALSE(g_acquiring);
    flyTo(4, 4, 10.1f);
    EXPECT_TRUE(g_acquiring);
    expectTail(true, 4, 6, 25);
    g_headingValid = true;
    flyTo(9, 3, 18);
    EXPECT_FALSE(g_acquiring);
    expectTail(true, 4, 6, 25);
    g_estimate.velocity.v[ENU_U] = 0;
    setVelocity(0, 0);
    craftAt(9, 3, 25);
    runTicks(10);
    EXPECT_EQ(0, flightPlanNavGetCurrentIndex());
    craftAt(4, 6, 25);
    runTicks(8);
    expectTail(false, 4, 6, 25);
}

TEST_F(FlightPlanNavTailsitterTest, CruiseSelectionSurvivesAReversalWithTheHoverSwitchOn)
{
    g_hover = g_hoverSwitch = true;
    craftAt(0, 0, 40);
    addWaypoint(0, 0, WAYPOINT_TYPE_TRANSITION_TO_CRUISE);
    addWaypoint(0, 350, WAYPOINT_TYPE_FLYOVER);
    addWaypoint(0, 0, WAYPOINT_TYPE_FLYOVER);
    addWaypoint(0, 0, WAYPOINT_TYPE_TRANSITION_TO_HOVER);
    addWaypoint(0, 0, WAYPOINT_TYPE_VTOL_LAND, 0, WAYPOINT_PATTERN_NONE, WAYPOINT_YAW_DEFAULT, 0);
    flightPlanNavEngage();
    g_hover = false;
    tick();
    expectWing();

    // The wing leg owns navigation. No active upright controller command,
    // and the switch remains where it was at vertical takeoff.
    g_cruiseInactive = true;
    setVelocity(0, 35);
    flyTo(0, 350);
    ASSERT_EQ(2, flightPlanNavGetCurrentIndex());
    expectWing();
    EXPECT_EQ(NAV_TRACK_LINE, g_nav.track);
    EXPECT_NEAR(0, targetNorthM(), 0.05f);
    setVelocity(0, -35);
    flyTo(0, 175);
    expectWing();
    flyTo(0, 0);
    ASSERT_EQ(3, flightPlanNavGetCurrentIndex());
    EXPECT_TRUE(tailsitterPlanTransition());
    expectTail(true, 0, 0, 40);
}

TEST_F(FlightPlanNavTailsitterTest, HoverOrbitUsesConfiguredSpeedAndGuidedRadius)
{
    g_hover = true;
    autopilotConfigMutable()->maxVelocity = 200;
    autopilotConfigMutable()->waypointHoldRadius = 1000;
    EXPECT_EQ(314, flightPlanNavHoverOrbitPeriodDs(0));
    EXPECT_EQ(314, flightPlanNavHoverOrbitPeriodDs(400));
    EXPECT_EQ(628, flightPlanNavHoverOrbitPeriodDs(100));
    EXPECT_EQ(471, flightPlanNavGuidedOrbitPeriodDs(0, -15.0f));
    g_hover = false;
    EXPECT_EQ(flightPlanNavOrbitPeriodDs(0), flightPlanNavGuidedOrbitPeriodDs(0, -15.0f));
}

TEST_F(FlightPlanNavTailsitterTest, GroundStartCanValidateTheSelectedHoverFrameBeforeArming)
{
    armingFlags = 0;
    g_cruiseInactive = true;
    addWaypoint(0, 0, WAYPOINT_TYPE_VTOL_TAKEOFF);
    addWaypoint(0, 0, WAYPOINT_TYPE_TRANSITION_TO_CRUISE);
    int32_t altitude = -1;
    EXPECT_FALSE(flightPlanNavMissionTakeoffAltitude(0, &altitude));
    g_hoverSwitch = true;
    EXPECT_TRUE(flightPlanNavMissionTakeoffAltitude(0, &altitude));
    EXPECT_EQ(14000, altitude);
}

TEST_F(FlightPlanNavTailsitterTest, ArmedSwitchAloneCannotAuthorizeSkippingAHoverTransition)
{
    g_hoverSwitch = g_cruiseInactive = true;
    addWaypoint(0, 0, WAYPOINT_TYPE_TRANSITION_TO_HOVER);
    addWaypoint(0, 25, WAYPOINT_TYPE_HOLD);
    EXPECT_FALSE(flightPlanNavSetCurrentIndex(1));
    g_hover = true;
    EXPECT_TRUE(flightPlanNavSetCurrentIndex(1));
}

TEST_F(FlightPlanNavTailsitterTest, RescueCompletesTheRotationBeforeFlyingTheWingRoute)
{
    g_cruiseInactive = true;
    craftAt(0, 460, 50);
    startRescue();
    expectTail(false, 0, 460, 50);
    runTicks(3);
    expectTail(false, 0, 460, 50);
    g_cruiseInactive = false;
    setVelocity(0, -15);
    tick();
    expectWing();
    EXPECT_EQ(NAV_TRACK_LINE, g_nav.track);
}

TEST_F(FlightPlanNavTailsitterTest, RejectedMissionRetainsThePilotsRotation)
{
    g_cruiseInactive = true;
    g_hoverSwitch = true;
    craftAt(0, 50, 30);
    addWaypoint(0, 0, WAYPOINT_TYPE_HOLD);
    flightPlanNavEngage();
    EXPECT_EQ(FP_ABORT_FRAME, flightPlanNavGetAbortReason());
    expectTail(true, 0, 50, 30);
    g_hover = true;
    craftAt(0, 45, 32);
    expectTail(true, 0, 45, 32);
}

TEST_F(FlightPlanNavTailsitterTest, RescueMayRegainHeadingBeforeLandingDispatch)
{
    craftAt(0, 460, 50);
    g_headingValid = false;
    startRescue();
    g_headingValid = true;
    setVelocity(0, -15);
    flyRescueTo(0, 0, 50);
    expectTail(true, 0, 0, 50);
}

TEST_F(FlightPlanNavTailsitterTest, FailedResumeDoesNotReplaceTheSavedFrameAtIndexZero)
{
    craftAt(0, 0, 40);
    addWaypoint(0, 60, WAYPOINT_TYPE_HOLD);
    flightPlanNavEngage();
    expectWing();
    flightPlanNavDisengage();
    g_hover = true;
    for (int i = 0; i < 2; i++) {
        flightPlanNavEngage();
        EXPECT_EQ(FP_ABORT_FRAME, flightPlanNavGetAbortReason());
        flightPlanNavDisengage();
    }
    g_hover = false;
    flightPlanNavEngage();
    expectWing();
    EXPECT_EQ(FP_ABORT_NONE, flightPlanNavGetAbortReason());
}

TEST_F(FlightPlanNavTailsitterTest, HoverLandingWaitsForDelayAndDurationBeforeDescending)
{
    g_hover = true;
    craftAt(0, 0, 40);
    addModifier(WAYPOINT_TYPE_DELAY, 30);
    addWaypoint(0, 0, WAYPOINT_TYPE_VTOL_LAND, 10, WAYPOINT_PATTERN_NONE, WAYPOINT_YAW_DEFAULT, 0);
    flightPlanNavEngage();
    runTicks(8);
    ASSERT_EQ(FP_NAV_HOLDING, flightPlanNavGetState());
    runTicks(30);
    EXPECT_FALSE(tailsitterPlanLanding());
    runTicks(3);
    EXPECT_TRUE(tailsitterPlanLanding());
    EXPECT_EQ(0, g_landingStarts);
}
