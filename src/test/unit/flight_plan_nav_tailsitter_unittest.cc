// Run the ordinary wing executor fixture against a build with the tailsitter leg planner.
#include "flight_plan_nav_wing_unittest.cc"

extern "C" {
#include "flight/tailsitter.h"
#include "flight/tailsitter_plan.h"
#include "pg/tailsitter.h"

tailsitterConfig_t tailsitterConfig_System;
static bool g_hover;
static bool g_fixedWing;
static bool g_navFailed;
static bool g_contact;
static unsigned g_contactChecks;

bool isFixedWing(void) { return g_fixedWing; }
bool tailsitterInHover(void) { return g_hover; }
bool tailsitterInCruise(void) { return !g_hover; }
bool tailsitterNavFailed(void) { return g_navFailed; }
bool positionEstimatorIsHeadingRequired(void) { return true; }
float getAltitudeDerivativeControl(void) { return g_estimate.velocity.v[ENU_U]; }
void landingWingTouchdownReset(landingWingTouchdown_t *state) { *state = {}; }
bool landingWingTouchdownUpdate(landingWingTouchdown_t *, timeUs_t, float heightM, float sinkDemandCmS)
{
    g_contactChecks++;
    return g_contact && fabsf(heightM) < 1.0f && getAltitudeDerivativeControl() == 0.0f && sinkDemandCmS > 0.0f;
}
}

class FlightPlanNavTailsitterTest : public FlightPlanNavWingTest {
protected:
    void SetUp() override
    {
        FlightPlanNavWingTest::SetUp();
        tailsitterConfigMutable()->enabled = true;
        tailsitterConfigMutable()->rthVertical = true;
        g_headingValid = true;
        g_estimate.isValidZ = g_estimate.isValidXY = true;
        g_fixedWing = true;
        g_hover = g_contact = g_navFailed = false;
        g_contactChecks = 0;
        setVelocity(0, 0);
    }

    void TearDown() override
    {
        // The ordinary wing fixtures also run in this binary.
        tailsitterConfigMutable()->enabled = false;
        tailsitterConfigMutable()->rthVertical = false;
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
        bool requested;
        vector2_t pos;
        float alt, climb;
        ASSERT_TRUE(tailsitterPlanTarget(&requested, &pos, &alt, &climb));
        EXPECT_EQ(hover, requested);
        EXPECT_NEAR(east, pos.v[ENU_E], 0.05f);
        EXPECT_NEAR(north, pos.v[ENU_N], 0.05f);
        EXPECT_NEAR(altitude, alt, 0.05f);
    }

    static void expectWing()
    {
        bool requested;
        vector2_t pos;
        float alt, climb;
        EXPECT_FALSE(tailsitterPlanTarget(&requested, &pos, &alt, &climb));
    }
};

TEST_F(FlightPlanNavTailsitterTest, VerticalTakeoffCruiseLegHoverHoldAndVerticalLanding)
{
    craftAt(40, -30, 0);
    addWaypoint(0, 0, WAYPOINT_TYPE_VTOL_TAKEOFF, 0, WAYPOINT_PATTERN_NONE, WAYPOINT_YAW_DEFAULT, 12);
    addWaypoint(0, 0, WAYPOINT_TYPE_TO_CRUISE);
    addWaypoint(100, 200, WAYPOINT_TYPE_FLYOVER, 0, WAYPOINT_PATTERN_NONE, WAYPOINT_YAW_DEFAULT, 12);
    addWaypoint(0, 0, WAYPOINT_TYPE_TO_HOVER);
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
    runTicks(8);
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

TEST_F(FlightPlanNavTailsitterTest, RescueWithoutVerticalOptInUsesTheWingLanding)
{
    tailsitterConfigMutable()->rthVertical = false;
    craftAt(0, 20, 15);
    startRescue();
    expectWing();
    tick();
    EXPECT_EQ(FP_NAV_LANDING, flightPlanNavGetState());
    EXPECT_EQ(1, g_landingStarts);
    EXPECT_EQ(0, g_disarmCalls);
}

TEST_F(FlightPlanNavTailsitterTest, RescueWithVerticalOptInUsesHomeAndPausesDescentWhenHeadingOrFixIsLost)
{
    craftAt(0, 20, 15);
    startRescue();
    expectTail(true, 0, 0, 15);
    g_hover = true;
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
    bool requested;
    vector2_t position;
    float height, climb;
    ASSERT_TRUE(tailsitterPlanTarget(&requested, &position, &height, &climb));
    EXPECT_LT(height, 13.0f);
    EXPECT_GT(height, 12.7f);
    EXPECT_EQ(0, g_landingStarts);
}

TEST_F(FlightPlanNavTailsitterTest, RescueWithSameVerticalOptInAndUntrustedHeadingUsesTheWingLanding)
{
    g_headingValid = false;
    craftAt(0, 20, 15);
    startRescue();
    expectWing();
    tick();
    EXPECT_EQ(FP_NAV_LANDING, flightPlanNavGetState());
    EXPECT_EQ(1, g_landingStarts);
    EXPECT_EQ(0, g_disarmCalls);
}

TEST_F(FlightPlanNavTailsitterTest, DistantRescueClimbsInHoverFliesHomeInCruiseAndThenRequestsVerticalLanding)
{
    g_hover = true;
    craftAt(0, 460, 10);
    startRescue();
    expectTail(true, 0, 460, 50);
    craftAt(0, 460, 50);
    runTicks(8);
    ASSERT_EQ(1, flightPlanNavGetCurrentIndex());
    expectTail(false, 0, 460, 50);
    g_hover = false;
    setVelocity(0, -15);
    tick();
    expectWing();
    EXPECT_EQ(NAV_TRACK_LINE, g_nav.track);
    flyRescueTo(0, 0, 50);
    ASSERT_EQ(2, flightPlanNavGetCurrentIndex());
    expectTail(true, 0, 0, 50);
    setVelocity(0, 0);
    g_hover = true;
    runTicks(8);
    EXPECT_TRUE(flightPlanNavIsLanding());
    EXPECT_TRUE(flightPlanNavIsRescuePlanActive());
    EXPECT_EQ(0, g_landingStarts);
}

TEST_F(FlightPlanNavTailsitterTest, CapturingHoverHighAbovePadKeepsFlyawayProgressContinuous)
{
    craftAt(0, 0, 450);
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
    tailsitterConfigMutable()->enabled = false;
    craftAt(0, 0, 20);
    addWaypoint(100, 200, WAYPOINT_TYPE_FLYOVER);
    addWaypoint(0, 0, WAYPOINT_TYPE_TO_HOVER);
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
    addWaypoint(0, 0, WAYPOINT_TYPE_TO_HOVER);
    flightPlanNavEngage();
    waypoint_t hold{};
    hold.type = WAYPOINT_TYPE_HOLD;
    hold.altitude = 14000;
    ASSERT_TRUE(flightPlanNavSetGuidedPlan(&hold, 1, 0));
    const auto calls = g_setTargetCalls;

    tailsitterConfigMutable()->enabled = false;
    int32_t altitude = -1;
    EXPECT_FALSE(flightPlanNavMissionTakeoffAltitude(0, &altitude));
    EXPECT_EQ(-1, altitude);
    EXPECT_FALSE(flightPlanNavSetCurrentIndex(1));
    EXPECT_FALSE(flightPlanNavResumeMission());
    EXPECT_FALSE(flightPlanNavStartMission(0));
    flightPlanNavLeaveGuided();
    EXPECT_TRUE(flightPlanNavIsGuided());
    EXPECT_EQ(calls, g_setTargetCalls);
    EXPECT_EQ(0, flightPlanNavGetMissionIndex());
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
    addWaypoint(0, 0, WAYPOINT_TYPE_TO_CRUISE);
    addWaypoint(0, 0, WAYPOINT_TYPE_VTOL_TAKEOFF);
    int32_t altitude = -1;
    EXPECT_FALSE(flightPlanNavMissionTakeoffAltitude(0, &altitude));
    EXPECT_TRUE(flightPlanNavMissionTakeoffAltitude(2, &altitude));
    EXPECT_EQ(14000, altitude);
}

TEST_F(FlightPlanNavTailsitterTest, RescueRechecksHeadingAtLandingDispatch)
{
    craftAt(0, 460, 50);
    startRescue();
    setVelocity(0, -15);
    g_headingValid = false;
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
    addWaypoint(0, 0, WAYPOINT_TYPE_TO_CRUISE);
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
