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
#include <stdint.h>
#include <string.h>
#include <math.h>

extern "C" {
    #include "platform.h"

    #include "build/debug.h"

    #include "common/axis.h"
    #include "common/bitarray.h"
    #include "common/maths.h"
    #include "common/vector.h"

    #include "pg/pg.h"
    #include "pg/pg_ids.h"
    #include "pg/rx.h"
    #include "pg/autopilot.h"

    #include "fc/controlrate_profile.h"
    #include "fc/rc.h"
    #include "fc/rc_controls.h"
    #include "fc/rc_modes.h"
    #include "fc/runtime_config.h"

    #include "config/config.h"

    #include "fc/core.h"
    #include "flight/failsafe.h"
    #include "flight/imu.h"
    #include "sensors/acceleration.h"
    #include "flight/pid.h"
    #include "flight/tailsitter.h"
    #include "flight/tailsitter_heading.h"
    #include "pg/tailsitter.h"

    #include "sensors/gyro.h"

    #include "rx/rx.h"

    #include "sensors/battery.h"

    PG_REGISTER(rxConfig_t, rxConfig, PG_RX_CONFIG, 0);
    PG_REGISTER(systemConfig_t, systemConfig, PG_SYSTEM_CONFIG, 2);
    PG_REGISTER(rcControlsConfig_t, rcControlsConfig, PG_RC_CONTROLS_CONFIG, 0);
    PG_REGISTER(flight3DConfig_t, flight3DConfig, PG_MOTOR_3D_CONFIG, 0);
    PG_REGISTER(autopilotConfig_t, autopilotConfig, PG_AUTOPILOT, 0);

    uint16_t flightModeFlags = 0;
    int16_t debug[DEBUG16_VALUE_COUNT];
    uint8_t debugMode;
    float rcCommand[4];
    PG_REGISTER(failsafeConfig_t, failsafeConfig, PG_FAILSAFE_CONFIG, 0);
    extern bool rxSignalReceived;
    extern uint8_t rxChannelCount;
    extern float rcRaw[MAX_SUPPORTED_RC_CHANNEL_COUNT];
    void detectAndApplySignalLossBehaviour(void);
    bool taskUpdateRxMainInProgress(void) { return false; }
    static timeMs_t rxTime;
    timeMs_t millis(void) { return rxTime; }
    void failsafeOnValidDataReceived(void) { }
    void failsafeOnValidDataFailed(void) { }
    bool failsafeGcsLossActive(void) { return false; }
    uint8_t armingFlags;
    static bool stageTwo;
    static bool launchLatched;
    static bool launchTerminal;
    bool launchWingLatched(void) { return launchLatched; }
    bool launchWingIsTerminal(void) { return launchTerminal; }
    float autopilotAngle[RP_AXIS_COUNT];
    float launchWingHandoverFactor(void) { return 0.0f; }
    gyro_t gyro;
    acc_t acc;
    accelerometerConfig_t accelerometerConfig_System;
    matrix33_t rMat;
    attitudeEulerAngles_t attitude;
    pidProfile_t *currentPidProfile;

    bool gyroOverflowDetected(void) { return false; }
    bool accIsCalibrationComplete(void) { return true; }
    bool sensors(uint32_t mask) { return mask == SENSOR_ACC; }
    bool imuAttitudeIsFresh(timeUs_t) { return true; }
    bool imuIsHeadingValid(void) { return false; }
    failsafePhase_e failsafePhase(void) {
        return stageTwo && FLIGHT_MODE(AUTOPILOT_MODE) ? FAILSAFE_AUTOPILOT : FAILSAFE_IDLE;
    }
    bool isLaunchControlActive(void) { return false; }
    bool wasThrottleRaised(void) { return false; }
    bool autopilotIsLanding(void) { return false; }
    bool isBelowLandingAltitude(void) { return false; }
    float getMotorMixRange(void) { return 0; }
    float mixerGetRcThrottle(void) { return .5f; }
    uint8_t calculateThrottlePercentAbs(void) { return 50; }
    void disarm(flightLogDisarmReason_e) { }
    void setArmingDisabled(armingDisableFlags_e) { }
    void systemBeep(bool) { }

    bool failsafeIsActive(void) { return stageTwo; }
    bool featureIsEnabled(const uint32_t) { return false; }
    uint32_t micros(void) { return rxTime * 1000; }
    bool isFixedWing(void) { return true; }
    float getSterm(int axis, const pidProfile_t *profile, float setpoint);
    bool autopilotYawControlActive(void) { return false; }
    float autopilotGetYawRate(void) { return 0.0f; }
    void imuQuaternionHeadfreeTransformVectorEarthToBody(vector3_t *) { }

    const lowVoltageCutoff_t *getLowVoltageCutoff(void)
    {
        static const lowVoltageCutoff_t cutoff = { false, 0, 0 };
        return &cutoff;
    }

}

#include "gtest/gtest.h"

class TailsitterRcTest : public ::testing::Test {
protected:
    pidProfile_t profile{};

    void selectHover(bool active) {
        boxBitmask_t mask{};
        if (active) {
            bitArraySet(&mask, BOXTAILSITTERHOVER);
        }
        rcModeUpdate(&mask);
    }

    void sample(float roll, float pitch, float yaw) {
        static timeUs_t now;
        now += 10000;
        updateRcRefreshRate(now, true);
        updateRcCommands();
        // Inputs after channel direction and deadband.
        rcCommand[ROLL] = roll;
        rcCommand[PITCH] = pitch;
        rcCommand[YAW] = yaw;
        processRcCommand();
    }

    void SetUp() override {
        pgResetAll();
        rcModeClearExternalOverrides();
        stageTwo = false;
        targetPidLooptime = 125;
        armingFlags = 0;
        selectHover(false);
        flightModeFlags = 0;
        modeActivationCondition_t *hover = modeActivationConditionsMutable(0);
        hover->modeId = BOXTAILSITTERHOVER;
        hover->range = {32, 48};
        analyzeModeActivationConditions();
        rxConfigMutable()->midrc = 1500;
        rxConfigMutable()->mincheck = 1050;
        rxConfigMutable()->rx_min_usec = 885;
        rxConfigMutable()->rx_max_usec = 2115;
        rxChannelCount = NON_AUX_CHANNEL_COUNT + 6;
        for (int i = 0; i < rxChannelCount; i++) {
            rcRaw[i] = 1500;
        }
        rxSignalReceived = true;
        rxTime = 1000;
        detectAndApplySignalLossBehaviour();
        loadControlRateProfile();
        currentControlRateProfile->rates[ROLL] = 70;
        currentControlRateProfile->rates[PITCH] = 25;
        currentControlRateProfile->rates[YAW] = 20;
        currentControlRateProfile->rcExpo[ROLL] = 30;
        currentControlRateProfile->rcExpo[YAW] = 60;
        profile.pid[ROLL].S = 50;
        profile.pid[YAW].S = 25;
        pidRuntime.feedforwardSmoothFactor = .012f;
        pidRuntime.feedforwardYawHoldTime = .1f;
        pidRuntime.feedforwardYawHoldGain = 12;
        pidRuntime.feedforwardJitterFactorInv = 100;
        pidRuntime.feedforwardBoostFactor = .05f;
        pidRuntime.feedforwardMaxRateLimit = 90;
        pidRuntime.feedforwardInterpolate = true;
        pidRuntime.feedforwardAveraging = FEEDFORWARD_AVERAGING_2_POINT;
        pidRuntime.pidCoefficient[ROLL].Kf = .002f;
        pidRuntime.pidCoefficient[YAW].Kf = .0005f;
        initRcProcessing();
        sample(0, 0, 0);
        armingFlags = ARMED;
        sample(0, 0, 0);
    }
};

TEST_F(TailsitterRcTest, AssignmentSelectsTailsitterWithoutChangingTheCurrentFrame)
{
    EXPECT_TRUE(tailsitterConfigured());
    EXPECT_FALSE(tailsitterHoverRequested());
    auto *hover = modeActivationConditionsMutable(0);
    hover->range = {};
    analyzeModeActivationConditions();
    EXPECT_FALSE(tailsitterConfigured());
    EXPECT_EQ(TAILSITTER_RC_DISABLED, tailsitterRcFrame());
    hover->linkedTo = BOXANGLE;
    analyzeModeActivationConditions();
    EXPECT_TRUE(tailsitterConfigured());
}

TEST_F(TailsitterRcTest, PhysicalCurvesAndSTermRemainOnTheirAxes)
{
    selectHover(true);
    sample(1, 0, 0);
    EXPECT_FLOAT_EQ(0, getSetpointRate(ROLL));
    EXPECT_FLOAT_EQ(-200, getSetpointRate(YAW));
    EXPECT_FLOAT_EQ(-250, getSterm(YAW, &profile, getSetpointRate(YAW)));
    sample(0, 0, 1);
    EXPECT_FLOAT_EQ(700, getSetpointRate(ROLL));
    EXPECT_FLOAT_EQ(0, getSetpointRate(YAW));
    EXPECT_FLOAT_EQ(500, getSterm(ROLL, &profile, getSetpointRate(ROLL)));
    EXPECT_FLOAT_EQ(1, rcCommand[YAW]);
    EXPECT_FLOAT_EQ(0, rcCommand[ROLL]);
}

TEST_F(TailsitterRcTest, HoverAndWingGiveIdenticalPhysicalRateAndFeedforwardTraces)
{
    const float steps[] = {0, .01f, .12f, .65f, .65f, .98f, 1, .5f, -.2f, -.97f, -.97f, 0, 0};
    struct Result { float rate, ff, s; };
    Result expected[ARRAYLEN(steps)][3]{};
    for (bool useHover : {false, true}) {
        armingFlags = 0;
        selectHover(useHover);
        sample(0, 0, 0);
        armingFlags = ARMED;
        for (unsigned i = 0; i < ARRAYLEN(steps); ++i) {
            const float value = steps[i];
            sample(value, -.7f * value, useHover ? value : -value);
            for (int axis = ROLL; axis <= YAW; ++axis) {
                const float rate = getSetpointRate(axis);
                const float ff = pidRuntime.pidCoefficient[axis].Kf * getFeedforward(axis);
                const float s = getSterm(axis, &profile, rate);
                if (useHover) {
                    EXPECT_FLOAT_EQ(expected[i][axis].rate, rate);
                    EXPECT_FLOAT_EQ(expected[i][axis].ff, ff);
                    EXPECT_FLOAT_EQ(expected[i][axis].s, s);
                } else {
                    expected[i][axis] = {rate, ff, s};
                }
            }
        }
    }
    EXPECT_GT(expected[3][ROLL].ff, 0);
    EXPECT_LT(expected[3][YAW].ff, 0);
}

TEST_F(TailsitterRcTest, HeldStickSwitchRebasesEvenBetweenPackets)
{
    for (bool smooth : {false, true}) {
        rxConfigMutable()->rc_smoothing = smooth;
        initRcProcessing();
        selectHover(false);
        sample(1, 0, 0);
        for (bool select : {true, false, true, false}) {
            selectHover(select);
            processRcCommand();
            EXPECT_FLOAT_EQ(select ? 0 : 700, getSetpointRate(ROLL));
            EXPECT_FLOAT_EQ(select ? -200 : 0, getSetpointRate(YAW));
            for (int axis = ROLL; axis <= YAW; ++axis) EXPECT_FLOAT_EQ(0, getFeedforward(axis));
        }
        selectHover(true);
        sample(-.5f, 0, 0);
        EXPECT_GT(getFeedforward(YAW), 0);
        EXPECT_FLOAT_EQ(0, getFeedforward(ROLL));
        sample(0, 0, 0);
        for (int i = 0; i < 480; ++i) processRcCommand();
        EXPECT_NEAR(0, getSetpointRate(YAW), .001);
    }
}

TEST_F(TailsitterRcTest, StickOrientationsAndThrustTrim)
{
    selectHover(true);
    for (float sign : {-1.0f, 1.0f}) {
        for (auto orientation : {TAILSITTER_BELLY, TAILSITTER_LEFT_WING, TAILSITTER_RIGHT_WING}) {
            tailsitterConfigMutable()->pilotOrientation = orientation;
            sample(0, sign, 0);
            const float yaw = orientation == TAILSITTER_BELLY ? 0 : orientation == TAILSITTER_LEFT_WING ? 200 : -200;
            EXPECT_FLOAT_EQ(sign * yaw, getSetpointRate(YAW));
            EXPECT_FLOAT_EQ(orientation == TAILSITTER_BELLY ? sign * 250 : 0, getSetpointRate(PITCH));
            sample(sign, 0, 0);
            const float pitch = orientation == TAILSITTER_BELLY ? 0 : orientation == TAILSITTER_LEFT_WING ? 250 : -250;
            EXPECT_FLOAT_EQ(sign * pitch, getSetpointRate(PITCH));
            EXPECT_FLOAT_EQ(orientation == TAILSITTER_BELLY ? -sign * 200 : 0, getSetpointRate(YAW));
            sample(0, 0, sign);
            EXPECT_FLOAT_EQ(sign * 700, getSetpointRate(ROLL));
        }
    }
    tailsitterConfigMutable()->pilotOrientation = TAILSITTER_BELLY;
    tailsitterConfigMutable()->thrustTrimDeg = 7;
    sample(1, 0, 1);
    EXPECT_FLOAT_EQ(700, getSetpointRate(ROLL));
    EXPECT_NEAR(sinf(DEGREES_TO_RADIANS(7)) - cosf(DEGREES_TO_RADIANS(7)), getRcDeflection(YAW), 1e-5);
    sample(1, 0, -1);
    EXPECT_FLOAT_EQ(-200, getSetpointRate(YAW));
}

TEST_F(TailsitterRcTest, HoverSTermUsesTheLimitedBodyRate)
{
    currentPidProfile = &profile;
    pidRuntime.dtermNotchApplyFn = nullFilterApply;
    pidRuntime.dtermLowpassApplyFn = nullFilterApply;
    pidRuntime.dtermLowpass2ApplyFn = nullFilterApply;
    pidRuntime.ptermYawLowpassApplyFn = nullFilterApply;
    pidRuntime.pidStabilisationEnabled = true;
    debugMode = DEBUG_SPA;
    for (unsigned axis = 0; axis < XYZ_AXIS_COUNT; axis++) {
        profile.spa_center[axis] = 100;
        profile.spa_width[axis] = 20;
    }
    pidRuntime.maxVelocity[ROLL] = 5;
    sample(0, 0, 1);
    pidController(&profile, 1000);
    selectHover(true);
    sample(0, 0, 1);
    ASSERT_FLOAT_EQ(700, getSetpointRate(ROLL));
    pidController(&profile, 2000);
    EXPECT_FLOAT_EQ(getSterm(ROLL, &profile, 5), pidData[ROLL].S);
    EXPECT_FLOAT_EQ(1.0f, pidRuntime.spa[ROLL]);
    EXPECT_EQ(1000, debug[ROLL]);
    debugMode = DEBUG_NONE;
}

class TailsitterLinkTest : public TailsitterRcTest {
protected:
    tailsitterCommand_t command{};

    void tick(timeUs_t now) {
        acc.lastSampleUs = now;
        processRcCommand();
        tailsitterUpdate(now, &profile, 5, &command);
    }

    void readChannels(timeMs_t ms, bool signal) {
        rxTime = ms;
        rxSignalReceived = signal;
        detectAndApplySignalLossBehaviour();
        updateActivatedModes();
        // Mirror the manual ANGLE selection in processRxModes with ACC present.
        flightModeFlags = IS_RC_MODE_ACTIVE(BOXANGLE) || stageTwo ? ANGLE_MODE : 0;
        updateRcRefreshRate(ms * 1000, true);
        updateRcCommands();
    }

    void receive(timeMs_t ms, bool signal) {
        readChannels(ms, signal);
        tick(ms * 1000);
    }

    void SetUp() override {
        TailsitterRcTest::SetUp();
        acc.isAccelUpdatedAtLeastOnce = true;
        rMat.m[NWU_U][X] = 1;
        rMat.m[NWU_U][Y] = 0;
        rMat.m[NWU_U][Z] = 0;
        const boxId_e boxes[] = { BOXTAILSITTERHOVER, BOXANGLE, BOXALTHOLD, BOXPOSHOLD, BOXFAILSAFE, BOXGPSRESCUE };
        for (unsigned i = 0; i < ARRAYLEN(boxes); ++i) {
            modeActivationCondition_t *mac = modeActivationConditionsMutable(i);
            mac->modeId = boxes[i];
            mac->auxChannelIndex = i;
            mac->range = {32, 48};
        }
        analyzeModeActivationConditions();
        armingFlags = 0;
        receive(1000, true);
        armingFlags = ARMED;
    }

    void checkHoverEdge(timeMs_t ms, bool angle) {
        rcRaw[AUX6] = 1100;
        rcRaw[AUX1] = 1900;
        rcRaw[ROLL] = 1700;
        readChannels(ms, true);
        EXPECT_TRUE(tailsitterHoverRequested());
        EXPECT_EQ(angle ? TAILSITTER_RC_ASSISTED : TAILSITTER_RC_HOVER, tailsitterRcFrame());
        tick(ms * 1000);
        EXPECT_TRUE(tailsitterActive());
        if (angle) {
            tick(ms * 1000 + 10000);
            EXPECT_EQ(TAILSITTER_RC_ASSISTED, tailsitterRcFrame());
            EXPECT_GT(tailsitterReferenceAngleDeg(), 0);
        } else {
            EXPECT_FLOAT_EQ(0, getSetpointRate(ROLL));
            EXPECT_LT(getSetpointRate(YAW), 0);
        }
    }

    void checkHeldSwitch(bool angle) {
        stageTwo = false;
        rcRaw[AUX6] = 1100;
        rcRaw[ROLL] = 1700;
        readChannels(1030, true);
        EXPECT_FALSE(tailsitterHoverRequested());
        EXPECT_EQ(angle ? TAILSITTER_RC_ASSISTED : TAILSITTER_RC_NORMAL, tailsitterRcFrame());
        tick(1030000);
        EXPECT_GT(getSetpointRate(ROLL), 0);
        EXPECT_FLOAT_EQ(0, getSetpointRate(YAW));
        EXPECT_TRUE(tailsitterInCruise());
        EXPECT_FLOAT_EQ(0, command.weight);
        receive(1040, true);
        EXPECT_TRUE(tailsitterInCruise());

        // A substituted low AUX value cannot release the switch.
        rxFailsafeChannelConfigsMutable(AUX1)->mode = RX_FAILSAFE_MODE_SET;
        rxFailsafeChannelConfigsMutable(AUX1)->step = CHANNEL_VALUE_TO_RXFAIL_STEP(1100);
        receive(1200, false);
        receive(1360, false);
        ASSERT_FALSE(IS_RC_MODE_ACTIVE(BOXTAILSITTERHOVER));
        receive(1370, true);
        EXPECT_TRUE(tailsitterInCruise());

        rcRaw[AUX1] = 1100;
        receive(1380, true);
        checkHoverEdge(1390, angle);
    }

    void selectOwner(boxId_e owner) {
        stageTwo = owner == BOXFAILSAFE;
        if (!stageTwo) {
            modeActivationConditionsMutable(5)->modeId = owner;
            rcRaw[AUX6] = 1900;
        }
        readChannels(1020, !stageTwo);
        if (stageTwo) {
            flightModeFlags |= FAILSAFE_MODE;
        } else {
            ASSERT_TRUE(IS_RC_MODE_ACTIVE(owner));
        }
    }

    void interruptHover(bool angle, boxId_e owner, bool held, float bank = 0, float pitch = 0) {
        rcRaw[AUX1] = 1900;
        rcRaw[AUX2] = angle ? 1900 : 1100;
        receive(1010, true);
        ASSERT_TRUE(tailsitterInHover());
        rcRaw[AUX1] = held ? 1900 : 1100;
        selectOwner(owner);
        if (owner == BOXLAUNCH) {
            flightModeFlags |= LAUNCH_MODE;
        }
        tick(1020000);
        ASSERT_FALSE(tailsitterActive());

        rMat.m[NWU_U][X] = sinf(DEGREES_TO_RADIANS(pitch));
        rMat.m[NWU_U][Y] = cosf(DEGREES_TO_RADIANS(pitch)) * sinf(DEGREES_TO_RADIANS(bank));
        rMat.m[NWU_U][Z] = cosf(DEGREES_TO_RADIANS(pitch)) * cosf(DEGREES_TO_RADIANS(bank));
        tick(1025000);
        ASSERT_FALSE(tailsitterInCruise());
    }
};

TEST_F(TailsitterLinkTest, WingAssistsCannotStealTheHoverFrame)
{
    for (auto box : {BOXHORIZON, BOXHEADFREE, BOXMAG, BOXPASSTHRU, BOXACROTRAINER, BOXFPVANGLEMIX}) {
        SetUp();
        modeActivationConditionsMutable(5)->modeId = box;
        rcRaw[AUX6] = 1900;
        receive(1005, true);
        ASSERT_TRUE(IS_RC_MODE_ACTIVE(box));
        rcRaw[AUX1] = 1900;
        receive(1010, true);
        EXPECT_FALSE(IS_RC_MODE_ACTIVE(box));
        EXPECT_EQ(box == BOXHORIZON, IS_RC_MODE_ACTIVE(BOXANGLE));
        EXPECT_TRUE(tailsitterActive());
        receive(1020, true);
        EXPECT_TRUE(tailsitterActive());
        rcRaw[AUX1] = rcRaw[AUX6] = 1100;
        receive(1030, true);
        rcRaw[AUX6] = 1900;
        receive(1040, true);
        EXPECT_TRUE(IS_RC_MODE_ACTIVE(box));
    }
}

TEST_F(TailsitterLinkTest, WingSwitchesReturnAtDisarmBeforeTheNextPidTick)
{
    modeActivationConditionsMutable(5)->modeId = BOXPASSTHRU;
    rcRaw[AUX1] = rcRaw[AUX6] = 1900;
    receive(1010, true);
    ASSERT_TRUE(tailsitterActive());
    EXPECT_FALSE(IS_RC_MODE_ACTIVE(BOXPASSTHRU));
    armingFlags = 0;
    rcRaw[AUX1] = 1100;
    readChannels(1020, true);
    EXPECT_TRUE(IS_RC_MODE_ACTIVE(BOXPASSTHRU));
}

TEST_F(TailsitterLinkTest, CruiseAfterConflictNeedsALiveSwitchCycle)
{
    const struct { float bank, pitch; } poses[] = {{0, 0}, {30, 0}, {0, 25}};
    for (const auto &pose : poses) {
        for (bool angle : {false, true}) {
            for (auto owner : {BOXLAUNCH, BOX3D, BOXFAILSAFE}) {
                SCOPED_TRACE(testing::Message() << pose.bank << "/" << pose.pitch << " angle=" << angle << " owner=" << owner);
                SetUp();
                interruptHover(angle, owner, true, pose.bank, pose.pitch);
                checkHeldSwitch(angle);
            }
        }
    }
}

TEST_F(TailsitterLinkTest, LaunchSwitchOnlyBlocksAnEligibleLaunchInFlight)
{
    for (bool angle : {false, true}) {
        SetUp();
        rcRaw[AUX1] = 1900;
        rcRaw[AUX2] = angle ? 1900 : 1100;
        receive(1010, true);
        ASSERT_TRUE(tailsitterInHover());

        modeActivationConditionsMutable(5)->modeId = BOXLAUNCH;
        rcRaw[AUX6] = 1900;
        receive(1020, true);
        ASSERT_TRUE(IS_RC_MODE_ACTIVE(BOXLAUNCH));
        ASSERT_FALSE(FLIGHT_MODE(LAUNCH_MODE));
        EXPECT_TRUE(tailsitterInHover());

        launchLatched = launchTerminal = true;
        receive(1030, true);
        EXPECT_TRUE(tailsitterInHover());
        launchTerminal = false;
        receive(1040, true);
        EXPECT_FALSE(tailsitterActive());
        launchLatched = false;
    }
}

TEST_F(TailsitterLinkTest, LaunchToHoverOnOneLiveSampleIsANewRequest)
{
    for (bool angle : {false, true}) {
        SetUp();
        interruptHover(angle, BOXLAUNCH, false);
        checkHoverEdge(1030, angle);
    }
}

TEST_F(TailsitterLinkTest, WingLegHandsBackPhysicalAxesBeforeTheFirstPidUpdate)
{
    for (bool angle : {false, true}) {
        for (auto owner : {BOXAUTOPILOT, BOXGPSRESCUE, BOXFAILSAFE}) {
            SetUp();
            rMat.m[NWU_U][X] = 0;
            rMat.m[NWU_U][Z] = 1;
            rcRaw[AUX2] = angle ? 1900 : 1100;
            receive(1010, true);
            // Both switch Rescue and link-loss Rescue use the plan controller.
            rcRaw[AUX1] = 1900;
            selectOwner(owner);
            flightModeFlags |= ANGLE_MODE | AUTOPILOT_MODE | ALT_HOLD_MODE | POS_HOLD_MODE;
            tick(1020000);
            ASSERT_TRUE(tailsitterInCruise());

            checkHeldSwitch(angle);
        }
    }
}

TEST_F(TailsitterLinkTest, MissionToHoverOnOneLiveSampleIsANewRequest)
{
    for (bool angle : {false, true}) {
        SetUp();
        rMat.m[NWU_U][X] = 0;
        rMat.m[NWU_U][Z] = 1;
        rcRaw[AUX2] = angle ? 1900 : 1100;
        receive(1010, true);
        flightModeFlags = AUTOPILOT_MODE | ALT_HOLD_MODE | POS_HOLD_MODE;
        tick(1020000);
        ASSERT_TRUE(tailsitterInCruise());

        checkHoverEdge(1030, angle);
    }
}

TEST_F(TailsitterLinkTest, CruiseInhibitDoesNotBlockNavigationOrRearming)
{
    rMat.m[NWU_U][X] = 0;
    rMat.m[NWU_U][Z] = 1;
    receive(1010, true);
    selectHover(true);
    flightModeFlags = AUTOPILOT_MODE | ALT_HOLD_MODE;
    tick(1020000);
    flightModeFlags = ANGLE_MODE | ALT_HOLD_MODE | POS_HOLD_MODE;
    EXPECT_FALSE(tailsitterHoverRequested()); // verticalNavigation reads this before PID.
    tick(1030000);
    EXPECT_TRUE(tailsitterInCruise());

    flightModeFlags = 0;
    armingFlags = 0;
    EXPECT_TRUE(tailsitterHoverRequested());
    tick(1040000);
    armingFlags = ARMED;
    EXPECT_EQ(TAILSITTER_RC_HOVER, tailsitterRcFrame());

    selectHover(false);
    tick(1050000);
    flightModeFlags = AUTOPILOT_MODE | ALT_HOLD_MODE;
    selectHover(true);
    tick(1060000);
    ASSERT_TRUE(tailsitterInCruise());
    tailsitterSetNav(1070000, true, 0, 0, 0, 0.5f);
    tick(1070000);
    EXPECT_TRUE(command.navigation);
    EXPECT_TRUE(tailsitterActive());
}

TEST_F(TailsitterLinkTest, StageOnePreservesFlightBoxesUntilFailsafe)
{
    rcRaw[AUX1] = 1900;
    rcRaw[ROLL] = 1700;
    receive(1010, true);
    ASSERT_TRUE(tailsitterInHover());
    for (int i = AUX1; i <= AUX6; ++i) {
        rxFailsafeChannelConfigsMutable(i)->mode = RX_FAILSAFE_MODE_SET;
        rxFailsafeChannelConfigsMutable(i)->step = CHANNEL_VALUE_TO_RXFAIL_STEP(i == AUX1 ? 1100 : 1900);
    }
    rxRuntimeState.rxProvider = RX_PROVIDER_SERIAL;
    rxRuntimeState.rcFrameStatusFn = [](rxRuntimeState_t *) -> uint8_t { return RX_FRAME_COMPLETE; };
    rxFrameCheck(1010000, 10000);
    rxRuntimeState.rcFrameStatusFn = [](rxRuntimeState_t *) -> uint8_t { return RX_FRAME_PENDING; };
    rxFrameCheck(1160000, 150000);
    EXPECT_TRUE(isRxReceivingSignal());
    rxFrameCheck(1160001, 150001);
    EXPECT_FALSE(isRxReceivingSignal());
    receive(1170, isRxReceivingSignal());
    EXPECT_FALSE(rxAreFlightChannelsValid());
    EXPECT_FLOAT_EQ(1700, rcNormToUs(rcData[ROLL]));
    EXPECT_FLOAT_EQ(1900, rcNormToUs(rcData[AUX1]));
    receive(1320, false);
    EXPECT_FLOAT_EQ(1500, rcNormToUs(rcData[ROLL]));
    EXPECT_FLOAT_EQ(1100, rcNormToUs(rcData[AUX1]));
    EXPECT_TRUE(IS_RC_MODE_ACTIVE(BOXTAILSITTERHOVER));
    EXPECT_FALSE(IS_RC_MODE_ACTIVE(BOXANGLE));
    EXPECT_FALSE(IS_RC_MODE_ACTIVE(BOXALTHOLD));
    EXPECT_FALSE(IS_RC_MODE_ACTIVE(BOXPOSHOLD));
    EXPECT_TRUE(IS_RC_MODE_ACTIVE(BOXFAILSAFE));
    EXPECT_FALSE(IS_RC_MODE_ACTIVE(BOXGPSRESCUE));
    stageTwo = true;
    updateActivatedModes();
    EXPECT_TRUE(IS_RC_MODE_ACTIVE(BOXGPSRESCUE));
    EXPECT_TRUE(IS_RC_MODE_ACTIVE(BOXANGLE));
    EXPECT_TRUE(IS_RC_MODE_ACTIVE(BOXALTHOLD));
    EXPECT_FALSE(IS_RC_MODE_ACTIVE(BOXTAILSITTERHOVER));
    tick(1320125);
    EXPECT_FALSE(tailsitterActive());
    EXPECT_FLOAT_EQ(0, command.weight);
}

TEST_F(TailsitterLinkTest, RescueIsOnlyRequestedFromLiveAuxDuringStageOne)
{
    rcRaw[AUX1] = 1900;
    rcRaw[AUX6] = 1100;
    receive(1010, true);
    rxFailsafeChannelConfigsMutable(AUX6)->mode = RX_FAILSAFE_MODE_SET;
    rxFailsafeChannelConfigsMutable(AUX6)->step = CHANNEL_VALUE_TO_RXFAIL_STEP(1900);
    receive(1170, false);
    receive(1330, false);
    EXPECT_FLOAT_EQ(1900, rcNormToUs(rcData[AUX6]));
    EXPECT_FALSE(IS_RC_MODE_ACTIVE(BOXGPSRESCUE));
    receive(1350, true);
    EXPECT_FALSE(IS_RC_MODE_ACTIVE(BOXGPSRESCUE));
    rcRaw[AUX6] = 1900;
    receive(1360, true);
    EXPECT_TRUE(IS_RC_MODE_ACTIVE(BOXGPSRESCUE));
}

TEST_F(TailsitterLinkTest, ExternalSetAndReleaseStayIndependentOfHeldSwitches)
{
    rcRaw[AUX1] = 1900;
    receive(1010, true);
    receive(1170, false);
    rcModeSetExternalOverride(BOXANGLE, true);
    receive(1220, false);
    EXPECT_TRUE(IS_RC_MODE_ACTIVE(BOXANGLE));
    rcModeClearExternalOverrides();
    receive(1270, false);
    EXPECT_FALSE(IS_RC_MODE_ACTIVE(BOXANGLE));
    rcModeSetExternalOverride(BOXANGLE, true);
    receive(1300, true);
    ASSERT_TRUE(IS_RC_MODE_ACTIVE(BOXANGLE));
    rcModeSetExternalOverride(BOXANGLE, false);
    receive(1460, false);
    EXPECT_FALSE(IS_RC_MODE_ACTIVE(BOXANGLE));
    rcRaw[AUX2] = 1900;
    rcModeSetExternalOverride(BOXANGLE, true);
    receive(1510, true);
    rcModeClearExternalOverrides();
    receive(1670, false);
    EXPECT_TRUE(IS_RC_MODE_ACTIVE(BOXANGLE));
}

TEST_F(TailsitterLinkTest, GapPausesEitherRotationBeforeTheNextOuterLoop)
{
    for (bool toHover : {false, true}) {
        armingFlags = 0;
        rcRaw[AUX1] = toHover ? 1100 : 1900;
        rcRaw[AUX2] = 1900;
        receive(1000, true);
        armingFlags = ARMED;
        receive(1010, true);
        rcRaw[AUX1] = toHover ? 1900 : 1100;
        const float pitch = DEGREES_TO_RADIANS(toHover ? 87 : 90);
        rMat.m[NWU_U][X] = sinf(pitch);
        rMat.m[NWU_U][Z] = cosf(pitch);
        receive(1020, true);
        const float tilt = tailsitterReferenceAngleDeg();
        ASSERT_GT(tilt, 85);
        ASSERT_TRUE(tailsitterActive());
        rxTime = 1180;
        // The PID task can run between channel validation and mode processing.
        tick(1169900);
        tick(1179900);
        ASSERT_GT(fabsf(command.rate.y), 15);
        rxSignalReceived = false;
        detectAndApplySignalLossBehaviour();
        const float atLoss = tailsitterReferenceAngleDeg();
        tick(1180025);
        EXPECT_FLOAT_EQ(1, command.weight);
        EXPECT_FLOAT_EQ(atLoss, tailsitterReferenceAngleDeg());
        EXPECT_LT(fabsf(command.rate.y), 5);
        for (int ms = 1181; ms <= 1531; ms += 50) {
            receive(ms, false);
        }
        EXPECT_TRUE(tailsitterActive());
        EXPECT_FALSE(tailsitterInHover());
        EXPECT_FALSE(tailsitterInCruise());
        EXPECT_FLOAT_EQ(atLoss, tailsitterReferenceAngleDeg());
        rcRaw[AUX1] = toHover ? 1100 : 1900;
        receive(1541, true);
        receive(1551, true);
        EXPECT_TRUE(tailsitterActive());
        EXPECT_EQ(toHover, tailsitterReferenceAngleDeg() < atLoss);
        stageTwo = true;
        tick(1551125);
        EXPECT_FALSE(tailsitterActive());
        EXPECT_FLOAT_EQ(0, command.weight);
        stageTwo = false;
    }
}

TEST_F(TailsitterLinkTest, HeldRollDoesNotBecomeYawWhenAngleRecovers)
{
    rcRaw[AUX1] = rcRaw[AUX2] = 1900;
    receive(1010, true);
    rMat.m[NWU_U][X] = NAN;
    rcRaw[ROLL] = 1990;
    receive(1020, true);
    tick(1020125);
    ASSERT_LT(command.rate.z, -150);
    rMat.m[NWU_U][X] = 1;
    tick(1030000);
    EXPECT_NEAR(0, command.rate.x, .01f);
    tick(1030125);
    EXPECT_NEAR(0, command.rate.x, .01f);
    EXPECT_LT(command.rate.z, -50);
}

TEST_F(TailsitterLinkTest, InvalidAttitudeKeepsRateAxesThroughHoldAndSetUntilDisarm)
{
    rcRaw[AUX1] = rcRaw[AUX2] = 1900;
    receive(1010, true);
    rMat.m[NWU_U][X] = NAN;
    rcRaw[ROLL] = 1990;
    receive(1020, true);
    tick(1020125);
    ASSERT_EQ(TAILSITTER_RC_RECOVERY, tailsitterRcFrame());
    rxFailsafeChannelConfigsMutable(ROLL)->mode = RX_FAILSAFE_MODE_SET;
    rxFailsafeChannelConfigsMutable(ROLL)->step = CHANNEL_VALUE_TO_RXFAIL_STEP(1000);
    receive(1180, false);
    EXPECT_FLOAT_EQ(1, command.weight);
    EXPECT_LT(command.rate.z, -150);
    receive(1330, false);
    EXPECT_EQ(TAILSITTER_RC_RECOVERY, tailsitterRcFrame());
    EXPECT_GT(command.rate.z, 150);
    armingFlags = 0;
    tick(1330125);
    EXPECT_FALSE(tailsitterActive());
    EXPECT_FLOAT_EQ(0, command.weight);
}

TEST_F(TailsitterLinkTest, FailsafeSwitchStartsStageOneBeforeChannelsAreMarkedInvalid)
{
    rcRaw[AUX1] = rcRaw[AUX2] = 1900;
    receive(1010, true);
    rcRaw[AUX5] = 1900;
    rcRaw[PITCH] = 1700;
    receive(1020, true);
    EXPECT_TRUE(rxAreFlightChannelsValid());
    EXPECT_TRUE(IS_RC_MODE_ACTIVE(BOXFAILSAFE));
    EXPECT_TRUE(tailsitterInHover());
    EXPECT_FLOAT_EQ(1700, rcNormToUs(rcData[PITCH]));
    receive(1030, true);
    EXPECT_FLOAT_EQ(1500, rcNormToUs(rcData[PITCH]));
    EXPECT_FALSE(rxAreFlightChannelsValid());
    EXPECT_TRUE(tailsitterInHover());
    stageTwo = true;
    tick(1030125);
    EXPECT_FALSE(tailsitterActive());
}
