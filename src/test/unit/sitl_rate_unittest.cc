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
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the GNU
 * General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this software.
 *
 * If not, see <http://www.gnu.org/licenses/>.
 */

#include "gtest/gtest.h"

extern "C" {
#include "sitl_rate.h"
#include "fc/runtime_config.h"

void beeperConfirmationBeeps(uint8_t) {}
}

TEST(SitlLockstepUnittest, IdleHasItsOwnArmingReason)
{
    EXPECT_EQ(1u << (ARMING_DISABLE_FLAGS_COUNT - 1), ARMING_DISABLED_ARM_SWITCH);
    EXPECT_STREQ("BST", getArmingDisableFlagName(ARMING_DISABLED_BST));
    const auto flags = static_cast<armingDisableFlags_e>(ARMING_DISABLED_NO_SIMULATOR | ARMING_DISABLED_ARM_SWITCH);
    EXPECT_STREQ("NOSIM", getArmingDisableFlagName(flags));
}

TEST(SitlRateUnittest, WaitsForWarmup)
{
    sitlRateEstimator_t estimator = {};
    double rate = 0.0;

    for (unsigned i = 0; i < 99; i++) {
        EXPECT_FALSE(sitlRateEstimatorUpdate(&estimator, 0.001, 0.001, &rate));
    }
    EXPECT_TRUE(sitlRateEstimatorUpdate(&estimator, 0.001, 0.001, &rate));
    EXPECT_DOUBLE_EQ(rate, 1.0);
}

static void feedRealTime(sitlRateEstimator_t *estimator, double *rate)
{
    for (unsigned i = 0; i < 200; i++) {
        sitlRateEstimatorUpdate(estimator, 0.001, 0.001, rate);
    }
}

TEST(SitlRateUnittest, BurstsGiveTheAverageRate)
{
    sitlRateEstimator_t estimator = {};
    double rate = 0.0;
    feedRealTime(&estimator, &rate);

    // ten steps of 1 ms arrive together every 10 ms
    for (unsigned i = 0; i < 4000; i++) {
        sitlRateEstimatorUpdate(&estimator, 0.001, i % 10 ? 0.000001 : 0.01 - 9 * 0.000001, &rate);
        if (i >= 2000) {
            EXPECT_NEAR(rate, 1.0, 0.0001);
        }
    }
}

// Some simulators send more than one packet for each step
TEST(SitlRateUnittest, RepeatedTimestampsKeepTheirRealTime)
{
    sitlRateEstimator_t estimator = {};
    double rate = 0.0;

    for (unsigned i = 0; i < 1000; i++) {
        sitlRateEstimatorUpdate(&estimator, 0.002, 0.001, &rate);
        sitlRateEstimatorUpdate(&estimator, 0.0, 0.001, &rate);
    }
    EXPECT_NEAR(rate, 1.0, 0.001);
}

TEST(SitlRateUnittest, PauseKeepsTheRate)
{
    sitlRateEstimator_t estimator = {};
    double rate = 0.0;
    feedRealTime(&estimator, &rate);

    for (unsigned i = 0; i < 500; i++) {
        sitlRateEstimatorUpdate(&estimator, 0.0, 0.001, &rate);
    }
    feedRealTime(&estimator, &rate);
    EXPECT_NEAR(rate, 1.0, 0.001);
}

TEST(SitlRateUnittest, TracksSustainedFastSimulation)
{
    sitlRateEstimator_t estimator = {};
    double rate = 0.0;

    for (unsigned i = 0; i < 20; i++) {
        sitlRateEstimatorUpdate(&estimator, 0.01, 0.005, &rate);
    }

    EXPECT_DOUBLE_EQ(rate, 2.0);
}

TEST(SitlRateUnittest, ResetDiscardsPreviousSamples)
{
    sitlRateEstimator_t estimator = {};
    double rate = 0.0;

    for (unsigned i = 0; i < 20; i++) {
        sitlRateEstimatorUpdate(&estimator, 0.01, 0.005, &rate);
    }
    sitlRateEstimatorReset(&estimator);

    EXPECT_FALSE(sitlRateEstimatorUpdate(&estimator, 0.01, 0.01, &rate));
}

TEST(SitlRateUnittest, PreservesWarmupAcrossExcludedGaps)
{
    sitlRateEstimator_t estimator = {};
    double rate = 1.0;

    for (unsigned cycle = 0; cycle < 3; cycle++) {
        for (unsigned sample = 0; sample < 8; sample++) {
            sitlRateEstimatorUpdate(&estimator, 0.01, 0.005, &rate);
        }
        EXPECT_FALSE(sitlRateEstimatorUpdate(&estimator, 0.03, 0.015, &rate));
    }

    EXPECT_TRUE(estimator.initialized);
    EXPECT_DOUBLE_EQ(rate, 2.0);
}

TEST(SitlRateUnittest, PausesWhenTimestampStops)
{
    sitlPause_t pause = {};

    for (unsigned i = 0; i < 99; i++) {
        EXPECT_FALSE(sitlPauseUpdate(&pause, 0.0, 0.001));
    }
    EXPECT_FALSE(pause.paused);

    EXPECT_TRUE(sitlPauseUpdate(&pause, 0.0, 0.001));
    EXPECT_TRUE(pause.paused);

    for (unsigned i = 0; i < 5000; i++) {
        EXPECT_FALSE(sitlPauseUpdate(&pause, 0.0, 0.001));
    }

    EXPECT_TRUE(sitlPauseUpdate(&pause, 0.001, 0.001));
    EXPECT_FALSE(pause.paused);
}

// Some simulators send more than one packet for each step
TEST(SitlRateUnittest, RepeatedTimestampsAreNotAPause)
{
    sitlPause_t pause = {};

    for (unsigned i = 0; i < 5000; i++) {
        sitlPauseUpdate(&pause, 0.002, 0.001);
        sitlPauseUpdate(&pause, 0.0, 0.001);
        EXPECT_FALSE(pause.paused);
    }
}

TEST(SitlRateUnittest, BackwardStepIsNotAPause)
{
    sitlPause_t pause = {};

    EXPECT_FALSE(sitlPauseUpdate(&pause, -1.0, 0.5));
    EXPECT_FALSE(pause.paused);
}

TEST(SitlRateUnittest, ClockStopsWhilePaused)
{
    sitlClock_t clock = {};
    sitlPause_t pause = {};
    double rate = 1.0;
    const uint64_t resumeNs = 1000000;

    EXPECT_FALSE(sitlClockUpdate(&clock, &pause, &rate, 1000, resumeNs));
    EXPECT_EQ(1000u, clock.simNs);

    pause.paused = true;
    EXPECT_FALSE(sitlClockUpdate(&clock, &pause, &rate, 5000, resumeNs));
    EXPECT_EQ(1000u, clock.simNs);

    // The paused time does not count
    EXPECT_TRUE(sitlPauseEnd(&pause));
    EXPECT_FALSE(sitlClockUpdate(&clock, &pause, &rate, 6000, resumeNs));
    EXPECT_EQ(2000u, clock.simNs);
}

TEST(SitlRateUnittest, ClockResumesFromTheTimeout)
{
    sitlClock_t clock = {};
    sitlPause_t pause = {};
    double rate = 2.0;
    const uint64_t resumeNs = 3000;

    pause.paused = true;
    pause.stillRealTime = 0.2;
    EXPECT_FALSE(sitlClockUpdate(&clock, &pause, &rate, 1000, resumeNs));
    EXPECT_EQ(0u, clock.simNs);

    // The simulator quit: real time from the timeout on
    EXPECT_TRUE(sitlClockUpdate(&clock, &pause, &rate, 5000, resumeNs));
    EXPECT_FALSE(pause.paused);
    EXPECT_EQ(0.0, pause.stillRealTime);
    EXPECT_EQ(1.0, rate);
    EXPECT_EQ(2000u, clock.simNs);

    EXPECT_FALSE(sitlClockUpdate(&clock, &pause, &rate, 6000, resumeNs));
    EXPECT_EQ(3000u, clock.simNs);
}

TEST(SitlRateUnittest, ClockIsMonotonicAcrossRateChanges)
{
    sitlClock_t clock = {};
    sitlPause_t pause = {};
    double rate = 2.0;
    const uint64_t resumeNs = 0;

    sitlClockUpdate(&clock, &pause, &rate, 1000, resumeNs);
    EXPECT_EQ(2000u, clock.simNs);

    rate = 0.5;
    sitlClockUpdate(&clock, &pause, &rate, 2000, resumeNs);
    EXPECT_EQ(2500u, clock.simNs);

    // Real time going back does not move the clock
    sitlClockUpdate(&clock, &pause, &rate, 1500, resumeNs);
    EXPECT_EQ(2500u, clock.simNs);
    sitlClockUpdate(&clock, &pause, &rate, 3000, resumeNs);
    EXPECT_EQ(3000u, clock.simNs);
}

TEST(SitlRateUnittest, FlaggedPauseIsAtOnce)
{
    sitlPause_t pause = {};

    EXPECT_FALSE(sitlPauseUpdateFlagged(&pause, false, 0.001, 0.001));
    // The first flagged packet pauses, timestamps moving or not
    EXPECT_TRUE(sitlPauseUpdateFlagged(&pause, true, 0.001, 0.001));
    EXPECT_TRUE(pause.paused);
    EXPECT_FALSE(sitlPauseUpdateFlagged(&pause, true, 0.0, 0.001));
    EXPECT_FALSE(sitlPauseUpdateFlagged(&pause, true, 0.5, 1.0));
    EXPECT_TRUE(pause.paused);
    // The first packet without the flag resumes, even with the timestamp standing
    EXPECT_TRUE(sitlPauseUpdateFlagged(&pause, false, 0.0, 0.150));
    EXPECT_FALSE(pause.paused);
    EXPECT_FALSE(pause.flagged);
    // then the detection works as without flags
    EXPECT_FALSE(sitlPauseUpdateFlagged(&pause, false, 0.0, 0.05));
    EXPECT_TRUE(sitlPauseUpdateFlagged(&pause, false, 0.0, 0.05));
    EXPECT_TRUE(pause.paused);
}

TEST(SitlRateUnittest, FlaggedPauseStopsTheClockAtOnce)
{
    sitlClock_t clock = {};
    sitlPause_t pause = {};
    double rate = 1.0;

    sitlClockUpdate(&clock, &pause, &rate, 1000, 1000000);
    EXPECT_EQ(1000u, clock.simNs);
    sitlPauseUpdateFlagged(&pause, true, 0.000001, 0.000001);
    sitlClockUpdate(&clock, &pause, &rate, 50000, 1000000);
    EXPECT_EQ(1000u, clock.simNs);
    sitlPauseUpdateFlagged(&pause, false, 0.000001, 0.000001);
    sitlClockUpdate(&clock, &pause, &rate, 51000, 1000000);
    EXPECT_EQ(2000u, clock.simNs);
}

TEST(SitlRateUnittest, NoFlagsIsTheDetectionAlone)
{
    // A simulator that never sets the flag: the same as sitlPauseUpdate, step for step
    sitlPause_t a = {};
    sitlPause_t b = {};
    const double steps[][2] = {
        { 0.001, 0.001 }, { 0.0, 0.03 }, { 0.0, 0.03 }, { 0.0, 0.03 }, { 0.0, 0.03 }, { 0.0, 0.2 },
        { 0.001, 0.001 }, { -1.0, 0.001 }, { 0.0, 0.1 }, { 0.002, 0.001 },
    };
    for (const auto &step : steps) {
        EXPECT_EQ(sitlPauseUpdate(&a, step[0], step[1]), sitlPauseUpdateFlagged(&b, false, step[0], step[1]));
        EXPECT_EQ(a.paused, b.paused);
        EXPECT_EQ(a.stillRealTime, b.stillRealTime);
    }
}

// Lockstep (--lockstep): the clock moves only with the FDM timestamps

static const uint64_t cycleNs = 1000 * 1000;  // 1 kHz

TEST(SitlLockstepUnittest, FirstTimestampRunsOneCycle)
{
    sitlLockstep_t lockstep;
    sitlLockstepInit(&lockstep, 500 * 1000 * 1000);

    // A large first timestamp (SITL restarted mid-flight) does not run all the time before it
    EXPECT_EQ(SITL_LOCKSTEP_REBASE, sitlLockstepUpdate(&lockstep, 1234.5, cycleNs));
    EXPECT_EQ(501000000u, lockstep.targetNs);
}

TEST(SitlLockstepUnittest, AdvancesOnlyByTimestamps)
{
    sitlLockstep_t lockstep;
    sitlLockstepInit(&lockstep, 0);
    sitlLockstepUpdate(&lockstep, 10.0, cycleNs);
    const uint64_t startNs = lockstep.targetNs;

    double t = 10.0;
    for (unsigned i = 1; i <= 1000; i++) {
        t += 0.001;
        EXPECT_EQ(SITL_LOCKSTEP_STEP, sitlLockstepUpdate(&lockstep, t, cycleNs));
        EXPECT_EQ(startNs + i * 1000000ULL, lockstep.targetNs);
    }
    // A partial cycle counts too
    EXPECT_EQ(SITL_LOCKSTEP_STEP, sitlLockstepUpdate(&lockstep, t + 0.00025, cycleNs));
    EXPECT_EQ(startNs + 1000250000ULL, lockstep.targetNs);
    // Any step up to a second
    EXPECT_EQ(SITL_LOCKSTEP_STEP, sitlLockstepUpdate(&lockstep, t + 1.00025, cycleNs));
    EXPECT_EQ(startNs + 2000250000ULL, lockstep.targetNs);
}

TEST(SitlLockstepUnittest, RepeatDoesNotAdvance)
{
    sitlLockstep_t lockstep;
    sitlLockstepInit(&lockstep, 0);
    sitlLockstepUpdate(&lockstep, 1.0, cycleNs);
    sitlLockstepUpdate(&lockstep, 1.001, cycleNs);
    const uint64_t targetNs = lockstep.targetNs;

    for (unsigned i = 0; i < 5; i++) {
        EXPECT_EQ(SITL_LOCKSTEP_REPEAT, sitlLockstepUpdate(&lockstep, 1.001, cycleNs));
        EXPECT_EQ(targetNs, lockstep.targetNs);
    }
    EXPECT_EQ(SITL_LOCKSTEP_STEP, sitlLockstepUpdate(&lockstep, 1.002, cycleNs));
    EXPECT_EQ(targetNs + 1000000, lockstep.targetNs);
}

TEST(SitlLockstepUnittest, OldPacketIsARepeat)
{
    sitlLockstep_t lockstep;
    sitlLockstepInit(&lockstep, 0);
    sitlLockstepUpdate(&lockstep, 100.0, cycleNs);
    sitlLockstepUpdate(&lockstep, 100.5, cycleNs);
    const uint64_t targetNs = lockstep.targetNs;

    // A duplicate or out-of-order packet up to a second old: no time, and the next step counts from the newest
    EXPECT_EQ(SITL_LOCKSTEP_REPEAT, sitlLockstepUpdate(&lockstep, 100.499, cycleNs));
    EXPECT_EQ(SITL_LOCKSTEP_REPEAT, sitlLockstepUpdate(&lockstep, 99.5, cycleNs));
    EXPECT_EQ(targetNs, lockstep.targetNs);
    EXPECT_EQ(SITL_LOCKSTEP_STEP, sitlLockstepUpdate(&lockstep, 100.501, cycleNs));
    EXPECT_EQ(targetNs + 1000000, lockstep.targetNs);
}

TEST(SitlLockstepUnittest, GoingBackRebases)
{
    sitlLockstep_t lockstep;
    sitlLockstepInit(&lockstep, 0);
    sitlLockstepUpdate(&lockstep, 100.0, cycleNs);
    sitlLockstepUpdate(&lockstep, 100.5, cycleNs);
    const uint64_t targetNs = lockstep.targetNs;

    // The simulator restarted (more than a second back): one cycle, never back
    EXPECT_EQ(SITL_LOCKSTEP_REBASE, sitlLockstepUpdate(&lockstep, 0.01, cycleNs));
    EXPECT_EQ(targetNs + cycleNs, lockstep.targetNs);
    // and the new timestamps move it from there
    EXPECT_EQ(SITL_LOCKSTEP_STEP, sitlLockstepUpdate(&lockstep, 0.02, cycleNs));
    EXPECT_EQ(targetNs + cycleNs + 10000000, lockstep.targetNs);
}

TEST(SitlLockstepUnittest, JumpOverASecondRebases)
{
    sitlLockstep_t lockstep;
    sitlLockstepInit(&lockstep, 0);
    sitlLockstepUpdate(&lockstep, 5.0, cycleNs);
    const uint64_t targetNs = lockstep.targetNs;

    EXPECT_EQ(SITL_LOCKSTEP_STEP, sitlLockstepUpdate(&lockstep, 6.0, cycleNs));
    EXPECT_EQ(targetNs + 1000000000, lockstep.targetNs);
    EXPECT_EQ(SITL_LOCKSTEP_REBASE, sitlLockstepUpdate(&lockstep, 7.001, cycleNs));
    EXPECT_EQ(targetNs + 1000000000 + cycleNs, lockstep.targetNs);
}

TEST(SitlLockstepUnittest, PausedPacketsHoldTheClock)
{
    sitlLockstep_t lockstep;
    sitlLockstepInit(&lockstep, 0);
    sitlLockstepUpdate(&lockstep, 5.0, cycleNs);
    sitlLockstepUpdate(&lockstep, 5.001, cycleNs);
    const uint64_t targetNs = lockstep.targetNs;

    // Paused with the timestamps running: no time
    EXPECT_TRUE(sitlLockstepHold(&lockstep, 5.002));
    EXPECT_TRUE(sitlLockstepHold(&lockstep, 5.5));
    EXPECT_FALSE(sitlLockstepHold(&lockstep, 5.1));  // delayed packet
    EXPECT_EQ(targetNs, lockstep.targetNs);
    // Resume from the newest paused timestamp.
    EXPECT_EQ(SITL_LOCKSTEP_STEP, sitlLockstepUpdate(&lockstep, 5.501, cycleNs));
    EXPECT_EQ(targetNs + 1000000, lockstep.targetNs);

    // Only an advancing packet can rebase the clock after a restart.
    EXPECT_FALSE(sitlLockstepHold(&lockstep, 0.01));
    EXPECT_EQ(SITL_LOCKSTEP_REBASE, sitlLockstepUpdate(&lockstep, 0.02, cycleNs));
    EXPECT_EQ(targetNs + 1000000 + cycleNs, lockstep.targetNs);
}

TEST(SitlLockstepUnittest, NotANumberIsARepeat)
{
    sitlLockstep_t lockstep;
    sitlLockstepInit(&lockstep, 0);
    sitlLockstepUpdate(&lockstep, 5.0, cycleNs);
    const uint64_t targetNs = lockstep.targetNs;
    volatile double big = 1e308;
    const double inf = big * 10.0;

    EXPECT_EQ(SITL_LOCKSTEP_REPEAT, sitlLockstepUpdate(&lockstep, inf - inf, cycleNs));
    EXPECT_EQ(SITL_LOCKSTEP_REPEAT, sitlLockstepUpdate(&lockstep, inf, cycleNs));
    EXPECT_EQ(targetNs, lockstep.targetNs);
}

// The main loop as sitl.c runs it: the gyro task runs when due, then the clock moves to its next start
static unsigned runTo(uint64_t *nowUs, uint32_t *nextGyroUs, uint32_t periodUs, uint64_t targetNs)
{
    unsigned cycles = 0;
    while (true) {
        if ((int32_t)(*nextGyroUs - (uint32_t)*nowUs) <= 0) {
            cycles++;
            *nextGyroUs += periodUs;
        }
        uint64_t nextUs = sitlLockstepNextUs(*nowUs, *nextGyroUs);
        if (nextUs == *nowUs) {
            nextUs++;
        }
        if (nextUs * 1000 > targetNs) {
            return cycles;
        }
        *nowUs = nextUs;
    }
}

static void expectCyclesPerStep(uint32_t periodUs, double stepS, const unsigned *expected, unsigned perSecond)
{
    sitlLockstep_t lockstep;
    uint64_t nowUs = 0xFFFF0000ULL;  // the scheduler's 32-bit time wraps during the run
    uint32_t nextGyroUs = (uint32_t)nowUs + periodUs;
    sitlLockstepInit(&lockstep, nowUs * 1000);

    // The first packet: one cycle
    double t = 77.0;
    EXPECT_EQ(SITL_LOCKSTEP_REBASE, sitlLockstepUpdate(&lockstep, t, periodUs * 1000ULL));
    EXPECT_EQ(1u, runTo(&nowUs, &nextGyroUs, periodUs, lockstep.targetNs));

    for (unsigned i = 0; i < 100; i++) {
        t = 77.0 + (i + 1) * stepS;
        sitlLockstepUpdate(&lockstep, t, periodUs * 1000ULL);
        EXPECT_EQ(expected[i % 4], runTo(&nowUs, &nextGyroUs, periodUs, lockstep.targetNs)) << "step " << i;
    }

    // A second of any steps runs the loop rate's cycles
    unsigned cycles = 0;
    const unsigned n = (unsigned)(1.0 / stepS + 0.5);
    const double t0 = t;
    for (unsigned i = 0; i < n; i++) {
        t = t0 + (i + 1) * stepS;
        sitlLockstepUpdate(&lockstep, t, periodUs * 1000ULL);
        cycles += runTo(&nowUs, &nextGyroUs, periodUs, lockstep.targetNs);
    }
    EXPECT_EQ(perSecond, cycles);
}

TEST(SitlLockstepUnittest, CyclesPerStepAtTheLoopRate)
{
    const unsigned one[4] = { 1, 1, 1, 1 };
    expectCyclesPerStep(1000, 0.001, one, 1000);       // 1 kHz, 1 ms steps
    const unsigned ten[4] = { 10, 10, 10, 10 };
    expectCyclesPerStep(1000, 0.010, ten, 1000);       // idle steps
    const unsigned quarter[4] = { 0, 0, 0, 1 };
    expectCyclesPerStep(1000, 0.00025, quarter, 1000); // partial steps add up
    const unsigned eight[4] = { 8, 8, 8, 8 };
    expectCyclesPerStep(125, 0.001, eight, 8000);      // 8 kHz
    const unsigned two[4] = { 2, 2, 2, 2 };
    expectCyclesPerStep(500, 0.001, two, 2000);        // 2 kHz
}

TEST(SitlLockstepUnittest, NextIsTheGyroStart)
{
    EXPECT_EQ(2000u, sitlLockstepNextUs(1000, 2000));
    EXPECT_EQ(1000u, sitlLockstepNextUs(1000, 1000));  // due: stay
    EXPECT_EQ(1000u, sitlLockstepNextUs(1000, 500));   // late: stay
    // across the scheduler's 32-bit wrap
    EXPECT_EQ(0x100000010ULL, sitlLockstepNextUs(0xFFFFFFF0ULL, 0x10));
}

TEST(SitlLockstepRcUnittest, ReorderedPacketDoesNotReplaceCurrentInput)
{
    sitlLockstepRc_t rc = {};
    ASSERT_TRUE(sitlLockstepRcReceive(&rc, 1, 1.0, 1000000000));
    sitlLockstepRcTimeout(&rc, 2, 1040000000);

    ASSERT_TRUE(sitlLockstepRcReceive(&rc, 3, 1.08, 1080000000));
    EXPECT_FALSE(sitlLockstepRcReceive(&rc, 3, 1.04, 1080000000));
    EXPECT_EQ(3u, rc.count);
    EXPECT_EQ(0u, rc.missing);
}

TEST(SitlLockstepRcUnittest, MissedReplyDoesNotSatisfyNextCount)
{
    sitlLockstepRc_t rc = {};
    ASSERT_TRUE(sitlLockstepRcReceive(&rc, 1, 1.0, 1000000000));
    sitlLockstepRcTimeout(&rc, 2, 1040000000);

    EXPECT_FALSE(sitlLockstepRcReceive(&rc, 3, 1.04, 1080000000));
    EXPECT_EQ(2u, rc.count);
    EXPECT_EQ(0u, rc.missing);
    ASSERT_TRUE(sitlLockstepRcReceive(&rc, 3, 1.08, 1080000000));
    EXPECT_EQ(3u, rc.count);
}

TEST(SitlLockstepRcUnittest, ConsecutiveTimeoutsRejectBothLateInputs)
{
    sitlLockstepRc_t rc = {};
    ASSERT_TRUE(sitlLockstepRcReceive(&rc, 1, 1.0, 1000000000));
    sitlLockstepRcTimeout(&rc, 2, 1040000000);
    sitlLockstepRcTimeout(&rc, 3, 1080000000);
    EXPECT_FALSE(sitlLockstepRcReceive(&rc, 4, 1.04, 1120000000));
    EXPECT_FALSE(sitlLockstepRcReceive(&rc, 4, 1.08, 1120000000));
    EXPECT_TRUE(sitlLockstepRcReceive(&rc, 4, 1.12, 1120000000));
    EXPECT_EQ(4u, rc.count);
    EXPECT_EQ(0u, rc.missing);
}

TEST(SitlLockstepRcUnittest, LateInputDoesNotRollBackUnchangedCount)
{
    sitlLockstepRc_t rc = {};
    ASSERT_TRUE(sitlLockstepRcReceive(&rc, 1, 1.0, 1000000000));
    sitlLockstepRcTimeout(&rc, 2, 1040000000);
    ASSERT_TRUE(sitlLockstepRcReceive(&rc, 3, 1.08, 1080000000));

    EXPECT_FALSE(sitlLockstepRcReceive(&rc, 3, 1.04, 1100000000));
    EXPECT_EQ(3u, rc.count);
    EXPECT_EQ(1080000000, rc.lastRcNs);
}

TEST(SitlLockstepRcUnittest, LaggedAndUntimedInputCanSatisfyCounts)
{
    sitlLockstepRc_t rc = {};
    ASSERT_TRUE(sitlLockstepRcReceive(&rc, 1, 0.96, 1000000000));
    sitlLockstepRcTimeout(&rc, 2, 1040000000);
    // With a one-step lag, 1.04 is the current RC sample.
    EXPECT_TRUE(sitlLockstepRcReceive(&rc, 3, 1.04, 1080000000));
    EXPECT_TRUE(sitlLockstepRcReceive(&rc, 4, 0.0, 1120000000));
    EXPECT_EQ(4u, rc.count);

    EXPECT_TRUE(sitlLockstepRcReceive(&rc, 0, 0.5, 0));
    EXPECT_EQ(5u, rc.count);
}

TEST(SitlLockstepRcUnittest, PausedInputCanRepeatATimestamp)
{
    sitlLockstepRc_t rc = {};
    ASSERT_TRUE(sitlLockstepRcReceive(&rc, 1, 1.0, 1000000000));
    sitlLockstepRcTimeout(&rc, 2, 1040000000);
    EXPECT_TRUE(sitlLockstepRcReceive(&rc, 3, 1.04, 0));
    EXPECT_TRUE(sitlLockstepRcReceive(&rc, 4, 1.04, 0));
    EXPECT_EQ(4u, rc.count);
}

TEST(SitlLockstepRcUnittest, RebaseStartsOneReplyBeforeAdvertisedCount)
{
    sitlLockstepRc_t rc = {};
    ASSERT_TRUE(sitlLockstepRcReceive(&rc, 1, 5.0, 5000000000LL));
    sitlLockstepRcBegin(&rc, 1, true);
    EXPECT_EQ(0u, rc.count);
    EXPECT_TRUE(sitlLockstepRcReceive(&rc, 1, 1.0, 1000000000));

    sitlLockstepRcTimeout(&rc, 5, 1040000000);
    ASSERT_NE(0u, rc.missing);
    sitlLockstepRcBegin(&rc, 101, true);
    EXPECT_EQ(100u, rc.count);
    EXPECT_EQ(0u, rc.missing);
    EXPECT_EQ(0, rc.lastRcNs);
    EXPECT_EQ(0, rc.missedFdmNs);
    EXPECT_TRUE(sitlLockstepRcReceive(&rc, 101, 0.5, 500000000));
    EXPECT_EQ(101u, rc.count);

    // The new sender can start with its radio off.
    sitlLockstepRcBegin(&rc, 0, true);
    EXPECT_EQ(0u, rc.count);
    sitlLockstepRcBegin(&rc, 1, false);
    EXPECT_TRUE(sitlLockstepRcReceive(&rc, 1, 0.1, 100000000));
    EXPECT_EQ(1u, rc.count);
}

TEST(SitlLockstepRcUnittest, TimeoutAtCounterWrapSkipsZero)
{
    sitlLockstepRc_t rc = {};
    rc.count = UINT32_MAX;
    sitlLockstepRcTimeout(&rc, 1, 1000000000);
    EXPECT_EQ(1u, rc.count);
    EXPECT_EQ(1u, rc.missing);
}
