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

#pragma once

#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#define SITL_RATE_WARMUP_SECONDS 0.1
#define SITL_RATE_WINDOW_SECONDS 0.025
#define SITL_RATE_FILTER_WEIGHT 0.1
#define SITL_PAUSE_SECONDS 0.1

typedef struct sitlRateEstimator_s {
    double simulatedInterval;
    double realInterval;
    double warmupSimulatedTime;
    double warmupRealTime;
    double windowSimulatedTime;
    double windowRealTime;
    double stillRealTime;
    unsigned warmupSamples;
    bool initialized;
} sitlRateEstimator_t;

static inline void sitlRateEstimatorReset(sitlRateEstimator_t *estimator)
{
    estimator->simulatedInterval = 0.0;
    estimator->realInterval = 0.0;
    estimator->warmupSimulatedTime = 0.0;
    estimator->warmupRealTime = 0.0;
    estimator->windowSimulatedTime = 0.0;
    estimator->windowRealTime = 0.0;
    estimator->stillRealTime = 0.0;
    estimator->warmupSamples = 0;
    estimator->initialized = false;
}

static inline bool sitlRateEstimatorUpdate(sitlRateEstimator_t *estimator, double deltaSim, double deltaReal, double *rate)
{
    // Exclude slow simulator intervals without discarding warm-up progress.
    if (deltaSim < 0.0 || deltaSim >= 0.02 || deltaReal < 0.0) {
        estimator->stillRealTime = 0.0;
        return false;
    }

    // A repeated timestamp keeps its real time for the next step, a pause does not
    if (deltaSim == 0.0) {
        estimator->stillRealTime += deltaReal;
        return false;
    }
    if (estimator->stillRealTime < SITL_PAUSE_SECONDS) {
        deltaReal += estimator->stillRealTime;
    }
    estimator->stillRealTime = 0.0;

    // Whole windows, so packets in bursts count as much as evenly spaced ones
    estimator->windowSimulatedTime += deltaSim;
    estimator->windowRealTime += deltaReal;
    if (estimator->windowRealTime + 1e-12 < SITL_RATE_WINDOW_SECONDS) {
        return false;
    }
    deltaSim = estimator->windowSimulatedTime;
    deltaReal = estimator->windowRealTime;
    estimator->windowSimulatedTime = 0.0;
    estimator->windowRealTime = 0.0;

    if (!estimator->initialized) {
        // Start from an interval average so an early packet burst cannot set an
        // extreme rate before the filter has a representative real-time span.
        estimator->warmupSimulatedTime += deltaSim;
        estimator->warmupRealTime += deltaReal;
        estimator->warmupSamples++;

        if (estimator->warmupRealTime + 1e-12 < SITL_RATE_WARMUP_SECONDS) {
            return false;
        }

        estimator->simulatedInterval = estimator->warmupSimulatedTime / estimator->warmupSamples;
        estimator->realInterval = estimator->warmupRealTime / estimator->warmupSamples;
        estimator->initialized = true;
    } else {
        // Filter both intervals before division. Filtering their ratio would
        // still let one near-zero real interval create an unbounded sample.
        estimator->simulatedInterval += (deltaSim - estimator->simulatedInterval) * SITL_RATE_FILTER_WEIGHT;
        estimator->realInterval += (deltaReal - estimator->realInterval) * SITL_RATE_FILTER_WEIGHT;
    }

    if (estimator->realInterval <= 0.0) {
        return false;
    }

    *rate = estimator->simulatedInterval / estimator->realInterval;
    return true;
}

typedef struct sitlPause_s {
    double stillRealTime;
    bool paused;
    bool flagged;  // the simulator said so (SITL_FDM_FLAG_PAUSED)
} sitlPause_t;

// Paused: the timestamp did not change for SITL_PAUSE_SECONDS. Returns true when the state changes
static inline bool sitlPauseUpdate(sitlPause_t *pause, double deltaSim, double deltaReal)
{
    const bool wasPaused = pause->paused;

    if (deltaSim < 0.0) {
        return false;  // the simulator restarted: not a pause
    }
    if (deltaSim > 0.0) {
        pause->stillRealTime = 0.0;
        pause->paused = false;
    } else {
        pause->stillRealTime += deltaReal;
        pause->paused = pause->stillRealTime >= SITL_PAUSE_SECONDS;
    }

    return pause->paused != wasPaused;
}

// Returns true when there was a pause to end
static inline bool sitlPauseEnd(sitlPause_t *pause)
{
    const bool wasPaused = pause->paused;

    pause->paused = false;
    pause->flagged = false;
    pause->stillRealTime = 0.0;

    return wasPaused;
}

// As sitlPauseUpdate, and a packet flagged paused (SITL_FDM_FLAG_PAUSED) pauses at once; the first packet without
// the flag ends that pause. A simulator that never sets the flag gets sitlPauseUpdate's detection alone
static inline bool sitlPauseUpdateFlagged(sitlPause_t *pause, bool flagged, double deltaSim, double deltaReal)
{
    const bool wasPaused = pause->paused;

    if (flagged) {
        pause->paused = true;
        pause->flagged = true;
        pause->stillRealTime = 0.0;
        return !wasPaused;
    }
    if (pause->flagged) {
        return sitlPauseEnd(pause);
    }
    sitlPauseUpdate(pause, deltaSim, deltaReal);

    return pause->paused != wasPaused;
}

typedef struct sitlClock_s {
    uint64_t realNs;  // real time of the last update
    uint64_t simNs;
} sitlClock_t;

// Runs the clock to realNs at *rate, frozen while paused. A paused simulator that sends nothing until resumeNs
// has quit: the clock runs again at real time from resumeNs. Returns true when that ends the pause
static inline bool sitlClockUpdate(sitlClock_t *clock, sitlPause_t *pause, double *rate, uint64_t realNs, uint64_t resumeNs)
{
    bool resumed = false;

    if (pause->paused && realNs > resumeNs) {
        if (clock->realNs < resumeNs) {
            clock->realNs = resumeNs;
        }
        resumed = sitlPauseEnd(pause);
        *rate = 1.0;
    }
    if (realNs > clock->realNs) {
        if (!pause->paused) {
            clock->simNs += (uint64_t)((realNs - clock->realNs) * *rate);
        }
        clock->realNs = realNs;
    }

    return resumed;
}

// Lockstep (--lockstep): the Betaflight clock moves only with the simulator's timestamps

#define SITL_LOCKSTEP_MAX_STEP_SECONDS 1.0

typedef enum {
    SITL_LOCKSTEP_REPEAT,  // the same timestamp again (a resend) or an older one: the clock stays
    SITL_LOCKSTEP_STEP,    // the clock moved as much as the timestamp
    SITL_LOCKSTEP_REBASE,  // the first timestamp, one going back or a jump: the clock moved one cycle
} sitlLockstepResult_e;

typedef struct sitlLockstep_s {
    uint64_t targetNs;     // the Betaflight clock the main loop runs to
    int64_t timestampNs;   // the simulator's last timestamp
    bool started;
} sitlLockstep_t;

static inline void sitlLockstepInit(sitlLockstep_t *lockstep, uint64_t nowNs)
{
    lockstep->targetNs = nowNs;
    lockstep->timestampNs = 0;
    lockstep->started = false;
}

static inline bool sitlLockstepTimestampNs(double timestamp, int64_t *ns)
{
    // -ffast-math lets the compiler drop isfinite() and NaN compares: test the bits
    uint64_t bits;
    memcpy(&bits, &timestamp, sizeof(bits));
    if ((bits & 0x7ff0000000000000ULL) == 0x7ff0000000000000ULL || timestamp <= -1e9 || timestamp >= 1e9) {
        return false;
    }
    *ns = (int64_t)(timestamp * 1e9 + (timestamp < 0.0 ? -0.5 : 0.5));
    return true;
}

// A timestamp later than the last one moves the clock as much. One up to SITL_LOCKSTEP_MAX_STEP_SECONDS earlier
// is an old packet (a duplicate, out of order): the clock stays. The first one, one going back further (the
// simulator restarted) and one more than SITL_LOCKSTEP_MAX_STEP_SECONDS later (a pump handing over to a flight)
// rebase: the clock moves one cycle (cycleNs), so a single cycle runs on the new values. It never goes back.
static inline sitlLockstepResult_e sitlLockstepUpdate(sitlLockstep_t *lockstep, double timestamp, uint64_t cycleNs)
{
    int64_t timestampNs;
    if (!sitlLockstepTimestampNs(timestamp, &timestampNs)) {
        return SITL_LOCKSTEP_REPEAT;
    }
    const int64_t deltaNs = timestampNs - lockstep->timestampNs;

    const int64_t maxStepNs = (int64_t)(SITL_LOCKSTEP_MAX_STEP_SECONDS * 1e9);
    if (lockstep->started && deltaNs <= 0 && deltaNs >= -maxStepNs) {
        return SITL_LOCKSTEP_REPEAT;
    }
    lockstep->timestampNs = timestampNs;
    if (!lockstep->started || deltaNs < 0 || deltaNs > maxStepNs) {
        lockstep->started = true;
        lockstep->targetNs += cycleNs;
        return SITL_LOCKSTEP_REBASE;
    }
    lockstep->targetNs += (uint64_t)deltaNs;
    return SITL_LOCKSTEP_STEP;
}

// Hold the clock and count the next step from the newest paused timestamp.
static inline bool sitlLockstepHold(sitlLockstep_t *lockstep, double timestamp)
{
    int64_t timestampNs;
    if (!sitlLockstepTimestampNs(timestamp, &timestampNs) || (lockstep->started && timestampNs < lockstep->timestampNs)) {
        return false;
    }
    lockstep->timestampNs = timestampNs;
    return true;
}

typedef struct {
    uint32_t count;
    uint32_t missing;
    int64_t lastRcNs;
    int64_t missedFdmNs;
    bool matchedFdmTime;
} sitlLockstepRc_t;

static inline void sitlLockstepRcBegin(sitlLockstepRc_t *rc, uint32_t sent, bool rebased)
{
    if (!sent) {
        const uint32_t count = rebased ? 0 : rc->count;
        memset(rc, 0, sizeof(*rc));
        rc->count = count;
    } else if (rebased || (int32_t)(sent - rc->count) < 0) {
        memset(rc, 0, sizeof(*rc));
        if (rebased) {
            // A new clock can start at any count. Wait for its current RC, not its history.
            rc->count = sent - 1;
        }
    }
}

static inline void sitlLockstepRcTimeout(sitlLockstepRc_t *rc, uint32_t sent, int64_t fdmNs)
{
    rc->missing += sent - rc->count - (sent < rc->count); // The sender skips zero on wraparound.
    rc->count = sent;
    rc->missedFdmNs = rc->matchedFdmTime ? fdmNs : 0;
}

// Zero FDM time here means there is no advancing counted step to pair with RC.
static inline bool sitlLockstepRcReceive(sitlLockstepRc_t *rc, uint32_t sent, double timestamp, int64_t fdmNs)
{
    if (sent) {
        int64_t rcNs;
        if (!sitlLockstepTimestampNs(timestamp, &rcNs)) {
            rcNs = 0;
        }
        // A late packet must not satisfy a new count or replace a newer input.
        if (rcNs && ((rc->lastRcNs && rcNs < rc->lastRcNs)
            || (fdmNs && rc->missing && rc->missedFdmNs && rcNs <= rc->missedFdmNs))) {
            if (rc->missing) {
                rc->missing--;
            }
            return false;
        }
        rc->lastRcNs = rcNs;
        if (fdmNs) {
            rc->matchedFdmTime = rcNs == fdmNs;
        }
    } else {
        rc->lastRcNs = 0;
        rc->matchedFdmTime = false;
        rc->missedFdmNs = 0;
    }
    rc->count = rc->count == UINT32_MAX ? 1 : rc->count + 1;
    return true;
}

// The main loop's clock after the passes at nowUs: the gyro task's next start (nextGyroUs, the scheduler's 32-bit
// time), or nowUs while it is due
static inline uint64_t sitlLockstepNextUs(uint64_t nowUs, uint32_t nextGyroUs)
{
    const int32_t aheadUs = (int32_t)(nextGyroUs - (uint32_t)nowUs);
    return aheadUs > 0 ? nowUs + (uint64_t)aheadUs : nowUs;
}
