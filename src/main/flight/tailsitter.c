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

#include "platform.h"

#if ENABLE_TAILSITTER

#include "build/debug.h"
#include "common/axis.h"
#include "common/maths.h"
#include "config/feature.h"
#include "fc/core.h"
#include "fc/rc.h"
#include "fc/rc_modes.h"
#include "fc/runtime_config.h"
#include "flight/failsafe.h"
#include "flight/imu.h"
#include "flight/flight_plan_nav.h"
#include "flight/mixer.h"
#include "flight/pid.h"
#include "flight/tailsitter.h"
#include "pg/tailsitter.h"
#include "rx/rx.h"
#include "sensors/acceleration.h"
#include "sensors/gyro.h"
#include "sensors/pitot.h"

typedef enum {
    TS_CRUISE, TS_TO_HOVER, TS_HOVER, TS_TO_CRUISE, TS_ABORTED, TS_RATE_RECOVERY, TS_HOVER_LOCKED
} tailsitterState_e;

typedef enum {
    TS_OK, TS_SENSOR, TS_CONFLICT, TS_RX, TS_STICK, TS_POWER, TS_TIMEOUT
} tailsitterExit_e;

static struct {
    tailsitterState_e state;
    tailsitterExit_e reason;
    bool wasArmed;
    bool settled;
    bool previousRequest;
    timeUs_t lastUpdate;
    timeUs_t transitionStart;
    timeUs_t recoveryStart;
    timeUs_t settledSince;
    float tilt;                 // Nose-up angle of the pilot frame in degrees.
    float sine;
    float cosine;
    float weight;               // Blend against the ordinary wing setpoint at the cruise end.
    float levelWeight;          // Blend against pilot ACRO at the hover end.
    vector3_t correction;       // Body rates from the outer attitude loop.
    vector3_t up;
} ts;

static struct {
    timeUs_t updatedAt;
    bool present;
    bool controlling;
    bool failed;
    bool hover;
    float rollDeg;
    float pitchDeg;
    float throttle;
} nav;

void tailsitterSetNav(timeUs_t now, bool hover, float rollDeg, float pitchDeg, float throttle)
{
    nav.updatedAt = now;
    nav.present = true;
    if (!floatIsFinite(rollDeg) || !floatIsFinite(pitchDeg) || !floatIsFinite(throttle) || throttle < 0.0f || throttle > 1.0f) {
        nav.failed = true;
        return;
    }
    nav.hover = hover;
    nav.rollDeg = constrainf(rollDeg, -90.0f, 90.0f);
    nav.pitchDeg = constrainf(pitchDeg, -90.0f, 90.0f);
    nav.throttle = throttle;
}

void tailsitterClearNav(void)
{
    nav.present = false;
    nav.failed = false;
}

bool tailsitterInHover(void)
{
    return ARMING_FLAG(ARMED) && (ts.state == TS_HOVER || ts.state == TS_HOVER_LOCKED);
}

bool tailsitterInCruise(void)
{
    return ARMING_FLAG(ARMED) && ts.state == TS_CRUISE;
}

bool tailsitterNavFailed(void)
{
    return nav.failed;
}

bool tailsitterHoverRequested(void)
{
    return tailsitterConfig()->enabled && isFixedWing() && IS_RC_MODE_ACTIVE(BOXTAILSITTERHOVER);
}

static const uint16_t navigationModes = GPS_RESCUE_MODE | AUTOPILOT_MODE | POS_HOLD_MODE | ALT_HOLD_MODE;
static const uint16_t incompatibleModes = HORIZON_MODE | MAG_MODE | HEADFREE_MODE | CHIRP_MODE | PASSTHRU_MODE | LAUNCH_MODE;

static bool modeConflict(bool navigating)
{
    return featureIsEnabled(FEATURE_3D) || FLIGHT_MODE(incompatibleModes)
        || IS_RC_MODE_ACTIVE(BOXLAUNCH) || IS_RC_MODE_ACTIVE(BOXLAUNCHCONTROL) || IS_RC_MODE_ACTIVE(BOXACROTRAINER)
        || IS_RC_MODE_ACTIVE(BOXFPVANGLEMIX) || IS_RC_MODE_ACTIVE(BOXCRASHFLIP) || IS_RC_MODE_ACTIVE(BOX3D)
        || IS_RC_MODE_ACTIVE(BOXHORIZON) || IS_RC_MODE_ACTIVE(BOXPASSTHRU)
        || (!navigating && (FLIGHT_MODE(navigationModes | FAILSAFE_MODE) || IS_RC_MODE_ACTIVE(BOXAUTOPILOT)
            || IS_RC_MODE_ACTIVE(BOXGPSRESCUE) || IS_RC_MODE_ACTIVE(BOXFAILSAFE)
            || IS_RC_MODE_ACTIVE(BOXALTHOLD) || IS_RC_MODE_ACTIVE(BOXPOSHOLD)));
}

static bool rescueOwnsAircraft(void)
{
#if ENABLE_RESCUE_PLAN
    return FLIGHT_MODE(AUTOPILOT_MODE) && flightPlanNavIsRescuePlanActive();
#else
    return false;
#endif
}

static bool readUp(timeUs_t now, vector3_t *up)
{
    const timeDelta_t age = cmpTimeUs(now, acc.lastSampleUs);
    if (!sensors(SENSOR_ACC) || !imuAttitudeIsFresh(now) || !acc.isAccelUpdatedAtLeastOnce
        || age < -2000 || age > 100000 || !accIsCalibrationComplete()) {
        return false;
    }
    for (int i = 0; i < XYZ_AXIS_COUNT; i++) {
        up->v[i] = rMat.m[NWU_U][i];
    }
    const float normSq = vector3NormSq(up);
    return floatIsFinite(normSq) && normSq > 0.98f && normSq < 1.02f;
}

static float hoverTilt(void)
{
    return 90.0f - tailsitterConfig()->thrustTrimDeg;
}

static float uprightDot(const vector3_t *up, float tilt)
{
    const float a = DEGREES_TO_RADIANS(tilt);
    return up->x * sin_approx(a) + up->z * cos_approx(a);
}

bool tailsitterCanArm(timeUs_t now)
{
    vector3_t up;
    const float tolerance = MIN(tailsitterConfig()->handoffAngleDeg, imuConfig()->small_angle);
    return tailsitterHoverRequested() && !modeConflict(false) && !failsafeIsActive() && rxAreFlightChannelsValid()
        && readUp(now, &up) && uprightDot(&up, hoverTilt()) >= cos_approx(DEGREES_TO_RADIANS(tolerance));
}

bool tailsitterActive(void)
{
    return ts.state == TS_TO_HOVER || ts.state == TS_HOVER || ts.state == TS_TO_CRUISE
        || ts.state == TS_RATE_RECOVERY || ts.state == TS_HOVER_LOCKED;
}

float tailsitterForwardFlightWeight(void)
{
    if (!tailsitterActive()) {
        return 1.0f;
    }
    return 1.0f - ts.weight * constrainf(ts.tilt / hoverTilt(), 0.0f, 1.0f);
}

static void abortTransition(tailsitterExit_e reason)
{
    ts.state = TS_ABORTED;
    ts.reason = reason;
    ts.weight = 0.0f;
}

// Bound only the automatic rate. The pilot retains the configured stick rates.
static void limitRate(vector3_t *rate, float limit)
{
    const float lengthSq = vector3NormSq(rate);
    if (lengthSq > sq(limit)) {
        vector3Scale(rate, rate, limit / sqrtf(lengthSq));
    }
}

static void enterRateRecovery(tailsitterExit_e reason, timeUs_t now)
{
    if (!tailsitterActive()) {
        ts.tilt = 0.0f;
    } else if (ts.state != TS_RATE_RECOVERY) {
        // At the cruise end the command was still blended with the body frame.
        ts.tilt *= ts.weight;
    }
    ts.sine = sin_approx(DEGREES_TO_RADIANS(ts.tilt));
    ts.cosine = cos_approx(DEGREES_TO_RADIANS(ts.tilt));
    if (reason == TS_STICK || reason == TS_SENSOR) {
        vector3Zero(&ts.correction);
    } else {
        vector3Scale(&ts.correction, &ts.correction, ts.levelWeight);
        limitRate(&ts.correction, 30.0f);
    }
    ts.recoveryStart = now;
    ts.state = TS_RATE_RECOVERY;
    ts.reason = reason;
    ts.levelWeight = 0.0f;
    ts.weight = 1.0f;
}

static bool sticksWithin(float limit)
{
    return getRcDeflectionAbs(FD_ROLL) <= limit && getRcDeflectionAbs(FD_PITCH) <= limit && getRcDeflectionAbs(FD_YAW) <= limit;
}

static bool pilotOverridesNav(void)
{
    // The navigation yaw controller can replace getRcDeflectionAbs(FD_YAW).
    // Read live receiver channels before that substitution.
    return fabsf(rcGetChannel(FD_ROLL)) > 0.8f || fabsf(rcGetChannel(FD_PITCH)) > 0.8f
        || fabsf(rcGetChannel(FD_YAW)) > 0.8f;
}

static bool tiltRateSettled(const vector3_t *up)
{
    const vector3_t rates = {.x = gyro.gyroADCf[X], .y = gyro.gyroADCf[Y], .z = gyro.gyroADCf[Z]};
    vector3_t tiltRate;
    vector3Cross(&tiltRate, &rates, up);  // Ignore yaw about earth up.
    return vector3NormSq(&tiltRate) < sq(35.0f);
}

static void startTransition(bool hover, timeUs_t now)
{
    ts.state = hover ? TS_TO_HOVER : TS_TO_CRUISE;
    ts.reason = TS_OK;
    ts.transitionStart = now;
    ts.settled = false;
}

static bool cruiseSpeedReady(void)
{
    if (!tailsitterConfig()->minAirspeedMs) {
        return true;
    }
#ifdef USE_PITOT
    return sensors(SENSOR_PITOT) && pitotIsCalibrated() && floatIsFinite(pitot.airspeed)
        && pitot.airspeed >= 100.0f * tailsitterConfig()->minAirspeedMs;
#else
    return false;
#endif
}

static vector3_t virtualToBody(float roll, float pitch, float yaw)
{
    return (vector3_t){.x = ts.cosine * roll + ts.sine * yaw, .y = pitch, .z = ts.cosine * yaw - ts.sine * roll};
}

static void updateFrame(timeUs_t now, const pidProfile_t *profile, float angleGain, bool request, bool justArmed, float dt)
{
    const tailsitterConfig_t *cfg = tailsitterConfig();
    const bool requestChanged = request != ts.previousRequest;
    ts.previousRequest = request;
    if (modeConflict(nav.controlling)) {
        abortTransition(TS_CONFLICT);
        return;
    }
    if (!readUp(now, &ts.up)) {
        vector3Zero(&ts.up);
        enterRateRecovery(TS_SENSOR, now);
        return;
    }

    const bool angle = nav.controlling || FLIGHT_MODE(ANGLE_MODE);
    const float hover = hoverTilt();
    const float cruise = angle ? -profile->angle_pitch_offset * 0.1f : 0.0f;
    const float gate = cos_approx(DEGREES_TO_RADIANS(cfg->handoffAngleDeg));
    const float throttlePercent = nav.controlling ? nav.throttle * 100.0f : calculateThrottlePercentAbs();
    const bool powered = throttlePercent >= cfg->minThrottlePercent;
    if (ts.state == TS_ABORTED && nav.controlling) {
        // The navigation mode can precede its first command by one scheduler tick.
        // Re-acquire the measured geometry before declaring either endpoint.
        ts.tilt = constrainf(RADIANS_TO_DEGREES(atan2_approx(ts.up.x, ts.up.z)), cruise, hover);
        ts.weight = 1.0f;
        ts.levelWeight = 1.0f;
        startTransition(request, now);
    } else if (ts.state == TS_RATE_RECOVERY) {
        if (!requestChanged || !powered || !sticksWithin(0.15f) || getMotorMixRange() >= 1.0f || !tiltRateSettled(&ts.up)) {
            return;
        }
        const float measured = constrainf(RADIANS_TO_DEGREES(atan2_approx(ts.up.x, ts.up.z)), cruise, hover);
        if (uprightDot(&ts.up, measured) < gate) {
            return;
        }
        ts.tilt = measured;
        startTransition(request, now);
    } else if (ts.state == TS_CRUISE && request) {
        if (justArmed && uprightDot(&ts.up, hover) >= gate) {
            ts.state = TS_HOVER;
            ts.weight = 1.0f;
            ts.levelWeight = angle;
            ts.tilt = hover;
        } else if (!powered) {
            abortTransition(TS_POWER);
            return;
        } else {
            ts.tilt = constrainf(RADIANS_TO_DEGREES(atan2_approx(ts.up.x, ts.up.z)), cruise, hover);
            // Outside the cruise envelope, stock cruise ANGLE can have a large pitch error.
            ts.weight = nav.controlling && uprightDot(&ts.up, cruise) < gate ? 1.0f : 0.0f;
            startTransition(true, now);
        }
    } else if (ts.state == TS_HOVER_LOCKED && request) {
        ts.state = TS_HOVER;
        ts.reason = TS_OK;
    } else if (ts.state == TS_HOVER && !request && !powered) {
        ts.state = TS_HOVER_LOCKED;
        ts.reason = TS_POWER;
    } else if ((ts.state == TS_HOVER || ts.state == TS_TO_HOVER) && !request) {
        startTransition(false, now);
    } else if (ts.state == TS_TO_CRUISE && request) {
        startTransition(true, now);
    }

    if (ts.state == TS_HOVER_LOCKED && !nav.controlling && !sticksWithin(0.8f)) {
        enterRateRecovery(TS_STICK, now);
        return;
    }
    const bool transition = ts.state == TS_TO_HOVER || ts.state == TS_TO_CRUISE;
    float pitchRate = 0.0f;
    // Spend 0.25 s blending the outer controller in or out. Never reset the body I terms here.
    const float blendStep = 4.0f * dt;
    ts.weight = fminf(1.0f, ts.weight + blendStep);
    ts.levelWeight = (transition || angle) ? fminf(1.0f, ts.levelWeight + blendStep) : fmaxf(0.0f, ts.levelWeight - blendStep);
    if (transition) {
        if (!nav.controlling && !sticksWithin(0.8f)) {
            enterRateRecovery(TS_STICK, now);
            return;
        }
        if (!powered) {
            enterRateRecovery(TS_POWER, now);
            return;
        }
        if (cmpTimeUs(now, ts.transitionStart) > cfg->timeoutSeconds * 1000000) {
            enterRateRecovery(TS_TIMEOUT, now);
            return;
        }
        const float goal = request ? hover : cruise;
        const float rate = request ? cfg->rateToHover : cfg->rateToCruise;
        if (uprightDot(&ts.up, ts.tilt) >= gate && getMotorMixRange() < 1.0f) {
            const float delta = constrainf(goal - ts.tilt, -rate * dt, rate * dt);
            ts.tilt += delta;
            pitchRate = -delta / dt;
        }
        const bool reached = tiltRateSettled(&ts.up) && fabsf(ts.tilt - goal) < 0.01f && uprightDot(&ts.up, goal) >= gate
            && getMotorMixRange() < 1.0f && (request || cruiseSpeedReady());
        if (!reached) {
            ts.settled = false;
        } else if (!ts.settled) {
            ts.settledSince = now;
            ts.settled = true;
        } else {
            const float handover = constrainf(cmpTimeUs(now, ts.settledSince) * 0.000004f, 0.0f, 1.0f);
            if (!request) {
                ts.weight = 1.0f - handover;
            } else if (!angle) {
                ts.levelWeight = 1.0f - handover;
            }
            if (handover == 1.0f) {
                ts.state = request ? TS_HOVER : TS_CRUISE;
            }
        }
    }

    const float tilt = DEGREES_TO_RADIANS(ts.tilt);
    ts.sine = sin_approx(tilt);
    ts.cosine = cos_approx(tilt);
    // In transit keep the virtual thrust axis upright. In hover ANGLE apply a bounded lean cone.
    float roll = 0.0f, pitch = 0.0f;
    if (angle && (ts.state == TS_HOVER || ts.state == TS_HOVER_LOCKED)) {
        roll = nav.controlling ? nav.rollDeg / cfg->hoverAngleDeg : getRcDeflection(FD_ROLL);
        // Navigation uses nose-up positive. Betaflight pitch rates use nose-down positive.
        pitch = nav.controlling ? -nav.pitchDeg / cfg->hoverAngleDeg : getRcDeflection(FD_PITCH);
        const float scale = DEGREES_TO_RADIANS(cfg->hoverAngleDeg) / fmaxf(1.0f, sqrtf(sq(roll) + sq(pitch)));
        roll *= scale;
        pitch *= scale;
    }
    const vector3_t target = virtualToBody(-sin_approx(pitch), cos_approx(pitch) * sin_approx(roll), cos_approx(pitch) * cos_approx(roll));
    vector3Cross(&ts.correction, &target, &ts.up);
    vector3Scale(&ts.correction, &ts.correction, RADIANS_TO_DEGREES(angleGain));
    ts.correction.y += pitchRate;
    if (transition) {
        const float pathRate = request ? cfg->rateToHover : cfg->rateToCruise;
        limitRate(&ts.correction, 1.5f * pathRate);
    }
}

void tailsitterUpdate(timeUs_t now, const pidProfile_t *profile, float angleGain, tailsitterCommand_t *command)
{
    command->weight = 0.0f;
    command->navigation = false;
    if (!tailsitterConfig()->enabled || !isFixedWing() || !ARMING_FLAG(ARMED)) {
        ts.state = TS_CRUISE;
        ts.reason = TS_OK;
        DEBUG_SET(DEBUG_TAILSITTER, 0, TS_CRUISE);  //!< Controller state
        DEBUG_SET(DEBUG_TAILSITTER, 3, TS_OK);      //!< Last abort reason
        nav.controlling = false;
        tailsitterClearNav();
        ts.wasArmed = false;
        ts.previousRequest = false;
        ts.levelWeight = 0.0f;
        return;
    }

    const bool justArmed = !ts.wasArmed;
    ts.wasArmed = true;
    const bool previousNav = nav.controlling;
    const bool failsafeActing = failsafeIsActive() || FLIGHT_MODE(FAILSAFE_MODE) || IS_RC_MODE_ACTIVE(BOXFAILSAFE);
    const bool receiverFault = !rxAreFlightChannelsValid() || failsafeActing;
    const bool navigationSelected = FLIGHT_MODE(navigationModes);
    // Before failsafe stage 2 an established pilot hover keeps its frame on the rxfail sticks.
    // Handing a nose-up aircraft to the wing controller would pitch it toward level.
    const bool linkGap = receiverFault && !failsafeActing && !navigationSelected && !previousNav
        && (ts.state == TS_HOVER || ts.state == TS_HOVER_LOCKED);
    const timeDelta_t navAge = cmpTimeUs(now, nav.updatedAt);
    if (nav.present && !navigationSelected && !previousNav && navAge >= 150000) {
        nav.present = false;
    }
    const bool freshNav = nav.present && !nav.failed && navAge >= -2000 && navAge < 150000;
    const bool rescue = freshNav && receiverFault && rescueOwnsAircraft();
    nav.controlling = navigationSelected && freshNav && (!receiverFault || rescue) && !modeConflict(true)
        && (!rxAreFlightChannelsValid() || !pilotOverridesNav());
    if (nav.present && (navigationSelected || previousNav) && !nav.controlling) {
        nav.failed = true;
    }
    // Substituted aux values must not start a transition during the gap.
    const bool request = nav.controlling ? nav.hover : linkGap ? ts.previousRequest : IS_RC_MODE_ACTIVE(BOXTAILSITTERHOVER);
    const bool navChanged = previousNav != nav.controlling;
    if (previousNav && !nav.controlling && !navigationSelected && !receiverFault
        && (ts.state == TS_TO_CRUISE || ts.state == TS_TO_HOVER)) {
        // Freeze the pilot frame only partway through a rotation. In established
        // hover, restore the pilot's selected ACRO/ANGLE and configuration.
        enterRateRecovery(TS_STICK, now);
        ts.previousRequest = request;
    }
    const bool adoptNav = nav.controlling && navChanged && ts.state == TS_ABORTED;
    if (!request && !adoptNav && (ts.state == TS_CRUISE || ts.state == TS_ABORTED)) {
        ts.state = TS_CRUISE;
        DEBUG_SET(DEBUG_TAILSITTER, 0, TS_CRUISE);  //!< Controller state
        ts.levelWeight = 0.0f;
        ts.previousRequest = false;
        return;
    }

    const bool receiverAbort = receiverFault && !rescue && !linkGap;
    if (receiverAbort || FLIGHT_MODE(incompatibleModes) || (navigationSelected && !nav.controlling)) {
        abortTransition(receiverAbort ? TS_RX : TS_CONFLICT);
        DEBUG_SET(DEBUG_TAILSITTER, 0, ts.state);   //!< Controller state
        DEBUG_SET(DEBUG_TAILSITTER, 3, ts.reason);  //!< Last abort reason
        return;
    }
    const timeDelta_t elapsed = cmpTimeUs(now, ts.lastUpdate);
    if (justArmed || navChanged || elapsed >= 10000 || elapsed < 0) {
        const float dt = constrainf(elapsed * 1e-6f, 0.001f, 0.025f);
        ts.lastUpdate = now;
        if (ts.state != TS_ABORTED || adoptNav) {
            updateFrame(now, profile, angleGain, request, justArmed, dt);
        }
        DEBUG_SET(DEBUG_TAILSITTER, 0, ts.state);                       //!< Controller state
        DEBUG_SET(DEBUG_TAILSITTER, 1, lrintf(ts.tilt * 10.0f));         //!< Reference nose-up angle [unit:0.1deg]
        DEBUG_SET(DEBUG_TAILSITTER, 2, lrintf(ts.up.x * 1000.0f));       //!< Vertical projection of the nose [unit:0.001]
        DEBUG_SET(DEBUG_TAILSITTER, 3, ts.reason);                      //!< Last abort reason
        DEBUG_SET(DEBUG_TAILSITTER, 4, nav.controlling ? lrintf(100.0f * nav.throttle) : calculateThrottlePercentAbs());  //!< Commanded throttle [unit:%]
    }
    if (nav.controlling && (ts.state == TS_ABORTED || ts.state == TS_RATE_RECOVERY || ts.state == TS_HOVER_LOCKED)) {
        nav.failed = true;
        nav.controlling = false;
        return;
    }
    if (!tailsitterActive()) {
        return;
    }

    command->navigation = nav.controlling;
    command->weight = ts.weight;
    if (nav.controlling) {
        command->rate = ts.correction;
        vector3Zero(&command->feedforward);
        return;
    }
    const float manual = 1.0f - ts.levelWeight;
    const float yawRate = getSetpointRate(FD_YAW);
    command->rate = virtualToBody(manual * getSetpointRate(FD_ROLL), manual * getSetpointRate(FD_PITCH), manual * yawRate);
    if (ts.state == TS_RATE_RECOVERY) {
        // The pilot frame is fixed. No gravity or attitude data enters the rate command.
        const timeDelta_t age = cmpTimeUs(now, ts.recoveryStart);
        if (age < 0 || age >= 250000 || !sticksWithin(0.8f)) {
            vector3Zero(&ts.correction);
        } else {
            const float remaining = 1.0f - age * 0.000004f;
            for (int i = 0; i < XYZ_AXIS_COUNT; i++) {
                command->rate.v[i] += remaining * ts.correction.v[i];
            }
        }
    } else {
        for (int i = 0; i < XYZ_AXIS_COUNT; i++) {
            command->rate.v[i] += ts.levelWeight * (ts.correction.v[i] + ts.up.v[i] * yawRate);
        }
    }
#ifdef USE_FEEDFORWARD
    command->feedforward = virtualToBody(manual * getFeedforward(FD_ROLL), manual * getFeedforward(FD_PITCH), manual * getFeedforward(FD_YAW));
#endif
}

#endif
