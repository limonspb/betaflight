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

#include <math.h>

#include "platform.h"

#if ENABLE_TAILSITTER

#include "build/debug.h"
#include "common/axis.h"
#include "common/maths.h"
#include "config/feature.h"
#include "drivers/time.h"
#include "fc/core.h"
#include "fc/rc.h"
#include "fc/rc_modes.h"
#include "fc/runtime_config.h"
#include "flight/failsafe.h"
#include "flight/imu.h"
#include "flight/launch_wing.h"
#include "flight/mixer.h"
#include "flight/pid.h"
#include "flight/tailsitter.h"
#include "pg/tailsitter.h"
#include "rx/rx.h"
#include "sensors/acceleration.h"
#include "sensors/gyro.h"

typedef enum {
    TS_OK, TS_SENSOR, TS_CONFLICT, TS_RX
} tailsitterExit_e;

#define HANDOFF_ANGLE_DEG 10
#define HANDOVER_TIME_US 250000
#define FRAME_INTERVAL_US 10000

static struct {
    tailsitterState_e state;
    tailsitterExit_e reason;
    bool wasArmed;
    bool settled;
    bool previousRequest;
    bool waitForHoverRelease;
    timeUs_t lastUpdate;
    bool assisted;
    bool paused;
    timeUs_t settledSince;
    float handoverStartWeight;
    bool knife;
    float bank;
    float lean;                     // Cross-course tilt remaining from the start of the departure.
    float rollStartDeg;
    vector2_t course;
    float tilt;                 // Nose-up angle of the pilot frame in degrees.
    float weight;               // Blend against the ordinary wing setpoint at the cruise end.
    vector3_t correction;       // Body rates from the outer attitude loop.
    vector3_t up;
} ts;

tailsitterState_e tailsitterState(void)
{
    return ts.state;
}

bool tailsitterInHover(void)
{
    return ARMING_FLAG(ARMED) && ts.state == TS_HOVER;
}

bool tailsitterInCruise(void)
{
    return ARMING_FLAG(ARMED) && ts.state == TS_CRUISE;
}

static const uint16_t navigationModes = GPS_RESCUE_MODE | AUTOPILOT_MODE | POS_HOLD_MODE | ALT_HOLD_MODE;
static const uint16_t incompatibleModes = CHIRP_MODE | LAUNCH_MODE;

// The FAILSAFE box can rise one RX cycle before channel validity changes.
// Stage two and kill are owned by the failsafe state machine.
static bool pilotLinkGap(void)
{
    return !rxAreFlightChannelsValid() || IS_RC_MODE_ACTIVE(BOXFAILSAFE);
}

static bool hoverSwitchAssigned;

void tailsitterSetSwitchAssigned(bool assigned)
{
    hoverSwitchAssigned = assigned;
}

bool tailsitterConfigured(void)
{
    return isFixedWing() && hoverSwitchAssigned;
}

static bool hoverSwitchOn(void)
{
    // In flight never use a substituted AUX value. Before arming, the
    // receiver check reports signal loss independently of the switch.
    return ARMING_FLAG(ARMED) && pilotLinkGap() ? tailsitterActive() && ts.previousRequest : IS_RC_MODE_ACTIVE(BOXTAILSITTERHOVER);
}

// Reject stale acceleration even if the gyro still updates the attitude.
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

// RC and altitude hold can read the switch before the first PID tick after handback.
static bool atCruiseHandback(void)
{
    if (ts.state != TS_ABORTED) {
        return ts.state == TS_CRUISE;
    }
    vector3_t up;
    if (!readUp(micros(), &up)) {
        // Keep physical axes in ACRO and let ANGLE fall back to gyro rates.
        return !FLIGHT_MODE(ANGLE_MODE);
    }
    // A banked wing can still be flying forward. Exclude inverted attitudes.
    return up.x < 0.70710678f && up.z > 0.0f;
}

bool tailsitterHoverRequested(void)
{
    const bool blocked = ARMING_FLAG(ARMED) && ts.waitForHoverRelease && atCruiseHandback();
    return tailsitterConfigured() && !blocked && hoverSwitchOn();
}

bool tailsitterUsesHoverFrame(void)
{
    return tailsitterHoverRequested() || (ARMING_FLAG(ARMED) && tailsitterActive());
}

static bool modeConflict(void)
{
    if (featureIsEnabled(FEATURE_3D) || FLIGHT_MODE(incompatibleModes) || FLIGHT_MODE(navigationModes | FAILSAFE_MODE)) {
        return true;
    }
    if (pilotLinkGap()) {
        return false; // AUX values can be substituted during stage one.
    }
    // A launch can only be latched at arm. The switch may stay on after launch.
    if (IS_RC_MODE_ACTIVE(BOXLAUNCH)) {
        if (!ARMING_FLAG(ARMED)) {
            return true;
        }
#ifdef USE_LAUNCH_WING
        if (launchWingLatched() && !launchWingIsTerminal()) {
            return true;
        }
#endif
    }
    return IS_RC_MODE_ACTIVE(BOXLAUNCHCONTROL)
        || IS_RC_MODE_ACTIVE(BOXCRASHFLIP) || IS_RC_MODE_ACTIVE(BOX3D);
}

static float uprightDot(const vector3_t *up, float tilt)
{
    const float a = DEGREES_TO_RADIANS(tilt);
    return up->x * sin_approx(a) + up->z * cos_approx(a);
}

uint32_t tailsitterArmingBlocker(timeUs_t now)
{
    if (!rxAreFlightChannelsValid()) {
        return ARMING_DISABLED_RX_FAILSAFE;
    }
    if (failsafeIsActive()) {
        return ARMING_DISABLED_FAILSAFE;
    }
    if (FLIGHT_MODE(FAILSAFE_MODE)) {
        return ARMING_DISABLED_BOXFAILSAFE;
    }
    vector3_t up;
    if (modeConflict() || !readUp(now, &up)) {
        return ARMING_DISABLED_TAIL_MODE;
    }
    const unsigned limit = imuConfig()->small_angle;
    const float minCos = cos_approx(DEGREES_TO_RADIANS(limit));
    // A pilot can rearm in hover while the wing is still level.
    const bool levelWing = hoverSwitchAssigned && up.z > minCos;
    return limit == IMU_SMALL_ANGLE_MAX || levelWing || uprightDot(&up, tailsitterHoverTiltDeg()) > minCos
        ? 0 : ARMING_DISABLED_ANGLE;
}

bool tailsitterActive(void)
{
    return ts.state == TS_TO_HOVER || ts.state == TS_HOVER || ts.state == TS_TO_CRUISE
        || ts.state == TS_RATE_RECOVERY;
}

float tailsitterForwardFlightWeight(void)
{
    if (!tailsitterActive()) {
        return 1.0f;
    }
    return 1.0f - ts.weight * constrainf(ts.tilt / tailsitterHoverTiltDeg(), 0.0f, 1.0f);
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

float tailsitterReferenceAngleDeg(void)
{
    return tailsitterActive() ? ts.tilt * ts.weight : 0.0f;
}

static void enterRateRecovery(tailsitterExit_e reason)
{
    if (!ts.knife) {
        ts.tilt = tailsitterReferenceAngleDeg();
    }
    ts.state = TS_RATE_RECOVERY;
    ts.reason = reason;
    ts.weight = 1.0f;
    vector3Zero(&ts.correction);
    DEBUG_SET(DEBUG_TAILSITTER, 5, 0);  //!< Accepted pitch rate [unit:0.1dps]
}

// Pilot orientation rotates the sticks about the virtual vertical, never the attitude estimate.
static vector2_t orientPilot(float roll, float pitch, float progress)
{
    const unsigned orientation = tailsitterConfig()->pilotOrientation;
    vector2_t result = { .x = roll, .y = pitch };
    if (orientation != TAILSITTER_BELLY && progress > 0.0f) {
        const float sign = orientation == TAILSITTER_LEFT_WING ? 1.0f : -1.0f;
        if (progress >= 1.0f) {
            result.x = -sign * pitch;
            result.y = sign * roll;
        } else {
            vector2Rotate(&result, &result, sign * progress * M_PIf * 0.5f);
        }
    }
    return result;
}

tailsitterRcFrame_e tailsitterRcFrame(void)
{
    if (!tailsitterConfigured()) {
        return TAILSITTER_RC_DISABLED;
    }
    if (failsafeIsActive() || modeConflict()) {
        return TAILSITTER_RC_NORMAL;
    }
    if (FLIGHT_MODE(ANGLE_MODE)) {
        return ts.state == TS_RATE_RECOVERY ? TAILSITTER_RC_RECOVERY : TAILSITTER_RC_ASSISTED;
    }
    return tailsitterHoverRequested() ? TAILSITTER_RC_HOVER : TAILSITTER_RC_NORMAL;
}

// Rotate the trimmed aircraft about the departure course. At 90 degrees of
// bank the selected wingtip points along that course and body yaw lowers the nose.
static vector3_t knifeToBody(float forward, float left, float up)
{
    const float trim = tailsitterConfig()->thrustTrimDeg;
    float st, ct, sb, cb, sp, cp;
    sincosf_approx(DEGREES_TO_RADIANS(trim + ts.lean), &st, &ct);
    sincosf_approx(DEGREES_TO_RADIANS(ts.bank), &sb, &cb);
    sincosf_approx(DEGREES_TO_RADIANS(ts.tilt + trim), &sp, &cp);
    const float x = cp * forward + sp * up;
    const float z = cp * up - sp * forward;
    const float vertical = sb * left + cb * z;
    return (vector3_t){ .x = ct * x - st * vertical, .y = cb * left - sb * z, .z = st * x + ct * vertical };
}

vector3_t tailsitterMapSticks(tailsitterRcFrame_e frame, vector3_t pilot)
{
    if (frame != TAILSITTER_RC_HOVER && frame != TAILSITTER_RC_RECOVERY) {
        return pilot;
    }
    if (frame == TAILSITTER_RC_RECOVERY && ts.knife) {
        // The reference bank and tilt stay frozen until fresh samples resume.
        vector3_t body = knifeToBody(pilot.x, pilot.y, pilot.z);
        for (int i = 0; i < XYZ_AXIS_COUNT; i++) {
            body.v[i] = constrainf(body.v[i], -1.0f, 1.0f);
        }
        return body;
    }
    const float tilt = frame == TAILSITTER_RC_HOVER ? tailsitterHoverTiltDeg() : ts.tilt;
    const vector2_t oriented = orientPilot(pilot.x, pilot.y, tilt / tailsitterHoverTiltDeg());
    const float angle = DEGREES_TO_RADIANS(tilt);
    const float sine = tilt == 90.0f ? 1.0f : sin_approx(angle);
    const float cosine = tilt == 90.0f ? 0.0f : cos_approx(angle);
    return (vector3_t) {
        .x = constrainf(cosine * oriented.x + sine * pilot.z, -1.0f, 1.0f),
        .y = constrainf(oriented.y, -1.0f, 1.0f),
        .z = constrainf(cosine * pilot.z - sine * oriented.x, -1.0f, 1.0f),
    };
}

static bool tiltRateSettled(const vector3_t *up)
{
    const vector3_t rates = {.x = gyro.gyroADCf[X], .y = gyro.gyroADCf[Y], .z = gyro.gyroADCf[Z]};
    vector3_t tiltRate;
    vector3Cross(&tiltRate, &rates, up);  // Ignore yaw about earth up.
    return vector3NormSq(&tiltRate) < sq(35.0f);
}

static void startTransition(bool hover)
{
    ts.state = hover ? TS_TO_HOVER : TS_TO_CRUISE;
    ts.reason = TS_OK;
    ts.settled = false;
}

static vector3_t virtualToBody(float roll, float pitch, float yaw)
{
    float sine, cosine;
    sincosf_approx(DEGREES_TO_RADIANS(ts.tilt), &sine, &cosine);
    return (vector3_t){.x = cosine * roll + sine * yaw, .y = pitch, .z = cosine * yaw - sine * roll};
}

bool tailsitterKnifeFrame(vector3_t *forward, vector3_t *left, vector3_t *up)
{
    if (!ts.knife || (ts.state != TS_TO_CRUISE && ts.state != TS_TO_HOVER)) {
        return false;
    }
    *forward = knifeToBody(1, 0, 0);
    *left = knifeToBody(0, 1, 0);
    *up = knifeToBody(0, 0, 1);
    return true;
}

static void startKnifeDeparture(float cruise)
{
    ts.knife = true;
    ts.bank = tailsitterConfig()->pilotOrientation == TAILSITTER_LEFT_WING ? 90.0f : -90.0f;
    // Resolve measured up along and across the selected course. Tilting
    // away from the selected wing gives an angle beyond vertical.
    const float trim = tailsitterConfig()->thrustTrimDeg;
    const float side = ts.bank / 90.0f;
    const float horizontal = sqrtf(sq(ts.up.x) + sq(ts.up.z));
    ts.tilt = RADIANS_TO_DEGREES(atan2_approx(horizontal, -side * ts.up.y)) - trim;
    ts.lean = RADIANS_TO_DEGREES(atan2_approx(ts.up.z, ts.up.x)) - trim;
    // Roll at the endpoint even if the cruise trim is above the configured elevation.
    ts.rollStartDeg = cruise;
    // A relative bearing needs no north reference. Never turn first to find one.
    ts.course = (vector2_t){{side * rMat.m[NWU_N][Y], side * rMat.m[NWU_W][Y]}};
    vector2Normalize(&ts.course, &ts.course);
}

// Start rolling at the measured nose elevation. Reversal restores the bank
// while the initial cross-course lean continues to decay.
static float advanceKnife(float goal, float cruise, float step)
{
    const float side = tailsitterConfig()->pilotOrientation == TAILSITTER_LEFT_WING ? 90.0f : -90.0f;
    const bool departing = goal == cruise;
    if (departing && ts.tilt > ts.rollStartDeg && ts.up.x <= sin_approx(DEGREES_TO_RADIANS(tailsitterConfig()->knifeEdgeAngleDeg))) {
        ts.rollStartDeg = ts.tilt;
    }
    const bool rolling = ts.tilt <= ts.rollStartDeg && (departing || ts.bank != side);
    const float pitch = (rolling && !departing ? ts.rollStartDeg : goal) - ts.tilt;
    const float roll = (rolling && departing ? 0.0f : side) - ts.bank;
    const float length = sqrtf(sq(pitch) + sq(roll) + sq(ts.lean));
    const float fraction = length > step ? step / length : 1.0f;
    ts.bank += roll * fraction;
    ts.lean -= ts.lean * fraction;
    return pitch * fraction;
}

static void knifeRates(float pitchRate, float rollRate, float angleGain, bool pilot)
{
    const vector3_t left = knifeToBody(0, 1, 0);
    vector3_t earth;
    matrixVectorMul(&earth, &rMat, &left);
    // A filtered POS HOLD yaw rate can outlive the switch edge.
    if (pilot && getRcDeflectionAbs(FD_YAW) > 0.0f) {
        ts.course = (vector2_t){{earth.v[NWU_W], -earth.v[NWU_N]}};
    }
    const float error = ts.course.x * earth.v[NWU_N] + ts.course.y * earth.v[NWU_W];
    const float yawRate = floatIsFinite(error) ? RADIANS_TO_DEGREES(angleGain * error) : 0.0f;
    for (int i = 0; i < XYZ_AXIS_COUNT; i++) {
        ts.correction.v[i] += pitchRate * left.v[i] + yawRate * ts.up.v[i];
    }
    const float trim = DEGREES_TO_RADIANS(tailsitterConfig()->thrustTrimDeg + ts.lean);
    ts.correction.x += rollRate * cos_approx(trim);
    ts.correction.z += rollRate * sin_approx(trim);
}

static float measuredTiltDeg(float cruise, float hover)
{
    return constrainf(RADIANS_TO_DEGREES(atan2_approx(ts.up.x, ts.up.z)), cruise, hover);
}

static void selectFrame(bool hover);

static float angleStick(int axis)
{
    const float maxRate = getMaxRcRate(axis);
    return maxRate > 0.0f ? getSetpointRate(axis) / maxRate : 0.0f;
}

static void updateFrame(timeUs_t now, const pidProfile_t *profile, float angleGain, bool request, float dt)
{
    const tailsitterConfig_t *cfg = tailsitterConfig();
    const bool requestChanged = request != ts.previousRequest;
    ts.previousRequest = request;
    if (!readUp(now, &ts.up)) {
        vector3Zero(&ts.up);
        enterRateRecovery(TS_SENSOR);
        return;
    }

    const float hover = tailsitterHoverTiltDeg();
    const float cruise = -profile->angle_pitch_offset * 0.1f;
    const float gate = cos_approx(DEGREES_TO_RADIANS(HANDOFF_ANGLE_DEG));
    const bool restoring = ts.state == TS_RATE_RECOVERY;
    if (!request && !ts.knife && cfg->pilotOrientation != TAILSITTER_BELLY
        && ((ts.state == TS_HOVER && requestChanged) || (restoring && ts.tilt == hover))) {
        startKnifeDeparture(cruise);
    }
    if (restoring) {
        // Resume the selected path from the frozen reference.
        if (request && !ts.knife && (ts.tilt == hover || uprightDot(&ts.up, hover) >= gate)) {
            selectFrame(true);
        } else {
            startTransition(request);
        }
    } else if (ts.state == TS_ABORTED) {
        selectFrame(request);
    } else if (ts.state == TS_CRUISE || (requestChanged && !(request && ts.state == TS_HOVER))) {
        // A change from ACRO to ANGLE in the same frame only levels the craft.
        if (ts.state == TS_CRUISE) {
            ts.tilt = measuredTiltDeg(cruise, hover);
            ts.weight = uprightDot(&ts.up, cruise) >= gate ? 0.0f : 1.0f;
        }
        startTransition(request);
    }

    const float pathRate = request ? cfg->rateToHoverDps : cfg->rateToCruiseDps;
    const bool transition = ts.state == TS_TO_HOVER || ts.state == TS_TO_CRUISE;
    float pitchRate = 0.0f, rollRate = 0.0f, leanRate = 0.0f;
    ts.weight = fminf(1.0f, ts.weight + dt * (1e6f / HANDOVER_TIME_US));
    if (transition && ts.paused) {
        // Keep correcting toward the last reference without advancing or completing the rotation.
        ts.settled = false;
    } else if (transition) {
        const float goal = request ? hover : cruise;
        const float alignment = uprightDot(&ts.up, goal);
        const vector3_t reference = ts.knife ? knifeToBody(0, 0, 1) : virtualToBody(0, 0, 1);
        if (dt > 0.0f && vector3Dot(&ts.up, &reference) >= gate) {
            const float bank = ts.bank;
            const float lean = ts.lean;
            const float delta = ts.knife ? advanceKnife(goal, cruise, pathRate * dt)
                : constrainf(goal - ts.tilt, -pathRate * dt, pathRate * dt);
            rollRate = (bank - ts.bank) / dt;
            leanRate = (ts.lean - lean) / dt;
            ts.tilt += delta;
            pitchRate = -delta / dt;
        }
        const bool atEndpoint = !ts.knife || (ts.lean == 0.0f && fabsf(ts.bank) == (request ? 90.0f : 0.0f));
        // A pilot who reached the hover reference needs full ANGLE authority,
        // even if a disturbance prevents a settled handover.
        if (request && ts.tilt == goal && atEndpoint && pitchRate == 0.0f) {
            selectFrame(true);
        }
        const bool reached = ts.state != TS_HOVER && tiltRateSettled(&ts.up) && fabsf(ts.tilt - goal) < 0.01f
            && atEndpoint && alignment >= gate;
        if (!reached) {
            ts.settled = false;
        } else if (!ts.settled) {
            // After an interruption, fade from the authority we actually regained.
            ts.handoverStartWeight = ts.weight;
            ts.settledSince = now;
            ts.settled = true;
        } else {
            const float handover = constrainf((float)cmpTimeUs(now, ts.settledSince) / HANDOVER_TIME_US, 0.0f, 1.0f);
            if (!request) {
                ts.weight = ts.handoverStartWeight * (1.0f - handover);
            }
            if (handover == 1.0f) {
                ts.knife = false;
                ts.state = request ? TS_HOVER : TS_CRUISE;
            }
        }
    }

    DEBUG_SET(DEBUG_TAILSITTER, 5, lrintf(pitchRate * 10.0f));  //!< Accepted pitch rate [unit:0.1dps]
    float roll = 0.0f, pitch = 0.0f;
    if (!restoring && (ts.state == TS_HOVER || transition)) {
        const float progress = ts.knife ? 0.0f : constrainf(tailsitterReferenceAngleDeg() / hover, 0.0f, 1.0f);
        const vector2_t pilot = orientPilot(angleStick(FD_ROLL), angleStick(FD_PITCH), progress);
        roll = pilot.x;
        pitch = pilot.y;
        const float scale = DEGREES_TO_RADIANS(cfg->hoverAngleDeg) / fmaxf(1.0f, sqrtf(sq(roll) + sq(pitch)));
        roll *= scale;
        pitch *= scale;
    }
    const vector3_t target = ts.knife
        ? knifeToBody(-sin_approx(pitch), cos_approx(pitch) * sin_approx(roll), cos_approx(pitch) * cos_approx(roll))
        : virtualToBody(-sin_approx(pitch), cos_approx(pitch) * sin_approx(roll), cos_approx(pitch) * cos_approx(roll));
    vector3Cross(&ts.correction, &target, &ts.up);
    // The cross product alone vanishes upside down. Keep full leveling
    // beyond 90 degrees, using pitch when either way round is equally short.
    if (vector3Dot(&target, &ts.up) < 0.0f) {
        const float length = vector3Norm(&ts.correction);
        if (length > 0.001f) {
            vector3Scale(&ts.correction, &ts.correction, 1.0f / length);
        } else {
            ts.correction = (vector3_t){ .y = 1.0f };
        }
    }
    vector3Scale(&ts.correction, &ts.correction, RADIANS_TO_DEGREES(angleGain));
    if (ts.knife) {
        knifeRates(pitchRate, rollRate, angleGain, true);
        ts.correction.y += leanRate;
    } else {
        ts.correction.y += pitchRate;
    }
    // Limit a moving ramp. At a paused pilot reference ANGLE must still
    // be able to level the aircraft at full strength.
    if (pitchRate != 0.0f || rollRate != 0.0f || leanRate != 0.0f) {
        limitRate(&ts.correction, 1.5f * pathRate);
    }
}

static void selectFrame(bool hover)
{
    ts.state = hover ? TS_HOVER : TS_CRUISE;
    ts.knife = false;
    ts.tilt = hover ? tailsitterHoverTiltDeg() : 0.0f;
    ts.weight = hover ? 1.0f : 0.0f;
    ts.previousRequest = hover;
    ts.reason = TS_OK;
    ts.settled = false;
    vector3Zero(&ts.correction);
    DEBUG_SET(DEBUG_TAILSITTER, 0, ts.state);                  //!< Controller state
    DEBUG_SET(DEBUG_TAILSITTER, 1, lrintf(ts.tilt * 10.0f));  //!< Reference nose-up angle [unit:0.1deg]
    DEBUG_SET(DEBUG_TAILSITTER, 3, ts.reason);                 //!< Last abort reason
    DEBUG_SET(DEBUG_TAILSITTER, 5, 0);                         //!< Accepted pitch rate [unit:0.1dps]
}

static void pilotRates(tailsitterCommand_t *command)
{
    // The receiver applied the frame before the physical rate curves and feedforward.
    for (int axis = FD_ROLL; axis <= FD_YAW; axis++) {
        command->rate.v[axis] = getSetpointRate(axis);
#ifdef USE_FEEDFORWARD
        command->feedforward.v[axis] = getFeedforward(axis);
#endif
    }
}

void tailsitterUpdate(timeUs_t now, const pidProfile_t *profile, float angleGain, tailsitterCommand_t *command)
{
    command->weight = 0.0f;
    const bool enabled = tailsitterConfigured();
    if (!enabled || !ARMING_FLAG(ARMED)) {
        const bool hover = enabled && !pilotLinkGap() && !failsafeIsActive() && !modeConflict()
            && tailsitterHoverRequested();
        selectFrame(hover);
        ts.wasArmed = false;
        ts.waitForHoverRelease = false;
        ts.assisted = false;
        ts.paused = false;
        return;
    }

    const bool wasRecovering = ts.state == TS_RATE_RECOVERY;
    const bool justArmed = !ts.wasArmed;
    ts.wasArmed = true;
    const bool failsafeActing = failsafeIsActive() || FLIGHT_MODE(FAILSAFE_MODE);
    const bool receiverFault = failsafeActing || pilotLinkGap();
    const bool linkGap = receiverFault && !failsafeActing && tailsitterActive();
    // A held launch switch is not a new request. A live OFF sample lets
    // the pilot select hover on the same frame that ends the wing leg.
    const bool conflict = modeConflict();
    const bool wingOwner = failsafeActing || conflict;
    if (wingOwner) {
        ts.waitForHoverRelease = receiverFault || hoverSwitchOn();
    } else if (!receiverFault && ts.waitForHoverRelease) {
        ts.waitForHoverRelease = atCruiseHandback() && hoverSwitchOn();
    }
    const bool request = tailsitterHoverRequested();
    const bool assisted = FLIGHT_MODE(ANGLE_MODE);
    const bool modeChanged = ts.assisted != assisted;
    const bool restart = justArmed || modeChanged || ts.state == TS_ABORTED || ts.paused != linkGap;
    ts.assisted = assisted;
    ts.paused = linkGap;
    if (justArmed) {
        selectFrame(request);
    }
    const bool releaseAbort = ts.state == TS_ABORTED && !wingOwner && !receiverFault;
    if (releaseAbort && (!request || atCruiseHandback())) {
        // Process a fresh switch edge from the ordinary wing frame.
        selectFrame(false);
    }
    if (!request && ts.state == TS_CRUISE) {
        DEBUG_SET(DEBUG_TAILSITTER, 0, TS_CRUISE);  //!< Controller state
        return;
    }

    const bool receiverAbort = receiverFault && !linkGap;
    if (receiverAbort || conflict) {
        abortTransition(receiverAbort ? TS_RX : TS_CONFLICT);
        DEBUG_SET(DEBUG_TAILSITTER, 0, ts.state);   //!< Controller state
        DEBUG_SET(DEBUG_TAILSITTER, 3, ts.reason);  //!< Last abort reason
        return;
    }
    const timeDelta_t elapsed = cmpTimeUs(now, ts.lastUpdate);
    if (!assisted) {
        if (request != ts.previousRequest || modeChanged || ts.state == TS_ABORTED) {
            selectFrame(request);
        }
    } else if (restart || request != ts.previousRequest || elapsed >= FRAME_INTERVAL_US || elapsed < 0) {
        // Do not turn a switch edge or a gap into a rotation impulse.
        const float dt = restart || ts.paused || elapsed <= 0 || elapsed > 25000 ? 0.0f : elapsed * 1e-6f;
        ts.lastUpdate = now;
        updateFrame(now, profile, angleGain, request, dt);
        DEBUG_SET(DEBUG_TAILSITTER, 0, ts.state);                       //!< Controller state
        DEBUG_SET(DEBUG_TAILSITTER, 1, lrintf(ts.tilt * 10.0f));         //!< Reference nose-up angle [unit:0.1deg]
        DEBUG_SET(DEBUG_TAILSITTER, 2, lrintf(ts.up.x * 1000.0f));       //!< Vertical projection of the nose [unit:0.001]
        DEBUG_SET(DEBUG_TAILSITTER, 3, ts.reason);                      //!< Last abort reason
        DEBUG_SET(DEBUG_TAILSITTER, 4, calculateThrottlePercentAbs());  //!< Commanded throttle [unit:%]
    }
    if (!tailsitterActive()) {
        return;
    }

    command->weight = ts.weight;
    if (!wasRecovering && ts.state == TS_RATE_RECOVERY) {
        // RC processing still has the old stick frame for this tick.
        vector3Zero(&command->rate);
        vector3Zero(&command->feedforward);
    } else if (!assisted || ts.state == TS_RATE_RECOVERY) {
        pilotRates(command);
    } else {
        // On the first fresh sample RC still holds body rates. Level now,
        // then read pilot sticks after the next RC frame rebase.
        if (wasRecovering) {
            ts.lastUpdate = now - FRAME_INTERVAL_US;
        }
        const float yawRate = wasRecovering ? 0.0f : getSetpointRate(FD_YAW);
        for (int i = 0; i < XYZ_AXIS_COUNT; i++) {
            command->rate.v[i] = ts.correction.v[i] + ts.up.v[i] * yawRate;
        }
        vector3Zero(&command->feedforward);
    }
}

#endif
