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
#include "flight/alt_hold.h"
#include "flight/failsafe.h"
#if ENABLE_FLIGHT_PLAN
#include "flight/flight_plan_nav.h"
#endif
#include "flight/imu.h"
#include "flight/launch_wing.h"
#include "flight/mixer.h"
#include "flight/pid.h"
#include "flight/tailsitter.h"
#include "flight/tailsitter_heading.h"
#include "flight/tilt.h"
#include "pg/tailsitter.h"
#include "rx/rx.h"
#include "sensors/acceleration.h"
#include "sensors/gyro.h"

typedef enum {
    TS_OK, TS_SENSOR, TS_CONFLICT, TS_RX, TS_STICK, TS_STALLED = 6
} tailsitterExit_e;

#define HANDOFF_ANGLE_DEG 10
#define HANDOVER_TIME_US 250000
#define FRAME_INTERVAL_US 10000
#define NO_PROGRESS_TIMEOUT_US 3000000
#define LAUNCH_BEARING_TIMEOUT_US 2000000
#define RELATIVE_LAUNCH_TIMEOUT_US 12000000

static struct {
    tailsitterState_e state;
    tailsitterExit_e reason;
    bool wasArmed;
    bool launchBearingValid;
    bool relativeLaunch;
    float launchTurnDeg;
    timeUs_t armedAt;
    vector2_t launchBearing;
    bool settled;
    bool previousRequest;
    bool waitForHoverRelease;
    timeUs_t lastUpdate;
    timeUs_t lastProgress;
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
    vector3_t targetUp;
} ts;

typedef enum {
    TS_GUIDANCE_HOLD,
    TS_GUIDANCE_MISSION,
    TS_GUIDANCE_LAND,
} guidanceSource_e;

static guidanceSource_e guidanceSource(void)
{
    if (FLIGHT_MODE(AUTOPILOT_MODE)) {
        return TS_GUIDANCE_MISSION;
    }
#ifdef USE_ALTITUDE_HOLD
    if (altHoldDescending()) {
        return TS_GUIDANCE_LAND;
    }
#endif
    return failsafePhase() == FAILSAFE_LANDING ? TS_GUIDANCE_LAND : TS_GUIDANCE_HOLD;
}

static struct {
    timeUs_t updatedAt;
    bool present;
    guidanceSource_e source;
    bool controlling;
    bool failed;
    bool hover;
    float rollDeg;
    float pitchDeg;
    float yawRateDps;
    float throttle;
} nav;

void tailsitterSetNav(timeUs_t now, bool hover, float rollDeg, float pitchDeg, float yawRateDps, float throttle)
{
    nav.updatedAt = now;
    nav.source = guidanceSource();
    nav.present = true;
    if (!floatIsFinite(rollDeg) || !floatIsFinite(pitchDeg)
        || !floatIsFinite(yawRateDps) || !floatIsFinite(throttle) || throttle < 0.0f || throttle > 1.0f) {
        nav.failed = true;
        return;
    }
    nav.failed = false;
    nav.hover = hover;
    nav.rollDeg = constrainf(rollDeg, -90.0f, 90.0f);
    nav.pitchDeg = constrainf(pitchDeg, -90.0f, 90.0f);
    nav.yawRateDps = yawRateDps;
    nav.throttle = throttle;
}

void tailsitterClearNav(void)
{
    nav.present = false;
    nav.failed = false;
}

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

bool tailsitterTransitionTarget(bool *hover)
{
    *hover = ts.state == TS_TO_HOVER;
    return ts.state == TS_TO_HOVER || ts.state == TS_TO_CRUISE;
}

bool tailsitterRateRecovery(void)
{
    return ts.state == TS_RATE_RECOVERY;
}

bool tailsitterNavFailed(void)
{
    return nav.failed;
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
    bool configured = hoverSwitchAssigned;
#if ENABLE_RESCUE_PLAN
    // Track heading in cruise before Rescue can request a switchless pull-up.
    configured = configured || tailsitterConfig()->gpsRescueVtolLand;
#endif
#if ENABLE_FLIGHT_PLAN
    // Replacing a stored plan in flight must not drop a live hover.
    configured = configured || flightPlanNavUsesVtol() || (ARMING_FLAG(ARMED) && tailsitterActive());
#endif
    return isFixedWing() && configured;
}

static bool hoverSwitchOn(void)
{
#if ENABLE_FLIGHT_PLAN
    if (!hoverSwitchAssigned) {
        // A mission-only aircraft starts in the takeoff frame and keeps the
        // last commanded frame on handback. Uploads never rotate it in flight.
        return ARMING_FLAG(ARMED) ? ts.previousRequest : flightPlanNavStartsVertical();
    }
#endif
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
    return tailsitterHoverRequested() || (ARMING_FLAG(ARMED)
        && (tailsitterActive() || (nav.present && nav.hover && FLIGHT_MODE(navigationModes))));
}

static bool modeConflict(bool navigating)
{
    if (featureIsEnabled(FEATURE_3D) || FLIGHT_MODE(incompatibleModes) || (!navigating && FLIGHT_MODE(navigationModes | FAILSAFE_MODE))) {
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

// Idle time before a vertical takeoff can already turn the aircraft in wind.
// Only the initial automatic capture may use the pilot's launch alignment.
bool tailsitterTakeLaunchBearing(timeUs_t now, vector2_t *bearing)
{
    if (ts.relativeLaunch && imuIsHeadingValid()) {
        // Use the new absolute reference, never the unaligned launch azimuth.
        ts.relativeLaunch = false;
        if (imuTailsitterHeading(&rMat, tailsitterHoverTiltDeg(), bearing)) {
            vector2Rotate(bearing, bearing, DEGREES_TO_RADIANS(-ts.launchTurnDeg));
            return true;
        }
    }
    const bool use = ts.launchBearingValid && (uint32_t)cmpTimeUs(now, ts.armedAt) < LAUNCH_BEARING_TIMEOUT_US;
    ts.launchBearingValid = false;
    if (use) {
        *bearing = ts.launchBearing;
    }
    return use;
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
    if (modeConflict(false) || !readUp(now, &up)) {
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
    if (ts.state == TS_RATE_RECOVERY && FLIGHT_MODE(ANGLE_MODE | navigationModes) && !failsafeIsActive() && !modeConflict(true)) {
        return TAILSITTER_RC_RECOVERY;
    }
    if (failsafeIsActive() || modeConflict(false)) {
        return TAILSITTER_RC_NORMAL;
    }
    if (FLIGHT_MODE(ANGLE_MODE)) {
        return TAILSITTER_RC_ASSISTED;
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

static bool sticksWithin(float limit)
{
    return getRcDeflectionAbs(FD_ROLL) <= limit && getRcDeflectionAbs(FD_PITCH) <= limit && getRcDeflectionAbs(FD_YAW) <= limit;
}

bool tailsitterPilotHold(void)
{
#ifdef USE_ALTITUDE_HOLD
    if (altHoldDescending()) {
        return false;
    }
#endif
    return FLIGHT_MODE(ALT_HOLD_MODE) && !FLIGHT_MODE(AUTOPILOT_MODE | GPS_RESCUE_MODE | FAILSAFE_MODE)
        && !failsafeIsActive() && !pilotLinkGap();
}

bool tailsitterHoldUnavailable(void)
{
    return tailsitterActive() && (tailsitterPilotHold() || FLIGHT_MODE(AUTOPILOT_MODE))
        && (!nav.controlling || ts.reason == TS_STALLED);
}

static bool guidanceFresh(timeUs_t now)
{
    const timeDelta_t age = cmpTimeUs(now, nav.updatedAt);
    return nav.present && !nav.failed && nav.source == guidanceSource()
        && age >= -2000 && age < TAILSITTER_NAV_TIMEOUT_US;
}

bool tailsitterHoverControlled(timeUs_t now)
{
    if (!tailsitterInHover() || !nav.controlling || !nav.hover || !guidanceFresh(now) || !imuAttitudeIsFresh(now)
        || !FLIGHT_MODE(ALT_HOLD_MODE) || modeConflict(true)) {
        return false;
    }
    if (failsafeIsActive() || FLIGHT_MODE(FAILSAFE_MODE)) {
        return failsafePhase() == (FLIGHT_MODE(AUTOPILOT_MODE) ? FAILSAFE_AUTOPILOT : FAILSAFE_LANDING);
    }
    return !pilotLinkGap();
}

bool tailsitterTiltExceeded(timeUs_t now, uint8_t degrees)
{
    vector3_t up;
    return (uint32_t)cmpTimeUs(now, ts.lastUpdate) <= TILT_SAMPLE_GAP_US && readUp(now, &up)
        && tiltErrorExceeded(&ts.targetUp, &up, degrees);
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
    ts.lastProgress = now;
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

// Choose the nearer frame when another controller hands back authority.
static void stabilize(tailsitterExit_e reason, bool request, float cruise)
{
    const float vertical = uprightDot(&ts.up, tailsitterHoverTiltDeg());
    const float forward = uprightDot(&ts.up, cruise);
    // A valid gravity vector always has a nearer endpoint, even on a
    // wingtip or inverted. Resolve an exact tie in the selected frame.
    const bool hover = vertical == forward ? request : vertical > forward;
    // OFF continues or reverses the rotation. Keep the immediate wing
    // handback if the aircraft is already on the cruise side and off track.
    if (reason == TS_STICK && hoverSwitchAssigned && !request
        && (hover || !tiltErrorExceeded(&ts.targetUp, &ts.up, HANDOFF_ANGLE_DEG))) {
        return;
    }
    selectFrame(hover);
    ts.reason = reason;
    if (hoverSwitchAssigned) {
        ts.previousRequest = request;
        ts.waitForHoverRelease = request && ts.state == TS_CRUISE;
    }
}

static float angleStick(int axis)
{
    const float maxRate = getMaxRcRate(axis);
    return maxRate > 0.0f ? getSetpointRate(axis) / maxRate : 0.0f;
}

vector2_t tailsitterPilotTilt(void)
{
    return orientPilot(angleStick(FD_ROLL), angleStick(FD_PITCH), 1.0f);
}

static void updateFrame(timeUs_t now, const pidProfile_t *profile, float angleGain, bool request, bool pilot, float dt)
{
    const tailsitterConfig_t *cfg = tailsitterConfig();
    const bool requestChanged = request != ts.previousRequest;
    ts.previousRequest = request;
    if (modeConflict(!pilot || tailsitterPilotHold())) {
        abortTransition(TS_CONFLICT);
        return;
    }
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
        if (request && !ts.knife && (ts.tilt == hover || (pilot && uprightDot(&ts.up, hover) >= gate))) {
            selectFrame(true);
        } else {
            startTransition(request, now);
        }
    } else if (ts.state == TS_ABORTED && pilot) {
        selectFrame(request);
    } else if (ts.state == TS_ABORTED) {
        stabilize(ts.reason, request, cruise);
        if (ts.state != TS_HOVER) {
            return;
        }
    } else if (ts.state == TS_CRUISE || (requestChanged && !(request && ts.state == TS_HOVER))) {
        // A change from ACRO to ANGLE in the same frame only levels the craft.
        if (ts.state == TS_CRUISE || (!pilot && ts.state == TS_HOVER && !request && !ts.knife)) {
            ts.tilt = measuredTiltDeg(cruise, hover);
            ts.weight = uprightDot(&ts.up, cruise) >= gate ? 0.0f : 1.0f;
        }
        startTransition(request, now);
    }

    const float pathRate = request ? cfg->rateToHoverDps : cfg->rateToCruiseDps;
    const bool transition = ts.state == TS_TO_HOVER || ts.state == TS_TO_CRUISE;
    float pitchRate = 0.0f, rollRate = 0.0f, leanRate = 0.0f;
    ts.weight = fminf(1.0f, ts.weight + dt * (1e6f / HANDOVER_TIME_US));
    if (transition && ts.paused) {
        // Keep correcting toward the last reference without advancing or completing the rotation.
        ts.settled = false;
        ts.lastProgress = now;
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
            ts.lastProgress = now;
        }
        const bool atEndpoint = !ts.knife || (ts.lean == 0.0f && fabsf(ts.bank) == (request ? 90.0f : 0.0f));
        // A pilot who reached the hover reference needs full ANGLE authority,
        // even if a disturbance prevents a settled handover.
        if (pilot && request && ts.tilt == goal && atEndpoint && pitchRate == 0.0f) {
            selectFrame(true);
        } else if (!pilot && cmpTimeUs(now, ts.lastProgress) > NO_PROGRESS_TIMEOUT_US) {
            ts.reason = TS_STALLED;
        } else if (ts.reason == TS_STALLED) {
            ts.reason = TS_OK;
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
                ts.reason = TS_OK;
            }
        }
    }

    DEBUG_SET(DEBUG_TAILSITTER, 5, lrintf(pitchRate * 10.0f));  //!< Accepted pitch rate [unit:0.1dps]
    // Autonomous rotation is independent of the sticks and any previous position target.
    float roll = 0.0f, pitch = 0.0f;
    if ((ts.state == TS_HOVER && (pilot || nav.controlling)) || (transition && pilot)) {
        if (ts.state == TS_HOVER && nav.controlling) {
            roll = nav.rollDeg / cfg->hoverAngleDeg;
            pitch = -nav.pitchDeg / cfg->hoverAngleDeg;
        } else if (!restoring) {
            const float progress = ts.knife ? 0.0f : constrainf(tailsitterReferenceAngleDeg() / hover, 0.0f, 1.0f);
            const vector2_t sticks = orientPilot(angleStick(FD_ROLL), angleStick(FD_PITCH), progress);
            roll = sticks.x;
            pitch = sticks.y;
        }
        const float scale = DEGREES_TO_RADIANS(cfg->hoverAngleDeg) / fmaxf(1.0f, sqrtf(sq(roll) + sq(pitch)));
        roll *= scale;
        pitch *= scale;
    }
    ts.targetUp = ts.knife
        ? knifeToBody(-sin_approx(pitch), cos_approx(pitch) * sin_approx(roll), cos_approx(pitch) * cos_approx(roll))
        : virtualToBody(-sin_approx(pitch), cos_approx(pitch) * sin_approx(roll), cos_approx(pitch) * cos_approx(roll));
    vector3Cross(&ts.correction, &ts.targetUp, &ts.up);
    // The cross product alone vanishes upside down. Keep full leveling
    // beyond 90 degrees, using pitch when either way round is equally short.
    if (vector3Dot(&ts.targetUp, &ts.up) < 0.0f) {
        const float length = vector3Norm(&ts.correction);
        if (length > 0.001f) {
            vector3Scale(&ts.correction, &ts.correction, 1.0f / length);
        } else {
            ts.correction = (vector3_t){ .y = 1.0f };
        }
    }
    vector3Scale(&ts.correction, &ts.correction, RADIANS_TO_DEGREES(angleGain));
    if (ts.knife) {
        knifeRates(pitchRate, rollRate, angleGain, pilot);
        ts.correction.y += leanRate;
    } else {
        ts.correction.y += pitchRate;
    }
    if (ts.state == TS_HOVER && !pilot && nav.controlling) {
        // During a blind takeoff damp only the rotation measured since launch.
        // A GPS correction can rotate the estimated north axis during the probe.
        if (ts.relativeLaunch) {
            const vector3_t rates = {{ gyro.gyroADCf[X], gyro.gyroADCf[Y], gyro.gyroADCf[Z] }};
            ts.launchTurnDeg += vector3Dot(&rates, &ts.up) * dt;
            if (!floatIsFinite(ts.launchTurnDeg) || fabsf(ts.launchTurnDeg) > 30.0f) {
                ts.relativeLaunch = false;
            }
        }
        const float yawRate = ts.relativeLaunch ? constrainf(-angleGain * ts.launchTurnDeg, -30.0f, 30.0f)
            : nav.yawRateDps;
        for (int i = 0; i < XYZ_AXIS_COUNT; i++) {
            ts.correction.v[i] += ts.up.v[i] * yawRate;
        }
    }
    // A paused reference needs full leveling authority.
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

// A missing sample pauses an automatic rotation in its current frame.
// Only the current owner may supply lean, yaw or landing authority.
static bool updateGuidance(timeUs_t now, bool selected, bool failsafeActing)
{
    if (!selected || nav.source != guidanceSource() || cmpTimeUs(now, nav.updatedAt) >= TAILSITTER_NAV_TIMEOUT_US) {
        tailsitterClearNav();
    }
    const bool mission = FLIGHT_MODE(AUTOPILOT_MODE) && (!failsafeActing || failsafePhase() == FAILSAFE_AUTOPILOT);
    const bool landing = failsafePhase() == FAILSAFE_LANDING && FLIGHT_MODE(ALT_HOLD_MODE);
    const bool allowed = selected && (!failsafeActing || mission || landing) && !modeConflict(true);
    if (nav.present && !allowed) {
        nav.failed = true;
    }
    nav.controlling = allowed && guidanceFresh(now);
    return allowed && tailsitterActive() && !nav.controlling && !tailsitterPilotHold()
        && FLIGHT_MODE(ALT_HOLD_MODE | POS_HOLD_MODE | AUTOPILOT_MODE);
}

void tailsitterUpdate(timeUs_t now, const pidProfile_t *profile, float angleGain, tailsitterCommand_t *command)
{
    command->weight = 0.0f;
    command->navigation = false;
    const bool enabled = tailsitterConfigured();
    if (!enabled || !ARMING_FLAG(ARMED)) {
        const bool hover = enabled && !pilotLinkGap() && !failsafeIsActive() && !modeConflict(false)
            && tailsitterHoverRequested();
        selectFrame(hover);
        nav.controlling = false;
        tailsitterClearNav();
        ts.wasArmed = false;
        ts.waitForHoverRelease = false;
        ts.launchBearingValid = false;
        ts.relativeLaunch = false;
        ts.assisted = false;
        ts.paused = false;
        return;
    }

    const bool wasRecovering = ts.state == TS_RATE_RECOVERY;
    const bool justArmed = !ts.wasArmed;
    ts.wasArmed = true;
    const bool previousNav = nav.controlling;
    const bool failsafeActing = failsafeIsActive() || FLIGHT_MODE(FAILSAFE_MODE);
    const bool receiverFault = failsafeActing || pilotLinkGap();
    const bool navigationSelected = FLIGHT_MODE(navigationModes);
    const bool linkGap = receiverFault && !failsafeActing && tailsitterActive() && !FLIGHT_MODE(AUTOPILOT_MODE);
    // Stage 2 can select the new owner a mode update before it takes control.
    const bool changingOwner = receiverFault
        && ((failsafePhase() == FAILSAFE_AUTOPILOT && !FLIGHT_MODE(AUTOPILOT_MODE))
            || (failsafePhase() == FAILSAFE_LANDING && (FLIGHT_MODE(AUTOPILOT_MODE) || !FLIGHT_MODE(ALT_HOLD_MODE))));
    // Until the new owner supplies guidance, level in the frozen frame.
    const bool handoff = (linkGap && (navigationSelected || previousNav)) || (changingOwner && tailsitterActive());
    const bool waiting = updateGuidance(now, navigationSelected && !handoff, failsafeActing) || handoff;
    const bool paused = linkGap || waiting;
    // A held launch switch is not a new request. A live OFF sample lets
    // the pilot select hover on the same frame that ends the wing leg.
    const bool wingOwner = failsafeActing || FLIGHT_MODE(AUTOPILOT_MODE | GPS_RESCUE_MODE) || modeConflict(true);
    if (wingOwner) {
        ts.waitForHoverRelease = receiverFault || hoverSwitchOn();
    } else if (!receiverFault && ts.waitForHoverRelease) {
        ts.waitForHoverRelease = atCruiseHandback() && hoverSwitchOn();
    }
    const bool pilotHold = tailsitterPilotHold();
    const bool automatic = waiting || (nav.controlling && !pilotHold);
    const bool request = automatic ? (waiting ? ts.previousRequest : nav.hover) : tailsitterHoverRequested();
    const bool navChanged = previousNav != nav.controlling;
    const bool assisted = automatic || pilotHold || FLIGHT_MODE(ANGLE_MODE);
    const bool modeChanged = ts.assisted != assisted;
    const bool restart = justArmed || modeChanged || ts.state == TS_ABORTED || ts.paused != paused;
    ts.assisted = assisted;
    ts.paused = paused;
    if (justArmed) {
        selectFrame(request);
        ts.armedAt = now;
        const bool launch = request && imuAttitudeIsFresh(now) && imuTailsitterHeading(&rMat, tailsitterHoverTiltDeg(), &ts.launchBearing);
        ts.launchBearingValid = launch && imuIsHeadingValid();
        ts.relativeLaunch = launch && !ts.launchBearingValid;
        ts.launchTurnDeg = 0;
    }
    if (ts.relativeLaunch) {
        const uint32_t age = cmpTimeUs(now, ts.armedAt);
        if (!request || receiverFault || !sticksWithin(0.15f) || !imuAttitudeIsFresh(now)
            || (!previousNav && age >= LAUNCH_BEARING_TIMEOUT_US) || age >= RELATIVE_LAUNCH_TIMEOUT_US
            || (previousNav && !nav.controlling) || (nav.controlling && !FLIGHT_MODE(AUTOPILOT_MODE))) {
            ts.relativeLaunch = false;
        } else if (nav.controlling && !previousNav) {
            vector2_t current;
            if (imuTailsitterHeading(&rMat, tailsitterHoverTiltDeg(), &current)) {
                ts.launchTurnDeg = RADIANS_TO_DEGREES(atan2_approx(vector2Cross(&ts.launchBearing, &current),
                    vector2Dot(&ts.launchBearing, &current)));
            } else {
                ts.relativeLaunch = false;
            }
        }
    }
    if (ts.launchBearingValid && (!request || receiverFault || !sticksWithin(0.15f)
        || (uint32_t)cmpTimeUs(now, ts.armedAt) >= LAUNCH_BEARING_TIMEOUT_US || !imuIsHeadingValid())) {
        ts.launchBearingValid = false;
    }
    if (previousNav && nav.source != TS_GUIDANCE_HOLD && !navigationSelected && !receiverFault && assisted
        && (ts.state == TS_TO_CRUISE || ts.state == TS_TO_HOVER)) {
        if (readUp(now, &ts.up)) {
            stabilize(TS_STICK, request, -profile->angle_pitch_offset * 0.1f);
        } else {
            enterRateRecovery(TS_SENSOR);
        }
    }
    const bool releaseAbort = ts.state == TS_ABORTED && !wingOwner && !receiverFault && !nav.controlling;
    if (releaseAbort && (!request || atCruiseHandback())) {
        // Process a fresh switch edge from the ordinary wing frame.
        selectFrame(false);
    }
    if (!request && ts.state == TS_CRUISE) {
        DEBUG_SET(DEBUG_TAILSITTER, 0, TS_CRUISE);  //!< Controller state
        return;
    }

    const bool receiverAbort = receiverFault && !automatic && !linkGap;
    if (receiverAbort || FLIGHT_MODE(incompatibleModes) || (navigationSelected && !automatic && !pilotHold)) {
        abortTransition(receiverAbort ? TS_RX : TS_CONFLICT);
        DEBUG_SET(DEBUG_TAILSITTER, 0, ts.state);   //!< Controller state
        DEBUG_SET(DEBUG_TAILSITTER, 3, ts.reason);  //!< Last abort reason
        return;
    }
    const timeDelta_t elapsed = cmpTimeUs(now, ts.lastUpdate);
    if (!assisted) {
        if (modeConflict(false)) {
            abortTransition(TS_CONFLICT);
            return;
        }
        if (request != ts.previousRequest || modeChanged || ts.state == TS_ABORTED) {
            selectFrame(request);
        }
    } else if (restart || navChanged || request != ts.previousRequest || elapsed >= FRAME_INTERVAL_US || elapsed < 0) {
        // Do not turn a switch edge or a gap into a rotation impulse.
        const float dt = restart || ts.paused || elapsed <= 0 || elapsed > 25000 ? 0.0f : elapsed * 1e-6f;
        ts.lastUpdate = now;
        updateFrame(now, profile, angleGain, request, !automatic, dt);
        DEBUG_SET(DEBUG_TAILSITTER, 0, ts.state);                       //!< Controller state
        DEBUG_SET(DEBUG_TAILSITTER, 1, lrintf(ts.tilt * 10.0f));         //!< Reference nose-up angle [unit:0.1deg]
        DEBUG_SET(DEBUG_TAILSITTER, 2, lrintf(ts.up.x * 1000.0f));       //!< Vertical projection of the nose [unit:0.001]
        DEBUG_SET(DEBUG_TAILSITTER, 3, ts.reason);                      //!< Last abort reason
        DEBUG_SET(DEBUG_TAILSITTER, 4, nav.controlling ? lrintf(100.0f * nav.throttle) : calculateThrottlePercentAbs());  //!< Commanded throttle [unit:%]
    }
    if (nav.controlling && (ts.state == TS_ABORTED || ts.state == TS_RATE_RECOVERY)) {
        tailsitterClearNav();
        nav.controlling = false;
    }
    if (!tailsitterActive()) {
        return;
    }

    command->navigation = nav.controlling;
    command->weight = ts.weight;
    if (automatic) {
        command->rate = ts.correction;
        vector3Zero(&command->feedforward);
        return;
    }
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
