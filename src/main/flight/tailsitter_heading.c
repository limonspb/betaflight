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
#include <stdbool.h>
#include <stdint.h>
#include <stdlib.h>

#include "platform.h"

#if ENABLE_TAILSITTER

#include "build/debug.h"

#include "common/axis.h"
#include "common/maths.h"
#include "common/vector.h"

#include "drivers/time.h"

#include "fc/runtime_config.h"

#include "flight/imu.h"
#include "flight/mixer.h"
#include "flight/pid.h"
#include "flight/position_estimator.h"
#include "flight/tailsitter.h"
#include "flight/tailsitter_heading.h"

#include "io/gps.h"

#include "pg/tailsitter.h"

#include "sensors/compass.h"
#include "sensors/gyro.h"
#include "sensors/sensors.h"

#define HEADING_LIMIT_DEG     45.0f
#define HEADING_DRIFT_DPS     0.08f
#define HEADING_DWELL_S       0.4f
#define LOW_DRIFT_CMS         150.0f
// At most 20 m of steady drift over the maximum 8 s maneuver.
#define MAX_DRIFT_CMS         250.0f
#define GPS_FIX_TIMEOUT_US    500000
// Velocity increments for recovery require at least 4 Hz.
#define DRIFT_FIX_GAP_US      250000

typedef enum {
    HEADING_NONE,
    HEADING_COMPASS,
    HEADING_CRUISE,
    HEADING_RECOVERY,
} headingSource_e;

typedef enum {
    HEADING_UNESTABLISHED,
    HEADING_ALIGNED,
    HEADING_COASTING,
    HEADING_INVALID,
} headingStatus_e;

typedef struct {
    headingSource_e source;
    headingStatus_e status;
    float uncertaintyDeg;
    float slowYawDeg;
    float travelDeg;
    int16_t ageDs;
    headingSource_e candidate;
    timeUs_t correctedAt;
    float dwell;
#ifdef USE_MAG
    float horizontalMagSq;
#endif
#ifdef USE_GPS
    uint8_t fixes;
    uint16_t stamp;
    uint32_t solutionTime;
    timeUs_t gpsTime;
    bool hasFix;
    bool timelyFixes;
    vector2_t lastDriftCmS;
    uint8_t driftFixes;
    timeUs_t steadyUs;
#endif
} headingState_t;

static headingState_t heading;

#ifdef USE_GPS
typedef struct {
    bool active;
    bool exhausted;
    bool drifting;
    bool responded;
    vector2_t response;
    timeUs_t start;
    int16_t initialPitch;
    vector2_t positionM;
    vector2_t velocityCmS;
    vector2_t lastVelocityCmS;
    timeUs_t lastFix;
} recovery_t;

static recovery_t recovery;
#endif

void tailsitterHeadingReset(void)
{
    heading = (headingState_t){ .ageDs = -1, .uncertaintyDeg = HEADING_LIMIT_DEG };
    imuSetTailsitterHeadingRecovery(false);
}

bool tailsitterHeadingValid(timeUs_t now)
{
#ifdef USE_IMU_CALC
    if (heading.status != HEADING_ALIGNED && heading.status != HEADING_COASTING) {
        return false;
    }
#endif
    return imuAttitudeIsFresh(now) && !gyroOverflowDetected();
}

static void invalidateHeading(void)
{
    heading.status = HEADING_INVALID;
    heading.uncertaintyDeg = HEADING_LIMIT_DEG;
    heading.candidate = HEADING_NONE;
    heading.dwell = 0.0f;
}

bool imuTailsitterHeadingCoasting(void)
{
    return heading.status == HEADING_COASTING && tailsitterHeadingValid(micros());
}

void imuRejectTailsitterHeading(void)
{
    // Navigation may reject a propagated bearing after a sustained wrong-way
    // response. A newly qualified independent observation takes precedence.
    if (heading.status == HEADING_COASTING) {
        invalidateHeading();
    }
}

#if defined(USE_MAG) || defined(USE_GPS)
static void checkHeadingDisagreement(float residualSq, float referenceSq)
{
    if (heading.source == HEADING_NONE) {
        return;
    }
    // Both observations use a sine residual saturated beyond a right angle.
    // The chord from 0 to 45 degrees gives a conservative angular allowance.
    if (residualSq >= 0.5f * referenceSq) {
        canUseGPSHeading = false;
        invalidateHeading();
    } else {
        const float disagreement = HEADING_LIMIT_DEG * sqrtf(2.0f * residualSq / referenceSq);
        heading.uncertaintyDeg = fmaxf(heading.uncertaintyDeg, disagreement);
    }
}
#endif

// An engineering allowance in degrees, not a measured gyro bias. Even a
// perfectly still trace spends the calibration margin with elapsed time.
// A persistent low rate about earth up could be bias. Count its net angle
// conservatively on the tail, plus scale error on all yaw motion. Oscillatory
// rates largely cancel, but uncertainty cannot shrink without a new reference.
static void propagateHeading(timeUs_t now, float dt, float yawDps, bool aligned)
{
    if (heading.source == HEADING_NONE) {
        return;
    }
    // The sensor task may timestamp a sample just after this task started.
    const uint32_t delta = now - heading.correctedAt;
    const uint32_t elapsed = delta > UINT32_MAX - 2000U ? 0 : delta;
    if (elapsed / 100000U >= INT16_MAX || heading.ageDs == INT16_MAX) {
        heading.ageDs = INT16_MAX;
        invalidateHeading();
        return;
    }
    heading.ageDs = elapsed / 100000;
    if (heading.status == HEADING_INVALID) {
        return;
    }
    if (tailsitterInHover()) {
        heading.slowYawDeg += constrainf(yawDps, -1.0f, 1.0f) * dt;
    }
    heading.travelDeg += fabsf(yawDps) * dt;
    const float baseline = heading.source == HEADING_COMPASS ? 5.0f : (heading.source == HEADING_CRUISE ? 8.0f : 9.0f);
    const float error = baseline + HEADING_DRIFT_DPS * elapsed * 1e-6f
        + 1.1f * fabsf(heading.slowYawDeg) + 0.01f * heading.travelDeg;
    heading.uncertaintyDeg = fmaxf(heading.uncertaintyDeg, error);
    if (heading.uncertaintyDeg >= HEADING_LIMIT_DEG) {
        invalidateHeading();
    } else {
        heading.status = aligned ? HEADING_ALIGNED : HEADING_COASTING;
    }
}

#ifdef USE_MAG
bool tailsitterCompassUsable(timeUs_t now)
{
    const timeDelta_t age = cmpTimeUs(now, mag.lastSampleUs);
    if (!mag.lastSampleUs || age < -2000 || age > 250000) {
        return false;
    }
    const float normSq = vector3NormSq(&mag.magADC);
    if (!floatIsFinite(normSq) || normSq <= 0.01f) {
        return false;
    }
    const vector3_t up = {{ rMat.m[NWU_U][X], rMat.m[NWU_U][Y], rMat.m[NWU_U][Z] }};
    // A nearly vertical field carries little information about north.
    heading.horizontalMagSq = 1.0f - sq(vector3Dot(&up, &mag.magADC)) / normSq;
    return heading.horizontalMagSq > 0.01f;
}
#endif

#ifdef USE_GPS
static vector2_t groundVelocityCmS(void)
{
    vector2_t velocity;
    sincosf_approx(DECIDEGREES_TO_RADIANS(gpsSol.groundCourse), &velocity.v[ENU_E], &velocity.v[ENU_N]);
    vector2Scale(&velocity, &velocity, gpsSol.groundSpeed);
    return velocity;
}

// A larger initial velocity is usable only as a stable baseline for a
// differential measurement. It never represents the aircraft's bearing.
static void updateDrift(timeDelta_t interval)
{
    if (!heading.hasFix || !tailsitterInHover() || recovery.active || gpsSol.groundSpeed > MAX_DRIFT_CMS) {
        heading.driftFixes = 0;
        return;
    }
    const vector2_t velocity = groundVelocityCmS();
    vector2_t change;
    vector2Sub(&change, &velocity, &heading.lastDriftCmS);
    // Allow 3 cm/s of receiver quantization in addition to 0.6 m/s^2.
    if (!heading.driftFixes || interval <= 0 || interval > DRIFT_FIX_GAP_US
        || vector2NormSq(&change) > sq(3.0f + 60.0f * interval * 1e-6f)) {
        heading.driftFixes = 1;
        heading.steadyUs = 0;
    } else {
        heading.driftFixes = MIN(4, heading.driftFixes + 1);
        heading.steadyUs = MIN(400000U, heading.steadyUs + interval);
    }
    heading.lastDriftCmS = velocity;
}

static bool inRecoveryEnvelope(timeUs_t now, bool starting)
{
    const positionEstimate3d_t *est = positionEstimatorGetEstimate();
    if (!ARMING_FLAG(ARMED) || !tailsitterConfigured() || !tailsitterInHover()
        || !heading.hasFix || !heading.timelyFixes || cmpTimeUs(now, heading.gpsTime) > DRIFT_FIX_GAP_US
        || gyroOverflowDetected() || !imuAttitudeIsFresh(now) || !est->isValidXY || !est->isValidZ) {
        return false;
    }

    const vector2_t position = positionEstimateHorizontalM(est);
    const float speed = positionEstimateGroundspeedCmS(est);
    if (!floatIsFinite(vector2NormSq(&position)) || !floatIsFinite(est->position.v[ENU_U]) || !floatIsFinite(speed)) {
        return false;
    }
    if (starting) {
        if (est->position.v[ENU_U] < 1000.0f || speed > MAX_DRIFT_CMS || gpsSol.groundSpeed > MAX_DRIFT_CMS) {
            return false;
        }
        recovery.drifting = speed > LOW_DRIFT_CMS || gpsSol.groundSpeed > LOW_DRIFT_CMS;
        if (!recovery.drifting) {
            return true;
        }
        const vector2_t fused = {{ est->velocity.v[ENU_E], est->velocity.v[ENU_N] }};
        vector2_t difference;
        vector2Sub(&difference, &fused, &heading.lastDriftCmS);
        return heading.driftFixes >= 4 && heading.steadyUs >= 400000U
            && vector2NormSq(&difference) <= sq(50.0f);
    }
    vector2_t travel;
    vector2Sub(&travel, &position, &recovery.positionM);
    return est->position.v[ENU_U] >= 800.0f && speed < 800.0f && gpsSol.groundSpeed < 800
        && vector2NormSq(&travel) < sq(TS_ACQUIRE_MAX_TRAVEL_M) && cmpTimeUs(now, recovery.start) < TS_ACQUIRE_TIMEOUT_US;
}

static bool exhaustRecovery(void)
{
    recovery.active = false;
    recovery.exhausted = true;
    return false;
}

static bool recoveryError(timeUs_t now, bool newFix, float *error)
{
    if (!inRecoveryEnvelope(now, false) || (recovery.drifting && !recovery.responded
        && cmpTimeUs(now, recovery.start) >= 2000000)) {
        return exhaustRecovery();
    }

    // Use the velocity gained under the commanded right lean, excluding initial drift.
    vector2_t motion = groundVelocityCmS();
    if (newFix) {
        vector2_t change;
        vector2Sub(&change, &motion, &recovery.lastVelocityCmS);
        const float interval = cmpTimeUs(now, recovery.lastFix) * 1e-6f;
        // Allow receiver quantization, but reject a velocity jump during a gentle lean.
        if (vector2NormSq(&change) > sq(50.0f + 600.0f * interval)) {
            return exhaustRecovery();
        }
        recovery.lastFix = now;
        recovery.lastVelocityCmS = motion;
    }
    vector2Sub(&motion, &motion, &recovery.velocityCmS);
    const float speedSq = vector2NormSq(&motion);
    if (speedSq < sq(100.0f) || fabsf(gyro.gyroADCf[X]) > 15.0f) {
        return false;
    }
    const attitudeEulerAngles_t control = imuControlAttitude();
    if (control.values.roll < 40 || control.values.roll > 300 || abs(control.values.pitch - recovery.initialPitch) > 60) {
        return false;
    }
    vector2Normalize(&motion, &motion);
    if (recovery.drifting && newFix) {
        // Track the observed response from 1 m/s gained. A turn of more than
        // 20 degrees during the push is not a consistent heading reference.
        if (vector2NormSq(&recovery.response) < 0.5f) {
            recovery.response = motion;
        } else if (vector2Dot(&recovery.response, &motion) < 0.9396926f) {
            return exhaustRecovery();
        }
        recovery.responded |= speedSq >= sq(200.0f);
    }
    if (speedSq < sq(200.0f)) {
        return false;
    }
    vector2_t forward;
    if (!imuTailsitterHeading(&rMat, tailsitterReferenceAngleDeg(), &forward)) {
        return false;
    }
    // In ENU the expected acceleration is 90 degrees clockwise from the nose.
    const vector2_t right = {{ forward.y, -forward.x }};
    const float cross = vector2Cross(&right, &motion);
    *error = vector2Dot(&right, &motion) > 0.0f ? cross : (cross < 0.0f ? -1.0f : 1.0f);
    return true;
}
#endif

void imuSetTailsitterHeadingRecovery(bool active)
{
#ifdef USE_GPS
    if (!active) {
        recovery.active = false;
        recovery.exhausted = false;
    } else if (!recovery.active && !recovery.exhausted) {
        const timeUs_t now = micros();
        if (!tailsitterHeadingValid(now) && inRecoveryEnvelope(now, true)) {
            recovery.start = now;
            recovery.responded = false;
            vector2Zero(&recovery.response);
            recovery.initialPitch = imuControlAttitude().values.pitch;
            recovery.positionM = positionEstimateHorizontalM(positionEstimatorGetEstimate());
            recovery.velocityCmS = groundVelocityCmS();
            recovery.lastVelocityCmS = recovery.velocityCmS;
            recovery.lastFix = heading.gpsTime;
            recovery.active = true;
        }
    }
#else
    UNUSED(active);
#endif
}

bool imuTailsitterHeadingRecoveryActive(void)
{
#ifdef USE_GPS
    return recovery.active;
#else
    return false;
#endif
}

float imuTailsitterHeadingRecoveryPitchDeg(void)
{
#ifdef USE_GPS
    return recovery.initialPitch * 0.1f;
#else
    return 0.0f;
#endif
}

static void qualifyHeading(timeUs_t now, float dt, float yawDps, headingSource_e candidate, bool newFix)
{
    if (candidate != heading.candidate || candidate == HEADING_NONE || dt <= 0.0f || dt > 0.1f) {
        heading.dwell = 0.0f;
        heading.candidate = candidate;
    } else {
        heading.dwell = fminf(HEADING_DWELL_S, heading.dwell + dt);
    }
    bool qualified = heading.dwell >= HEADING_DWELL_S;
#ifdef USE_GPS
    if (heading.dwell == 0.0f) {
        heading.fixes = 0;
    }
    if (newFix && heading.fixes < 3) {
        heading.fixes++;
    }
    if (candidate == HEADING_CRUISE || candidate == HEADING_RECOVERY) {
        qualified = qualified && heading.fixes >= 3;
    }
#else
    UNUSED(newFix);
#endif
    if (qualified) {
        heading.source = candidate;
        heading.status = HEADING_ALIGNED;
        heading.ageDs = 0;
        heading.uncertaintyDeg = 0.0f;
        heading.slowYawDeg = 0.0f;
        heading.travelDeg = 0.0f;
        // Reusing a measurement between sensor updates cannot extend its lifetime.
#ifdef USE_GPS
        heading.correctedAt = heading.gpsTime;
#endif
#ifdef USE_MAG
        if (candidate == HEADING_COMPASS) {
            heading.correctedAt = mag.lastSampleUs;
        }
#endif
        imuSetTailsitterHeadingRecovery(false);
    }
    propagateHeading(now, dt, yawDps, qualified);

    DEBUG_SET(DEBUG_TAILSITTER_HEADING, 0, heading.source);                                      //!< Heading source
    DEBUG_SET(DEBUG_TAILSITTER_HEADING, 1, heading.status);                                      //!< Qualification state
    DEBUG_SET(DEBUG_TAILSITTER_HEADING, 2, lrintf(10.0f * heading.uncertaintyDeg));               //!< Uncertainty [unit:0.1deg]
    DEBUG_SET(DEBUG_TAILSITTER_HEADING, 3, heading.ageDs);                                       //!< Correction age [unit:0.1s]
    DEBUG_SET(DEBUG_TAILSITTER_HEADING, 4, imuTailsitterHeadingRecoveryActive());                //!< Recovery active
    DEBUG_SET(DEBUG_TAILSITTER_HEADING, 5, imuControlAttitude().values.yaw);                      //!< Control heading [unit:0.1deg]
}

float tailsitterHeadingUpdate(timeUs_t now, float dt, const float *gyroDps, bool useMag, float magError, float courseGain, float courseError)
{
    headingSource_e candidate = HEADING_NONE;
    float correction = 0.0f;
    bool newFix = false;
    const float yawDps = rMat.m[NWU_U][X] * gyroDps[X] + rMat.m[NWU_U][Y] * gyroDps[Y] + rMat.m[NWU_U][Z] * gyroDps[Z];
    const bool continuous = imuAttitudeIsFresh(now) && !gyroOverflowDetected() && floatIsFinite(yawDps)
        && dt > 0.0f && dt <= 0.1f;
    if (!ARMING_FLAG(ARMED) && heading.source && (heading.source != HEADING_COMPASS || !useMag)) {
        tailsitterHeadingReset();
    }
#ifdef USE_GPS
    // A receiver can repeat the same solution in several packets. Providers
    // without solution timestamps still rely on the GPS publication stamp.
    newFix = gpsHasNewData(&heading.stamp) && (!gpsSol.time || gpsSol.time != heading.solutionTime);
    const timeDelta_t interval = cmpTimeUs(now, heading.gpsTime);
    if (newFix) {
        heading.timelyFixes = heading.hasFix && interval > 0 && interval <= DRIFT_FIX_GAP_US;
        heading.solutionTime = gpsSol.time;
        heading.gpsTime = now;
        heading.hasFix = true;
    }
    heading.hasFix = heading.hasFix && sensors(SENSOR_GPS) && STATE(GPS_FIX)
        && gpsSol.numSat > GPS_MIN_SAT_COUNT && cmpTimeUs(now, heading.gpsTime) <= GPS_FIX_TIMEOUT_US;
    if (newFix || !heading.hasFix) {
        updateDrift(interval);
    }
    DEBUG_SET(DEBUG_TAILSITTER_HEADING, 7, heading.hasFix);  //!< Fresh GPS fix
    if (!ARMING_FLAG(ARMED)) {
        imuSetTailsitterHeadingRecovery(false);
    } else if (recovery.active) {
        float error;
        if (recoveryError(now, newFix, &error) && !useMag) {
            correction = error * 12.0f;
            if (fabsf(error) < 0.2f) {
                candidate = HEADING_RECOVERY;
            }
        }
    } else if (heading.hasFix) {
        correction = courseGain * courseError;
        if (courseGain >= 1.5f) {
            if (fabsf(courseError) < 0.2f) {
                candidate = HEADING_CRUISE;
            } else {
                checkHeadingDisagreement(sq(courseError), 1.0f);
            }
        }
    }
#else
    UNUSED(courseGain);
    UNUSED(courseError);
#endif
#ifdef USE_MAG
    // imuCalcMagErr scales the yaw residual by horizontal field strength. Apply
    // the same scale to the alignment threshold, including at steep magnetic dip.
    if (useMag && sq(magError) < sq(0.2f) * heading.horizontalMagSq) {
        candidate = HEADING_COMPASS;
    } else if (useMag) {
        checkHeadingDisagreement(sq(magError), heading.horizontalMagSq);
    }
#else
    UNUSED(magError);
#endif
    DEBUG_SET(DEBUG_TAILSITTER_HEADING, 6, useMag);  //!< Compass usable
    if (!continuous) {
        if (heading.source) {
            invalidateHeading();
        }
        candidate = HEADING_NONE;
    }
    qualifyHeading(now, dt, yawDps, candidate, newFix);
    // Course corrections are suppressed in banked turns. Keep an established
    // wing course through a loiter without extending the hover estimate.
    const bool keepCourse = continuous && tailsitterInCruise() && heading.source == HEADING_CRUISE && canUseGPSHeading;
    canUseGPSHeading = keepCourse || (tailsitterHeadingValid(now) && heading.source != HEADING_COMPASS);
    return correction;
}

static attitudeEulerAngles_t frameAttitude(bool pilot)
{
    if (!tailsitterActive()) {
        return attitude;
    }
    const float reference = tailsitterReferenceAngleDeg();
    float sine, cosine;
    sincosf_approx(DEGREES_TO_RADIANS(reference), &sine, &cosine);
    const float upX = rMat.m[NWU_U][X] * cosine - rMat.m[NWU_U][Z] * sine;
    float upZ = rMat.m[NWU_U][X] * sine + rMat.m[NWU_U][Z] * cosine;
    if (!floatIsFinite(upX) || !floatIsFinite(upZ) || !floatIsFinite(rMat.m[NWU_U][Y])) {
        return attitude;
    }
    vector2_t up = { .x = upX, .y = rMat.m[NWU_U][Y] };
    vector2_t forward = { .x = 1.0f };
    vector3_t body, left, vertical;
    const bool knife = pilot && tailsitterKnifeFrame(&body, &left, &vertical);
    if (knife) {
        const vector3_t gravity = {{rMat.m[NWU_U][X], rMat.m[NWU_U][Y], rMat.m[NWU_U][Z]}};
        up.x = vector3Dot(&gravity, &body);
        up.y = vector3Dot(&gravity, &left);
        upZ = vector3Dot(&gravity, &vertical);
    } else if (pilot && tailsitterConfig()->pilotOrientation != TAILSITTER_BELLY) {
        // Invert the pilot-to-hover rotation before extracting Euler angles.
        const float sign = tailsitterConfig()->pilotOrientation == TAILSITTER_LEFT_WING ? 1.0f : -1.0f;
        const float progress = constrainf(reference / tailsitterHoverTiltDeg(), 0.0f, 1.0f);
        sincosf_approx(sign * progress * M_PIf * 0.5f, &forward.y, &forward.x);
        up = (vector2_t){ .x = vector2Dot(&forward, &up), .y = vector2Cross(&forward, &up) };
    }
    attitudeEulerAngles_t control = attitude;
    control.values.roll = lrintf(atan2_approx(up.y, upZ) * (1800.0f / M_PIf));
    control.values.pitch = lrintf((0.5f * M_PIf - acos_approx(constrainf(-up.x, -1.0f, 1.0f))) * (1800.0f / M_PIf));
    // Project the same forward axis onto the horizontal plane for the HUD.
    if (!knife) {
        body = (vector3_t){ .x = forward.x * cosine, .y = forward.y, .z = -forward.x * sine };
    }
    vector3_t earth;
    matrixVectorMul(&earth, &rMat, &body);
    const float lengthSq = sq(earth.v[NWU_N]) + sq(earth.v[NWU_W]);
    if (lengthSq >= 0.25f && lengthSq <= 1.02f) {
        const float yaw = atan2_approx(-earth.v[NWU_W], earth.v[NWU_N]);
        control.values.yaw = (lrintf(yaw * (1800.0f / M_PIf)) + 3600) % 3600;
    }
    return control;
}

attitudeEulerAngles_t imuControlAttitude(void)
{
    return frameAttitude(false);
}

attitudeEulerAngles_t imuPilotAttitude(void)
{
    return frameAttitude(true);
}

#endif // ENABLE_TAILSITTER
