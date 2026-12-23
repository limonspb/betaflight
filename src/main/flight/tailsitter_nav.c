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

#include "common/axis.h"
#include "common/maths.h"
#include "flight/imu.h"
#include "flight/mixer.h"
#include "flight/pid.h"
#include "flight/position.h"
#include "flight/position_estimator.h"
#include "flight/tailsitter.h"
#include "flight/tailsitter_nav.h"
#include "pg/autopilot.h"
#include "pg/autopilot_wing.h"
#include "pg/tailsitter.h"
#include "rx/rx.h"

#define HOVER_MAX_SPEED_MPS         3.0f
#define HOVER_MAX_LEAN_DEG         23.0f
#define HOVER_POSITION_GAIN         0.6f  // m/s per metre of position error
#define HOVER_VELOCITY_GAIN         1.4f  // m/s^2 per m/s of velocity error
#define HOVER_WIND_GAIN             0.25f // m/s^2 per metre of accumulated velocity error
#define HOVER_MAX_WIND_ACCEL        3.2f  // m/s^2
#define HOVER_ALTITUDE_GAIN         0.8f  // m/s per metre of altitude error
#define HOVER_MAX_CLIMB_MPS         3.0f
#define HOVER_MAX_DESCENT_MPS       2.0f
#define HOVER_CLIMB_GAIN            0.10f // normalized throttle per m/s
#define HOVER_CLIMB_I_GAIN          0.07f // normalized throttle per metre
#define HOVER_MAX_TRIM              0.35f // maximum learned throttle offset
#define HOVER_RESEED_GAP_US       250000

static struct {
    timeUs_t lastUpdate;
    bool active;
    float hoverThrottle;
    float throttleTrim;
    vector2_t windAccel;
} nav;

static void limitVector(vector2_t *v, float limit)
{
    // Keep the direction of distant targets and keep the squared length in range.
    const float axisMax = fmaxf(fabsf(v->x), fabsf(v->y));
    if (axisMax > limit) {
        vector2Scale(v, v, limit / axisMax);
    }
    const float lengthSq = vector2NormSq(v);
    if (lengthSq > sq(limit)) {
        vector2Scale(v, v, limit / sqrtf(lengthSq));
    }
}

// At nose-up hover, body X points up. Project virtual forward (cos tilt, 0, -sin tilt)
// onto the horizontal plane. This remains well defined through 90 degrees of body pitch.
static bool virtualHeading(const matrix33_t *rotation, float trimDeg, vector2_t *heading)
{
    float sine, cosine;
    sincosf_approx(DEGREES_TO_RADIANS(90.0f - trimDeg), &sine, &cosine);
    heading->v[ENU_E] = -(rotation->m[NWU_W][X] * cosine - rotation->m[NWU_W][Z] * sine);
    heading->v[ENU_N] = rotation->m[NWU_N][X] * cosine - rotation->m[NWU_N][Z] * sine;
    const float lengthSq = vector2NormSq(heading);
    if (!floatIsFinite(lengthSq) || lengthSq < 0.25f || lengthSq > 1.02f) {
        return false;
    }
    vector2Scale(heading, heading, 1.0f / sqrtf(lengthSq));
    return true;
}

// Take a bounded position step, then damp the measured velocity. Integrate in the
// earth frame so that a steady wind correction stays in place when the craft yaws.
static void hoverLean(const positionEstimate3d_t *est, const vector2_t *target, const vector2_t *heading,
                      float dt, float limitDeg, float *rollDeg, float *pitchDeg)
{
    vector2_t velocityError;
    for (int i = 0; i < EF_AXIS_COUNT; i++) {
        const float offsetM = target->v[i] - est->position.v[i] * 0.01f;
        if (!floatIsFinite(offsetM) || !floatIsFinite(est->velocity.v[i])) {
            vector2Zero(&nav.windAccel);
            return;
        }
        velocityError.v[i] = offsetM * HOVER_POSITION_GAIN;
    }
    limitVector(&velocityError, HOVER_MAX_SPEED_MPS);
    for (int i = 0; i < EF_AXIS_COUNT; i++) {
        velocityError.v[i] -= constrainf(est->velocity.v[i] * 0.01f, -100.0f, 100.0f);
    }

    vector2_t accel;
    vector2Scale(&accel, &velocityError, HOVER_VELOCITY_GAIN);
    vector2Add(&accel, &accel, &nav.windAccel);
    const float maxAccel = G_ACCELERATION * tan_approx(DEGREES_TO_RADIANS(limitDeg));
    if (vector2NormSq(&accel) < sq(maxAccel) || vector2Dot(&accel, &velocityError) < 0.0f) {
        vector2_t delta;
        vector2Scale(&delta, &velocityError, HOVER_WIND_GAIN * dt);
        vector2Add(&nav.windAccel, &nav.windAccel, &delta);
        limitVector(&nav.windAccel, HOVER_MAX_WIND_ACCEL);
    }
    const float magnitude = vector2Norm(&accel);
    if (magnitude > 0.0001f) {
        const float leanDeg = fminf(limitDeg, RADIANS_TO_DEGREES(atan2_approx(magnitude, G_ACCELERATION)));
        vector2Scale(&accel, &accel, leanDeg / magnitude);
        *rollDeg = -vector2Cross(heading, &accel); // East of a north heading leans right.
        *pitchDeg = -vector2Dot(heading, &accel);  // Forward acceleration leans nose down.
    }
}

static float normalizedThrottle(float pwm)
{
    const float low = constrainf(rxConfig()->mincheck, PWM_RANGE_MIN, RX_MIN_CHECK_MAX);
    return constrainf((pwm - low) / (PWM_RANGE_MAX - low), 0.0f, 1.0f);
}

static float hoverThrottleTrim(void)
{
    if (autopilotConfig()->hoverThrottle) {
        return normalizedThrottle(autopilotConfig()->hoverThrottle);
    }
    const float throttle = mixerGetThrottle();
    return floatIsFinite(throttle) && throttle > tailsitterConfig()->minThrottlePercent * 0.01f
        ? constrainf(throttle, 0.0f, normalizedThrottle(AUTOPILOT_HOVER_THROTTLE_MAX))
        : normalizedThrottle(AP_HOVER_THROTTLE_DEFAULT);
}

void tailsitterNavReset(void)
{
    nav.active = false;
    tailsitterClearNav();
}

bool tailsitterNavUpdate(timeUs_t now, bool hover, bool holdXY, float leanScale, vector2_t targetEnuM, float altitudeM, float climbMps, float *throttle)
{
    const positionEstimate3d_t *est = positionEstimatorGetEstimate();
    const float heightM = getAltitudeCmControl() * 0.01f;
    const float velocityUpMps = getAltitudeDerivativeControl() * 0.01f;
    if (tailsitterNavFailed()) {
        return false; // The attitude controller owns this latch until an explicit reset.
    }
    if (!est->isValidZ || !imuAttitudeIsFresh(now) || !floatIsFinite(heightM) || !floatIsFinite(velocityUpMps)
        || !floatIsFinite(altitudeM) || !floatIsFinite(climbMps)) {
        tailsitterNavReset();
        return false;
    }
    const timeDelta_t elapsed = cmpTimeUs(now, nav.lastUpdate);
    float dt = 0.0f;
    if (!nav.active || elapsed < 0 || elapsed > HOVER_RESEED_GAP_US) {
        nav.active = true;
        nav.hoverThrottle = hoverThrottleTrim();
        nav.throttleTrim = 0.0f;
        vector2Zero(&nav.windAccel);
    } else {
        dt = elapsed * 1e-6f;
    }
    nav.lastUpdate = now;

    const bool inHover = hover && tailsitterInHover();
    const float wingWeight = tailsitterForwardFlightWeight();
    float rollDeg = 0.0f;
    float pitchDeg = 0.0f;
    vector2_t heading;
    if (inHover && holdXY && est->isValidXY
        && (!positionEstimatorIsHeadingRequired() || imuIsHeadingValid())
        && virtualHeading(&rMat, tailsitterConfig()->thrustTrimDeg, &heading)) {
        const float maxLean = fminf(tailsitterConfig()->hoverAngleDeg, HOVER_MAX_LEAN_DEG);
        hoverLean(est, &targetEnuM, &heading, dt, maxLean, &rollDeg, &pitchDeg);
        rollDeg *= leanScale;
        pitchDeg *= leanScale;
    } else {
        vector2Zero(&nav.windAccel);
    }

    const float targetRate = constrainf(climbMps + HOVER_ALTITUDE_GAIN * (altitudeM - heightM), -HOVER_MAX_DESCENT_MPS, HOVER_MAX_CLIMB_MPS);
    const float rateError = targetRate - velocityUpMps;
    const float leanRad = DEGREES_TO_RADIANS(sqrtf(sq(rollDeg) + sq(pitchDeg)));
    const float hoverBase = nav.hoverThrottle / cos_approx(leanRad);
    const float cruiseBase = autopilotWingConfig()->cruiseThrottle * 0.01f;
    const float base = hoverBase + wingWeight * (cruiseBase - hoverBase);
    // Keep the transition above the throttle gate after rounding.
    const float powerFloor = (tailsitterConfig()->minThrottlePercent + 0.01f) * 0.01f;
    // The configured maximum wins. A transit floor above it fails the power gate instead.
    const float high = normalizedThrottle(autopilotConfig()->throttleMax);
    const float low = fminf(high, inHover ? normalizedThrottle(autopilotConfig()->throttleMin) : powerFloor);
    const float proportional = HOVER_CLIMB_GAIN * rateError;
    const float demand = base + proportional + nav.throttleTrim;
    // The wing carries part of the weight in transit. Learn hover trim only on the tail.
    if (inHover && ((rateError > 0.0f && demand < high) || (rateError < 0.0f && demand > low))) {
        nav.throttleTrim = constrainf(nav.throttleTrim + HOVER_CLIMB_I_GAIN * dt * rateError, -HOVER_MAX_TRIM, HOVER_MAX_TRIM);
    }
    *throttle = constrainf(base + proportional + nav.throttleTrim, low, high);
    tailsitterSetNav(now, hover, rollDeg, pitchDeg, *throttle);
    return !tailsitterNavFailed();
}

#endif // ENABLE_TAILSITTER
