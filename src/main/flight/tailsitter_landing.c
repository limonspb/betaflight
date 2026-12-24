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
#include <string.h>

#include "platform.h"

#if ENABLE_TAILSITTER && (ENABLE_FLIGHT_PLAN || defined(USE_ALTITUDE_HOLD))

#include "common/maths.h"
#include "fc/runtime_config.h"
#include "flight/alt_hold.h"
#include "flight/autopilot.h"
#include "flight/imu.h"
#include "flight/landing.h"
#include "flight/landing_wing.h"
#include "flight/position.h"
#include "flight/position_estimator.h"
#include "flight/tailsitter.h"
#include "flight/tailsitter_landing.h"
#include "flight/tilt.h"
#include "pg/tailsitter.h"
#include "sensors/acceleration.h"

static struct {
    landingDetector_t touchdown;
    tiltDetector_t tilt;
    timeUs_t estimateUs;
    float rateCmS;
    float groundCm;
    bool local;
    bool emergency;
    bool braking;
} landing;

void tailsitterLandingReset(void)
{
    memset(&landing, 0, sizeof(landing));
}

void tailsitterLandingEmergency(void)
{
    landing.tilt.sinceUs = 0;
    landing.emergency = true;
    landing.braking = false;
}

bool tailsitterLandingIsEmergency(void)
{
    return landing.emergency;
}

float tailsitterLandingGroundCm(void)
{
    return landing.groundCm;
}

float tailsitterLandingRateCmS(void)
{
    return landing.rateCmS;
}

void tailsitterLandingPositionLost(timeUs_t now)
{
    landing.touchdown = (landingDetector_t){0};
    landing.tilt.sinceUs = 0;
    landing.rateCmS = 0;
    landing.estimateUs = now - LANDING_REQUEST_TIMEOUT_US;
}

static bool landingRequestCurrent(timeUs_t now)
{
    const bool requested = landing.local ? !FLIGHT_MODE(AUTOPILOT_MODE) && altHoldDescending() : FLIGHT_MODE(AUTOPILOT_MODE);
    return requested && positionEstimatorGetEstimate()->isValidZ && tailsitterHoverControlled(now)
        && (uint32_t)cmpTimeUs(now, landing.estimateUs) < LANDING_REQUEST_TIMEOUT_US;
}

static bool descentRequested(void)
{
    return landing.touchdown.startUs && autopilotIsLanding();
}

bool tailsitterLandingDescending(timeUs_t now)
{
    return descentRequested() && landingRequestCurrent(now);
}

bool tailsitterLandingCrash(timeUs_t now, bool throttleRaised)
{
    const uint8_t limit = tailsitterConfig()->crashAngleDeg;
    const timeUs_t sample = imuAttitudeSampleTimeUs();
    // Only the tilt check can span landing brakes and the full descent height.
    if (!limit || !throttleRaised || !(descentRequested() || landing.braking)
        || !landingRequestCurrent(now)
        || !tiltSampleFresh(now, acc.lastSampleUs)) {
        landing.tilt.sinceUs = 0;
        return false;
    }
    // Avoid reading the attitude and evaluating the angle again on faster PID ticks.
    const bool exceeded = sample != landing.tilt.sampleUs && tailsitterTiltExceeded(now, limit);
    return tiltErrorConfirmed(&landing.tilt, now, sample, exceeded);
}

bool tailsitterLandingActive(void)
{
    return landing.rateCmS > 0 || landing.braking;
}

bool tailsitterLandingLocal(bool active, timeUs_t now, float *altitudeCm, float rateCmS)
{
    if (active != landing.local) {
        tailsitterLandingReset();
        landing.local = active;
        if (active) {
            *altitudeCm = getAltitudeCmControl();
            tailsitterLandingEmergency();
        }
    }
    if (!active) {
        return false;
    }
    float targetM = *altitudeCm * 0.01f;
    const tailsitterLandingStatus_e event = tailsitterLandingUpdate(now, landingWingHomeGroundM(), rateCmS * 0.01f, &targetM);
    *altitudeCm = targetM * 100.0f;
    return event == TS_LANDING_SUPPORTED;
}

tailsitterLandingStatus_e tailsitterLandingUpdate(timeUs_t now, float groundM, float rateMps, float *altitudeM)
{
    const positionEstimate3d_t *est = positionEstimatorGetEstimate();
    const float heightM = getAltitudeCmControl() * 0.01f;
    const float climbCmS = getAltitudeDerivativeControl();
    const float clearance = heightM - groundM;
    if (!est->isValidZ || !floatIsFinite(clearance) || !floatIsFinite(climbCmS)
        || !floatIsFinite(rateMps) || rateMps <= 0) {
        tailsitterLandingReset();
        return TS_LANDING_FAILED;
    }
    if ((uint32_t)cmpTimeUs(now, landing.estimateUs) >= LANDING_REQUEST_TIMEOUT_US) {
        tailsitterLandingPositionLost(now);
    }
    landing.groundCm = groundM * 100.0f;
    const bool fresh = positionEstimatorTakeUpdate(POS_EST_CONSUMER_LANDING);
    if (fresh) {
        landing.estimateUs = now;
    }
    // The plan already captured the landing point. Keep tracking it through drift.
    if (!landing.emergency && (!est->isValidXY || !imuIsHeadingValid())) {
        const bool descending = (landing.touchdown.startUs || landing.braking) && landingRequestCurrent(now);
        if (descending && clearance <= 1.0f) {
            tailsitterLandingEmergency();
        } else {
            if (!landing.braking) {
                *altitudeM = heightM;
            }
            landing.braking = landing.braking || landing.touchdown.startUs;
            landing.touchdown = (landingDetector_t){0};
            landing.rateCmS = 0;
            return TS_LANDING_DESCENDING;
        }
    }
    const bool requested = autopilotIsLanding();
    const bool resume = landing.braking && !requested;
    if (resume) {
        *altitudeM = heightM;
    }
    landing.braking = false;
    landing.rateCmS = rateMps * 100.0f;
    if (!landingRequestCurrent(now) || (!requested && !resume)) {
        landing.touchdown = (landingDetector_t){0};
        return TS_LANDING_DESCENDING;
    }
    if (requested) {
        *altitudeM = autopilotLandingTargetAltitudeCm() * 0.01f;
    }
    if (fresh) {
        if (!landing.touchdown.startUs) {
            landing.touchdown.startUs = now;
        }
        if (landingDetected(&landing.touchdown, now, est, autopilotLandingRateCmS(),
                isBelowLandingAltitude(), autopilotConfig()->landingVelocityThreshold, AP_HOVER_DETECTION_DS)) {
            return TS_LANDING_SUPPORTED;
        }
    }
    return TS_LANDING_DESCENDING;
}
#endif
