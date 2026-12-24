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

#include "platform.h"

#if ENABLE_TAILSITTER

#include "common/axis.h"
#include "common/maths.h"
#include "fc/rc.h"
#include "fc/runtime_config.h"
#include "flight/autopilot.h"
#include "flight/flight_plan_nav.h"
#include "flight/imu.h"
#include "flight/pos_hold.h"
#include "flight/position.h"
#include "flight/position_estimator.h"
#include "flight/position_nav.h"
#include "flight/tailsitter.h"
#include "flight/tailsitter_heading.h"
#include "flight/tailsitter_landing.h"
#include "flight/tailsitter_nav.h"
#include "pg/autopilot_wing.h"
#include "pg/pos_hold.h"
#include "pg/tailsitter.h"
#include "rx/rx.h"
#include "scheduler/scheduler.h"

static timeUs_t positionUs;
static uint32_t commandSequence;
static bool positionValid;
static bool pilotPosition;

float tailsitterAutoThrottle(float throttle, uint16_t hoverPwm)
{
    const float low = MAX(rxConfig()->mincheck, PWM_RANGE_MIN);
    const float hover = constrainf((hoverPwm - low) / (PWM_RANGE_MAX - low), 0.0f, 1.0f);
    const float floor = hover * tailsitterConfig()->minThrottlePercent * 0.01f;
    const float cruise = autopilotWingConfig()->cruiseThrottle * 0.01f;
    const float power = fmaxf(throttle, floor);
    const float maximum = (autopilotConfig()->throttleMax - low) / (PWM_RANGE_MAX - low);
    return constrainf(power + tailsitterForwardFlightWeight() * (cruise - power), 0.0f, maximum);
}

void tailsitterPositionReset(void)
{
    positionValid = false;
    autopilotDisableYawControl();
}

static uint32_t activeSequence(void)
{
    return positionNavHasActiveTarget() ? positionNavGetActiveCommand()->sequence : 0;
}

bool tailsitterPositionReady(timeUs_t now)
{
    return positionValid && (uint32_t)cmpTimeUs(now, positionUs) < TAILSITTER_NAV_TIMEOUT_US
        && commandSequence == activeSequence() && pilotPosition == tailsitterPilotHold();
}

bool tailsitterPositionControl(timeUs_t now)
{
#ifndef USE_POSITION_HOLD
    UNUSED(now);
    return false;
#else
    const positionEstimate3d_t *est = positionEstimatorGetEstimate();
    static bool turned;
    const bool pilot = tailsitterPilotHold();
    vector2_t heading;
    const positionNavCommand_t *cmd = positionNavGetActiveCommand();
    if (!est->isValidXY || !floatIsFinite(positionEstimateGroundspeedCmS(est))
        || (cmd->active && (!floatIsFinite(cmd->targetPosEfM.x) || !floatIsFinite(cmd->targetPosEfM.y)
            || !floatIsFinite(cmd->targetPosEfM.z) || (cmd->velocityFfValid
                && (!floatIsFinite(cmd->velocityFfEfMps.x) || !floatIsFinite(cmd->velocityFfEfMps.y)))))
        || !floatIsFinite(est->position.x) || !floatIsFinite(est->position.y)
        || !floatIsFinite(est->acceleration.x) || !floatIsFinite(est->acceleration.y)) {
        tailsitterPositionReset();
        return false;
    }
    if (!imuAttitudeIsFresh(now) || !imuIsHeadingValid()
        || !imuTailsitterHeading(&rMat, 90.0f - tailsitterConfig()->thrustTrimDeg, &heading)) {
        if (cmd->active && FLIGHT_MODE(AUTOPILOT_MODE)) {
            positionNavUpdate(US_TO_INTERVAL(autopilotTaskIntervalUs(TASK_PERIOD_HZ(POSHOLD_TASK_RATE_HZ))), est);
        }
        tailsitterPositionReset();
        return false;
    }
    if (!positionValid || pilotPosition != pilot || (uint32_t)cmpTimeUs(now, positionUs) >= TAILSITTER_NAV_TIMEOUT_US) {
        hoverResetPosition();
        pilotPosition = pilot;
        turned = false;
        if (!pilot) {
            vector2_t bearing;
            if (tailsitterTakeLaunchBearing(now, &bearing)) {
                autopilotSetNavHeadingOverride(true, RADIANS_TO_DEGREES(atan2_approx(bearing.x, bearing.y)));
            } else if (flightPlanNavIsRescuePlanActive()) {
                autopilotSetNavHeadingOverride(true, RADIANS_TO_DEGREES(atan2_approx(heading.x, heading.y)));
            }
        }
    }
    if (turned && (cmd->completed || commandSequence != activeSequence())) {
        autopilotSetNavHeadingOverride(false, 0.0f);
        turned = false;
    }
    const float deadband = posHoldConfig()->deadband * 0.01f;
    hoverSetSticksActive(pilot && (getRcDeflectionAbs(FD_ROLL) > deadband || getRcDeflectionAbs(FD_PITCH) > deadband));
    positionUs = now;
    commandSequence = activeSequence();
    positionValid = hoverPositionControl() && floatIsFinite(hoverAngle[AI_ROLL])
        && floatIsFinite(hoverAngle[AI_PITCH]) && floatIsFinite(hoverYawRate());
    if (!positionValid && imuTailsitterHeadingCoasting()) {
        imuRejectTailsitterHeading();
    }
    const float limit = MIN(tailsitterConfig()->hoverAngleDeg, autopilotConfig()->maxAngle);
    if (positionValid && !turned && FLIGHT_MODE(AUTOPILOT_MODE) && fabsf(hoverAngle[AI_PITCH]) >= 0.95f * limit
        && cmd->active && !cmd->completed && cmd->track == NAV_TRACK_POINT && cmd->fixedTarget && !tailsitterLandingActive()
        && getAltitudeCmControl() > autopilotConfig()->landingAltitudeM * 100.0f) {
        const vector2_t velocity = {{ est->velocity.x, est->velocity.y }};
        const vector2_t error = {{ cmd->targetPosEfM.x * 100.0f - est->position.x, cmd->targetPosEfM.y * 100.0f - est->position.y }};
        if (vector2Dot(&error, &velocity) < 0 && vector2Norm(&error) > autopilotConfig()->waypointHoldRadius) {
            const float side = hoverAngle[AI_ROLL] < 0.0f ? -1.0f : 1.0f;
            const float bearing = RADIANS_TO_DEGREES(atan2_approx(error.x, error.y));
            autopilotSetNavHeadingOverride(true, bearing - side * 90.0f);
            turned = true;
        }
    }
    return positionValid;
#endif
}

void tailsitterNavReset(void)
{
    hoverResetAltitude();
    tailsitterPositionReset();
    tailsitterClearNav();
}

bool tailsitterNavUpdate(timeUs_t now, timeUs_t intervalUs, const hoverTarget_t *target, float *throttle)
{
    const positionEstimate3d_t *est = positionEstimatorGetEstimate();
    if (!est->isValidZ || !imuAttitudeIsFresh(now) || !floatIsFinite(rMat.m[NWU_U][X]) || !floatIsFinite(rMat.m[NWU_U][Z])
        || !floatIsFinite(getAltitudeCmControl()) || !floatIsFinite(getAltitudeDerivativeControl())
        || !floatIsFinite(getAltitudeAccelerationControl()) || !floatIsFinite(target->altitudeM)
        || !floatIsFinite(target->climbMps) || !floatIsFinite(target->rateLimitMps)) {
        tailsitterClearNav();
        return false;
    }

    const bool hover = tailsitterInHover() && target->hover;
    float roll = 0, pitch = 0, yaw = 0;
    if (hover && target->holdXY && tailsitterPositionReady(now) && pilotPosition == target->pilot
        && est->isValidXY && imuIsHeadingValid() && !tailsitterLandingIsEmergency()) {
        roll = hoverAngle[AI_ROLL];
        pitch = -hoverAngle[AI_PITCH];
        yaw = hoverYawRate();
    } else if (hover && target->pilot) {
        const float scale = tailsitterConfig()->hoverAngleDeg / fmaxf(1.0f, vector2Norm(&target->pilotTilt));
        roll = scale * target->pilotTilt.x;
        pitch = -scale * target->pilotTilt.y;
    } else if (hover && target->holdXY && imuTailsitterHeadingRecoveryActive()) {
        pitch = -imuTailsitterHeadingRecoveryPitchDeg();
        roll = 12.0f;
    }

    if (tailsitterLandingRateCmS() > 0) {
        const float rate = tailsitterLandingRateCmS();
        const landingProfile_t profile = { .touchdownRateCmS = fminf(rate, AP_HOVER_TOUCHDOWN_CM_S), .maxRateCmS = rate };
        autopilotLand(&profile, target->altitudeM * 100.0f, intervalUs);
    } else {
        hoverAltitudeControl(target->altitudeM * 100.0f, intervalUs, target->climbMps * 100.0f, target->rateLimitMps * 100.0f);
    }
    *throttle = hoverThrottle();
    tailsitterSetNav(now, target->hover, roll, pitch, yaw, *throttle);
    return !tailsitterNavFailed();
}

#endif
