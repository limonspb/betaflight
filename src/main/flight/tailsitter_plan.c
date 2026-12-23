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

#if ENABLE_TAILSITTER && ENABLE_FLIGHT_PLAN

#include "common/maths.h"
#include "drivers/time.h"
#include "flight/imu.h"
#include "flight/landing_wing.h"
#include "flight/mixer.h"
#include "flight/position.h"
#include "flight/position_estimator.h"
#include "flight/tailsitter.h"
#include "flight/tailsitter_plan.h"
#include "pg/tailsitter.h"

// The normal wing executor owns the itinerary, geofence, progress checks and
// waypoint notifications. Only the vertical portion of a leg is flown here.
typedef enum {
    TS_LEG_WING,
    TS_LEG_CLIMB_OUT,
    TS_LEG_DEPART,
    TS_LEG_HOVER,
    TS_LEG_CAPTURE,
    TS_LEG_DESCEND,
    TS_LEG_INVALID,
} tailLeg_e;

static struct {
    tailLeg_e leg;
    bool hover;
    bool explicitTransition;
    bool landing;
    bool descentSeen;
    bool weightOnFeet;
    float previousClimbCmS;
    float arrestRemainingS;
    vector2_t targetM;
    float altitudeM;
    float groundM;
    float leanCutoffM;
    float rateMps;
    timeUs_t settleUs;
    timeUs_t lastUs;
    landingWingTouchdown_t contact;
} plan;

void tailsitterPlanReset(void)
{
    memset(&plan, 0, sizeof(plan));
}

void tailsitterPlanFinish(void)
{
    // A last hover leg keeps its anchor instead of starting a loiter.
    if (plan.leg != TS_LEG_HOVER) {
        tailsitterPlanReset();
    }
}

bool tailsitterPlanAvailable(void)
{
    return tailsitterConfig()->enabled && isFixedWing();
}

bool tailsitterPlanFailed(void)
{
    return plan.leg != TS_LEG_WING && (plan.leg == TS_LEG_INVALID
        || tailsitterNavFailed() || !positionEstimatorGetEstimate()->isValidZ);
}

bool tailsitterPlanHeadingReady(void)
{
    return !positionEstimatorIsHeadingRequired() || imuIsHeadingValid();
}

void tailsitterPlanPositionLost(timeUs_t now)
{
    // The wing executor pauses waypoint updates while waiting for a fix.
    // Time in that pause must never count towards settling or touchdown.
    plan.settleUs = 0;
    plan.lastUs = now;
    plan.previousClimbCmS = 0;
    plan.arrestRemainingS = 0;
    plan.weightOnFeet = false;
    landingWingTouchdownReset(&plan.contact);
    if (plan.leg == TS_LEG_DESCEND) {
        plan.altitudeM = getAltitudeCmControl() * 0.01f;
    }
}

bool tailsitterPlanLanding(void)
{
    return plan.leg == TS_LEG_DESCEND;
}

static void startLeg(tailLeg_e leg, timeUs_t now)
{
    plan.leg = leg;
    plan.lastUs = now;
    plan.settleUs = 0;
}

bool tailsitterPlanSupported(void)
{
    return tailsitterPlanLanding() && plan.weightOnFeet;
}

float tailsitterPlanLeanScale(void)
{
    // Arrest the lateral correction before contact. The feet need to be
    // under the thrust line even if the last GPS fix is slightly off pad.
    if (!tailsitterPlanLanding()) {
        return 1.0f;
    }
    const float clearanceM = getAltitudeCmControl() * 0.01f - plan.leanCutoffM;
    return constrainf(clearanceM / 1.0f, 0.0f, 1.0f);
}

void tailsitterPlanAbortHover(void)
{
    // Do not drop a vertical aircraft into the conventional wing pitch loop.
    const positionEstimate3d_t *est = positionEstimatorGetEstimate();
    if (tailsitterPlanAvailable() && tailsitterInHover() && est->isValidZ && !tailsitterNavFailed()) {
        plan.targetM = positionEstimateHorizontalM(est);
        plan.altitudeM = getAltitudeCmControl() * 0.01f;
        plan.hover = true;
        startLeg(TS_LEG_HOVER, micros());
    }
}

bool tailsitterPlanDispatch(const waypoint_t *wp, vector3_t *targetM, bool rescue)
{
    const bool vertical = wp->type == WAYPOINT_TYPE_VTOL_TAKEOFF || wp->type == WAYPOINT_TYPE_VTOL_LAND;
    const bool transition = wp->type == WAYPOINT_TYPE_TO_HOVER || wp->type == WAYPOINT_TYPE_TO_CRUISE;
    const bool canHover = tailsitterPlanAvailable();
    const bool previousHover = plan.hover || tailsitterInHover();
    tailsitterPlanReset();
    if (!canHover) {
        if (vertical || transition) {
            plan.leg = TS_LEG_INVALID;
            return true;
        }
        return false;
    }

    const positionEstimate3d_t *est = positionEstimatorGetEstimate();
    const vector2_t here = positionEstimateHorizontalM(est);
    const float height = getAltitudeCmControl() * 0.01f;
    const timeUs_t now = micros();
    plan.targetM = (vector2_t){{targetM->x, targetM->y}};
    plan.altitudeM = targetM->z;
    plan.explicitTransition = transition;
    plan.rateMps = wp->vertRate ? constrainf(wp->vertRate * 0.01f, 0.2f, 2.0f) : 0.8f;
    plan.landing = wp->type == WAYPOINT_TYPE_VTOL_LAND;
    if (transition || wp->type == WAYPOINT_TYPE_VTOL_TAKEOFF) {
        // A configuration change has no map coordinate. Never head for (0,0).
        plan.targetM = here;
        targetM->x = here.x;
        targetM->y = here.y;
        if (transition) {
            targetM->z = plan.altitudeM = height;
        }
    }
    if (!tailsitterPlanHeadingReady() && (vertical || wp->type == WAYPOINT_TYPE_TO_HOVER)) {
        plan.leg = TS_LEG_INVALID;
        return true;
    }
    if (plan.landing) {
        plan.groundM = rescue ? landingWingHomeGroundM() : targetM->z;
        // Home on a standing start is already the sensor height at rest.
        // A surveyed pad instead specifies the surface under the feet.
        // Applying that clearance twice releases lateral braking too soon.
        plan.leanCutoffM = plan.groundM + (rescue && plan.groundM == 0.0f ? 0.0f : 0.35f);
        plan.altitudeM = targetM->z = fmaxf(height, plan.groundM + 5.0f);
        plan.hover = true;
        startLeg(TS_LEG_CAPTURE, now);
    } else if (wp->type == WAYPOINT_TYPE_TO_CRUISE || (previousHover &&
            (wp->type == WAYPOINT_TYPE_LAND || (rescue && wp->type != WAYPOINT_TYPE_HOLD)))) {
        plan.targetM = here;
        plan.altitudeM = height;
        startLeg(TS_LEG_DEPART, now);
        if (!transition && height < landingWingHomeGroundM() + 20.0f) {
            // Climb before handing a low return to the normal wing navigator.
            plan.hover = true;
            plan.altitudeM = landingWingHomeGroundM() + 20.0f;
            startLeg(TS_LEG_CLIMB_OUT, now);
        }
    } else if (wp->type == WAYPOINT_TYPE_TO_HOVER || wp->type == WAYPOINT_TYPE_VTOL_TAKEOFF || previousHover) {
        plan.hover = true;
        startLeg(TS_LEG_HOVER, now);
    }
    return plan.leg != TS_LEG_WING;
}

bool tailsitterPlanTarget(bool *hover, vector2_t *positionM, float *altM, float *climbMps)
{
    if (plan.leg == TS_LEG_WING || plan.leg == TS_LEG_INVALID) {
        return false;
    }
    *hover = plan.hover;
    *positionM = plan.targetM;
    *altM = plan.altitudeM;
    *climbMps = 0.0f;
    return true;
}

tailsitterPlanEvent_e tailsitterPlanUpdate(timeUs_t now, float *remainingM)
{
    if (plan.leg == TS_LEG_WING) {
        return TS_PLAN_WING;
    }
    if (plan.leg == TS_LEG_INVALID || tailsitterNavFailed()) {
        return TS_PLAN_FAILED;
    }
    const positionEstimate3d_t *est = positionEstimatorGetEstimate();
    const vector2_t here = positionEstimateHorizontalM(est);
    if (!est->isValidZ) {
        return TS_PLAN_FAILED;
    }
    const float distance = hypotf(here.x - plan.targetM.x, here.y - plan.targetM.y);
    const float height = getAltitudeCmControl() * 0.01f;
    const float heightError = fabsf(height - plan.altitudeM);
    const float dt = constrainf(cmpTimeUs(now, plan.lastUs) * 1e-6f, 0.0f, 0.2f);
    plan.lastUs = now;
    *remainingM = distance + heightError;
    if (plan.leg == TS_LEG_DEPART) {
        if (tailsitterInCruise()) {
            plan.leg = TS_LEG_WING;
            return plan.explicitTransition ? TS_PLAN_REACHED : TS_PLAN_WING;
        }
        return TS_PLAN_WAIT;
    }
    if (plan.leg == TS_LEG_CAPTURE) {
        // Keep progress continuous when the descent ramp takes ownership.
        *remainingM += fmaxf(0, plan.altitudeM - plan.groundM);
    }
    const bool supported = plan.weightOnFeet;
    plan.weightOnFeet = false;
    if (!tailsitterInHover()) {
        plan.arrestRemainingS = 0;
        plan.previousClimbCmS = 0;
        landingWingTouchdownReset(&plan.contact);
        plan.settleUs = 0;
        return TS_PLAN_WAIT;
    }
    const float aboveGround = height - plan.groundM;
    if (plan.leg == TS_LEG_DESCEND) {
        *remainingM = distance + fmaxf(0, aboveGround);
        // Hold altitude if blown off the pad. Require descent followed by
        // a sustained stop near the declared touchdown elevation.
        if (distance > 2.0f || !est->isValidXY || !tailsitterPlanHeadingReady()) {
            plan.altitudeM = height;
            plan.previousClimbCmS = 0;
            plan.arrestRemainingS = 0;
            landingWingTouchdownReset(&plan.contact);
            return TS_PLAN_WAIT;
        }
        // The height loop trails a descending reference. Give it time to
        // shed a fast rescue descent before the final lean correction fades.
        // Below 6 m use at most the normal vertical landing ramp (0.8 m/s).
        const float approachLimit = 0.8f + 0.7f * constrainf((aboveGround - 6.0f) / 4.0f, 0.0f, 1.0f);
        const float rate = fminf(plan.rateMps, constrainf(aboveGround * 0.35f, 0.3f, approachLimit));
        plan.altitudeM = fmaxf(plan.altitudeM - rate * dt, height - 1.5f);
        const float climbCmS = getAltitudeDerivativeControl();
        plan.descentSeen |= climbCmS < -20.0f;
        // The impact and full sink demand can arrive on different estimator updates.
        const bool nearPad = plan.descentSeen && fabsf(aboveGround) < 0.75f
            && plan.altitudeM < height && positionEstimateGroundspeedCmS(est) < 75.0f;
        if (!nearPad || dt > 0.1f || climbCmS >= 25.0f || climbCmS < plan.previousClimbCmS - 5.0f) {
            plan.arrestRemainingS = 0;
        } else if (dt > 0 && plan.previousClimbCmS < -20.0f && climbCmS - plan.previousClimbCmS > 250.0f * dt) {
            plan.arrestRemainingS = 0.12f;
        } else {
            plan.arrestRemainingS = fmaxf(0.0f, plan.arrestRemainingS - dt);
        }
        plan.weightOnFeet = nearPad && plan.altitudeM < height - 0.25f
            && fabsf(climbCmS) < 25.0f && (supported || plan.arrestRemainingS > 0);
        if (plan.weightOnFeet) {
            plan.arrestRemainingS = 0;
        }
        plan.previousClimbCmS = climbCmS;
        if (!plan.descentSeen || fabsf(aboveGround) >= 1.0f || plan.altitudeM >= height - 0.25f) {
            landingWingTouchdownReset(&plan.contact);
        } else if (landingWingTouchdownUpdate(&plan.contact, now, aboveGround, rate * 100.0f)) {
            return TS_PLAN_LANDED;
        }
        return TS_PLAN_WAIT;
    }

    const bool settled = est->isValidXY && tailsitterPlanHeadingReady() && distance < 1.5f && heightError < 1.0f
        && positionEstimateGroundspeedCmS(est) < 100.0f && fabsf(getAltitudeDerivativeControl()) < 65.0f;
    if (!settled) {
        plan.settleUs = 0;
    } else if (!plan.settleUs) {
        plan.settleUs = now;
    } else if (cmpTimeUs(now, plan.settleUs) >= 700000) {
        if (plan.leg == TS_LEG_CLIMB_OUT) {
            plan.hover = false;
            startLeg(TS_LEG_DEPART, now);
        } else if (plan.landing) {
            startLeg(TS_LEG_DESCEND, now);
        } else {
            return TS_PLAN_REACHED;
        }
    }
    return TS_PLAN_WAIT;
}

#endif
