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
#include "fc/runtime_config.h"
#include "flight/flight_plan_nav.h"
#include "flight/imu.h"
#include "flight/landing_wing.h"
#include "flight/position.h"
#include "flight/position_nav.h"
#include "flight/position_estimator.h"
#include "flight/tailsitter.h"
#include "flight/tailsitter_heading.h"
#include "flight/tailsitter_landing.h"
#include "flight/tailsitter_plan.h"
#include "pg/autopilot.h"
#include "pg/gps_rescue.h"
#include "sensors/gyro.h"

#define TS_ACQUIRE_MIN_HEIGHT_M       10.0f
#define TS_ACQUIRE_MAX_SPEED_CMS      800.0f
#define TS_PASS_RADIUS_M              1.5f
#define TS_TURN_ACCEL_MPS2            1.5f
#define TS_DWELL_MAX_SPEED_CMS        25.0f

typedef enum {
    TS_LEG_WING,
    TS_LEG_CLIMB_OUT,
    TS_LEG_ALIGN,
    TS_LEG_DEPART,
    TS_LEG_ARRIVE,
    TS_LEG_HOVER,
    TS_LEG_PASS,
    TS_LEG_CAPTURE,
    TS_LEG_DESCEND,
    TS_LEG_INVALID,
} tailLeg_e;

static struct {
    tailLeg_e leg;
    bool selected;
    bool hover;
    bool explicitTransition;
    bool rescue;
    bool wingDeparture;
    bool takeoff;
    bool timedStation;
    bool flyBy;
    bool pattern;
    bool recovering;
    bool leaning;
    vector2_t recoveryStartM;
    timeUs_t recoveryStartUs;
    vector2_t targetM;
    vector2_t track;
    vector2_t velocityMps;
    float lengthM;
    float turnLeadM;
    float altitudeM;
    float groundM;
    float rateMps;
    timeUs_t settleUs;
    timeUs_t alignStartUs;
} plan;

static void stopRecovery(void)
{
    if (plan.recovering || imuTailsitterHeadingRecoveryActive()) {
        imuSetTailsitterHeadingRecovery(false);
    }
    plan.leaning = false;
    plan.recovering = false;
}

void tailsitterPlanReset(void)
{
    stopRecovery();
    tailsitterLandingReset();
    memset(&plan, 0, sizeof(plan));
}

void tailsitterPlanFinish(void)
{
    stopRecovery();
    if (plan.leg == TS_LEG_HOVER || plan.leg == TS_LEG_PASS) {
        plan.leg = TS_LEG_HOVER;
        plan.pattern = false;
        vector2Zero(&plan.velocityMps);
    } else if (tailsitterInHover()) {
        tailsitterPlanAbortHover();
    } else {
        tailsitterPlanReset();
    }
}

// A change of configuration is a real command. Starting later in a saved
// plan must not skip a required rotation or substitute a wing leg for hover.
bool tailsitterPlanCanStart(const waypoint_t *waypoints, uint8_t count, uint8_t index)
{
    if (!autopilotVtolAvailable()) {
        return true;
    }
    // Neither endpoint is established mid-rotation. A dispatched wing leg
    // retains cruise ownership after the vertical controller releases it.
    const bool armed = ARMING_FLAG(ARMED);
    const bool startHover = armed ? tailsitterInHover() : tailsitterHoverRequested();
    const bool startCruise = !startHover && (!armed || tailsitterInCruise() || (plan.selected && plan.leg == TS_LEG_WING));
    bool hover = startHover;
    for (unsigned i = 0; i < count; ++i) {
        const waypointType_e type = waypoints[i].type;
        if (waypointIsTransition(type)) {
            hover = type == WAYPOINT_TYPE_TRANSITION_TO_HOVER;
        } else if (i >= index) {
            if (i == index && !(hover ? startHover : startCruise)) {
                return false;
            }
            if (!hover && (type == WAYPOINT_TYPE_VTOL_TAKEOFF || type == WAYPOINT_TYPE_VTOL_LAND)) {
                return false;
            }
        } else if (type == WAYPOINT_TYPE_VTOL_TAKEOFF) {
            hover = true;
        }
    }
    return true;
}

bool tailsitterPlanFailed(void)
{
    return plan.leg != TS_LEG_WING && (plan.leg == TS_LEG_INVALID
        || tailsitterNavFailed() || !positionEstimatorGetEstimate()->isValidZ);
}

bool tailsitterPlanHeadingReady(void)
{
    // Optical flow in cruise cannot supply heading after the rotation.
    return tailsitterHeadingValid(micros());
}

void tailsitterPlanPositionLost(timeUs_t now)
{
    plan.settleUs = 0;
    stopRecovery();
    if (!positionEstimatorGetEstimate()->isValidZ) {
        tailsitterLandingPositionLost(now);
        return;
    }
    if (tailsitterPlanLanding()) {
        if (tailsitterLandingDescending(now) && getAltitudeCmControl() * 0.01f - plan.groundM <= 1.0f) {
            tailsitterLandingEmergency();
            return;
        }
        tailsitterLandingPositionLost(now);
        plan.altitudeM = getAltitudeCmControl() * 0.01f;
    }
}

bool tailsitterPlanLanding(void)
{
    return plan.leg == TS_LEG_DESCEND;
}

void tailsitterPlanDescend(void)
{
    plan.leg = TS_LEG_DESCEND;
}

bool tailsitterPlanTransition(void)
{
    return plan.leg == TS_LEG_ARRIVE || plan.leg == TS_LEG_DEPART;
}

bool tailsitterPlanHolding(void)
{
    return plan.leg == TS_LEG_HOVER;
}

bool tailsitterPlanFacingHome(void)
{
    return plan.wingDeparture && (plan.leg == TS_LEG_HOVER || plan.leg == TS_LEG_CLIMB_OUT || plan.leg == TS_LEG_ALIGN);
}

bool tailsitterPlanRecovering(void)
{
    return plan.recovering;
}

void tailsitterPlanAbortHover(void)
{
    tailsitterPlanReset();
    const positionEstimate3d_t *est = positionEstimatorGetEstimate();
    if (!autopilotVtolAvailable() || !est->isValidZ || tailsitterNavFailed()) {
        return;
    }
    // Reject the route without reversing or abandoning the rotation in progress.
    plan.altitudeM = getAltitudeCmControl() * 0.01f;
    if (tailsitterTransitionTarget(&plan.hover)) {
        plan.leg = plan.hover ? TS_LEG_ARRIVE : TS_LEG_DEPART;
    } else if (tailsitterInHover()) {
        plan.targetM = positionEstimateHorizontalM(est);
        plan.hover = true;
        plan.leg = TS_LEG_HOVER;
    }
}

void tailsitterPlanStartTransition(bool hover)
{
    tailsitterPlanReset();
    if (!autopilotVtolAvailable()) {
        plan.leg = TS_LEG_INVALID;
        return;
    }
    plan.selected = true;
    plan.explicitTransition = true;
    plan.altitudeM = getAltitudeCmControl() * 0.01f;
    plan.hover = hover;
    plan.leg = hover ? TS_LEG_ARRIVE : TS_LEG_DEPART;
}

static float departureClearanceM(void)
{
    return landingWingHomeGroundM() + fmaxf(TS_ACQUIRE_MIN_HEIGHT_M, gpsRescueConfig()->initialClimbM);
}

// A wing departure uses gravity for the rotation. Course becomes available
// with forward motion. Never waive the attitude checks along with heading.
static bool rescueDepartureReady(timeUs_t now, float height, float minimumM)
{
    const positionEstimate3d_t *est = positionEstimatorGetEstimate();
    return plan.wingDeparture && height >= minimumM
        && STATE(GPS_FIX_HOME) && STATE(GPS_FIX) && est->isValidXY && est->isValidZ
        && imuAttitudeIsFresh(now) && !gyroOverflowDetected();
}

// Start the bounded yaw wait only once departure is otherwise possible.
// Keep the hover controller holding station while the wing line is queued.
static void departOrAlign(timeUs_t now, float height)
{
#if ENABLE_RESCUE_PLAN
    plan.leg = TS_LEG_ALIGN;
    if (plan.wingDeparture && flightPlanNavRescueTurnNeeded(cmpTimeUs(now, plan.alignStartUs))) {
        plan.hover = true;
        return;
    }
#else
    UNUSED(now);
#endif
    plan.hover = false;
    plan.altitudeM = height;
    plan.leg = TS_LEG_DEPART;
}

bool tailsitterPlanDispatch(const waypoint_t *wp, vector3_t *targetM, tailsitterRoute_e route)
{
    // Reissuing a lost wing line must not move the hover point or restart the yaw wait.
    if (plan.leg == TS_LEG_ALIGN && route == TS_ROUTE_RESCUE_DEPARTURE && wp->type == WAYPOINT_TYPE_FLYOVER) {
        return true;
    }
    // Once dispatched, the mission owns the configuration. A conventional
    // wing leg releases the vertical controller, and the pilot's switch
    // can still be ON from takeoff when the next wing waypoint arrives.
    const bool rescue = route != TS_ROUTE_MISSION;
    bool toHover = false;
    const bool rotating = rescue && !plan.selected && tailsitterTransitionTarget(&toHover);
    const bool hovering = plan.selected ? plan.hover : tailsitterInHover() || rotating;
    const bool vertical = wp->type == WAYPOINT_TYPE_VTOL_TAKEOFF || wp->type == WAYPOINT_TYPE_VTOL_LAND;
    tailsitterPlanReset();
    if (!autopilotVtolAvailable() || (!rescue && vertical && !hovering)) {
        if (vertical) {
            plan.leg = TS_LEG_INVALID;
            return true;
        }
        return false;
    }

    const vector2_t here = positionEstimateHorizontalM(positionEstimatorGetEstimate());
    const float height = getAltitudeCmControl() * 0.01f;
    plan.targetM = (vector2_t){{targetM->x, targetM->y}};
    plan.altitudeM = targetM->z;
    plan.selected = true;
    plan.rescue = rescue;
    plan.wingDeparture = route == TS_ROUTE_RESCUE_DEPARTURE;
    plan.takeoff = wp->type == WAYPOINT_TYPE_VTOL_TAKEOFF || (hovering && wp->type == WAYPOINT_TYPE_TAKEOFF);
    plan.rateMps = wp->vertRate * 0.01f;
    if (plan.takeoff) {
        plan.targetM = here;
        targetM->x = here.x;
        targetM->y = here.y;
    }

    if (rotating && !toHover && !vertical) {
        plan.altitudeM = height;
        plan.leg = TS_LEG_DEPART;
    } else if (rescue && hovering && (wp->type == WAYPOINT_TYPE_LAND || wp->type == WAYPOINT_TYPE_FLYOVER)) {
        // A low rescue climbs on the tail before the wing takes over its route.
        plan.targetM = here;
        plan.altitudeM = fmaxf(height, departureClearanceM());
        const timeUs_t now = micros();
        if (rotating || height < plan.altitudeM
            || (!tailsitterPlanHeadingReady() && !rescueDepartureReady(now, height, plan.altitudeM))) {
            plan.hover = true;
            plan.leg = TS_LEG_CLIMB_OUT;
        } else {
            plan.alignStartUs = now;
            departOrAlign(now, height);
        }
    } else if (wp->type == WAYPOINT_TYPE_VTOL_LAND || (hovering && wp->type == WAYPOINT_TYPE_LAND)) {
        plan.rateMps = wp->vertRate ? plan.rateMps : autopilotConfig()->landingDescentRate * 0.01f;
        plan.groundM = rescue ? landingWingHomeGroundM() : targetM->z;
        plan.altitudeM = targetM->z = fmaxf(height, plan.groundM + 5.0f);
        plan.hover = true;
        plan.leg = TS_LEG_CAPTURE;
    } else if (hovering) {
        plan.hover = true;
        plan.timedStation = wp->duration && !plan.takeoff && wp->pattern == WAYPOINT_PATTERN_NONE;
        plan.flyBy = wp->type == WAYPOINT_TYPE_FLYBY;
        if (!wp->duration && (wp->type == WAYPOINT_TYPE_FLYOVER || plan.flyBy)) {
            plan.leg = TS_LEG_PASS;
            vector2Sub(&plan.track, &plan.targetM, &here);
            plan.lengthM = vector2Norm(&plan.track);
            vector2Normalize(&plan.track, &plan.track);
        } else {
            plan.leg = TS_LEG_HOVER;
        }
    }
    return plan.leg != TS_LEG_WING;
}

static void updateMovingTarget(void)
{
    hoverTarget_t target;
    if (positionNavHasActiveTarget() && tailsitterPlanTarget(&target)) {
        const vector3_t moving = { .x = target.positionM.x, .y = target.positionM.y, .z = target.altitudeM };
        positionNavMoveTargetEf(&moving);
        positionNavSetVelocityFeedforward(&target.velocityMps);
    }
}

void tailsitterPlanSetPath(float speedMps, const vector2_t *nextM)
{
    if (plan.leg != TS_LEG_PASS) {
        return;
    }
    // Keep a nonzero velocity along the leg. Position control removes cross-track error.
    const float speed = fmaxf(speedMps, 0.1f);
    plan.turnLeadM = 0.0f;
    vector2Scale(&plan.velocityMps, &plan.track, speed);
    updateMovingTarget();
    if (plan.flyBy && nextM) {
        vector2_t outgoing;
        vector2Sub(&outgoing, nextM, &plan.targetM);
        const float lengthM = vector2Norm(&outgoing);
        if (lengthM > TS_PASS_RADIUS_M) {
            const float cosine = constrainf(vector2Dot(&plan.track, &outgoing) / lengthM, -1.0f, 1.0f);
            const float radiusM = sq(speed) / TS_TURN_ACCEL_MPS2;
            plan.turnLeadM = fminf(fminf(lengthM, plan.lengthM) * 0.5f, radiusM * sqrtf((1.0f - cosine) / fmaxf(0.25f, 1.0f + cosine)));
        }
    }
}

void tailsitterPlanPattern(vector2_t targetM, vector2_t velocityMps)
{
    plan.pattern = true;
    plan.targetM = targetM;
    plan.velocityMps = velocityMps;
    updateMovingTarget();
}

bool tailsitterPlanPassing(void)
{
    return plan.leg == TS_LEG_PASS;
}

static float distanceToGate(const vector2_t *here)
{
    vector2_t toGate;
    vector2Sub(&toGate, &plan.targetM, here);
    return vector2Dot(&plan.track, &toGate);
}

static void planVelocity(vector2_t *velocityMps)
{
    *velocityMps = plan.velocityMps;
    if (tailsitterPlanPassing()) {
        const vector2_t here = positionEstimateHorizontalM(positionEstimatorGetEstimate());
        const float along = distanceToGate(&here);
        // A missed gate (crosswind or height error) must be recaptured. Do
        // not keep propelling the aircraft down the extension of the line.
        if (along < 0.0f) {
            vector2Zero(velocityMps);
        } else if (fabsf(plan.altitudeM - getAltitudeCmControl() * 0.01f) >= 1.0f) {
            const float limit = sqrtf(2.0f * TS_TURN_ACCEL_MPS2 * along);
            vector2Scale(velocityMps, &plan.track, fminf(vector2Norm(&plan.velocityMps), limit));
        }
    }
}

bool tailsitterPlanTarget(hoverTarget_t *target)
{
    if (!plan.selected && tailsitterPlanTransition() && (plan.hover ? tailsitterInHover() : tailsitterInCruise())) {
        tailsitterPlanAbortHover();
    }
    if (plan.leg == TS_LEG_WING || plan.leg == TS_LEG_INVALID) {
        return false;
    }
    *target = (hoverTarget_t){
        .positionM = plan.targetM,
        .altitudeM = plan.altitudeM,
        .hover = plan.hover,
        .holdXY = !tailsitterPlanTransition(),
        .landing = tailsitterPlanLanding(),
    };
    if (!target->holdXY) {
        target->positionM = positionEstimateHorizontalM(positionEstimatorGetEstimate());
        // Resist height loss during departure until the wing takes over.
        const float height = getAltitudeCmControl() * 0.01f;
        target->altitudeM = plan.hover ? height : fmaxf(height, plan.altitudeM);
    } else if (tailsitterPlanPassing()) {
        const vector2_t here = positionEstimateHorizontalM(positionEstimatorGetEstimate());
        vector2_t along;
        vector2Scale(&along, &plan.track, fmaxf(distanceToGate(&here), 0.0f));
        vector2Sub(&target->positionM, &plan.targetM, &along);
    }
    if ((tailsitterPlanPassing() || plan.pattern) && !plan.recovering) {
        planVelocity(&target->velocityMps);
    }
    if (plan.wingDeparture && plan.leg == TS_LEG_CLIMB_OUT) {
        target->rateLimitMps = gpsRescueConfig()->ascendRate * 0.01f;
    } else if (!plan.rescue && (tailsitterPlanHolding() || tailsitterPlanPassing())) {
        target->rateLimitMps = plan.rateMps;
    }
    return true;
}

// A stationary GPS cannot distinguish the nose from a sideways drift. Request
// a short lean only after a vertical climb and a low-speed sample.
static tailsitterPlanEvent_e recoverHeading(timeUs_t now, const positionEstimate3d_t *est, float height)
{
    const vector2_t here = positionEstimateHorizontalM(est);
    if (!plan.recovering) {
        plan.recoveryStartUs = now;
        plan.recoveryStartM = here;
        plan.recovering = true;
    }
    vector2_t drift;
    vector2Sub(&drift, &here, &plan.recoveryStartM);
    const float speedCmS = positionEstimateGroundspeedCmS(est);
    const float minHeight = landingWingHomeGroundM() + TS_ACQUIRE_MIN_HEIGHT_M;
    if (!est->isValidXY || (height < minHeight && (plan.leaning || plan.altitudeM < minHeight))
        || cmpTimeUs(now, plan.recoveryStartUs) >= TS_ACQUIRE_TIMEOUT_US
        || vector2NormSq(&drift) >= sq(TS_ACQUIRE_MAX_TRAVEL_M) || speedCmS > TS_ACQUIRE_MAX_SPEED_CMS) {
        stopRecovery();
        if (!plan.rescue) {
            return TS_PLAN_NO_HEADING;
        }
        // Descend locally. Only brake drift if heading and position recover.
        plan.leg = TS_LEG_DESCEND;
        plan.targetM = here;
        plan.groundM = landingWingHomeGroundM();
        plan.altitudeM = height;
        plan.rateMps = 0.5f;
        tailsitterLandingEmergency();
    } else if (rescueDepartureReady(now, height, plan.altitudeM)) {
        // An expired or unsafe recovery still lands, even at the climb limit.
        stopRecovery();
        if (plan.leg == TS_LEG_HOVER) {
            // Advance the injected climb HOLD to its wing leg.
            return TS_PLAN_REACHED;
        }
        plan.hover = false;
        plan.altitudeM = height;
        plan.leg = TS_LEG_DEPART;
    } else if (!plan.leaning && height >= minHeight) {
        // The IMU checks speed and the history of independent fixes.
        imuSetTailsitterHeadingRecovery(true);
        plan.leaning = imuTailsitterHeadingRecoveryActive();
    }
    return TS_PLAN_WAIT;
}

tailsitterPlanEvent_e tailsitterPlanUpdate(timeUs_t now, float *remainingM)
{
    if (plan.leg == TS_LEG_WING) {
        return TS_PLAN_WING;
    }
    if (tailsitterPlanFailed()) {
        return TS_PLAN_FAILED;
    }
    const positionEstimate3d_t *est = positionEstimatorGetEstimate();
    const vector2_t here = positionEstimateHorizontalM(est);
    const float height = getAltitudeCmControl() * 0.01f;
    if (tailsitterPlanTransition()) {
        // Handoff is an attitude decision. Never fly back to the entry point.
        *remainingM = 0.0f;
        if (plan.leg == TS_LEG_DEPART && tailsitterInCruise()) {
            plan.leg = TS_LEG_WING;
            return plan.explicitTransition ? TS_PLAN_REACHED : TS_PLAN_WING;
        }
        if (plan.leg == TS_LEG_ARRIVE && tailsitterInHover()) {
            plan.leg = TS_LEG_HOVER;
            plan.targetM = here;
            plan.altitudeM = height;
            return TS_PLAN_REACHED;
        }
        return TS_PLAN_WAIT;
    }
    const float heightError = fabsf(height - plan.altitudeM);
    vector2_t delta;
    vector2Sub(&delta, &plan.targetM, &here);
    const float distance = vector2Norm(&delta);
    *remainingM = distance + heightError;
    if (plan.leg == TS_LEG_DESCEND) {
        *remainingM = tailsitterLandingIsEmergency() ? height - plan.groundM
            : distance + fmaxf(0.0f, height - plan.groundM);
        const tailsitterLandingStatus_e status = tailsitterLandingUpdate(now, plan.groundM, plan.rateMps, &plan.altitudeM);
        if (status == TS_LANDING_SUPPORTED) {
            return TS_PLAN_LANDED;
        }
        return status == TS_LANDING_DESCENDING ? TS_PLAN_WAIT : TS_PLAN_FAILED;
    }
    if (plan.leg == TS_LEG_CAPTURE) {
        *remainingM += fmaxf(0.0f, plan.altitudeM - plan.groundM);
    }
    if (!tailsitterInHover()) {
        plan.settleUs = 0;
        return TS_PLAN_WAIT;
    }

    if (plan.leg == TS_LEG_ALIGN) {
        // The climb is complete. Keep the clearance floor and flight
        // checks even if heading drops or the yaw wait expires.
        if (rescueDepartureReady(now, height, departureClearanceM())) {
            departOrAlign(now, height);
        }
        return TS_PLAN_WAIT;
    }

    const bool climb = plan.takeoff || plan.leg == TS_LEG_CLIMB_OUT || (plan.rescue && plan.leg == TS_LEG_HOVER);
    if (!tailsitterPlanHeadingReady()) {
        plan.settleUs = 0;
        // Waiting for the entire climb lets wind carry a blind takeoff away.
        const float acquireM = fminf(plan.altitudeM - 0.5f, landingWingHomeGroundM() + TS_ACQUIRE_MIN_HEIGHT_M);
        if (climb && !plan.recovering && height < acquireM) {
            *remainingM = heightError;
            return TS_PLAN_WAIT;
        }
        return recoverHeading(now, est, height);
    }
    if (plan.recovering) {
        stopRecovery();
        // Rescue can leave from here. A mission takeoff keeps the launch point.
        if (climb && plan.rescue) {
            plan.targetM = here;
            if (positionNavHasActiveTarget() && positionNavGetActiveCommand()->track == NAV_TRACK_POINT) {
                const vector3_t target = { .x = here.x, .y = here.y, .z = plan.altitudeM };
                positionNavMoveTargetEf(&target);
            }
            return TS_PLAN_WAIT;
        }
    }
    if (plan.leg == TS_LEG_PASS) {
        updateMovingTarget();
        const float along = vector2Dot(&delta, &plan.track);
        const float cross = fabsf(vector2Cross(&delta, &plan.track));
        const bool reached = distance <= TS_PASS_RADIUS_M
            || (plan.lengthM > 0.0f && along >= -TS_PASS_RADIUS_M && along <= plan.turnLeadM && cross <= TS_PASS_RADIUS_M);
        if (reached && heightError < 1.0f) {
            return TS_PLAN_REACHED;
        }
        return TS_PLAN_WAIT;
    }

    if (plan.leg == TS_LEG_CAPTURE && flightPlanNavIsRescuePlanActive()) {
        // Keep flying the point command while descending from the actual arrival height.
        if (positionNavHasActiveTarget() && est->isValidXY && floatIsFinite(height)
            && distance <= FP_RESCUE_DESCENT_START_M) {
            plan.altitudeM = height;
            plan.leg = TS_LEG_HOVER;
            return TS_PLAN_CAPTURED;
        }
        return TS_PLAN_WAIT;
    }

    // A slow approach can spend the entire requested dwell inside the
    // arrival radius. Count station time only once the motion has died away.
    if (plan.selected && plan.leg != TS_LEG_CLIMB_OUT && positionNavHasActiveTarget() && !positionNavTargetReached()) {
        plan.settleUs = 0;
        return TS_PLAN_WAIT;
    }
    const bool capturing = plan.timedStation && !plan.settleUs;
    const float radiusM = autopilotConfig()->waypointHoldRadius * 0.01f;
    // A vertical takeoff must finish braking the acquisition maneuver
    // before leaving the launch column. Do not constrain a transition.
    const bool station = capturing || (plan.takeoff && !plan.rescue);
    const float speedCmS = station ? TS_DWELL_MAX_SPEED_CMS : 100.0f;
    const bool settled = est->isValidXY && distance < radiusM && heightError < 1.0f
        && positionEstimateGroundspeedCmS(est) < speedCmS
        && fabsf(getAltitudeDerivativeControl()) < (capturing ? TS_DWELL_MAX_SPEED_CMS : 65.0f);
    if (!settled) {
        plan.settleUs = 0;
    } else if (!plan.settleUs) {
        plan.settleUs = now;
    } else if (cmpTimeUs(now, plan.settleUs) >= 700000) {
        if (plan.leg == TS_LEG_CLIMB_OUT) {
            plan.alignStartUs = now;
            departOrAlign(now, height);
        } else if (plan.leg == TS_LEG_CAPTURE) {
            plan.leg = TS_LEG_HOVER;
            return TS_PLAN_CAPTURED;
        } else {
            return TS_PLAN_REACHED;
        }
    }
    return TS_PLAN_WAIT;
}

#endif // ENABLE_TAILSITTER && ENABLE_FLIGHT_PLAN
