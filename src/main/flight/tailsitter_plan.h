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

#pragma once

#if ENABLE_TAILSITTER && ENABLE_FLIGHT_PLAN

#include <stdbool.h>

#include "common/time.h"
#include "flight/autopilot_wing.h"
#include "pg/flight_plan.h"

typedef enum {
    TS_PLAN_WING,
    TS_PLAN_WAIT,
    TS_PLAN_REACHED,
    TS_PLAN_CAPTURED,
    TS_PLAN_LANDED,
    TS_PLAN_FAILED,
    TS_PLAN_NO_HEADING,
} tailsitterPlanEvent_e;

typedef enum {
    TS_ROUTE_MISSION,
    TS_ROUTE_RETURN,
    TS_ROUTE_RESCUE_DEPARTURE,
} tailsitterRoute_e;

void tailsitterPlanReset(void);
void tailsitterPlanPositionLost(timeUs_t now);
bool tailsitterPlanCanStart(const waypoint_t *waypoints, uint8_t count, uint8_t index);
bool tailsitterPlanFailed(void);
bool tailsitterPlanHeadingReady(void);
void tailsitterPlanStartTransition(bool hover);
bool tailsitterPlanDispatch(const waypoint_t *wp, vector3_t *targetM, tailsitterRoute_e route);
tailsitterPlanEvent_e tailsitterPlanUpdate(timeUs_t now, float *remainingM);
bool tailsitterPlanTarget(hoverTarget_t *target);
bool tailsitterPlanLanding(void);
void tailsitterPlanDescend(void);
bool tailsitterPlanTransition(void);
bool tailsitterPlanPassing(void);
bool tailsitterPlanPointArrival(void);
void tailsitterPlanSetPath(float speedMps, float gateM, float cornerMps);
void tailsitterPlanPattern(vector2_t targetM, vector2_t velocityMps);
bool tailsitterPlanHolding(void);
bool tailsitterPlanFacingHome(void);
bool tailsitterPlanRecovering(void);
void tailsitterPlanAbortHover(void);
void tailsitterPlanFinish(void);

#endif // ENABLE_TAILSITTER && ENABLE_FLIGHT_PLAN
