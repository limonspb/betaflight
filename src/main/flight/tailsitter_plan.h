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

#include "common/time.h"
#include "common/vector.h"
#include "pg/flight_plan.h"

typedef enum {
    TS_PLAN_WING,
    TS_PLAN_WAIT,
    TS_PLAN_REACHED,
    TS_PLAN_LANDED,
    TS_PLAN_FAILED,
} tailsitterPlanEvent_e;

void tailsitterPlanReset(void);
void tailsitterPlanPositionLost(timeUs_t now);
bool tailsitterPlanAvailable(void);
bool tailsitterPlanFailed(void);
bool tailsitterPlanHeadingReady(void);
bool tailsitterPlanDispatch(const waypoint_t *wp, vector3_t *targetM, bool rescue);
tailsitterPlanEvent_e tailsitterPlanUpdate(timeUs_t now, float *remainingM);
bool tailsitterPlanTarget(bool *hover, vector2_t *positionM, float *altM, float *climbMps);
bool tailsitterPlanLanding(void);
float tailsitterPlanLeanScale(void);
bool tailsitterPlanSupported(void);
void tailsitterPlanAbortHover(void);
void tailsitterPlanFinish(void);
