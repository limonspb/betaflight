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

#if ENABLE_TAILSITTER

#include <stdbool.h>

#include "common/time.h"

typedef enum {
    TS_LANDING_DESCENDING,
    TS_LANDING_SUPPORTED,
    TS_LANDING_FAILED,
} tailsitterLandingStatus_e;

void tailsitterLandingReset(void);
bool tailsitterLandingActive(void);
bool tailsitterLandingLocal(bool active, timeUs_t now, float *altitudeCm, float rateCmS);
void tailsitterLandingPositionLost(timeUs_t now);
tailsitterLandingStatus_e tailsitterLandingUpdate(timeUs_t now, float groundM, float rateMps, float *altitudeM);
bool tailsitterLandingDescending(timeUs_t now);
bool tailsitterLandingCrash(timeUs_t now, bool throttleRaised);
float tailsitterLandingGroundCm(void);
float tailsitterLandingRateCmS(void);
void tailsitterLandingEmergency(void);
bool tailsitterLandingIsEmergency(void);

#endif // ENABLE_TAILSITTER
