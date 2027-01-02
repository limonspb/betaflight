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

#include <stdint.h>

#include "pg/pg.h"

#define TAILSITTER_THRUST_TRIM_MIN (-15)
#define TAILSITTER_THRUST_TRIM_MAX 15
#define TAILSITTER_HOVER_ANGLE_MIN 5
#define TAILSITTER_HOVER_ANGLE_MAX 45
#define TAILSITTER_KNIFE_EDGE_ANGLE_MIN 15
#define TAILSITTER_KNIFE_EDGE_ANGLE_MAX 75
#define TAILSITTER_RATE_TO_HOVER_MIN 10
#define TAILSITTER_RATE_TO_HOVER_MAX 180
#define TAILSITTER_RATE_TO_CRUISE_MIN 10
#define TAILSITTER_RATE_TO_CRUISE_MAX 180
#define TAILSITTER_THROTTLE_FLOOR_MAX 100
#define TAILSITTER_MAX_SINK_RATE_MAX 200
#define TAILSITTER_CRASH_ANGLE_MAX 90
#define VTOL_TRANSITION_DISTANCE_MAX 200

typedef enum {
    TAILSITTER_BELLY,
    TAILSITTER_LEFT_WING,
    TAILSITTER_RIGHT_WING,
} tailsitterPilotOrientation_e;

typedef struct tailsitterConfig_s {
    int8_t thrustTrimDeg;
    uint8_t hoverAngleDeg;
    uint8_t rateToHoverDps;
    uint8_t rateToCruiseDps;
    uint8_t reservedV2; // Keep the saved offsets of the following fields.
    uint8_t pilotOrientation;
    uint8_t legacyVtolLand; // The old default ON did not imply an opt-in.
    uint8_t legacyMinThrottlePercent;
    uint8_t crashAngleDeg;
    uint8_t reserved[7]; // Former navigation gains in longer v2 records.
    uint8_t vtolTransitionDistanceM;
    uint8_t gpsRescueVtolLand;
    uint8_t knifeEdgeAngleDeg;
    uint8_t throttleFloorPercent; // Absolute collective before mixing, 0 disables.
    uint8_t maxSinkRate;          // dm/s, 0 disables.
} tailsitterConfig_t;

PG_DECLARE(tailsitterConfig_t, tailsitterConfig);
void validateTailsitterConfig(void);

static inline float tailsitterSinkLimitCmS(float limitCmS)
{
    const float maxSinkCmS = tailsitterConfig()->maxSinkRate * 10.0f;
    return maxSinkCmS > 0 && maxSinkCmS < limitCmS ? maxSinkCmS : limitCmS;
}

static inline float tailsitterHoverTiltDeg(void)
{
    return 90.0f - tailsitterConfig()->thrustTrimDeg;
}

#endif
