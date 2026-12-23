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

#include "pg/pg.h"

#define TAILSITTER_THRUST_TRIM_MIN (-15)
#define TAILSITTER_THRUST_TRIM_MAX 15
#define TAILSITTER_HOVER_ANGLE_MIN 5
#define TAILSITTER_HOVER_ANGLE_MAX 45
#define TAILSITTER_RATE_TO_HOVER_MIN 10
#define TAILSITTER_RATE_TO_HOVER_MAX 60
#define TAILSITTER_RATE_TO_CRUISE_MIN 10
#define TAILSITTER_RATE_TO_CRUISE_MAX 60
#define TAILSITTER_HANDOFF_ANGLE_MIN 3
#define TAILSITTER_HANDOFF_ANGLE_MAX 20
#define TAILSITTER_MIN_THROTTLE_MIN 5
#define TAILSITTER_MIN_THROTTLE_MAX 80
#define TAILSITTER_MIN_AIRSPEED_MIN 0
#define TAILSITTER_MIN_AIRSPEED_MAX 40
#define TAILSITTER_TIMEOUT_MIN 3
#define TAILSITTER_TIMEOUT_MAX 30

typedef struct tailsitterConfig_s {
    uint8_t enabled;
    int8_t thrustTrimDeg;
    uint8_t hoverAngleDeg;
    uint8_t rateToHover;
    uint8_t rateToCruise;
    uint8_t handoffAngleDeg;
    uint8_t minThrottlePercent;
    uint8_t minAirspeedMs;
    uint8_t timeoutSeconds;
    uint8_t rthVertical;
} tailsitterConfig_t;

PG_DECLARE(tailsitterConfig_t, tailsitterConfig);
void validateTailsitterConfig(void);

#endif
