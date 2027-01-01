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

#include "common/maths.h"
#include "pg/pg_ids.h"
#include "pg/tailsitter.h"

PG_REGISTER_WITH_RESET_TEMPLATE(tailsitterConfig_t, tailsitterConfig, PG_TAILSITTER_CONFIG, 2);

PG_RESET_TEMPLATE(tailsitterConfig_t, tailsitterConfig,
    .thrustTrimDeg = 0,
    .hoverAngleDeg = 25,
    .rateToHoverDps = 25,
    .rateToCruiseDps = 30,
    .pilotOrientation = TAILSITTER_BELLY,
    .crashAngleDeg = 70,
    .legacyMinThrottlePercent = 65, // Preserve the previous default on downgrade.
    .vtolTransitionDistanceM = 30,
    .gpsRescueVtolLand = 0,
    .knifeEdgeAngleDeg = 45,
    .throttleFloorPercent = 15,
    .maxSinkRate = 20,
);

void validateTailsitterConfig(void)
{
    tailsitterConfig_t *config = tailsitterConfigMutable();
    if (config->pilotOrientation > TAILSITTER_RIGHT_WING) {
        config->pilotOrientation = TAILSITTER_BELLY;
    }
    config->gpsRescueVtolLand = config->gpsRescueVtolLand == 1;
    config->thrustTrimDeg = constrain(config->thrustTrimDeg, TAILSITTER_THRUST_TRIM_MIN, TAILSITTER_THRUST_TRIM_MAX);
    config->hoverAngleDeg = constrain(config->hoverAngleDeg, TAILSITTER_HOVER_ANGLE_MIN, TAILSITTER_HOVER_ANGLE_MAX);
    config->knifeEdgeAngleDeg = constrain(config->knifeEdgeAngleDeg, TAILSITTER_KNIFE_EDGE_ANGLE_MIN, TAILSITTER_KNIFE_EDGE_ANGLE_MAX);
    config->rateToHoverDps = constrain(config->rateToHoverDps, TAILSITTER_RATE_TO_HOVER_MIN, TAILSITTER_RATE_TO_HOVER_MAX);
    config->rateToCruiseDps = constrain(config->rateToCruiseDps, TAILSITTER_RATE_TO_CRUISE_MIN, TAILSITTER_RATE_TO_CRUISE_MAX);
    config->crashAngleDeg = MIN(config->crashAngleDeg, TAILSITTER_CRASH_ANGLE_MAX);
    config->vtolTransitionDistanceM = MIN(config->vtolTransitionDistanceM, VTOL_TRANSITION_DISTANCE_MAX);
    config->throttleFloorPercent = MIN(config->throttleFloorPercent, TAILSITTER_THROTTLE_FLOOR_MAX);
    config->maxSinkRate = MIN(config->maxSinkRate, TAILSITTER_MAX_SINK_RATE_MAX);
}

#endif
