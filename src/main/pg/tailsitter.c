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

PG_REGISTER_WITH_RESET_TEMPLATE(tailsitterConfig_t, tailsitterConfig, PG_TAILSITTER_CONFIG, 0);

PG_RESET_TEMPLATE(tailsitterConfig_t, tailsitterConfig,
    .enabled = 0,
    .thrustTrimDeg = 0,
    .hoverAngleDeg = 25,
    .rateToHover = 25,
    .rateToCruise = 30,
    .handoffAngleDeg = 10,
    .minThrottlePercent = 20,
    .minAirspeedMs = 0,
    .timeoutSeconds = 8,
    .rthVertical = 0,
);

void validateTailsitterConfig(void)
{
    tailsitterConfig_t *config = tailsitterConfigMutable();
    config->enabled = config->enabled == 1;
    config->rthVertical = config->rthVertical == 1;
    config->thrustTrimDeg = constrain(config->thrustTrimDeg, TAILSITTER_THRUST_TRIM_MIN, TAILSITTER_THRUST_TRIM_MAX);
    config->hoverAngleDeg = constrain(config->hoverAngleDeg, TAILSITTER_HOVER_ANGLE_MIN, TAILSITTER_HOVER_ANGLE_MAX);
    config->rateToHover = constrain(config->rateToHover, TAILSITTER_RATE_TO_HOVER_MIN, TAILSITTER_RATE_TO_HOVER_MAX);
    config->rateToCruise = constrain(config->rateToCruise, TAILSITTER_RATE_TO_CRUISE_MIN, TAILSITTER_RATE_TO_CRUISE_MAX);
    config->handoffAngleDeg = constrain(config->handoffAngleDeg, TAILSITTER_HANDOFF_ANGLE_MIN, TAILSITTER_HANDOFF_ANGLE_MAX);
    config->minThrottlePercent = constrain(config->minThrottlePercent, TAILSITTER_MIN_THROTTLE_MIN, TAILSITTER_MIN_THROTTLE_MAX);
    config->minAirspeedMs = constrain(config->minAirspeedMs, TAILSITTER_MIN_AIRSPEED_MIN, TAILSITTER_MIN_AIRSPEED_MAX);
    config->timeoutSeconds = constrain(config->timeoutSeconds, TAILSITTER_TIMEOUT_MIN, TAILSITTER_TIMEOUT_MAX);
}

#endif
