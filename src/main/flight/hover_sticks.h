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

#include "common/maths.h"
#include "common/vector.h"
#include "rx/rx.h"

static inline uint16_t hoverCapturePwm(float throttle)
{
    return (uint16_t)lrintf(constrainf(rcThrottleToUs(throttle), 1100.0f, 1700.0f));
}

// Callers park the target at low throttle. Just above low is full descent.
static inline float hoverClimbStick(float throttle, float hover, float deadband)
{
    const float low = hover - deadband * hover;
    const float high = hover + deadband * (1.0f - hover);
    if (throttle < low) {
        return scaleRangef(throttle, 0.0f, low, -1.0f, 0.0f);
    }
    if (throttle > high) {
        return scaleRangef(throttle, high, 1.0f, 0.0f, 1.0f);
    }
    return 0.0f;
}

// Keep the altitude target within one second of travel at the configured rate.
static inline void hoverAdvanceAltitude(float *target, float altitude, float velocity, float limit, float dt)
{
    if (fabsf(altitude - *target) < limit) {
        *target += velocity * dt;
    }
}

// Rotate pilot forward and right into east and north.
static inline vector2_t hoverStickVelocity(float forward, float right, float cosYaw, float sinYaw)
{
    return (vector2_t){ .x = forward * sinYaw + right * cosYaw, .y = forward * cosYaw - right * sinYaw };
}
