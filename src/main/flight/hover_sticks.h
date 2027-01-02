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
static inline void hoverAdvanceAltitude(float *targetCm, float altitudeCm, float velocityCmS, float limitCmS, float dtS)
{
    if (fabsf(altitudeCm - *targetCm) < limitCmS) {
        *targetCm += velocityCmS * dtS;
    }
}
