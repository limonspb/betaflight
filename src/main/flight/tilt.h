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

#include "common/vector.h"

// Use the final commanded and measured up vectors in the same frame.
// Rotation about earth up alone does not change either direction.
static inline bool tiltErrorExceeded(const vector3_t *targetUp, const vector3_t *up, uint8_t degrees)
{
    const float scale = sqrtf(vector3NormSq(up) * vector3NormSq(targetUp));
    // Treat the boundary as within the handoff angle despite roundoff.
    return floatIsFinite(scale) && scale > 0.0f
        && vector3Dot(up, targetUp) < scale * (cos_approx(DEGREES_TO_RADIANS(degrees)) - 1e-6f);
}
