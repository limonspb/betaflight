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

#include "common/axis.h"
#include "common/maths.h"
#include "common/time.h"
#include "common/vector.h"

// Both the planner and the heading estimator bound the acquisition maneuver.
#define TS_ACQUIRE_MAX_TRAVEL_M 30.0f
#define TS_ACQUIRE_TIMEOUT_US   8000000

bool imuTailsitterHeadingCoasting(void);
void imuRejectTailsitterHeading(void);
void imuSetTailsitterHeadingRecovery(bool active);
bool imuTailsitterHeadingRecoveryActive(void);
float imuTailsitterHeadingRecoveryPitchDeg(void);

// Resolve the control frame's forward axis in the ENU horizontal plane.
static inline bool imuTailsitterHeading(const matrix33_t *rotation, float referenceDeg, vector2_t *heading)
{
    float sine, cosine;
    sincosf_approx(DEGREES_TO_RADIANS(referenceDeg), &sine, &cosine);
    heading->v[ENU_E] = rotation->m[NWU_W][Z] * sine - rotation->m[NWU_W][X] * cosine;
    heading->v[ENU_N] = rotation->m[NWU_N][X] * cosine - rotation->m[NWU_N][Z] * sine;
    const float lengthSq = vector2NormSq(heading);
    if (!floatIsFinite(lengthSq) || lengthSq < 0.25f || lengthSq > 1.02f) {
        return false;
    }
    vector2Scale(heading, heading, 1.0f / sqrtf(lengthSq));
    return true;
}

void tailsitterHeadingReset(void);
bool tailsitterHeadingValid(timeUs_t now);
#ifdef USE_MAG
bool tailsitterCompassUsable(timeUs_t now);
#endif
float tailsitterHeadingUpdate(timeUs_t now, float dt, const float *gyroDps, bool useMag, float magError, float courseGain, float courseError);

#endif
