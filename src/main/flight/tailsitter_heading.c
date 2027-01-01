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

#include <math.h>

#include "platform.h"

#if ENABLE_TAILSITTER

#include "common/axis.h"
#include "common/maths.h"
#include "flight/imu.h"
#include "flight/tailsitter.h"
#include "pg/tailsitter.h"

attitudeEulerAngles_t imuPilotAttitude(void)
{
    if (!tailsitterActive()) {
        return attitude;
    }
    const float reference = tailsitterReferenceAngleDeg();
    float sine, cosine;
    sincosf_approx(DEGREES_TO_RADIANS(reference), &sine, &cosine);
    const float upX = rMat.m[NWU_U][X] * cosine - rMat.m[NWU_U][Z] * sine;
    float upZ = rMat.m[NWU_U][X] * sine + rMat.m[NWU_U][Z] * cosine;
    if (!floatIsFinite(upX) || !floatIsFinite(upZ) || !floatIsFinite(rMat.m[NWU_U][Y])) {
        return attitude;
    }
    vector2_t up = { .x = upX, .y = rMat.m[NWU_U][Y] };
    vector2_t forward = { .x = 1.0f };
    vector3_t body, left, vertical;
    const bool knife = tailsitterKnifeFrame(&body, &left, &vertical);
    if (knife) {
        const vector3_t gravity = {{rMat.m[NWU_U][X], rMat.m[NWU_U][Y], rMat.m[NWU_U][Z]}};
        up.x = vector3Dot(&gravity, &body);
        up.y = vector3Dot(&gravity, &left);
        upZ = vector3Dot(&gravity, &vertical);
    } else if (tailsitterConfig()->pilotOrientation != TAILSITTER_BELLY) {
        // Invert the pilot-to-hover rotation before extracting Euler angles.
        const float sign = tailsitterConfig()->pilotOrientation == TAILSITTER_LEFT_WING ? 1.0f : -1.0f;
        const float progress = constrainf(reference / tailsitterHoverTiltDeg(), 0.0f, 1.0f);
        sincosf_approx(sign * progress * M_PIf * 0.5f, &forward.y, &forward.x);
        up = (vector2_t){ .x = vector2Dot(&forward, &up), .y = vector2Cross(&forward, &up) };
    }
    attitudeEulerAngles_t control = attitude;
    control.values.roll = lrintf(atan2_approx(up.y, upZ) * (1800.0f / M_PIf));
    control.values.pitch = lrintf((0.5f * M_PIf - acos_approx(constrainf(-up.x, -1.0f, 1.0f))) * (1800.0f / M_PIf));
    // Project the same forward axis onto the horizontal plane for the HUD.
    if (!knife) {
        body = (vector3_t){ .x = forward.x * cosine, .y = forward.y, .z = -forward.x * sine };
    }
    vector3_t earth;
    matrixVectorMul(&earth, &rMat, &body);
    const float lengthSq = sq(earth.v[NWU_N]) + sq(earth.v[NWU_W]);
    if (lengthSq >= 0.25f && lengthSq <= 1.02f) {
        const float yaw = atan2_approx(-earth.v[NWU_W], earth.v[NWU_N]);
        control.values.yaw = (lrintf(yaw * (1800.0f / M_PIf)) + 3600) % 3600;
    }
    return control;
}

#endif // ENABLE_TAILSITTER
