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

#include <stdbool.h>

#include "common/time.h"
#include "flight/position_estimator.h"

#define FP_LANDING_ESTABLISH_TIMEOUT_US 5000000
#define FP_TOUCHDOWN_MAX_GROUND_MPS 1.0f

// Touchdown while commanding a vertical descent. The caller owns the
// approach, starts a fresh detector for each descent and acts on the result.
typedef struct {
    timeUs_t startUs;
    timeUs_t quietStartUs;
    bool descentEstablished;
} landingDetector_t;

static inline bool landingDetected(landingDetector_t *detector, timeUs_t now, const positionEstimate3d_t *est,
    float commandedDescentCmS, bool belowLandingAltitude, uint8_t velocityThresholdCmS, uint8_t detectionTimeDs)
{
    const float verticalVelocityCmS = est->velocity.v[ENU_U];
    const float sinkThreshold = -0.25f * commandedDescentCmS;
    if (verticalVelocityCmS < sinkThreshold) {
        detector->descentEstablished = true;
    }

    // Braking can stop the descent in mid-air. Above landing altitude
    // require a prior descent and less than 1 m/s across the ground.
    // Near the ground allow a landing that started already at rest.
    const bool monitor = (detector->descentEstablished
            && (belowLandingAltitude || positionEstimateGroundspeedCmS(est) * 0.01f < FP_TOUCHDOWN_MAX_GROUND_MPS))
        || (belowLandingAltitude && cmpTimeUs(now, detector->startUs) >= FP_LANDING_ESTABLISH_TIMEOUT_US);

    // A descent at the commanded rate must never count as quiet.
    const bool quiet = verticalVelocityCmS > sinkThreshold && fabsf(verticalVelocityCmS) < velocityThresholdCmS;
    if (!monitor || !quiet) {
        detector->quietStartUs = 0;
        return false;
    }
    if (!detector->quietStartUs) {
        detector->quietStartUs = now;
        return false;
    }
    return cmpTimeUs(now, detector->quietStartUs) >= (timeDelta_t)(detectionTimeDs * 100000);
}
