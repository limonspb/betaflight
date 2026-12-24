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

#include "common/time.h"
#include "common/vector.h"

#define TILT_SAMPLE_GAP_US 25000
#define TILT_CONFIRM_US 200000

// One detector per command source. Reset sinceUs when control is interrupted,
// keeping the sample timestamp so the same reading cannot restart the dwell.
typedef struct {
    timeUs_t sinceUs;
    timeUs_t sampleUs;
} tiltDetector_t;

static inline bool tiltSampleFresh(timeUs_t now, timeUs_t sample)
{
    // A sample can arrive just after the scheduler timestamps the task.
    const timeDelta_t age = cmpTimeUs(now, sample);
    return age >= -2000 && age <= TILT_SAMPLE_GAP_US;
}

// Use the final commanded and measured up vectors in the same frame.
// Rotation about earth up alone does not change either direction.
static inline bool tiltErrorExceeded(const vector3_t *targetUp, const vector3_t *up, uint8_t degrees)
{
    const float scale = sqrtf(vector3NormSq(up) * vector3NormSq(targetUp));
    // Roundoff at equality must favour staying armed.
    return floatIsFinite(scale) && scale > 0.0f
        && vector3Dot(up, targetUp) < scale * (cos_approx(DEGREES_TO_RADIANS(degrees)) - 1e-6f);
}

// Pass the result of tiltErrorExceeded for each new attitude sample.
// A repeated read cannot advance the dwell, but a frozen estimate expires.
static inline bool tiltErrorConfirmed(tiltDetector_t *detector, timeUs_t now, timeUs_t sample, bool exceeded)
{
    if (!tiltSampleFresh(now, sample)) {
        detector->sinceUs = 0;
        return false;
    }
    const timeDelta_t gap = cmpTimeUs(sample, detector->sampleUs);
    if (!gap) {
        return false;
    }
    detector->sampleUs = sample;
    if ((detector->sinceUs && gap < 0) || !exceeded) {
        detector->sinceUs = 0;
        return false;
    }
    if (!detector->sinceUs || gap > TILT_SAMPLE_GAP_US) {
        detector->sinceUs = sample;
    }
    return cmpTimeUs(sample, detector->sinceUs) >= TILT_CONFIRM_US;
}
