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

extern "C" {
#include "platform.h"
#include "flight/tilt.h"
}

#include "gtest/gtest.h"

TEST(Tilt, ComparesDirectionsWithStrictBoundary)
{
    const vector3_t target = {{0, 0, 1}};
    vector3_t up = {{sqrtf(3.0f), 0, 1}};
    EXPECT_FALSE(tiltErrorExceeded(&target, &up, 60));
    up.z = 0.999f;
    EXPECT_TRUE(tiltErrorExceeded(&target, &up, 60));
    up.x = NAN;
    EXPECT_FALSE(tiltErrorExceeded(&target, &up, 60));
    up = {};
    EXPECT_FALSE(tiltErrorExceeded(&target, &up, 60));
}

TEST(Tilt, IndependentDwellAcrossClockWrap)
{
    tiltDetector_t a = {}, b = {};
    timeUs_t now = TIMEUS_MAX - 100000;
    for (int i = 0; i <= 10; ++i, now += 20000) {
        EXPECT_EQ(i == 10, tiltErrorConfirmed(&a, now, now, true));
        EXPECT_FALSE(tiltErrorConfirmed(&b, now, now, i != 5));
    }
    EXPECT_FALSE(tiltErrorConfirmed(&a, now, now - 20000, true));
    EXPECT_FALSE(tiltErrorConfirmed(&a, now, now, false));
    EXPECT_FALSE(tiltErrorConfirmed(&a, now + 20000, now + 20000, true));
}

TEST(Tilt, StaleBackwardsAndGappedSamplesInterruptDwell)
{
    tiltDetector_t detector = {};
    timeUs_t now = 1000000;
    for (int i = 0; i < 10; ++i, now += 20000) {
        ASSERT_FALSE(tiltErrorConfirmed(&detector, now, now, true));
    }
    EXPECT_FALSE(tiltErrorConfirmed(&detector, now + 6000, now - 20000, true));
    EXPECT_FALSE(tiltErrorConfirmed(&detector, now + 6000, now + 5000, true));
    EXPECT_FALSE(tiltErrorConfirmed(&detector, now + 6000, now + 4000, true));
    EXPECT_EQ(0u, detector.sinceUs);
    EXPECT_FALSE(tiltErrorConfirmed(&detector, now + 10000, now + 10000, true));
    EXPECT_FALSE(tiltErrorConfirmed(&detector, now + 36000, now + 36000, true));
    EXPECT_EQ(now + 36000, detector.sinceUs);
}
