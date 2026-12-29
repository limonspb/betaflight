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
#include <stdint.h>

#include "drivers/dshot.h"
#include "drivers/dshot_command.h"

#include "sitl_sensors.h"

// DShot encodes the electrical period in microseconds as a 3-bit exponent and a 9-bit mantissa.
// A zero period is invalid. 0xfff is the ESC's stopped code.
static inline uint16_t sitlDshotPeriod(float rpm, uint8_t poles)
{
    if (!sitlIsFinite(rpm) || poles < MOTOR_POLE_COUNT_MIN) {
        return 0;
    }

    const float erpm = fabsf(rpm) * (poles * 0.5f);
    if (erpm <= 60000000.0f / (511 << 7)) {
        return 0xfff;
    }

    const float periodUs = 60000000.0f / erpm;
    if (periodUs < 10.0f) { // Decoded eRPM in units of 100 must fit uint16_t.
        return 0;
    }

    unsigned mantissa = (unsigned)(periodUs + 0.5f);
    unsigned exponent = 0;
    while (mantissa > 511) {
        mantissa >>= 1;
        exponent++;
    }
    return (exponent << 9) | mantissa;
}

// Motor speed for a DShot value, negative when the motor turns in reverse
static inline float sitlDshotMotorSpeed(uint16_t value, bool is3D, bool *reversed)
{
    if (value == DSHOT_CMD_SPIN_DIRECTION_NORMAL) {
        *reversed = false;
    } else if (value == DSHOT_CMD_SPIN_DIRECTION_REVERSED) {
        *reversed = true;
    }

    if (value < DSHOT_MIN_THROTTLE) {
        return 0.0f;
    }

    float speed;
    if (!is3D) {
        speed = (float)(value - DSHOT_MIN_THROTTLE) / DSHOT_RANGE;
    } else if (value < DSHOT_3D_FORWARD_MIN_THROTTLE) {
        speed = -(float)(value - DSHOT_MIN_THROTTLE) / (DSHOT_3D_FORWARD_MIN_THROTTLE - 1 - DSHOT_MIN_THROTTLE);
    } else {
        speed = (float)(value - DSHOT_3D_FORWARD_MIN_THROTTLE) / (DSHOT_MAX_THROTTLE - DSHOT_3D_FORWARD_MIN_THROTTLE);
    }

    return *reversed ? -speed : speed;
}
