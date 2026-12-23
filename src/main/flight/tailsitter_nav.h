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

#include "common/time.h"
#include "common/vector.h"

// The target is in metres from the estimator origin. Climb rate is positive up.
// A false result releases throttle ownership. End the manoeuvre and reset before re-entry.
bool tailsitterNavUpdate(timeUs_t now, bool hover, bool holdXY, float leanScale, vector2_t targetEnuM, float altitudeM, float climbMps, float *throttle);
void tailsitterNavReset(void);

#endif // ENABLE_TAILSITTER
