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

#if ENABLE_TAILSITTER

#include "common/time.h"
#include "common/vector.h"

struct pidProfile_s;

typedef enum {
    TS_CRUISE, TS_TO_HOVER, TS_HOVER, TS_TO_CRUISE, TS_ABORTED, TS_RATE_RECOVERY
} tailsitterState_e;

tailsitterState_e tailsitterState(void);

// The virtual frame rotates about body Y from cruise to nose-up hover.
typedef struct tailsitterCommand_s {
    vector3_t rate;
    vector3_t feedforward;
    float weight;
} tailsitterCommand_t;

typedef enum {
    TAILSITTER_RC_DISABLED,
    TAILSITTER_RC_NORMAL,
    TAILSITTER_RC_HOVER,
    TAILSITTER_RC_ASSISTED,
    TAILSITTER_RC_RECOVERY,
} tailsitterRcFrame_e;

tailsitterRcFrame_e tailsitterRcFrame(void);
vector3_t tailsitterMapSticks(tailsitterRcFrame_e frame, vector3_t pilot);
float tailsitterReferenceAngleDeg(void);
bool tailsitterAirspeedReady(void);
void tailsitterSetSwitchAssigned(bool assigned);
bool tailsitterConfigured(void);
uint32_t tailsitterArmingBlocker(timeUs_t now);
bool tailsitterUsesHoverFrame(void);
bool tailsitterHoverRequested(void);
bool tailsitterInHover(void);
bool tailsitterInCruise(void);
bool tailsitterActive(void);
float tailsitterForwardFlightWeight(void);
void tailsitterUpdate(timeUs_t now, const struct pidProfile_s *profile, float angleGain, tailsitterCommand_t *command);

#else

static inline bool tailsitterUsesHoverFrame(void)
{
    return false;
}

#endif
