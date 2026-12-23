# Fixed-wing tailsitter

A tailsitter stands on its tail and uses the same motors and control surfaces in forward flight and hover. This controller is for a fixed-wing mixer with three usable body axes in propeller wash. It uses the installed flight-controller alignment. Keep that alignment correct for ordinary forward flight.

## Set up

1. Verify ordinary wing ACRO, surface travel and signs, rates, trim and propeller wash. An axis with no control authority in hover needs an airframe or mixer change.
2. Build with `USE_WING`, `USE_ACC` and `ENABLE_TAILSITTER=1`. The feature is off by default. Set `tailsitter_enabled = ON` in the CLI and save. A fixed-wing mixer and a detected accelerometer make **TAILSITTER HOVER** available in the Modes tab (permanent ID 59).
3. Assign that mode to a separate AUX switch. Select ACRO or ANGLE as usual. With propellers removed, check the flight-controller attitude display, AUX ranges, all three mixer axes and disarm. A hover request permits arming only when the measured thrust axis points up within both the handoff tolerance and the normal small-angle setting. All other arming checks still apply.
4. Record a Blackbox log with `debug_mode = TAILSITTER`. Establish the required hover thrust and usable controls in a simulator before trying transitions. This contribution has no real-aircraft flight validation.

## Controls

Arming with the hover switch off starts the ordinary wing controller. Switching it off while hovering requests a transition to cruise. With the switch on at arming and the aircraft upright on its tail, the pilot starts directly in hover. In manual ACRO and ANGLE the pilot commands throttle, liftoff, climb, descent and touchdown. Neither mode holds position or altitude.

Hover ACRO rotates the three pilot rate commands and their feedforward into the aircraft body axes. Centering the sticks requests zero rate. Aircraft attitude can pass through vertical in either direction. At a 90° nose-up reference, a positive Betaflight virtual roll rate commands negative body yaw, virtual pitch commands body pitch, and virtual yaw commands body roll. The radio yaw channel has its usual Betaflight sign conversion before the rotation.

Hover ANGLE commands a limited lean from the thrust-up attitude on roll and pitch. Center both sticks to level the thrust axis. The yaw stick commands a turn around earth up. In established hover the controller blends between attitude and manual rates over 0.25 s when the pilot changes ACRO or ANGLE.

Switch hover on in flight to rotate the reference nose-up. Switch it off to rotate toward cruise. Either direction accepts a reversal without resetting the reference. The reference advances while measured attitude follows it and the motor mix has headroom. Automatic body-rate correction during a transition is capped at 1.5 times the configured path rate, separately from the pilot’s yaw-rate input. Maintain enough thrust and keep roll and pitch sticks close to center. During the transition, the controller levels the moving reference and leaves heading rate to the pilot. At handoff it checks measured attitude, tilt rate under 35°/s and the motor mix, then blends control over 0.25 s. The pilot judges airspeed unless a pitot threshold is configured. A motor mix reading cannot detect every surface stall or servo limit.

If you request cruise from established hover below the transition throttle floor, the aircraft stays in the selected hover ACRO or ANGLE mode. Raising the throttle alone leaves it there. Return the switch to hover, supply enough throttle, then switch to cruise to make another request. An underpowered request from ordinary cruise leaves the cruise controller in charge.

If throttle falls below the floor **during** a transition, or the transition times out, the controller stops advancing the reference. The sticks now command gyro rates in the fixed pilot frame captured at the interruption, including when ANGLE is selected. The last automatic correction is limited to 30°/s and fades to zero in 0.25 s. Moving any stick beyond 80% during the transition immediately gives full pilot rate control and cancels this residual correction. A strong stick input also gives rate control in a hover with a refused cruise request.

Loss of a fresh attitude estimate or accelerometer sample immediately cancels attitude assistance at the next outer-loop update. The pilot retains rate control about the fixed frame. The pilot’s throttle continues to pass through. Returning sensor data, restoring power or centering sticks does not restart the transition.

To resume after a rate-control interruption, stabilize the aircraft and move the AUX switch to request the intended regime. Each edge requires fresh attitude, adequate throttle, motor-mix headroom, all sticks within 15%, tilt rate under 35°/s, and measured attitude aligned within the handoff tolerance of a point on the nose-up path. An edge outside those limits is consumed. A valid edge starts the ramp at the measured pitch. Handoff to ordinary cruise control still needs its endpoint checks. Disarm and active receiver failsafe or competing flight modes give immediate priority to their normal handlers.

During a brief receiver gap, established manual hover keeps the hover frame and uses the configured receiver fallback inputs. This does not maintain altitude or guarantee the aircraft stays upright. Stage 2 takes priority. A gap during a transition or navigation can interrupt assistance.

Launch, passthrough, HORIZON, headfree, MAG mode, chirp, acro trainer, FPV angle mix, crash flip and reversible thrust conflict with the controller. Disengage automatic modes before arming on the stand.

## Experimental navigation

Use a disposable simulator configuration. No autonomous mode here has real-aircraft validation. An accurate heading, reliable altitude and horizontal estimates, sufficient thrust and clearance for a transition are essential. The aircraft can lose height and travel considerably while rotating. No obstacle avoidance or landing-site survey is performed.

With **ALT HOLD**, the hover switch changes the attitude and throttle controller under the existing height target. With **POS HOLD**, the wing circles its selected centre in forward flight and uses that centre as its hover target on the tail. Motion is arrested after the transition. Release the stick to recapture the centre. Set `ap_hover_throttle` for the actual aircraft. The simulated twin uses 1580. Level hover uses the configured thrust trim and a bounded lean correction with velocity damping. Lateral drift in hover cannot establish a GPS course heading. A GPS-only airframe starting vertically may have no usable heading before forward flight. The simulator’s direct attitude feed does not test this limitation.

Enabling tailsitter flight leaves the normal rescue landing in place. When the wing rescue-plan executor is available, `tailsitter_rth_vertical` selects the same finish for pilot GPS Rescue and a failsafe configured to invoke GPS Rescue. It has no effect on other failsafe procedures. If heading is unavailable at plan creation or when starting the landing leg, the executor selects conventional landing. A distant rescue can first climb on the tail, transition to the wing, fly home, then capture the landing point vertically. A nearby rescue can proceed directly to the finish. Verify the approach, height estimate and power margin for the actual aircraft.

### Mission actions

Build with wing flight planning. Arm manually. Request AUTOPILOT only after arming. A mission owns the configuration while active. The hover AUX selection resumes on pilot takeover. Match the switch to the current configuration before releasing the mission. A cruise selection can start a forward transition as soon as control returns.

| CLI action | Behaviour |
| --- | --- |
| `VTOL_TAKEOFF` | Climb at the current position to the specified AMSL altitude. |
| `TO_CRUISE` | Transition in place of a waypoint. The wing resumes route guidance on handoff. |
| `TO_HOVER` | Capture the position and altitude at the request and return there after rotation. |
| `VTOL_LAND` | Capture the specified pad above its declared AMSL ground elevation, descend, then check for sustained touchdown before disarming. |

A `HOLD` following vertical takeoff or a hover transition is stationary. To reach a distant landing site efficiently, insert a cruise leg to the approach before requesting vertical landing. Use explicit transitions to specify the sequence. Standard MAVLink VTOL takeoff implies forward transition, so the MAVLink mission transfer requires `TO_CRUISE` immediately after `VTOL_TAKEOFF`. A hover-only takeoff sequence uses the CLI. Waypoint altitudes in CLI inserts are centimetres AMSL and hold durations are tenths of a second.

A fix interruption pauses progress and touchdown timing. A sustained position loss can abort a mission. An established hover with valid height and working attitude control can retain height after abort. A failed transition or a lost attitude estimate cannot guarantee that recovery. Keep a manual recovery option available.

## Settings and tuning order

The values below are starting points for simulation. They are global settings. A positive thrust trim means the propulsion axis points toward the canopy relative to the nose, so the wing needs less nose-up pitch for vertical thrust.

| Setting | Range | Default | Effect |
| --- | --- | --- | --- |
| `tailsitter_enabled` | OFF, ON | OFF | Enables the hover AUX mode after save and reboot. |
| `tailsitter_rth_vertical` | OFF, ON | OFF | Request vertical landing on wing GPS Rescue. |
| `tailsitter_thrust_trim` | −15 to +15° | 0° | Installed thrust-axis angle relative to the forward body axis. |
| `tailsitter_hover_angle` | 5–45° | 25° | Maximum requested hover lean in ANGLE. |
| `tailsitter_min_throttle` | 5–80% | 20% | Minimum pilot throttle during an assisted transition. |
| `tailsitter_rate_to_hover` | 10–60°/s | 25°/s | Maximum nose-up reference rate. |
| `tailsitter_rate_to_cruise` | 10–60°/s | 30°/s | Maximum cruise-entry reference rate. |
| `tailsitter_handoff_angle` | 3–20° | 10° | Tracking error allowed for reference progression, handoff and tail arming. |
| `tailsitter_min_airspeed` | 0–40 m/s | 0 | At zero, handoff uses attitude, tilt rate, power and mix headroom. Above zero, cruise handoff also requires a calibrated pitot reading at or above the threshold. Missing data waits until the timeout. |
| `tailsitter_timeout` | 3–30 s | 8 s | Maximum time for each requested transition, including handoff. Allow more than travel divided by rate plus the blend interval. |

Start from the ordinary wing tune. Check hover rate tracking and mixer saturation first, then thrust trim and ANGLE response using the existing LEVEL gain. Adjust the throttle floor and transition rates before the handoff tolerance. If the reference repeatedly stops advancing, compare actual attitude, surface travel, throttle and mix authority before raising the tolerance. Set a cruise airspeed gate only with a validated pitot and an airframe-specific stall margin.

The wing IMU gradually removes its forward-flight centripetal-acceleration correction as the reference rotates into hover. The controller reuses body-axis I terms, their limits, the normal P/D gain attenuation and servo S term. It blends out wing rate-setpoint rescaling while active. Feedforward follows manual rates, and the attitude loop supplies its own tilt rate during transitions. Tune the wing TPA and SPA curves across the prop-wash and cruise operating points. Excess control gain at low speed or lack of aerodynamic authority can prevent a transition.

For example, motors angled 7° above the controller’s forward axis need `tailsitter_thrust_trim = 7`. Vertical thrust then requires 83° nose-up. Measure your own installation. Cruise ANGLE uses the separate `angle_pitch_offset` setting.

## Logs and validation

`DEBUG_TAILSITTER` channel 0 reports cruise (0), to hover (1), hover (2), to cruise (3), ordinary controller or failsafe in charge after abort (4), pilot rate recovery (5) or hover with cruise request refused (6). Channel 1 gives requested nose-up tilt in 0.1°. Channel 2 gives the measured vertical projection of the nose, scaled by 1000. Channel 3 records the last exit reason: none (0), attitude sensor (1), mode conflict (2), receiver (3), stick (4), low throttle (5) or timeout (6). Channel 4 records the active throttle command in percent. Compare these with Blackbox gyro, setpoint, PID sums and motor outputs.

In smooth forward acceleration or braking the IMU can interpret some specific force as tilt. For example, 0.3 g horizontal acceleration with gravity gives 1.044 g total, inside the upstream 0.9–1.1 g accelerometer gate. The initial apparent tilt is about 17°, while the filter response depends on its gains and how long acceleration persists. A clean simulator attitude feed cannot test this failure case. Compare the regular gyro/accelerometer estimator against an independent attitude reference during both transitions.

Use `get tailsitter`, `diff all` and `dump` to inspect configuration in a disposable firmware configuration. Save, reconnect and verify the values and AUX assignment. Reset that disposable configuration to verify the global defaults. Real-aircraft axis signs, wash, stalls, servo saturation, failsafe trajectories and flight-controller timing require independent flight validation.
