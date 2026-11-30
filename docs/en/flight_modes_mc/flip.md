# Multicopter Flip (local release candidate)

In Stabilized, Acro, Altitude or Position mode, move the mapped Flip AUX switch from low to high and leave it high. After the standby message, center roll and pitch, then move one stick to select a single flip. Right/left roll selects a roll in that direction. Forward/back pitch selects a forward/back flip. Centered sticks leave the vehicle in the original flight mode until a direction is selected.

Commander accepts high after 40 ms. Both axes must be within 1/30 of center before selection; roll or pitch must then exceed 1/15 of normalized travel. Pitch takes priority if both cross the threshold. A stick already held on entry must be centered first. Lowering AUX, changing mode or losing eligibility cancels standby. The vehicle records its entry position and begins the maneuver when it accepts the direction input.

Normal completion hands control back to the original flight mode. A high switch cannot retrigger another flip. Lowering AUX during an active maneuver requests recovery. Failsafe and pilot mode changes take precedence.

Flip uses the valid manual input selected by `COM_RC_IN_MODE`. RC channels and MAVLink 2 `MANUAL_CONTROL` AUX extensions both support the standby switch. A change of input source cancels standby or requests recovery during a maneuver.

For a QGC joystick button, copy [FlipActions.json](../../../Tools/simulation/FlipActions.json) to the QGC save location's `MavlinkActions` folder. Select it as the Joystick Actions file and assign **Flip** and **Flip Cancel** in Joystick > Buttons. Select `MC_FLIP_AUX=7`. The actions set the switch high and low. Release the switch with **Flip Cancel** before using it again.

In Altitude and Position, standby commands the native vertical controller to brake and hold altitude. A deflected climb stick stays neutral for Flip until it passes through center during the maneuver. On cancellation of standby or on handoff, the original mode uses the current climb stick immediately. Active cancellation requests recovery before handoff.

For the QGC screen joystick, select joystick input and set `MC_FLIP_AUX=7` in SITL. With the joystick transmitting and the aircraft in an eligible mode, enter `commander flip on` at the PX4 prompt. After the standby indication, center the sticks and move roll or pitch in the QGC flight view. Use `commander flip off` to cancel or to reset the switch before another flip.

| Parameter | Default | Function |
|---|---:|---|
| MC_FLIP_AUX | 0 | 0 disables Flip, 1–6 select an AUX channel, 7 selects the QGC button or SITL console switch |
| MC_FLIP_PROFILE | 0 | Standard flip, or 1 for guided upward entry in Altitude and Position |
| MC_FLIP_RATE | 400 deg/s | Spin rate. The validated Position profile requires 900 ±1 deg/s |
| MC_FLIP_MIN_ALT | 15 m | Minimum entry height (2.5–100 m). The FPV5 Gazebo profile uses 2.5 m |
| MC_FLIP_H_CAP | 0 m | Position height budget, zero selects 0.60 m |
| MC_FLIP_R_VZ / MC_FLIP_P_VZ | 0 m/s | Per-axis upward speed required to begin rotation |

Guided entry in Altitude ends at a 5-degree recovery-axis error. Position also performs a terminal correction to the maneuver entry point before handoff. Its completion gates use estimated horizontal/vertical errors of 0.12/0.10 m, horizontal and vertical speeds of at most 0.20 m/s, and tilt within 5 degrees. On normal handoff, centered sticks brake and held sticks command translation.

The Position terminal correction has a separate 5-second limit, starting on entry to `STATE_RETURN`. This gives the position and velocity loops more time to settle after the fast rotation. Reaching the completion gates hands control back immediately. The rotation and abnormal-recovery time limits remain separate; cancellation, estimator faults and failsafes retain their existing behavior.

The height-model candidate removes `MC_FLIP_R_RISE` and `MC_FLIP_P_RISE`. Position admission predicts the first-half ascent from the current upward speed, hover thrust and existing thrust schedule, with a 0.08 s response assumption and 0.06 m height reserve. Invalid predictions reject the maneuver. Accepted maneuvers retain their existing control schedule. Only the two launch-speed values remain as exposed airframe-specific Flip calibration parameters; internal profile constants still require validation on the aircraft.

Older exported parameter files should omit the two removed RISE entries. They are not replaced by hidden per-axis calibration values. This change has SITL evidence only and does not establish a hardware-safe height bound.

Guided entry now requires a usable hover-thrust reference. With `MPC_USE_HTE=1`, the estimate must be valid, finite, within 0.05–0.90 and less than 100 ms old when the direction is accepted. Otherwise Flip rejects preparation with estimator reason 6. With `MPC_USE_HTE=0`, it uses the configured `MPC_THR_HOVER`, subject to the same value limits. This does not add a Flip parameter.

The accepted reference stays fixed for that maneuver, including its recovery. An HTE restart or invalid update cannot replace it with the configured default during rotation. Attitude and position validity checks, estimator reset handling and failsafe precedence remain active. Latching does not compensate for a sudden loss of propulsion during the maneuver.

For the guided Position profile, near-upright recovery combines the remaining-height braking demand with vertical-speed feedback using the existing `MPC_Z_VEL_P_ACC`. It no longer forecasts time to the 5-degree gate from angular velocity or adds the former 60 ms timing allowance. The stopping-distance response assumptions remain; the old FPV5 pitch-only thrust corrections have been removed. This is not an airframe-independent controller.

## Physical thrust scheduling and recovery timing

The current candidate is `accel-linearized-tuned2`, based on PX4 v1.17.0
(`d6f12ad1c4f70ad3230afd7d86e971421e02fef4`). Task05 changes formatting,
configuration and documentation only. It does not change the control behavior.

At neutral collective, START requests body-axis specific force **2.10 g**;
REDUCED and the inverted floor request **0.32 g**. The shared
`flip_height::rotation_thrust()` converts specific force to normalized thrust
as `hover_thrust * specific_force / g`, capped at 1. Both the flight controller
and `predict_peak()` use this function. The old absolute `+0.20 / -0.24`
collective offsets, fixed 0.12 rotating floor and FPV5 pitch-only patches are
removed. Existing 0.12 limits in RETURN and rejected-PREPARE exit are retained.
The return arc also uses onboard vertical-state feedback and existing limits;
0.32 g is not a constant command throughout RECOVER.

PX4 Control Allocation first allocates thrust and torque to individual motors.
The native output-layer `FunctionMotors` then inverts
`T = (1-f)*u + f*u*u`, where `f = THR_MDL_FAC`. This affects both collective
and differential motor response. Changing airframe requires fitting the motor/
propeller bench curve, setting `THR_MDL_FAC` and `MPC_THR_HOVER` together,
and validating normal attitude control, HTE convergence and inverted motor
control margin. The model is approximate, not an exact thrust measurement.

For guided endpoint recovery, both axes use the same effective closed-loop
braking calibration, **5000 deg/s²**:

```text
lead = constrain(rate² / (2 * alpha) + rate * 0.004 s, 45 deg, 120 deg)
recovery_angle = 360 deg - lead
```

Use consistent angular units. At 900 deg/s the threshold is 275.4 degrees;
invalid/nonpositive rate uses a 90-degree lead. This is a calibrated model,
not online acceleration-arc identification. The non-endpoint legacy branch
retains its 270-degree roll / 315-degree pitch thresholds. PREPARE uses
`coast_time = 1.45 * 2*pi / rate`, the symmetric 0.16 m displacement allowance,
EKF position/velocity feedback and the existing 10-degree tilt limit.

`PeakCache` rounds launch speed upward in 0.02 m/s bins and recalculates only
when its speed, hover, rate, acceleration or maximum-thrust inputs change past
the implemented tolerances. Non-finite inputs return NaN without changing the
cache. A prediction whose apex would occur after the first half turn also
returns NaN and is rejected; this safety behavior is retained.

## Validated configuration and limits

The full-open amphibious SITL overlay uses `MC_FLIP_R_VZ=MC_FLIP_P_VZ=0.85`,
`THR_MDL_FAC=0.50`, `MPC_THR_HOVER=0.190`, `MC_FLIP_PROFILE=1`,
`MC_FLIP_RATE=900`, and `MC_FLIP_H_CAP=0.60`. It depends on the archived model,
ESC mapping, allocator and base PID configuration, not just these seven values.
The workspace public overlay is `flip-predeployment/config/amphibious-flip-900.params`.

Task04 completed 57 expected outcomes: 48 normal maneuvers, one inverted
cancellation and eight expected refusals. Its nominal Position sample has five
normal maneuvers per direction; the following are **Gazebo truth medians**:

| Direction | Maximum horizontal displacement (m) | First upright horizontal speed (m/s) | RETURN (s) |
|---|---:|---:|---:|
| Right | 0.165 | 0.388 | 0.504 |
| Left | 0.155 | 0.420 | 0.508 |
| Forward | 0.191 | 0.580 | 0.584 |
| Back | 0.171 | 0.518 | 0.572 |

The normal Position maximum rise was 0.479 m; maximum loss through four seconds
after handoff was 0.134 m. One left roll reached 0.297 m horizontal displacement.
Truth is used only for offline scoring; controllers use onboard estimates.

- Task03's earlier `tuned-v2` with roughly 0.5 m/s initial velocity along the
  flip direction reached 0.40–0.44 m horizontal displacement. That moving-entry
  case was not repeated in Task04; its hover-entry compactness cannot be
  extended to moving entry or treated as a newly measured result.
- Task04 mass/inertia ×1.15, thrust ×0.85 and delay +12 ms completed normally,
  but one horizontal excursion reached 0.395 m. Passing normal-completion
  checks does not make every disturbed maneuver as compact as nominal hover.
- Inverted cancellation recovered but rose 1.198 m. The 0.60 m normal-entry
  budget does not constrain cancellation recovery to the same height envelope.
- Native AUTO_TAKEOFF with short `MPC_TKO_RAMP_T=0.35 s` had startup failures.
  This remains unfixed; successful regressions use Position throttle takeoff.
- FPV5 completed with both zero and fitted thrust-model factors, but did not
  match amphibious compactness. A new airframe needs its own verification.
- There is no hardware firmware, flashing or real-flight qualification from
  these experiments. Task05 post-format build/regression and patch hashes are
  recorded separately in `amphibious-release-cleanup/release-summary.md`.
