# The racing robot steers by feedforward curvature with damped path feedback, and drives its pedals from the plan with traction and lock control

- Status: accepted
- Code: `tools/drive/src/autopilot.rs` (`Autopilot::racing_controls`, `feather`, `traction`, `shift`, `TRACTION_SLIP`, `TRACTION_SQUEEZE`, `LOCK_SLIP`, `LOCK_SQUEEZE`, `BRAKE_FEEL_*`, `PUSH_LIFT`, `SPEED_LEAD`, `FEED_LEAD`, `cornering_drag`, `LEAD`, `HAND`, `Join`, `JOIN_SLOPE`, `ease_to_line`)
- Issues: APE-20, APE-35, APE-176, APE-188, APE-215, APE-376, APE-409, APE-459

## Context

The racing robot follows its plan's line and speed profile near the car's limit, on cold and warm tires and brakes, in any car the library has.

## Decision

- **Steering**: the line's curvature a little ahead (`LEAD` 0.12 s: the hand's low-pass and the tires' relaxation make the car answer late), fed forward through the car's own measured understeer gradient, plus feedback on the lateral error (proportional and integral), the heading error and the yaw-rate error: a damped path follower over a preview distance that grows with speed. Yaw-rate damping gives a car rotating faster than the line asks less lock, or opposite lock, at once. The hand is low-passed (`HAND` 0.03 s). The line's direction is taken between its stations (`interp_dir`), not the nearest station's: that one turned the heading error, and with it the steering rate, in a step twice a station (APE-376; `track/nearest-station-lookup.md`). The gains were tuned on `drive lap`: tighter ones spin the car at the hairpin on cold tires.
- **Joining the line** (APE-409): placed somewhere (the grid, a reset), the robot starts with its line shifted to where the car stands and moves it back over the road, not over time: a smoothstep over |offset| / `JOIN_SLOPE` (0.04, so 25 m per metre across; 117 m for the 4.7 m from Zandvoort's centreline to its line before Tarzan), with the integral held until the line is reached. Steering straight for a line 4.7 m away from a standing start overshot it by up to 1 m at 30 m/s and put a tire 0.15-0.25 m past the edge; a time-based ease (3 m/s) moved the line too fast while the car was slow, and a feedback integral that ran during the join wound up and overshot. After a spin recovery the line still comes back over `SHIFT_TIME` (0.5 s) at up to `SHIFT_RATE` (3 m/s).
- **Speed target** (APE-459): the robot chases the plan's speed `SPEED_LEAD` (0.08 s) ahead and feeds forward the plan's acceleration `FEED_LEAD` (0.3 s) ahead. The brakes reach their deceleration in about 50 ms, so a longer lead on the speed only moves the plan earlier: at 0.15 s, under 13-15 m/s^2 of braking, the target was 2 m/s under the plan where the car was, and the robot braked about 8 m early and ran 1.7-2 m/s under the plan through every braking zone. At 0.03 s it ran wide at Zandvoort's s ~ 3096 m at the car's full grip. At Zandvoort, lap 3: 1:56.459 -> 1:55.835 at the full grip, 2:00.761 -> 2:00.352 at the default pace.
- **Cornering drag** (`cornering_drag`, APE-459): a cornering tire's force leans back by its slip angle, so the throttle's feedforward adds the lateral acceleration times the slip angles (weighted by the axles' share of the weight) to drag, rolling resistance and the hill. Without it the robot held a corner's apex 0.4-0.5 m/s under the plan at 1.2 g. 1:55.835 -> 1:55.495 at the full grip.
- **Brakes**: the brakes give what the plan's deceleration needs beyond what drag, rolling resistance and the hill give anyway, with feedback on the speed; asked for less than nothing (slower than the plan, or the hill doing it all), it drives instead. Up a steep hill, full braking left a car 3 m/s under its plan (APE-215).
- **Brake feel** (APE-215): the deceleration its brakes give per unit of pedal is learned while braking (pedal at least 0.2, no wheel locking) over a 0.3 s time constant, within 0.3-2.0 times the car file's figure, from what the pedal gave last step beyond drag and rolling resistance. Cold pads bite less, warm ones more, and the overrun adds engine braking: the car file's figure alone over-braked on warm brakes.
- **Locking** (`feather`): past `LOCK_SLIP` (0.12; the tires' peak is near 0.1) it eases the brake at once to

  ```text
  share = (LOCK_SLIP / slip)^2
  ```

  so a wheel just past it costs a little pedal and a sliding one much, and the foot comes back over `LOCK_SQUEEZE` (0.05 s) once the wheel turns. A fixed cut of 40 % at every lock was slower on warm brakes than on cold ones (APE-188).
- **Wheelspin** (`traction`), at any speed (APE-35 launches; APE-176 a crest, or a corner exit on a light rear), on whichever wheels the car drives: past `TRACTION_SLIP` (0.1, just past the tires' peak of 7-10 %) it lifts at once to (TRACTION_SLIP / spin)^2 of the throttle, and the foot comes back over `TRACTION_SQUEEZE` (0.05 s) rather than stabbing straight back into the spin; a 0.2 s comeback cost ~0.1 s a lap on corner exits.
- **Understeer**: past the front tires' peak slip angle the front has no more to give, and power only takes load off it; lifting puts load back and slows the car into what grip there is. The throttle is all off `PUSH_LIFT` (0.5 of the peak) past it.
- **Shifts** go by the ECU's rpm, its mean over a firing interval: on the crank's own speed the firing pulses would pick the shift.

## Consequences

The robot's lap depends on these controllers as much as on the car; any change here moves the `robot_lap` windows and the FF1600 envelope's lap.
