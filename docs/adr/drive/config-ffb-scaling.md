# The wheel's force is the car's rim torque times the rig's gain and the car's scale over the base's peak, clipped at a command of 1 and then scaled by the output cap

- Status: accepted
- Code: `tools/drive/src/app/config.rs` (`ControlsConfig::ffb_gain`, `ffb_max_output`, `car_ffb_gain`, `car_ffb_command_per_nm`, `brake_long_pedal`, `brake_pedal_reserve`, `brake_pedal`), `tools/drive/src/app/session.rs` (`physics`, the CLIP column), `crates/vehicle/src/params.rs` (`SteeringParams::ffb_reference_torque`, `ffb_scale`, `FFB_REFERENCE_TORQUE_NM`, `FFB_CAR_SCALE`), `tools/ffb-replay/src/main.rs`
- Issues: APE-238, APE-505

## Context

The physics gives the steering torque at the car's steering wheel in N m (ISO). A direct drive base takes a command in its own units, a fraction of its peak torque. The rack's torque, the column's friction and damping and the soft lock all have to land on one scale, and the driver needs two knobs: how strong the car feels, and how strong the base may ever push.

The cars on the ladder differ: an F4's rack under downforce peaks well above the FF1600's 9.6 N m. With one rig gain for every car, the gain that suits the FF1600 clips the F4, and the one that suits the F4 leaves the FF1600 light (APE-505).

## Decision

- The rack command is

  ```text
  command = torque * (ffb_gain * car_scale) / base_max_torque_nm      (full scale 1)
  car_scale = 9.6 N m / steering.ffb_reference_torque
  ```

  The column's friction and damping (from the car's `[steering.column]`) go through the same gain (`session-ffb-threads.md` has the conversion and the sign). `ffb_gain` 1.0 is true N m at the rim for the rack only with `ffb_max_output` 1.0 and a car scale of 1.
- `ffb_reference_torque` in the car's `[steering]` is the rim torque the rig's gain is set for: the car's typical peak. 9.6 N m (`FFB_REFERENCE_TORQUE_NM`) is the FF1600's ramp-steer peak (chassis-rig) and the reference itself, so the FF1600's scale is 1.0 exactly (x / x is exact in IEEE arithmetic) and `ffb_gain * 1.0` is `ffb_gain` to the bit: its wheel output did not move. A car file without the key is scaled as the reference. A heavier car states a larger torque and lands at about the FF1600's command for its own peak; a driver's one `ffb_gain` then suits both.
- The car scale is checked at load to lie within 0.25..=2 (`FFB_CAR_SCALE`, a reference torque of 4.8 to 38.4 N m), so a typo in a car file cannot make the gain a hundred times stronger or zero.
- The car scale only multiplies the rig's gain before the command. It cannot raise the output past the rig's cap: `ffb_max_output` is the output scale and the hard cap, a fraction of the base's peak torque: it is the FFB thread's `max_output`, which clamps the rack command to -1..=1, scales it, then caps the total (`platform/ffb-safety.md`). So the command clips above 1, not above the cap. The soft lock is in command units of the cap, not through the gain, so a car's scale leaves the end stop as strong as before. The session's console marks CLIP when |command| > 1.
- The scale is shown where the gain is: the session's `ffb:` line (rig gain x car scale = applied gain), each `drive lap` lap's `ffb:` line (the lap's peak and p99 rim torque times the scale: what the rig's gain sees), and `ffb-replay hands-off|parking|signal|end-stop --car FILE`, whose rigs run at the applied gain.
- `brake_long_pedal` (APE-238, `apex_vehicle::brakes`, the pedal's sensor) reads the brake pedal as its travel, not its force. On a load-cell pedal a long pedal (boiling fluid) is then felt as brakes that bite later and less, instead of not at all. `brake_pedal_reserve` is how far past a sound circuit's full pedal the pedal's stop goes (0.25: full pressure at 80 % of the reading).

## Consequences

Changing the base (its peak torque) needs only `base_max_torque_nm`; the car's feel is unchanged. A new car needs its `ffb_reference_torque` measured as the FF1600's was, its ramp-steer peak at 72 km/h (`chassis-rig CAR_FILE`, "ramp steer ... peak"); its `drive lap` p99 times 0.85 is a cross-check (the FF1600 at Zandvoort: 9.6 N m against a lap p99 of 11.2-11.4 N m and a peak of 12.4-12.8 N m). Until then it is scaled as the FF1600. The HUD's FFB meter and clip share (`hud::ClipMeter`) depend on this clip point: if the FFB thread ever clipped after the cap instead, both would be wrong. The preview's simulated wheel (no config) uses its fixed scale times the car's.
