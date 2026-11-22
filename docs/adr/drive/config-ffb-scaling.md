# The wheel's force is the car's rim torque times one gain over the base's peak, clipped at a command of 1 and then scaled by the output cap

- Status: accepted
- Code: `tools/drive/src/app/config.rs` (`ControlsConfig::ffb_gain`, `ffb_max_output`, `brake_long_pedal`, `brake_pedal_reserve`, `brake_pedal`), `tools/drive/src/app/session.rs` (`physics`, the CLIP column)
- Issues: APE-238

## Context

The physics gives the steering torque at the car's steering wheel in N m (ISO). A direct drive base takes a command in its own units, a fraction of its peak torque. The rack's torque, the column's friction and damping and the soft lock all have to land on one scale, and the driver needs two knobs: how strong the car feels, and how strong the base may ever push.

## Decision

- The rack command is

  ```text
  command = torque * ffb_gain / base_max_torque_nm      (full scale 1)
  ```

  The column's friction and damping (from the car's `[steering.column]`) go through the same gain (`session-ffb-threads.md` has the conversion and the sign). `ffb_gain` 1.0 is true N m at the rim for the rack only with `ffb_max_output` 1.0.
- `ffb_max_output` is the output scale and the hard cap, a fraction of the base's peak torque: it is the FFB thread's `max_output`, which clamps the rack command to -1..=1, scales it, then caps the total (`platform/ffb-safety.md`). So the command clips above 1, not above the cap. The session's console marks CLIP when |command| > 1.
- `brake_long_pedal` (APE-238, `apex_vehicle::brakes`, the pedal's sensor) reads the brake pedal as its travel, not its force. On a load-cell pedal a long pedal (boiling fluid) is then felt as brakes that bite later and less, instead of not at all. `brake_pedal_reserve` is how far past a sound circuit's full pedal the pedal's stop goes (0.25: full pressure at 80 % of the reading).

## Consequences

Changing the base (its peak torque) needs only `base_max_torque_nm`; the car's feel is unchanged. The HUD's FFB meter and clip share (`hud::ClipMeter`) depend on this clip point: if the FFB thread ever clipped after the cap instead, both would be wrong.
