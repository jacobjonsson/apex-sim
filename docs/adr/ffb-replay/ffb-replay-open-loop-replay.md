# ffb-replay replays a session open loop and splits the rim torque by physical source

- Status: accepted
- Code: `tools/ffb-replay/src/main.rs` (`load_inputs`, `variant`, `OLD_DAMPING`, `OLD_VELOCITY_TAU`, `Losses`)
- Issues: APE-9, APE-218, APE-223, APE-257, APE-275

## Context

Steering feel is judged from sessions logged by `drive`
(out/drive/session.csv). Without the wheel, the analysis has to come
from the log alone, and logs from different versions carry different
channels.

## Decision

- The replay feeds the recorded driver inputs through the physics open
  loop. No driver corrects the car, so it does not retrace the original
  path exactly: compare statistics, not individual samples.
- The torque at the steering wheel is split into its sources:

  ```text
  aligning  tyre Mz from pneumatic trail (the feel of grip)
  lateral   Fy about the steering axis (mechanical trail)
  long      Fx about the steering axis (scrub radius; on a driven front
            with its half-shaft torque, about the wheel-centre offset,
            and through CV joints their couple: torque steer, APE-218)
  vertical  Fz about the steering axis (KPI and caster jacking)
  bore      contact-patch twist (parking-speed effort)
  column    column friction and damping, from the recorded wheel speed
  ```

  The sources add up to the rack torque the car reports (a test checks
  it).
- Log columns are found by name, with the unit after the name dropped,
  so channels added anywhere in the log (aero, brakes, driveline, ...)
  and older logs without them both load, and "brake" is not
  "brake_disc_fl". The rack and assist torques (APE-275) are read when
  present. A last row cut short (the log stopped mid-write) is skipped.
- The "old" variant reproduces the steering before APE-9: a vertical
  steering axis through the trail, steered by `ratio` and `ackermann`
  rather than through the rack (APE-223), and the drive tool's old
  column stand-in. That stand-in was `ffb_damping` 0.015 device fraction
  per rad/s on a 12 N m base at gain 0.5:

  ```text
  OLD_DAMPING = 0.015 * 12 / 0.5 = 0.36 N m s/rad at the car's wheel
  ```

  on a 10 ms low-passed wheel speed in the physics loop. With the axis
  vertical a `[front.linkage]`'s tie rod no longer follows the rack to
  the lock (APE-257), so the variant drops the rack travel, and the
  steering's stiffness, which acts along the rack, goes with it.

## Consequences

The default replay runs on flat ground, where point-contact and
enveloping tyres agree; kerbs need `ffb-replay track`. The old variant
is a fixed reference, not a model to tune.
