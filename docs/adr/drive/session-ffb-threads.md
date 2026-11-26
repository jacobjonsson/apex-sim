# Physics renders the rack's torque and the FFB thread the end stop and column, in device units where + is right

- Status: accepted
- Code: `tools/drive/src/app/session.rs` (`session`, `physics`, `column_feel`, `SOFT_LOCK_RAMP`)
- Issues: APE-396, APE-400

## Context

`drive` runs physics at 1 kHz and a separate FFB thread that polls the wheel and writes the force. The base's axis and force are + = right (clockwise); the car's steering angle and torque are ISO, + = left (docs/CONVENTIONS.md). An error on the render side must never leave a force on the wheel.

## Decision

- Whatever happens on the render side, the session sets `stop` and joins the physics thread: stopping physics is what zeroes the wheel's force on the way out.
- Signs: device +X is clockwise (right), ISO steering is positive left, so

  ```text
  steering_wheel_angle = -wheel * half_rotation
  device_command       = -steering_torque * ffb_gain / base_max_torque_nm
  ```

- The rack force (tires through the kingpins) comes from physics. The end stop (soft lock, full opposing force `SOFT_LOCK_RAMP` = 10 deg past the car's lock) and the column's friction and damping are rendered on the FFB thread (why: `platform/ffb-soft-lock-and-column.md`). The gain and the cap are `config-ffb-scaling.md`'s. `column_feel` (through `ColumnFeel::at_rim`, which `ffb-replay signal` shares) converts the car's column (N m and rad/s at the steering wheel, ISO) into the FFB thread's units (output fraction, axis units, + = right) through the same gain as the rack:

  ```text
  friction       = column.friction * gain / base_max_torque
  damping        = column.damping * half_rotation * gain / base_max_torque
  friction_speed = column.friction_speed / half_rotation
  ```

- The telemetry stream starts before the FFB thread, which pushes its final output (after the soft lock and column feel) into the stream's FFB lane.
- The 100 Hz session log, session.csv, is `apex_core`'s chunked CSV recorder (APE-396, APE-400; `core/telemetry-csv-recorder.md`).

## Consequences

A force path that bypasses the physics thread's shutdown would outlive an error. A new force term that needs the wheel's speed belongs on the FFB thread; one that comes from the car belongs in physics.
