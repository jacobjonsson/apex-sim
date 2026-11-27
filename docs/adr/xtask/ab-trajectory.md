# The A/B trajectory run replays the base's tape on both sides and reports the first step that differs

- Status: accepted
- Code: `tools/xtask/src/ab/trajectory.rs`, `tools/xtask/src/ab/mod.rs`
  (`run_trajectory`), `crates/core/src/trajectory.rs` (`TrajectoryWriter`,
  `Trajectory`, `compare`, `tolerance`), `tools/drive/src/app/trajectory.rs`
  (`trajectory_channels`, `trajectory_row`)
- Issues: APE-336

## Context

`cargo xtask ab lap` says a lap time moved; it does not say where the two
runs parted or what moved first. In closed loop the robot reacts to the
car, so one changed tire number changes the steering a few steps later
and from there both cars drive different laps: every channel differs and
the cause is buried.

## Decision

- **Open loop on the same inputs.** The base's robot drives `lap LAPS
  --record`; both sides then play that one tape with `drive replay
  --headless --trajectory`. A tape holds every step's controls and the
  commands (shifts, resets, recoveries), so the inputs are the same step
  for step and any difference is the physics or its data. The base's own
  replay must end bit-identical to its recording (its verdict line is the
  run's base status); the working tree's verdict says DIVERGED when the
  car changed, which is expected, and its trajectory is kept.
- **Every step, every value as f64.** A text header (`APEXTRAJ 1`, dt,
  source, one `channel NAME<TAB>UNIT<TAB>GROUP` line each, `data`) and
  then rows of little-endian f64. The first difference is judged bit for
  bit, so nothing is rounded or decimated. 56 channels at 1 kHz are
  about 60 MB per Zandvoort lap per side, written in ~3.5 s.
- **Two first divergences.** The first step any channel's bits differ
  (NaN equals NaN), and the first step one differs by more than its
  tolerance. At both, every differing channel is listed with base, now,
  delta, tolerance and delta / tolerance, largest first. Per channel: its
  first difference, first step beyond tolerance and largest delta.
  Row k is the state after step k + 1, printed as `step k+1 (t s)`.
- **Tolerances by unit** (`tolerance`): m and m/s 1e-3, mm 0.01, deg
  0.01, deg/s 0.05, rad/s 0.01, N 1, N m 0.01, rpm 1, anything else 1e-4.
  They are the size of a difference a reader would call real at a
  glance, not a gate: the A/B never fails on differences, and a flag
  counts each channel that went beyond its tolerance (and a length
  mismatch).
- **Channels by name.** The two files are aligned by channel name, so a
  channel added or dropped on one side is listed and the rest compared.
  Yaw is unwrapped so a heading through 180 degrees is not a 360 degree
  jump.

## Consequences

- A base older than `drive replay --trajectory` cannot run it; the run
  says so and compares nothing.
- What the robot would do differently with the changed car is not in
  this run; `ab lap` (closed loop) still shows that.
- The `tolerance` table lives in now's code, so a base and a working tree
  are judged by the same numbers. A channel with a new unit needs its
  tolerance added there.
