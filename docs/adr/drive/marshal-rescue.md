# The marshal puts the robot back only after it has given up getting going itself

- Status: accepted
- Code: `tools/drive/src/marshal.rs` (`Marshal::step`, `rejoin`, `STUCK_*`, `OFF_*`, `WRONG_TIME`, `OVER_TIME`, `SETTLE`)
- Issues: APE-36, APE-234, APE-484

## Context

The robot is the test driver in `drive lap`, the preview and the
scenarios. After a spin or an off it must get going again without a
person.

## Decision

The marshal watches the car and steps in when it is:

- **stuck**: under `STUCK_SPEED` for `STUCK_TIME` (against a barrier,
  beached, spun to a stop), outside the start's first `SETTLE` seconds;
- **off and slow**: more than `OFF_BY` beyond the edge and under
  `OFF_SPEED` for `OFF_TIME` (it would only dig in further);
- **the wrong way**: pointing more than 120 deg from the lap's direction
  for `WRONG_TIME` (spun round);
- **turned over**: not upright (`Car::upright`) and under `OFF_SPEED`
  for `OVER_TIME` (2 s), even in the start's first `SETTLE` seconds and
  even while the robot is recovering: nothing the robot does rights a
  car on its roof, so it keeps off the pedals and waits (APE-484).

It puts the car back on the centreline where it is, facing along the lap,
at rest. A car that can still drive off by itself is left to its
controller, which steers it back to its line, and so is a robot turning
round under its own power (`Autopilot::self_help`, APE-234): the marshal
steps in only once that has given up.

## Consequences

Scenarios see the robot's own recovery first and the marshal only as a
last resort; both are events in the trace.
