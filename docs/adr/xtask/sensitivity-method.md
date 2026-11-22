# Sensitivity is a central elasticity per parameter, with the lap ranked only when its response is a slope past a noise floor

- Status: accepted
- Code: `tools/xtask/src/sensitivity.rs` (`classify`, `scale`, `elasticity`, `response`, `LAP_NOISE_S`, the run loop)
- Issues: APE-436, APE-438

## Context

We want to know which of the FF1600's parameters move its lap time and
handling targets, so we know which few to measure. The lap time is not a
smooth function of a parameter: the robot's decisions are discrete.

## Decision

- Every numeric parameter of the car, tire and wheel files the car's
  provenance file covers is scaled by `1 - step` and `1 + step` in turn,
  one at a time, and the frozen headless cases rerun on each copy.
- The elasticity is the metric's relative change over the parameter's:

  ```text
  e = (m+ - m-) / (2 step m0)
  ```

  1 means a 10 % change moves the metric 10 %; one-sided when one run is
  missing.
- What a step scales: a non-zero float; each element of a numeric array of
  up to four (`path[i]`); every element of a longer one (`path[*]`); the
  last column of a table of rows (`path[*][-1]`: a curve's values, not its
  axis, e.g. torque against rpm). Integers, booleans, zeros and arrays of
  tables are skipped: a relative step is undefined or meaningless for
  them.
- The lap response is classified against a noise floor (`--lap-noise`,
  default 0.05 s): with either rear tire's surface heat capacity or cold
  window 10 % down, sector 1 is 35-44 ms quicker on every lap while the
  other sectors move by at most 1 ms, and 10 % up moves nothing. `noise`
  when neither side moves the lap past the floor, `monotone` when the two
  sides move it in opposite directions, `not monotone` otherwise (a step,
  not a slope). Only monotone responses are ranked and count towards an
  estimate's score.
- The `lap` case plans at a fixed share of the car's own grip (APE-438),
  so a change of grip moves the pace and the lap; `lap-fixed` drives at
  the envelope's fixed 1.1 g and sees power, mass, drag and gearing but
  hardly grip.
- Each run gets its own copy of the five files under
  `out/sensitivity/work/<run>/data/`, the car naming its tire and wheel
  copies by absolute path, and runs from that folder: chassis-rig reads
  `data/` from its working directory and finds the car's validation
  targets by its relative name.
- Only the base run's replay is kept: nothing reads a perturbed run's,
  and 785 of them are ~3 GB.

## Consequences

A parameter whose lap response is a robot step is listed, not ranked. The
noise floor must stay above the robot's discrete steps.
