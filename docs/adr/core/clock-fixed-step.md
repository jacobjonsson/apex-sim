# The fixed-step clock counts integer nanoseconds and drops time it cannot catch up

- Status: accepted
- Code: `crates/core/src/clock.rs` (`FixedStep`, `FixedStep::from_rate_hz`, `FixedStep::advance`, `StepPlan`)
- Issues: none

## Context

Physics advances in identical steps, independent of frame rate. The caller
feeds in wall-clock time; the clock answers how many steps to run now and
how far between the last two physics states the present is (for render
interpolation).

## Decision

- Time is accumulated in integer nanoseconds, so step scheduling is exact
  and reproducible: the same sequence of `advance` calls always yields
  the same sequence of step counts. A float accumulator would drift.
- `max_steps_per_advance` bounds the catch-up work after a stall, so a
  slow frame cannot snowball. Time beyond it is thrown away and reported
  as `dropped` (non-zero means a hitch).

## Consequences

After a hitch the simulation runs behind wall time rather than racing to
catch up. `dt()` is exactly the step physics integrates with.
