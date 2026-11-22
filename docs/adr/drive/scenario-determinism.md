# Scenarios step their car as drive lap does, and a run gives the same trace to the byte

- Status: accepted
- Code: `tools/drive/src/scenario/mod.rs` (`Scenario`, `Params`, `run`), `tools/drive/src/scenario/world.rs` (`World::step`), `tools/drive/src/scenario/runner.rs` (`trace_text`)
- Issues: APE-386, APE-333, APE-334, APE-335

## Context

`drive scenario` sets the car up for one situation (into a barrier, a
spin, a spec's timeline), runs it with the event trace on and checks it.
Its results must say something about the car as `drive lap` drives it,
and a rerun must be checkable against an evidence bundle.

## Decision

- Scenarios with a setup that places the car, picks its robot and may
  script its first seconds are defined in code, each with its checks next
  to it: a data file could only describe such a setup with a little
  language of its own. Their numbers are parameters with defaults that
  `--set key=value` overrides, as are the barrier contact constants
  (`contact.*`). Simpler situations are TOML specs (APE-333) run through
  the same runner, trace and evidence.
- The car is stepped on the run's own thread exactly as `drive lap` steps
  its robot: the barriers, the marshal, the controls, then `Car::step`, so
  it drives as it does there. After every step the car's physical
  invariants are checked (APE-334); the first broken one ends the run.
- A run is deterministic: the same scenario, seed and parameters give the
  same trace to the byte, on one thread or many. Seed 1 is the scenario as
  described; other seeds change what each scenario says they change.
- The trace holds no wall time (that is in `summary.jsonl` and
  `result.json`), so its SHA-256 in an evidence bundle can be checked
  against a rerun.

## Consequences

A change to the order `drive lap` steps the car in must be made in
`World::step` too. One car on the track, as the sim is practice only
(APE-386).
