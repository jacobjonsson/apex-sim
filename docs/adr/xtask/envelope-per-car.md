# Each car's envelope, validation report and sensitivity come from files named by its id, and a saved reference's header fixes its cases

- Status: accepted
- Code: `tools/xtask/src/car.rs` (`CarSpec::resolve`, `scenarios_of`), `tools/xtask/src/envelope.rs` (`input_digests`, `case_commands`), `crates/vehicle/src/params.rs` (`car_id`), `crates/vehicle/src/validation.rs` (`TargetFile`)
- Issues: APE-501, APE-372

## Context

The envelope, the validation report and the sensitivity sweep had the
FF1600's reference, car, tires, scenarios, manoeuvre bands and
validation targets as constants. A second car on the ladder (the F4)
needs the same judging with no new tooling, and the FF1600's envelope
must not move.

## Decision

- A car's **id** is its file's name without `.toml` and `_placeholder`
  (`cars/ff1600_placeholder.toml` is `ff1600`, `cars/f4.toml` is `f4`).
  Every per-car file is found by it: `data/reference/<id>_v<N>.toml`
  (the highest N), `data/targets/validation/<id>.toml`,
  `data/targets/manoeuvres/<id>.toml`, `data/targets/<id>.toml` (lap
  bands), `data/validation/<id>.toml` (behaviours),
  `data/sensitivity/<id>_zero_steps.toml`. Files that name a car file
  (`car = ...`) must name this one. Outputs go under `out/envelope/<id>/`,
  `out/validation/<id>/` and `out/sensitivity/<id>/`.
- A **saved reference's header is the car's set-up**: its car file,
  track, version and `conditions.scenarios` say what runs. The tires and
  wheels are the car file's. A car with no reference runs at Zandvoort
  with the quick-suite scenarios named `<id>_*` whose spec's `car` is
  this car (a spec without one is the FF1600's), and `--save` writes
  that as its first reference. A scenario added later is not an
  envelope case until the reference's list names it and it is re-saved:
  the run prints the ones left out (the FF1600's `ff1600_rollover`), so
  a new spec does not move a car's envelope unasked.
- The frozen inputs are those the header implies: car, provenance,
  tires, wheels, manoeuvre bands, the track's files (and those of every
  library track a scenario uses), the scenario specs and their own
  tracks. The validation targets file is not among them: its bands come
  with the chassis-rig run, so a changed band already shows as a moved
  band on the validation metrics, and the FF1600's inputs stay those
  its reference was saved with.
- `--layout` variants (FWD, AWD) keep their estimated targets in code:
  they belong to the code-built variants of the FF1600, not to a file.
- `verify --envelope` and CI run every car that has a reference
  (`cargo xtask envelope --list`). A test fails when a reference,
  target or provenance file is not in `data/verify/references.toml`.

## Consequences

The FF1600's case commands, conditions and frozen inputs are the same
strings and digests as before, so its envelope reads the same. A new
car needs its car file, then `envelope --car ID --save` and the new
files in the registry; nothing in code names it. Renaming a car file
renames its id and so every file found by it.
