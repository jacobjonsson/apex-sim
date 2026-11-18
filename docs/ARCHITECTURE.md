# Architecture: data-oriented rules

apex-sim is written data-oriented. Code is shaped by the data it reads
and writes each step, not by objects that own everything about a thing.
With agents writing the code, the best layout costs about the same to
write as the convenient one, so use it from the start: don't wait for a
profiler to find a problem. New code copies the code around it, so this
file names the code to copy, and the issues that bring the rest in line.

This is not an engine-wide ECS. The sim has one car on the track. Here,
"data-oriented" means the seven rules below.

## Scope

The rules bind the shipped sim's hot paths: what runs every physics step
(1 kHz), every render frame and every audio buffer. Code that runs once
(loading a car, building a track, planning the robot's line) may use
whatever is clearest: `Arc`, `HashMap`, `String`, fresh `Vec`s.

Test-harness code (the robot, scenario scripts, the rigs, `drive lap`'s
statistics) follows the allocation rule only where it runs every step.
Once per lap is not every step: the robot's learning at the line, a lap's
console lines. The `--repeatable` preview's lockstep (`Mutex` + `Condvar`
in `tools/drive/src/app/shared.rs`) blocks on purpose and is exempt.

[CONVENTIONS.md](CONVENTIONS.md) still holds: units, axes, and
determinism (no `HashMap` iteration order in sim code).

## The rules

### 1. Lay data out by how it is read

Use columns (a `Vec` per field) where a loop runs over many items:
stations, scenery, telemetry. Use `[f64; 4]` lanes for per-wheel state,
so a stage of the step runs over all four wheels at once.

Why: a loop reads only the fields it needs, packed together, and a
stage of the step reads as what it computes, without a loop around it.
(On the x86-64 baseline, SSE2, the compiler keeps the FF1600's lanes
scalar: the payoff is the layout, not SIMD; APE-393.)

Follows it:
- `RacingLine` (`crates/track/src/racing_line.rs`): one column per
  quantity, indexed by station.
- The track's triangle grid (`Grid` in `crates/track/src/lib.rs`):
  compressed rows, `starts` and `items` as `u32`s.
- `StationCentres` (`crates/track/src/nearest.rs`): the stations'
  centres as x and y columns, with a grid over them, for
  `Track::locate` (APE-394).
- `WallMap` (`crates/vehicle/src/contact.rs`): the barrier walls' grid
  as compressed rows like the track's, and each wall's centre line in a
  compact `Span` for a distance test before the capsules' (APE-398).
- `BrushState` (`crates/tire/src/brush.rs`): fixed-size arrays per
  bristle cell.
- The car's wheels and corners (APE-393): `Wheels<N>`
  (`crates/vehicle/src/wheel.rs`) holds each wheel quantity as an
  `[f64; N]` column, one lane per wheel (four on the car, one on a
  rig's lone wheel), and `Corners` in `car.rs` the suspension's travel
  and yield. `Car::step` runs named stages over the four lanes, each a
  function of the model over the state (`impl CarModel` in `car.rs`):
  suspension kinematics, ground contact, contact patches, tire forces,
  thermal, the tires on the body, wheel spin, brakes, suspension forces,
  unsprung masses.
- The telemetry `Recorder` (`crates/core/src/telemetry.rs`, APE-396):
  fixed-size column chunks of 1,000 rows, each channel contiguous in a
  chunk; a full chunk is never moved. A real-time thread's log, the
  `CsvRecorder` (APE-400), takes new chunks ready from a pool and hands
  each full one to a helper thread, through bounded channels it only
  `try_recv`s and `try_send`s (rule 4); the helper writes it to CSV and
  puts it back in the pool, so `drive`'s log stays at a few chunks. Not
  a power-of-two stride: that put a row's values in the same few cache
  sets, `record` ~15x slower.

### 2. Keep parameters apart from state

The stepped object borrows its definition, and does not own it. State is
plain fixed-size data: `Copy` where it can be, no `Vec`, `String`, `Box`
or `Arc` inside it.

Why: the step reads parameters and writes state. Kept apart, state is
small, cheap to snapshot, compare and replay, and the parameters are
shared without reference counting.

Follows it:
- `Brush::step(&self, state: &mut BrushState, ...)`
  (`crates/tire/src/brush.rs`): the tire file's brush section steps a
  state it does not own.
- `AxleBrakeParams::step(&self, state: &mut BrakeTemperatures, ...)`
  (`crates/vehicle/src/brakes.rs`).
- `Car` (`crates/vehicle/src/car.rs`, `model.rs`; APE-392): its
  parameters are a `CarModel` (the car file and what is derived from it
  at load: corner geometry, envelopes, drivetrain parameters, the rack),
  shared read-only by every clone through one `ModelRef`. Everything the
  step writes is `car.state`, a `CarState` that is `Copy` (12.3 kB):
  corners, wheels, drivetrain, brakes, fuel, pose. The wheels'
  (`WheelState`) and drivetrain's (`Drivetrain`) methods borrow their
  tire and parameters in each call. A test checks it stays `Copy`.
- The driver aids (`crates/vehicle/src/aids.rs`, APE-399): their ABS,
  traction control and ESC tables are an `AidsParams` on the
  `CarModel`, and `AidsParams::step(&self, state: &mut AidsState, ...)`
  steps the controllers, the hydraulic unit and the driver's switches
  in `CarState`.

### 3. Use concrete types in hot code

No `dyn`, `Arc`, `Mutex` or `RefCell` in code run every step, frame or
audio buffer. Use a concrete type or an `enum`; a generic where a caller
picks the type. `Cell` is fine.

Why: a virtual call can't be inlined, a reference count is an atomic
write, and a lock can make the step wait.

Follows it:
- The audio `Synth` (`crates/audio/src/lib.rs`): concrete filters in
  arrays.
- `apex_core::phase`: per-thread `Cell`s, no lock and no `RefCell`.
- `Ground` (`crates/vehicle/src/ground.rs`, APE-391): the car reaches
  its ground through an enum over the grounds that exist (flat, a
  track, the test and rig grounds as data), and the tire envelope takes
  it as a generic `S: Surface` and asks for heights alone. The track
  inside is an `Arc` set once when the car is put on it; the step
  borrows it and never clones it.
- The car's wheels (`crates/vehicle/src/wheel.rs`, APE-392): each
  borrows its tire from the shared `CarModel` for the step, no
  `Arc::clone`.

### 4. No heap allocation in a steady step, frame or audio buffer

Buffers are owned by whoever steps and reused: `clear()` and refill, not
`collect()`. Size them before the loop where the size is known.

Why: an allocation can take a lock in the allocator, and its time is
unbounded. A growing `Vec` copies itself when it doubles.

Follows it:
- `Barriers` (`tools/drive/src/walls.rs`): keeps its `contacts` and
  `ids` and refills them every step, and `wall_forces` takes the walls
  and those ids rather than a fresh list of references (APE-318; a
  generic iterator there cost 2 us a step).
- The telemetry row (`telemetry_row` in `tools/drive/src/app/
  telemetry.rs`): one `Vec` with the channels' capacity, refilled.
- The renderer's draw lists (`FrameLists` in `crates/render/src/
  d3d12.rs`, APE-326): kept by the renderer and refilled every frame
  and view, sized when the static meshes are added; the hazes and leaf
  cards sorted in place. The HUD writes its numbers into one `String`
  kept by the render loop.
- The scenario world (`tools/drive/src/scenario/world.rs`, APE-397):
  the trace's buffers and the barriers' contacts sized when a run
  starts, so a step that hits a wall or records an event allocates
  nothing; `a_steady_scenario_step_allocates_nothing` checks it.
- The car's suspension, posed every frame (`CarModel::corner_parts` in
  `tools/drive/src/car_model.rs`): each corner's links and joints in
  arrays sized for the most a corner has (`Fixed`), not `Vec`s.

Checked by: `a_steady_car_step_allocates_nothing`
(`crates/vehicle/tests/step_allocations.rs`) and
`a_steady_robot_step_allocates_nothing` (`tools/drive/src/app/tests.rs`),
which count a settled step's allocations by phase; and
`physics_allocations` in `drive preview` and `drive lap`'s `--summary`.
The render thread: `a_steady_frame_allocates_nothing`
(`crates/render/tests/frame_allocations.rs`), and
`render_allocations` per frame in `drive preview` and `bench`'s
`--summary`: 0 in a steady frame. `cargo xtask verify --perf` gates
both threads' steady counts against the baseline (at most 5 more):
`physics_steady_allocations` and `render_steady_allocations`, the
latter in the perf previews and each bench preset (APE-401).

### 5. Refer to items by index, not by reference

Hold a `u32` or `usize` index into a column, not a reference or an
`Arc` to the item.

Why: an index is plain data. It can be stored in state, copied, compared
and replayed, and it does not tie the holder's lifetime to the
container's.

Follows it:
- The track grid's `items` and `WallMap`'s ids are `u32` indices.
- The renderer's draw lists hold `u32`s into its static meshes (kept as
  columns, `StaticMeshes`) and the frame's instances, not references.
- `Track::locate`'s `Location::index`, kept by its caller as the next
  query's hint.

### 6. Hand values between threads lock-free, as latest-value buffers

Physics publishes its newest value, and readers take the newest when
they want it. Neither side waits for the other. Use atomics, an
`apex_core::latest` buffer or a ring, not a `Mutex`.

Why: physics runs at 1 kHz and must never wait for the renderer or the
audio thread. A latest-value buffer also drops stale values for free.

Follows it:
- The render snapshot and the sound frame (`handoffs` in
  `tools/drive/src/app/shared.rs`, APE-395): `apex_core::latest`, a
  triple buffer whose halves each live on their thread. A value bigger
  than a word goes through one of these.
- The telemetry stream (`crates/core/src/telemetry/stream.rs`): a
  single-producer, single-consumer ring of `AtomicU64`s.
- The FFB thread's targets and wheel position
  (`crates/platform/src/ffb.rs`): `AtomicF64` and `AtomicU64`.

### 7. Diagnostics are numbers and codes

Every step records numbers: counts, times, codes. Text is built only when
something has failed or is shown.

Why: building a `String` allocates (rule 4), and most steps have nothing
to say.

Follows it:
- `apex_core::phase` and `StepMeter` (`tools/drive/src/app/
  step_meter.rs`): fixed histograms per phase; the lines are built when
  the run prints them.
- The preview and `drive` end the step before a lap's lines are built.
- `apex_vehicle::invariants::check` (APE-397): reads the state as
  numbers against fixed tables of names; a violation's text is built
  when one is found.
- The scenario trace's events (`What` in `tools/drive/src/trace.rs`,
  APE-397): typed records, written as text when the trace is.

## Constraints

- **`unsafe` stays in `crates/platform` and `crates/render`.** So physics
  has no SIMD intrinsics (`std::simd` is nightly-only). Write lane loops
  the compiler can auto-vectorize: plain `for i in 0..4` over arrays, no
  early exits. Keep transcendentals (`sin`, `exp`, `atan2`) scalar per
  lane, so results stay bit-identical.
- **Sums across wheels keep their order.** Floating-point addition is not
  associative: FL, FR, RL, RR, as the code sums them now.
- **A layout change is bit-identical.** Check it with `cargo xtask
  envelope --twice` and `cargo xtask ab main lap chassis-rig tire-rig
  parking`. A change to the numbers is its own issue; an envelope re-save
  needs Jacob's approval.
- **Physics stays readable.** Name the stages after what they compute, in
  CONVENTIONS' units and axes.
- **Measure before and after.** `cargo xtask verify --perf`, and the
  per-phase times in `physics_phases_us`. Record the numbers in the
  issue's closing comment.

## Measuring

`drive preview` and `drive lap` print the physics step's time per phase
(car, surface, tires, drivetrain, barriers, robot, marshal, sound,
telemetry, other) and the heap allocations each step makes. Their
`--summary` has these as `physics_phases_us` and `physics_allocations`.
`apex_core::phase` explains the clock. A timed step costs ~2 us more (a
clock read at each of ~30 phase boundaries), so the tools time one step
in seven and count allocations in every one; `APEX_PHASE_TIMES=0` turns
the clock off to check its cost. `cargo xtask verify --perf` gates each
phase's p50 (APE-320).

## Lints

`clippy.toml` lists the types rules 3 and 4 keep out of hot code: `Arc`,
`Rc`, `Mutex`, `RwLock`, `RefCell`, `HashMap` and `HashSet`. The lint is
allowed across the workspace (`Cargo.toml`), and a module that runs whole
per step denies it at its top:

```rust
// Run every step: no Arc, Mutex, RefCell or HashMap (docs/ARCHITECTURE.md).
#![deny(clippy::disallowed_types)]
```

These modules do (APE-390):

- `apex_core`: `math`, `phase`, `surface`
- `apex_tire`: `brush`, `friction`, `mf`, `thermal`, `tire`
- `apex_vehicle`: `aero`, `aids`, `brakes`, `car`, `contact`,
  `drivetrain`, `envelope`, `fuel`, `invariants`, `steering`,
  `suspension`, `wheel`
- `apex_audio`: the whole crate

A new module that runs every step starts with the same two lines.

Not yet, with what brings each in:

- `params.rs`, `model.rs`, `ground.rs`: load-time. The car file's tires
  are `Arc`s, the model is shared through one, and the ground holds the
  track in one, each set when the car is made or put on a track; the
  step borrows through them and never clones them (rule 2, rule 3).

`dyn` has no lint, since it isn't a type a path can name. Review catches
it; since APE-391 the step has none.
