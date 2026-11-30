# Physics invariants and properties

What must hold whatever the car is doing (APE-334): invariants checked
after every step of every run, and properties: relations the physics
implies under stated assumptions, checked on seeded random cases that
shrink to a minimal repro when one fails.

## Invariants

`apex_vehicle::invariants` (`crates/vehicle/src/invariants.rs`):
`check(car, out, limits)` returns every invariant the car breaks after a
step; it only reads. They are plausibility limits far outside anything
the car does (a barrier hit peaks near 70 g), so a break means the
simulation failed, not the driving:

| Invariant | Holds |
|---|---|
| `state.finite` | every number of the body, wheels and tires |
| `output.finite` | the step's loads, forces, torques, engine speed |
| `orientation.unit` | the attitude quaternion within 1e-6 of unit length |
| `position.bound` | within 100 km of the origin, above -1 km |
| `speed.bound` | under 150 m/s |
| `spin.bound` | body under 60 rad/s |
| `wheel_spin.bound` | each wheel under 600 rad/s |
| `load.nonnegative` | no wheel load under -1 N (tires push, never pull) |
| `load.bound` | each wheel under 40 times the car's weight |
| `accel.bound` | under 300 g |
| `rpm.bound` | within 1.5 times the rev limit either way (a stalled engine turns backwards as the car rolls back in gear) |
| `temperature.bound` | every tire node 150 .. 900 K |

**Every scenario checks them** (`drive scenario`, code and specs): every
car, every step. The first break ends the run; the run fails its
`invariants hold` check with the car, the step, the time, what broke and
the car's state (position, velocity, attitude, wheel speeds, loads,
engine), also in the trace (`invariant` event) and in `result.json`'s
check `details.invariant`.

`--inject KIND@STEP` breaks car 0 before step STEP (`nan`: the velocity
NaN, `spin`: 1000 rad/s, `sink`: 5 km under the ground, `skew`: the
quaternion off unit length), to see the checks catch it:

```bash
cargo run --release -p apex-drive -- scenario barrier_hit_25 --inject nan@1500
# FAIL barrier_hit_25 seed 1: invariants hold: c0 state.finite at 1.500 s (step 1500): velocity.x = NaN; state: pos (4.785, 3.927, 6.229) m; ...
```

## Properties

`tools/props` (`apex-props`, bin `props`): a case is the FF1600 (or the
car `--car FILE` names, relative to `data/`) on the
flat proving ground (level asphalt everywhere), set going at a speed and
yaw rate and driven by a few segments of constant throttle, brake and
steering. Each property draws cases within its assumptions from a seed
(SplitMix64: case S of a property is always the same) and checks every
step's invariants plus its own relation:

| Property | Relation | Assumes | Tolerance | Measured (200-400 cases) |
|---|---|---|---|---|
| `invariants` | the invariants, every step | any start to 60 m/s, any inputs, to 8 s | - | 0 broken |
| `determinism` | the same case twice: the same state to the bit (`Car::state_digest`) at every sample | always | exact | exact |
| `mirror` | steered the other way: the mirror image of the path | a left-right symmetric car, below the grip limit | 1e-9 m | 4e-14 m |
| `translation` | started elsewhere: the same path moved | level ground, up to 5 km away | 1e-8 m | 4e-11 m |
| `rotation` | started facing another way: the same path turned | level ground, below the limit | 1e-8 m | 2e-12 m |
| `coast` | off the pedals: no speed gained over 0.5 s | level ground, from 10..50 m/s, above 5 m/s | 0.005 m/s | 0 |
| `brake_monotone` | a firmer pedal stops in no more distance | straight, both pedals under the 100 km/h lock pedal, no wheel locking (else the case says nothing) | 1e-3 m | 6e-6 m |
| `free_fall` | in the air, velocity changes by -g t and the drag alone | dropped 0.3..1.5 m, wheels hung free for 0.2 s | 1e-4 m/s beyond the drag's bound | 0 |
| `standstill` | braked at rest, it stays | level ground, brake 0.3..1 | 2e-3 m | 0.6 mm |

A case outside a property's assumptions once run (a stop where a wheel
locked) is counted `n/a`, never as a pass.

```bash
cargo run --release -p apex-props -- list                  # properties, assumptions, tolerances
cargo run --release -p apex-props -- run all --cases 200   # every property, seeds 1..200
cargo run --release -p apex-props -- run mirror --seed 57 --cases 1   # case 57 again
cargo run --release -p apex-props -- run invariants --inject nan@1234 --cases 3
cargo run --release -p apex-props -- run --case out/props/invariants/1.toml
cargo run --release -p apex-props -- kept                  # data/props/cases
cargo run --release -p apex-props -- run all --car cars/f4.toml   # another car (default: the FF1600)
```

A failing case is **shrunk** (segments dropped, durations halved,
inputs zeroed or halved, the start slowed) while it still fails the same
way, and written to `out/props/<property>/<seed>.toml`: the minimal case,
what failed, the step, the time and the car's state there, and the
command that reruns it. `out/props/result.json` is the campaign in the
shared result schema (a check per property: cases, failed, the worst
error against the tolerance and where the tolerance comes from, the
failing cases as evidence), also bundled in `out/evidence/props-<id>`.

**Kept cases**: a failing case worth keeping goes in `data/props/cases/`
(copy the written file, say what it found in `note`). `cargo test -p
apex-props` and `props kept` rerun them: each must hold or fall outside
its property's assumptions, never fail again. The first is
`brake_lock_from_10ms.toml`: the first campaign found that from 10 m/s a
pedal under the 100 km/h lock pedal locks a wheel and stops longer than a
lighter one, so `brake_monotone` now leaves locking stops out.

## Governance

The invariants' limits (`invariant_limits`), each property's assumptions
and tolerance (`property_tolerances`) and the kept cases
(`kept_property_cases`) are governed references
(`data/verify/references.toml`, docs/VERIFICATION.md): a branch that
changes one needs review. Never widen a tolerance to make a case pass:
find out why it fails.
