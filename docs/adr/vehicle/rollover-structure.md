# A car turned over rests on its roll hoop, front roll bar, nose and gearbox, as points pushed out of the ground

- Status: accepted
- Code: `crates/vehicle/src/rollover.rs` (`RolloverParams`, `GroundSpring`), `crates/vehicle/src/car.rs` (`Car::rollover_force`, `Car::ground_push`, `Car::upright`, `UPRIGHT_COS`)
- Issues: APE-484

## Context

The car met the ground only through its tyres and, where a car has one,
its plank. A car rolled onto its roof fell until the tops of its tyres
touched the asphalt: the contact patch is placed where the wheel is
nearest the ground, which on an inverted wheel is its top. All four
tyres carried 1.4–2.3 kN, and the driven rear wheels pushed the car along
the ground backwards at up to 8.4 m/s under the robot's throttle
(`drive campaign ff1600_steer_kicks`, the 60 deg kick on the main
straight).

## Decision

A car file's `[rollover]` lists points on its structure, given the same
way as the plank's skids (x behind the front axle, y left, height above
the ground at rest). Each point is a spring-damper with sliding friction
along the ground's normal (the plank's law, `Car::ground_push`, shared
with it). Every point sits above the ground when the car is upright, so
the points push only on a car that has turned over or is on its side.

The FF1600's points come from the drawn car (`tools/drive/src/car_model.rs`):
the roll hoop's top either side (1.02 m, 2.10 m behind the front axle),
the front roll bar at the scuttle (0.60 m), the nose's tip and the
gearbox's back. On its roof the car lies on the hoop and the front tyres'
tops, nose down 12.5 deg. The rear (driven) wheels are clear of the
ground, so the throttle cannot move it. The front tyres carry about
0.86 kN each, as a real car's would, and the hoop, nose and gearbox about
3.0 kN together. The spring (300 kN/m per point, ~5 mm in) and the
damper are modelling choices, not measured.

The tyres keep their contact model unchanged: a tyre that does touch the
ground on its top still carries load. That is what a rolled single-seater
does, and it is the hoop's height that holds the driven wheels clear.

`Car::upright` (body up more than 60 deg from down, `UPRIGHT_COS`) is
the one test of "turned over" that the scenarios' `upright` channel, the
robot and the marshal share.

## Consequences

- Upright running is unchanged: the points never reach the ground.
- A car without `[rollover]` behaves as before.
- The robot does not drive an inverted car and does not start a spin
  recovery on one. The marshal rights it 2 s after it is slow
  (`marshal::OVER_TIME`; drive/marshal-rescue.md).
- `data/scenarios/ff1600_rollover.toml` checks it: the car dropped on its
  roof under full throttle.
