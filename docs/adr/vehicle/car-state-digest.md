# The state digest hashes the car's old Debug text, so replays recorded before the parameter split still check

- Status: accepted
- Code: `crates/vehicle/src/car.rs` (`Car::state_digest`, `mod digest`, `Owner`, `Skip`, `as_digested`), `crates/vehicle/src/aids.rs` (`AidsState::legacy_debug`)
- Issues: APE-392, APE-399, APE-264, APE-385, APE-464, APE-465, APE-469

## Context

A replay checks at its end that the car's state is bit-identical to the one
recorded, by a 64-bit digest (`apex_core::digest`). APE-392 split the car's
parameters from its state, and APE-399 moved the aids' tables to the car's
model. Either change alters the `Debug` text a naive digest would hash, and
every replay recorded before would fail.

## Decision

`Car::state_digest` hashes the text the car's `Debug` printed before its
parameters and state were split: each corner's geometry beside its travel
(a corner printed as one struct, its fields in their old order), each wheel
and the drivetrain with their parameters ahead of their state (`Owner`
streams a state's `Debug` with its own name left off, after the owning
struct's parameter fields). It covers body pose and velocities, every
corner, wheel and tire (slip, temperatures), the drivetrain, the fuel
aboard, the brakes' temperatures and the step-to-step memory (previous
steer and acceleration). The surface is left out (it does not evolve). The
parameters are in it, so a change to the car's data changes the digest (as
it changes how the car drives).

The aids are hashed only where fitted, so a car without them keeps the
digest it had, and printed with their tables as before APE-399
(`AidsState::legacy_debug`). The clutch's heat and friction (APE-464,
APE-465) likewise: a car without `[clutch.thermal]` hashes the
drivetrain's text with the `thermal: None` parameter and the
`clutch_temperature` state left out, one without `[clutch.friction]` with
`friction: None` and `clutch_stuck` left out, one without lining wear
(APE-469) with the three `None` wear parameters and `clutch_lining: None`
left out
(`DrivetrainParams::legacy_debug`, `Drivetrain::legacy_debug`). A tire
at the reference wet loss (`[wet] loss_scale = 1`, APE-504) prints
without its `wet` field (`LegacyTire` in `wheel.rs`).

The digest tests pin values taken before the moves (car: on main at
b7ee364; aids: at 5a6f40f). They check the digest's form, not the car's
data: `as_digested` undoes what has changed in the FF1600's files since
(APE-385: the tires' `hysteresis_force_share` back to 0.1; APE-464 and
APE-465: no `[clutch.thermal]` or `[clutch.friction]`).

## Consequences

- A field added to the car's state must be added to the digest text, or a
  replay will not see it.
- When the FF1600's data changes, `as_digested` must undo it, or the
  digest tests fail although the form is unchanged.
