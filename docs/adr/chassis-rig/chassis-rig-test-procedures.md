# The chassis rig runs fixed handling tests whose set-ups stand in for real procedures

- Status: accepted
- Code: `tools/chassis-rig/src/main.rs` (`main`, `validate`, `ramp_steer`, `acceleration`, `anti_pitch`, `crank_at`, `power_understeer`, `driver_aids`, `unequal_shafts`)
- Issues: APE-75, APE-188, APE-209, APE-218, APE-220, APE-230, APE-237, APE-264, APE-370, APE-372, APE-375, APE-436

## Context

`chassis-rig` runs a car through the standard handling tests on a
proving ground, prints what it measured and ends with the validation
table (`apex_vehicle::validation`). Some set-ups are chosen to stand for
something the code does not name: another drive layout, a grade, a
regulation test. docs/VALIDATION.md has the targets and results.

## Decision

- Drive layouts (`--layout`, APE-209, `validation::layout_variant`):
  `fwd` drives the fronts (the car's `[lsd]` on the front axle); `awd`
  drives all four through a clutch-pack centre differential, 40 % to the
  front, preload 50 N m, ramps 0.3 on power and 0.1 on the overrun, open
  axle differentials but the car's `[lsd]` at the rear, the front final
  drive matched to the tyre sizes (`CarDefinition::matched_front_ratio`).
  A driven front runs on a transverse engine's unequal half-shafts
  through CV joints (APE-218, `vehicle/validation-manoeuvre-methods.md`).
  The variants have their own
  estimated targets (`validation::fwd_targets`, `awd_targets`), in code
  since they belong to the code-built variants, not to a car file.
- The validation table gives each target its basis: reg (class rules),
  pub (published), inf, est (our estimate) or feel. A car's targets are
  its `data/targets/validation/<id>.toml` (`validation::car_targets`,
  APE-501); a car without one skips the table. A FAIL exits non-zero.
- The full-pedal stop from 100 km/h is reported but not banded (since
  APE-375): the targets judge the best constant pedal's stop
  (`threshold_braking_100`, `_decel`).
- Understeer gradient: from the ramp steer's linear range, 0.1 to
  0.4 g, as the steering-wheel angle above the kinematic (neutral)
  angle per g, at the road wheels. On power it is measured against a
  pull of 0.25 g at the CG: a 25 % grade's worth, so the driven wheels
  carry 0.25 g of drive at a steady speed, with an acceleration's load
  transfer.
- Acceleration upshifts 300 rpm short of the car's own limiter
  (`validation::upshift_rpm`; the validation table, the manoeuvre
  suite and the acceleration log alike), and only once
  the driven wheels hook up: a spinning wheel's rpm is not the car's
  speed.
- Anti-dive is measured braking with the clutch in, since engine
  braking would act through the half-shafts.
- Cranking (`crank_at`): the engine counts as idling once it runs above
  half its warm idle with the ECU's mean speed within 2 % for 1 s (8 s
  at most). The bar is half the warm idle because the proportional
  governor droops below a cold fast idle's target.
- Driver aids (APE-264) include FMVSS 126's sine with dwell at 5 to 13
  times the steering angle for 0.3 g, with and without ESC, and a stop
  on a split-friction road (1.0 left, 0.3 right).
- `--validation-only` runs just the validation table: what `cargo
  xtask sensitivity` reruns per parameter (APE-436). `--summary FILE`
  (APE-372) writes the key numbers by name for `cargo xtask envelope`.

## Consequences

The FWD and AWD numbers are those of the FF1600 driven differently, not
of a real car. A change to any of these set-ups moves the rig's
summary and the FF1600 envelope, which are governed.
