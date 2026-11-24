# The tyre rig judges the brush against the Magic Formula and measures relaxation by mean delay

- Status: accepted
- Code: `tools/tire-rig/src/main.rs` (`main`, `corner_mass`, `launch_torque`, `aligning_sweep`, `transient`, `step_steer_relaxation`, `brush_vs_mf`, `fit_brush`, `fit_friction`, `temperature_sweep`)
- Issues: APE-198, APE-451

## Context

`tire-rig` is the software equivalent of a flat-track tyre tester. A
tyre file has a Magic Formula (MF) and may have a `[brush]` section, a
friction law (`[brush.friction]`) and `[targets]`.

## Decision

- The MF is the oracle: the brush is compared with it in pure slip
  (`brush_vs_mf.csv`), fitted to it when the tyre has no `[targets]`
  (`fit-brush`: geometry from 0.5 to MAX_LOAD_FACTOR x the nominal load
  on constant mu, patch length factor 1.0 and load range 2 x by default;
  then `fit-friction`, `apex_tire::brush_fit`'s T_g, mu_x and mu_y and
  its working range, `tire/brush_fit-tuning-to-mf.md`). With
  `[targets]`, `fit` and `report` judge the brush against them
  (`apex_tire::target_fit`, `apex_tire::targets`).
- The aligning sweep compares where |Mz| and Fy peak: the gap between
  them is the steering's early warning of the grip limit.
- Relaxation length is measured, for the MF and the brush alike, by the
  mean delay after a small step steer:

  ```text
  sigma = integral over distance rolled of (1 - Fy / Fy_steady)
  ```

  which is the relaxation length of a first-order lag. The step is
  0.25 deg at 30 m/s: small, in the linear range, where relaxation
  length is defined. The MF lags on its carcass deflection (C / k); the
  brush on its own memory and the carcass (2a/3 + C / k).
- The patch length is cross-checked with Tremlett's contact length for
  racing tyres:

  ```text
  c_l = 0.056 Fz^0.7   (m, Fz in kN)
  ```

- The quarter-car runs (lock-up, launch, the brush on a slope) carry
  the static corner load of the axle the tyre is on, from the car file
  (`--car`, the FF1600 by default; APE-451): `mass x weight share / 2`,
  100 kg on the FF1600's front, 150 kg on its rear. A tyre on neither
  axle of the car is an error, not a guess. It was a fixed 140 kg,
  sized for a car that is gone.
- The quarter-car launch drives at 0.875 of the traction limit at that
  load, the MF's peak Fx times the loaded radius (331 N m front, 514 N m
  rear on the FF1600): just under it, as the earlier fixed 450 N m was
  under its ~515 N m. With no engine to limit it, excess torque spins
  the wheel up without bound; that case is covered by the wheel tests
  and by the drivetrain.
- Every load sweep that judges the brush (`brush_vs_mf`, the camber
  thrust, `fit-friction`, `report`'s load CSV) stays within the load
  range the brush is fitted over, 0.5 to 2 x the nominal load
  (`FITTED_LOAD_FACTOR`, also `fit`'s and `fit-brush`'s default);
  `fit-brush` prints up to the range it was asked to fit. Past it the
  brush-vs-MF error is extrapolation, not a fault (APE-451).

## Consequences

The brush is only as right as the MF it is fitted to, where a tyre has
no targets. The relaxation figure assumes a first-order response.
