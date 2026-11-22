# The tyre rig judges the brush against the Magic Formula and measures relaxation by mean delay

- Status: accepted
- Code: `tools/tire-rig/src/main.rs` (`main`, `aligning_sweep`, `launch`'s `DRIVE`, `transient`, `step_steer_relaxation`, `brush_vs_mf`, `fit_brush`, `fit_friction`, `temperature_sweep`)
- Issues: APE-198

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

- The quarter-car launch uses 450 N m, just under the traction limit
  (about 515 N m for the rig's load). With no engine to limit it,
  excess torque spins the wheel up without bound; that case is covered
  by the wheel tests and by the drivetrain.

## Consequences

The brush is only as right as the MF it is fitted to, where a tyre has
no targets. The relaxation figure assumes a first-order response.
