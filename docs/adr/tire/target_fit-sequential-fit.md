# The brush is fitted to its targets sequentially, one parameter per target

- Status: accepted
- Code: `crates/tire/src/target_fit.rs` (`fit`, `default_brush`, `window`, `friction`, `stiffness`, `camber`, `carcass`, `MAX_PASSES`)
- Issues: APE-195, APE-198, APE-168, APE-207

## Context

A tire's `[targets]` (`targets-tire-file-targets.md`) state what it is
meant to do; the brush's free parameters must be set from them, or from
the Magic Formula when there are none (`brush_fit::fit`).

## Decision

Sequential, not a global optimiser: each target pins one parameter (given
the others), and the passes repeat (at most 12, until no parameter moves
by 1e-3 relative, T_g by 0.05 K) because they interact. In the order of a
pass:

| target | parameter |
|---|---|
| `working_range_c` (centre), else `warm_up_c` | the law's `glass_temperature_c` (the window moves with T_g) |
| `mu_loss_per_doubling`, else the fall of `peak_mu_y` over its loads | the law's `pressure_sensitivity` n in (p / p_ref)^-n |
| `peak_mu_y`, `peak_mu_x` | `friction_y`, `friction_x` (mu, or the law's scale) |
| `trail` | `patch_length_factor` (trail grows with a) |
| `cornering_stiffness`, `slip_stiffness` | `stiffness_y` / `_x` (c_p) and, over 2+ loads, `bending_stiffness_y` / `_x`: the APE-195 stiffness law fitted to them |
| else `peak_slip_angle_deg`, `peak_slip_ratio` | the same, from the slip stiffness each peak slip implies (C ~ 3 mu Fz / slip, repeated, bounded) |
| `camber_thrust_per_deg` | `camber_factor` (thrust linear in it) |
| `relaxation_length_y` | `structure.lateral_carcass_stiffness`: suggested, set only with `fit_carcass = true` |
| `locked_mu`, the width of `working_range_c` | none: checked only |

- Peak slip pins the stiffness only where the peak is full sliding: a
  constant-mu brush, or a law whose mu falls with sliding speed there. A
  law whose mu still rises (the FF1600's, APE-168: a flat top) places the
  peak itself, whatever the stiffness, so the implied stiffness ratio is
  clamped to 0.8 - 1.25 and the iteration stops when it no longer helps;
  give `cornering_stiffness` / `slip_stiffness` then.
- T_g is kept below the law's reference temperature (1 K under), the
  law's validity.
- The carcass stiffness follows from sigma = sigma(rigid carcass) + C' / k,
  k = C' / (sigma - sigma_rigid) per target, the geometric mean over them.
- Not pinned by any target, kept from the file's `[brush]`: `elements`,
  `pressure_exponent`, the share of the linear modes in the stiffness's
  saturation, and the friction law's shape. A tire without `[brush]`
  starts from its MF fit when it has an MF, else from `default_brush`: 30
  cells, the geometric patch, a pressure exponent of 3 and the base modes
  of the FF1600 fit (APE-195: linear share 0.1 in x, 0.2 in y, no bending
  until two loads pin it), a stiffness of 25 Fz0 per unit slip, mu 1.

## Consequences

The FF1600 front's targets alone tune its brush to within 2 % of the
MF-fitted file (bending within 5 %, T_g within 0.5 K); its pressure
exponent stays the default 3, since no target pins it.
