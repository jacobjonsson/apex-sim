# The brush is tuned to the Magic Formula, which stays the regression oracle

- Status: accepted
- Code: `crates/tire/src/brush_fit.rs` (`fit`, `fit_geometry`, `fit_stiffness`, `compare_shape`, `camber_factor`, `calibrate_friction`, `centre_window`, `working_range`, `LINEAR_SHARES`, `TOLERANCE_RMS`)
- Issues: APE-167, APE-168, APE-195

## Context

The brush has no measured data of its own yet. The MF is well understood
and validated, so the brush is fitted to it.

## Decision

Over a range of loads (0.5 to `max_load_factor` x Fz0 in steps of
0.25 Fz0):

- Slip stiffnesses: per axis, c_p and the base's linear mode (stretch /
  twist) and bending, so that C / ((1 + beta_l)(1 + beta_b)), with a
  growing as the patch does, follows the MF's Kx(Fz) and Ky(Fz) (least
  squares on the log of their ratio). The stiffness law fixes all but the
  mix of the two modes, which shapes the knee of the curve: the mix is
  chosen from `LINEAR_SHARES` by the curves' shape.
- Friction: mu is the MF peak over Fz at the nominal load. The geometry is
  fitted on the constant-mu brush (the friction law left out), judging the
  curves' shape with the brush's mu scaled to the MF peak at each load
  (`compare_shape`; `compare` reports the brush as it is).
- The pressure exponent shapes the curve between, fitted to the MF curves
  from zero slip to their peaks over all the loads, over 1 ..= 8 (coarse,
  then fine around the best). The mode mix and the exponent are fitted
  twice in turn, as they interact.
- The camber factor matches the MF's camber thrust at zero slip at 1, 2
  and 3 deg. The brush's thrust is linear in it while the patch adheres,
  so the factor is the geometric mean of the MF's thrust over the brush's
  at a factor of one.

Shape errors are judged against the APE-167 tolerance (RMS 5 %, max 8 % of
the peak force), minimising (RMS / 5 %)^2 + (max / 8 %)^2.

With a friction law (`[brush.friction]`, APE-168) the law shapes the
friction against sliding speed, temperature and load, and mu_x, mu_y
become its scale: T_g is set to centre the lateral working range on the
law's reference temperature (`centre_window`; the WLF shift moves the
whole window with T_g), and mu_x, mu_y so the brush's peak forces at the
nominal load, reference speed and temperature are the MF peaks
(`calibrate_friction`, iterated because the flash temperature depends on
the friction). The working range is where the peak force is within 3 % of
its peak (Pirelli's definition). The law's own shape (its speed and
temperature curves, the pressure exponent of mu) is set by hand in the
tire file.

The friction law's load dependence is deliberately steeper than the MF's
(APE-168), so absolute errors are reported by the tire rig and the files
are checked on shape. Measured, worst load: FF1600 on its friction law
3.1 % / 6.0 %, on constant mu 3.2 % / 5.7 %. The fitted stiffness law
follows the MF's saturating Kx(Fz), Ky(Fz) within 2.6 % from 0.5 to 2 x
Fz0, where the rigid-base brush (C linear in Fz) is 60 % off at 2 x Fz0.

## Consequences

Without a law the brush stays at mu Fz past the peak where the MF falls.
The brush's camber thrust grows as a^3 / (1 + beta_b) (about Fz^1.3) while
the MF's grows as Fz (pvy3 only): they match within 5 % at the nominal
load and within 30 % over the load range.
