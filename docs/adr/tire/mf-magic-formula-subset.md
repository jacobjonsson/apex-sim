# The baseline tire is a Pacejka MF 5.2 subset with TNO coefficient names

- Status: accepted
- Code: `crates/tire/src/mf.rs` (`MagicFormula`, `MagicFormula::forces`, `trail_at`, `residual_at`)
- Issues: none

## Context

An empirical steady-state model that is well understood and easy to
validate is the baseline every car runs on and the reference the brush is
tuned against.

## Decision

- Equations follow Pacejka, *Tire and Vehicle Dynamics* (3rd ed.), ch. 4,
  with the scaling factors (lambda) omitted and coefficient names matching
  the TNO `.tir` convention (lower-cased), so published coefficient sets
  can be dropped in.
- Surface grip is MF 5.2's lambda_mu_x = lambda_mu_y: it scales the peak
  forces, not the slip stiffness, so on low grip the peak comes at less
  slip.
- In the trail, `cos_alpha` is the cosine of the unshifted slip angle, per
  MF 5.2.
- Subset of MF 5.2: no overturning or rolling-resistance moments; forward
  rolling only (no sign(v_x) handling); the trail term multiplies the full
  Fy rather than Fy at zero camber with the vertical shift removed.

## Consequences

The simplifications are to revisit when fitting real data.
