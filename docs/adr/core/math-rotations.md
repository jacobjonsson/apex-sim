# Orientations are unit quaternions integrated by the exponential map

- Status: accepted
- Code: `crates/core/src/math.rs` (`Quat`, `Quat::from_rotation_vector`, `Quat::to_rotation_vector`, `Quat::from_mat3`, `Quat::to_mat3`, `Quat::integrate`, `Quat::integrate_world`)
- Issues: none

## Context

The car body's orientation is advanced every physics step from its angular
velocity, for hours at 1 kHz, and must not drift or skew.

## Decision

- `q.rotate(v)` maps a vector from the rotated (body) frame into the
  reference (world) frame. `to_mat3` gives the matrix whose columns are
  the body axes in world coordinates. `q` and `-q` are the same rotation;
  functions that pick one say which (`from_mat3` returns `w >= 0`).
- `integrate` advances by `self * exp(omega_body dt)`, renormalised
  (`integrate_world`: `exp(omega_world dt) * self`). The exponential map is
  exact for any magnitude, so a constant body rate gathers no error beyond
  rounding (a steady spin never skews).
- The log map returns the angle in [0, pi], the shorter way round. Near
  zero, angle / s tends to 2 / w; below s = 1e-8 the series' next term
  (s^2 / 3w^2) is far under f64 resolution, so `2 / w` is used.
- `from_mat3` is Shepperd's method: it divides by the largest of 4w^2,
  4x^2, 4y^2, 4z^2, so it is accurate for every angle including 180 deg,
  and a slightly non-orthonormal matrix gives a nearby unit quaternion.

## Consequences

Integration error comes only from a rate that changes within a step (the
caller's choice of rate), not from the rotation update itself.
