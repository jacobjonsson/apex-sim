# The soft lock and the column losses are rendered on the FFB thread

- Status: accepted
- Code: `crates/platform/src/ffb_policy.rs` (`SoftLock`, `SoftLock::new`, `ColumnFeel`, `ColumnFeel::at_rim`, `VELOCITY_FILTER_TAU`), `tools/ffb-replay/src/main.rs` (`HandsOff`, `PHYSICS_DELAY_MS`, `FFB_DELAY_MS`, `spin_down`, `Placement`)
- Issues: none

## Context

A stiff virtual wall is a stability problem. With loop delay `T`, a wall
of stiffness `K` needs damping above roughly `K * T / 2` or it bounces
(Colgate & Schenkel's passivity condition for sampled virtual walls).
Computed in physics, `T` was several ms plus a velocity filter, and the
wall chattered at ~10 Hz.

The column's friction and damping act on the wheel's speed too. Computed
in physics, they reach the rim through physics' whole delay (read, step,
hand over, write, device); computed on the FFB thread, through about one
tick. `ffb-replay hands-off` is the rig behind putting them on the FFB
thread: a simulated rim (its inertia only, no hands) driven by the rack
torque through physics' delay and by the column losses through either
thread's.

## Decision

- The end stop at the car's steering lock is rendered on the FFB thread
  from the freshest wheel position, so `T` is about one tick.
- Its damping time constant is 40 ms (`damping = 0.04 * stiffness`): about
  critically damped (zeta ~0.7) for a hands-off rim on a ~12 N m base, and
  ~20x the passivity minimum (stiffness * delay / 2 with ~4 ms effective
  delay).
- The wheel speed for the damping is low-passed with a 3 ms time constant:
  every ms of filter delay eats into the wall's stability margin.
- Column friction (Coulomb, built up over `friction_speed` by tanh) and
  viscous damping, the car's rack and column losses, are rendered there
  too: they depend only on the rim's own motion and want the freshest
  velocity. Friction changes sign with velocity, and with physics' several
  ms of delay and a 10 ms velocity filter it lagged the rim's reversals and
  fought it.
- Units: the wheel axis (-1..=1 of full rotation), axis units/s and
  output fractions.

**The hands-off rig** (`ffb-replay hands-off`):

- Default delays: physics about 12 ms with device filtering (as
  estimated for the old soft lock, which chattered at about 10 Hz); the
  FFB thread about one tick (2 ms). Physics steps at its own rate and
  its torque is held between steps; the FFB thread runs at 1 kHz.
- Stability: the losses' slope at rest is a delayed damper on the
  rim's inertia,

  ```text
  slope = friction / friction_speed + damping
  stable only while slope * delay / inertia < pi / 2
  ```

  so more delay leaves less room for a crisp (narrow tanh band)
  friction. On a free rim flicked at 3 rad/s a crisp friction makes a
  limit cycle computed in physics and a clean stop on the FFB thread.

## Consequences

Both terms only dissipate, so they stay on when physics stalls (see
`ffb-safety.md`). The column's friction can be tuned crisper than
physics' delay would allow. Anything that adds delay on the FFB path
narrows that margin.
