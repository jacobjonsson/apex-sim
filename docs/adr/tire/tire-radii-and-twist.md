# Rolling radius, patch twist relaxation and bore torque follow brush theory

- Status: accepted
- Code: `crates/tire/src/tire.rs` (`Tire::effective_rolling_radius`, `Tire::twist_relaxation_length`, `Tire::max_bore_torque`)
- Issues: none

## Context

The wheel's transient model needs a rolling radius and a model of the
contact patch's twist (parking effort, turn slip) that the MF does not
give.

## Decision

- Effective rolling radius (v = omega r_e when free rolling): for a
  radial-like carcass it sits about a third of the way from the unloaded
  to the loaded radius (Pacejka, sec. 9.2).
- Twist relaxation length: chosen so the steady moment from turn slip
  (the wheel heading rotating while rolling, as in any corner) matches
  brush theory, moment per unit path curvature = Ky a^2 / 3. With twist
  stiffness k and relaxation length s the model's steady moment per
  curvature is k s, hence

  ```text
    s = Ky a^2 / (3 k)
  ```

  That is a couple of centimetres: parking effort fades within a few cm of
  rolling and is negligible at speed.
- Bore torque: the patch resists at most (2/3) mu Fz r about the vertical
  before it slides in rotation, the value for a disc of radius r
  (`patch_radius`).

## Consequences

The brush has no turn slip of its own; this twist model serves both force
models.
