# The chassis rig prints toe, compliance and pivot sweep with their own signs

- Status: accepted
- Code: `tools/chassis-rig/src/main.rs` (`kinematics`, `compliance_table`, `compliance_at`, `hardpoints`)
- Issues: APE-237, APE-381

## Context

docs/CONVENTIONS.md gives ISO signs: steer positive to the left, camber
positive leaning the top to the left. For a table of left and right
wheels a reader wants toe-in, toe-out and "top outward" whatever the
side, so the printout departs from ISO.

## Decision

- Static toe (APE-381): + is toe-in. The left wheel's at rest is its ISO
  steer angle negated (compliance and the rest travel on top).
- Compliance steer and camber (APE-237) against the lateral force
  pushing the tyre inboard: toe-out is + and camber top outward is +.
  On the left wheel toe-out steers left (+) and top outward is +; on
  the right wheel toe-out turns it right (-) and top outward is -y (-),
  so the right wheel's ISO values are negated.
- Plan-view sweep of a pivot axis: + means the front pivot is further
  inboard.

## Consequences

The printed toe and compliance numbers cannot be compared with
telemetry in ISO signs without flipping them.
