# Torque steer comes from the half-shafts' constant-velocity joints, each passing its torque along the bisector of its shafts

- Status: accepted
- Code: `crates/vehicle/src/steering.rs` (`KingpinAxis::drive_lever`, `KingpinAxis::shaft_lever`, `HalfShaft`, `ShaftLever`), `crates/vehicle/src/params.rs` (`CvJointParams`)
- Issues: APE-218

## Context

A driven front wheel takes its torque through a half-shaft with a
constant-velocity joint at each end: the inner one plunging, at the
differential (fixed in the body), the outer one in the upright. A
transverse engine's differential sits to one side, so one shaft is short
and steep, and the column pulls on power.

## Decision

Without the joints' positions the shaft's torque is taken along the spin
axis (`drive_lever`): a half-shaft's torque is reacted in the
differential, not in the upright, so the drive force acts about the
wheel-centre offset rather than the scrub radius.

With `[front.cv_joints]` (`shaft_lever`) the shaft runs at an angle to the
hub and to the differential's output, and the angles follow the suspension
(the upright moves, the differential does not) and the steer. A
homokinetic joint is symmetric about the plane bisecting its two shafts,
so the torque it passes is a vector normal to that plane: along `a + h`
for a shaft along `a` and a hub along `h` at angle `beta`. Turning both at
the same speed it delivers the drive torque `T` along each:

```text
torque vector   = T (a + h) / (1 + cos beta)
hub: T about its spin axis, plus a couple T tan(beta / 2) across it,
     in the plane of the shafts
force pair      = (C_inner - C_outer) x u / L     (u the shaft's direction, L its length)
```

(Seherr-Thoss, Schmelz and Aucktor, *Universal Joints and Driveshafts*,
2006.) The shaft carries different couples across it at its two ends; the
force pair at the joint centres balances them (the inner joint plunges, so
neither carries an axial force). The hub's moment about the steering axis
is the couple's component along it plus that force's moment from the outer
joint's centre.

On a straight shaft (`a = h = y`) this is exactly `T e . h`, the
`drive_lever` moment. With mirror-image shafts the two sides' moments
cancel at the rack; unequal ones do not. The moment is the virtual work of
the mechanism: with the differential held, steering the hub by `d delta`
turns the wheel about its spin axis by `d phi` through the joints, and the
moment is `-T d phi / d delta` (a test turns each joint's output as the
mirror image of its input across the bisecting plane and checks it).

## Consequences

The force pair and the couples' components across the spin axis pass from
the upright to the body through the links; the suspension's generalised
force does not count them (small beside the tire forces).
