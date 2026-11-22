# The car file's steering values must agree with its hardpoints, and static toe is toe-in on both sides

- Status: accepted
- Code: `crates/vehicle/src/params.rs` (`AxleParams::static_toe_deg`, `CarDefinition::check_rack`, `CarDefinition::check_steering_axis`, `CarDefinition::rack_values`), `crates/vehicle/src/model.rs` (`CornerParams::toe`, `CarModel::new`)
- Issues: APE-223, APE-381

## Context

A car with a 3D front linkage and a rack steers through its hardpoints,
but the car file also gives `[steering]`'s ratio, Ackermann, caster, KPI,
trail and scrub. Those simpler values are what the comparison runs (the
linear suspension, steering by ratio and Ackermann) and the tools use. Toe
is set per wheel, but a sign that flips between sides is easy to get
wrong in a file.

## Decision

**Steering values agree with the hardpoints.** A car that steers through
its rack must give `[steering]`'s ratio (on centre, within 1 %) and
Ackermann (at the lock, within 0.02): they are the comparison runs'
steering and the tools' gear. Its tie rods must follow the rack to the
lock. Given front hardpoints must put the steering axis where `[steering]`
says, because the car turns the wheels about that axis. The loader refuses
a file that disagrees and says what the hardpoints give.

**Toe sign.** In the car file, static toe per wheel [deg] is positive for
toe-in (the wheel's front towards the centreline) on both sides (APE-381).
It is set with the tie rod's length at ride height, so the linkage, the
bump steer and the compliance turn the wheel from it. In the model it is
an ISO steer angle [rad], positive turning the wheel's front to the left:
toe-in is negative on the left, positive on the right.

## Consequences

Changing a hardpoint can make a car file fail to load until its
`[steering]` values are brought in line. Code reading `CornerParams::toe`
must treat it as a signed steer angle, not as toe-in.
