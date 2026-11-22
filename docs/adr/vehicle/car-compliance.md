# Suspension and steering compliance follow the forces with a 5 ms lag, stepped by backward Euler

- Status: accepted
- Code: `crates/vehicle/src/car.rs` (`COMPLIANCE_LAG`, `Car::step` steering yield, `CarModel::suspension_kinematics`)
- Issues: APE-237, APE-252, APE-265, APE-274

## Context

The bushes and links yield to the tire's forces (compliance steer and
camber, APE-237), and the column, rack mounts and tie rods yield to the
kingpin moments (APE-252). At a standstill the tire holds the contact patch
on stiff, sticky bristles, so a toe change within one step meets a large
force against its rate. Yielding to the last step's force at once
overshoots back and forth every step (a 1.4 kN limit cycle at 10 kHz).

## Decision

The yield relaxes towards what the forces ask for with a time constant,
`COMPLIANCE_LAG` = 5 ms [est: a ~30 Hz toe mode on rubber-damped mounts]:
the bushes' and links' own damping. Backward Euler, stable at any step. The
same lag holds the steering's yield stable at rest against the tire's
bristles.

The steering yields along the rack: each wheel's force along the rack is
its kingpin moment's virtual work per metre of rack. The column and rack
mounts give to both wheels together, each tie rod to its own. The yield is
massless: the column still feels the moments' work. The column's
compliance referred to the rack goes with the square of the rack's travel
per radian of rim at this angle (a progressive rack, APE-274). With power
steering (APE-265) the assist pushes the rack below the column, so the
column twists under the driver's share only.

## Consequences

- A steering three times as soft as the FF1600's (2.4 N m/deg at the rim)
  settles without chatter; five times as soft chatters at 360 Hz.
- A zero compliance table, or an empty `[steering.stiffness]`, is the rigid
  car bit for bit.
