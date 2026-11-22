# The column carries the kingpin moments' virtual work through the rack's gear, with compliance, assist and smoothed friction

- Status: accepted
- Code: `crates/vehicle/src/steering.rs` (`Rack`, `ProgressiveRack`, `ackermann_fraction`, `SteeringStiffness`, `ColumnParams`, `AssistParams::split`, `AssistParams::step`), `crates/vehicle/src/model.rs` (`CarModel::steer_compliance`, `CarModel::column_compliance`)
- Issues: APE-223, APE-252, APE-265, APE-274

## Context

The driver feels the kingpin moments of both front wheels through the
steering gear, the column's own losses, its compliance and, on a road car,
a power-steering motor. The force feedback plays what the rim carries, so
each part must keep the virtual work exact and stay quiet on a direct
drive wheel.

## Decision

**Gear.** Without a rack each front wheel's heading comes from the
steering-wheel angle through `[steering] ratio` and a fraction `ackermann`
of ideal Ackermann. A car whose front corners are a 3D double wishbone
with a tie rod can steer through its rack (`rack_travel_per_rev`): the
pinion moves the rack, the rack carries the tie rods' inner joints, and
Ackermann, the gear's variation with lock and the bump steer at lock all
follow from the hardpoints. The fraction of Ackermann is defined so that
the wheels aim at turn centres that differ by `ackermann` x the track:

```text
cot(outer) - cot(inner) = ackermann x track / wheelbase
(1: both aim at one point on the rear axle's line, 0: parallel, negative: anti-Ackermann)
```

**Progressive rack (APE-274).** A variable tooth pitch is given as the gear
at steering-wheel angles from the centre; the pitch (1 / gear) varies
linearly between them and holds past the last, the same each way. The
rack's travel is the pitch's integral, taken as the steering-wheel angle a
constant on-centre gear would need for it, so `max_wheel_angle_deg` x
`ratio` is that angle at the end stops: the road-wheel lock and the
linkage's Ackermann at the lock are unchanged, and the steering-wheel angle
at the stops shrinks. The pitch enters each wheel's gear d(kingpin
angle)/d(steering-wheel angle), so the column still carries the kingpin
moments' virtual work.

**Stiffness (APE-252).** Each front wheel's kingpin moment pushes along the
rack with `M d(kingpin angle)/d(rack)`. The column (twisting between the
rim and the pinion) and the rack's mounts carry both wheels' pushes
together; each tie rod only its own. In a corner both aligning moments
push the same way, the column and the mounts give and both wheels steer
less than the rim (understeer, a slower gear under load, a softer
on-centre feel); braking about the scrub the two moments cancel at the
rack and only the tie rods stretch, toeing both wheels out. The rack and
the uprights are massless, so the column still carries exactly the
moments' virtual work; only the road wheels' angle changes. The yield
follows its target with the same 5 ms lag as the bushes' compliance
(`COMPLIANCE_LAG` in `car.rs`), which keeps it quiet at rest against the
tire's sticky bristles. With power steering the column twists under the
driver's torque only. This is the part of the compliance steer that
depends on the kingpin moment; the bushes' part is `[front.compliance]`
(APE-237).

**Column friction.** Friction builds up to its full value over
`friction_speed` with a tanh. A true Coulomb step cannot be rendered: the
velocity from the wheel's encoder is noisy around zero and would make it
buzz.

**Power steering (APE-265).** The controller reads the torsion bar, which
carries the driver's torque `Td`, and asks the motor for an assist
`A(|Td|, v)` from its boost curve (zero up to a small deadband, then
rising ever steeper, and falling with road speed):

```text
T_rack = Td + A(Td, v)        the driver feels Td = T_rack - A
```

`Td + A(Td)` rises monotonically (the curve never falls), so each rack
torque has exactly one split, found on the table's segments. The motor's
torque is capped at `max_torque`; past it the driver takes the rest. The
assist follows through the controller's lag at `bandwidth_hz`; it answers
the torsion bar, whose torque falls as the assist rises, so the loop
closes at `bandwidth (1 + K)`, `K` the boost curve's slope (Zaremba et
al., SAE 980255; Badawy et al., SAE 1999-01-0399): on centre a quick rise
in the rack's torque reaches the rim almost whole (road feel); where the
assist is strong (parking, the snatch of torque steer as the clutch takes
up) the motor catches it within a few ms. The step is that linearised
loop's exact solution with the rack's torque held, so it is the same at
any step. The assist is held between 0 and the rack's torque, so the rim
never carries more than the rack alone would, nor against it: when the
rack's torque drops or reverses faster than the lag, the assist follows it
down at once (a real motor would overshoot for a few ms; on a direct drive
wheel that would be a kick the car never made). The motor's inertia,
friction and damping, as felt at the rim after the controller's
compensation, add to `[steering.column]`. `CarOutput::rack_torque` is the
kingpin moments' virtual work; `CarOutput::steering_torque`, what the force
feedback plays, is the driver's share.

## Consequences

The rim torque stays the exact virtual work of the kingpin moments through
every gear, compliance and assist. The assist never overshoots the rack's
torque, unlike a real motor.
