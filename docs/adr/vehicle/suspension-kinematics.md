# Suspension kinematics are a linear instant-centre model, refined by a front-view four-bar or a 3D linkage that agrees with it at ride height

- Status: accepted
- Code: `crates/vehicle/src/suspension.rs` (`AxleGeometry`, `AxleGeometry::hardpoints`, `AxleGeometry::validate`, `CornerKinematics::pose`, `CornerKinematics::pose_with_rack`, `CornerPose`, `Linkage`, `SpatialLinkage`, `SpatialLinkage::check_rack`, `Compliance`), `crates/vehicle/src/params.rs` (`LinkageParams`, `TieRodParams`, `HardpointParams`)
- Issues: APE-72, APE-73, APE-237, APE-257

## Context

A double wishbone moves the wheel, at any instant, as a rotation about an
instant centre (IC) in the front view and another in the side view. Fixed
instant centres are only right at ride height. A car file gives the
classic linear values (roll centre, swing arms, bump steer) and may give
the real hardpoints; the comparison runs and the rig need the linear model
as a reference.

## Decision

**Linear model.** The front-view IC lies `fv_swing_arm_length` inboard of
the contact patch, at the height that puts the roll centre at
`roll_centre_height`. In bump the wheel tilts about it: camber gain is
1 / swing-arm length [rad per m], top inboard, and the patch moves outward
by rc / (t / 2) per metre of bump. The side-view IC lies
`sv_swing_arm_length` towards the middle of the car at `sv_ic_height`; the
upright pitches about it, giving anti-dive (front) and anti-lift (rear)
from brake forces reacted on the upright (outboard brakes), and anti-squat
(rear) and anti-lift on power (front) from drive torque through a driven
axle's half-shafts (a chassis-mounted differential). Bump steer is a
constant toe change per metre of travel. Without a linkage this model is
used, kept for comparison.

**Front-view four-bar.** With a `Linkage` the front view is a real four-bar.
The ball joints sit on the upright's axis (the steering axis at the front:
KPI and scrub radius) at the given heights; each wishbone points from its
ball joint at the design IC and has the given length. So at ride height the
IC, roll centre, camber gain and scrub are exactly the linear model's; away
from it the arms swing through arcs and the curves bend. The side view
rotates exactly about the fixed side-view IC.

**3D linkage (APE-73).** A linkage with a tie rod (a toe link at the rear)
is solved in 3D: each wishbone swings about the axis through its two
chassis pivots, the upright hangs between the ball joints, and the tie rod
sets how far the upright turns about its ball-joint axis. Assembly is
closed-form for a given lower-arm angle (the upper ball joint on its circle
at the upright's length from the lower, then the tie rod on its sphere),
and a Newton step on that angle finds the travel; the rates come from the
linkage's velocities (a rigid-body twist), not from differences. An axis
not swept in plan view moves its ball joint along a straight line in side
view, so with both unswept the IC rides up and down with the wheel and the
anti percentages barely change (the fixed IC let them fall ~10 % of their
value per 10 mm of bump).

The upright's motion is split as the car uses it: an unsteered part (pitch
about y after a camber turn about x), which moves the contact patch and the
steering axis, plus a turn about the ball-joint axis, which is the bump
steer. The car turns the wheel about that axis by the bump steer as it does
for the driver's steer, so the contact patch swings with that turn too
(APE-72).

The linkages are solved in the left wheel's frame: x forward, y outward,
z up, from the design contact patch. The right corner mirrors it; the rack
moving left moves the left inner joint outward and the right one inward.

**Building hardpoints from the linear model.** Without given hardpoints
they are built: the ball joints on the steering axis (with its caster and
trail); each wishbone's pivot axis lies in the plane through its ball joint
across that joint's velocity, as fore-aft as it can be, so the joint moves
as the linear model's instant centres say at ride height; the arm reaches
it inboard, the front-view length long. The tie rod's inner joint sits
where the rod lies across the outer joint's velocity, at the height that
gives the linear bump steer: the rod turns the upright about its
ball-joint axis `u` as fast as the bump steer needs, and the heading of
the spin axis (0, cos g, -sin g) changes at `omega.y tan g + omega.z` per
unit turn rate omega. Built that way, the ride-height rates are the linear
model's (to 1e-9). Built axes can be swept in plan view (`sweep_deg`,
APE-237): each turned about its ball joint's velocity, so ride height is
unchanged, but the joint's path curves fore-aft in side view and the anti
percentages change with travel (front pivots inboard: anti-dive falls in
bump).

**Given hardpoints must agree.** Hardpoints given in the car file must give
the file's linear values at ride height (they are the linear model, the
comparison runs and the rig's reference), within what rounding the file's
numbers needs. The loader refuses them otherwise, and says what they give.
The linkage must assemble and move through +-80 mm.

**Generalised force.** The car uses the pose as generalised-force
coefficients (virtual work): a force F at the contact patch pushes on the
suspension with F . J, J the patch's motion per metre of bump; a
half-shaft torque T pushes with T x (upright pitch per metre). Whatever the
springs do not carry goes straight through the links into the body:
geometric load transfer, jacking and the anti effects. Travel is positive
in bump and is the contact patch's vertical motion, so J.z = 1.

**Robust on the physics thread.** Outside the travel range a linkage
assembles over, the pose is extrapolated along the edge's rates. A
non-finite travel (a blown-up step) solves at ride height and propagates
rather than panicking; a non-finite rack solves centred. A rack past where
the tie rod can follow (a linkage changed after the load-time
`check_rack`, APE-257) approaches a dead centre with the steering arm,
where the steer per metre of rack grows without bound; the rack is then
held as at an end stop where the rod still steers the wheel at most twice
as fast as on centre (bisection from centre), and the steer no longer
follows the rack (`steer_per_rack` 0).

**Compliance (APE-237).** The bushes, the rack and its mounts, the links
and the upright give a little under the tire's forces, so the wheel toes
and leans by a small angle per kN. Linear and quasi-static (the bushes
settle much faster than the car moves); the car lets it follow the tire's
forces with a 5 ms lag (`COMPLIANCE_LAG` in `car.rs`). A rose-jointed
racing car gives hundredths of a degree per kN, a road car on rubber
bushes a tenth or more.

## Consequences

The linear values in a car file stay meaningful with hardpoints: they are
checked against them. The linkage never panics on the physics thread; a
broken state shows up as invariant breaks instead.
