# The car is a 6-DOF rigid body about its real CG with unsprung masses along their travel

- Status: accepted
- Code: `crates/vehicle/src/car.rs` (`Car::step`, `CarModel::suspension_kinematics`, `CarModel::contact_patches`, `CarModel::unsprung`, `Car::place`, `Car::ground_under`, `Car::front_steer`, `MassProperties`)
- Issues: APE-72, APE-73, APE-189, APE-211, APE-220, APE-223, APE-227, APE-240, APE-458

## Context

The car must carry suspension kinematics, steering geometry, fuel that
burns and sloshes, and contact patches that move, while staying a single
rigid body integrator that is deterministic and bit-identical when a
feature is absent. Frames follow docs/CONVENTIONS.md (ISO, x forward, y
left, z up).

## Decision

**Body.** Rigid, 6 DOF, principal inertia about the CG. Linear motion in
the world frame, rotation in the body frame with the gyroscopic term
(Euler's equations), orientation advanced by the exponential map.
Semi-implicit Euler.

**Corners.** Double-wishbone kinematics (`crate::suspension`): each wheel
moves relative to the body along one travel coordinate, with roll centres,
camber gain, bump steer and anti-dive/-lift/-squat from the linkage's
instant centres, which move with the travel (a solved front-view four-bar,
or the whole double wishbone and tie rod in 3D). Each has its own unsprung
mass on the tire's vertical spring, under the suspension spring,
bump/rebound damper, anti-roll bar, progressive bump rubber (with
hysteresis) and droop limit. Spring preloads are set so the car sits level
at its design ride height under static load. The steering axis rides with
the upright.

**Unsprung mass.** The body carries the whole car's mass and inertia; each
unsprung mass adds its motion relative to the body along the travel
(Lagrange, generalised force = F . J for a force F at the contact patch
moving J per metre of bump; at a steered front, J is the motion of the
upright's material point at the swung patch: the upright's own travel
twist, plus its turn about the steering axis as the bump steer changes with
the rack held, so J.z is not exactly 1). The body feels the tire force at
the contact patch less that relative inertia. The half-shaft torque acts
through the upright's pitch (anti-squat at the rear, anti-lift on power at
the front); the brakes are outboard, so their torque stays inside the
corner. The body's acceleration seen by the unsprung masses lags one step,
and their rotational coupling is ignored (both small: 14-16 kg against
500 kg).

**Contact patch.** Each wheel stands on its lowest point, not on the
upright's material point that was lowest at design: with the upright
pitched by the anti geometry they are R sin(pitch) apart (~1.5 mm at 20 mm
of travel, APE-227). Unsteered wheels: the lowest point towards the ground.
A steered wheel stands on its lowest point towards the surface's own
normal (with the body pitched or rolled, not along the body's z), not the
enveloped road's, whose slope over a kerb ridge is the envelope's to take.
A front wheel turns about its own steering axis, which cambers it and
swings its contact point round the axis and up or down: the tire is
squeezed and the car rises (APE-72). A rear wheel with a 3D toe link turns
about its ball joints' axis by its toe, bump steer and a bent link
(APE-240), and its contact point swings as a front one does.

**Ground queries.** The ground under a wheel, the plank or a placed corner
is asked from a little above the point (0.3 m for a wheel: the patch dips
below the ground as the tire deflects), so that where surfaces overlap the
one the car is on wins. A wheel's query is straight above its contact
point, not along the body's up (APE-458): the track's smoothed normals
differ from its height's real gradient by up to ~1.4 deg (they are
averaged across the profile's creases), and a sample 50 mm aside on a
banked road turned that into 1.4 mm of deflection, ~250 N at s 800 at
Zandvoort. Sampled under the tire, the normal's error only enters through
the cosine. `Car::place` puts the body on
the plane of the four corners' ground heights, pitched and rolled with the
road: set down level on a slope, a car with a plank would start with a skid
deep in the road (APE-211).

**Steering without a rack.** Turn radius of the front-axle centre
`r = L / tan(d)`; the wheels aim at a centre `half` nearer (inner, left for
d > 0) or farther, for the chosen fraction of ideal Ackermann:

```text
  angle = atan(L / (r -+ half)) = atan(L t / (L -+ half t)),   t = tan d
```

With a rack (APE-223) the hardpoints give each wheel's angle and gear.

**Fuel and mass properties** (APE-189, APE-220). The body frame's origin,
`Car::position`, is the reference point: the CG of the car as its `[mass]`
weighs it (empty tank), fixed in the chassis. Every geometric point hangs
off it. With fuel, the fuel is a point mass at the tank, and the mass, the
CG's offset and the moments about the CG follow it, recomputed from the
fuel left after every step (a pure function of the state, so a replay and
`Car::state_digest` stay exact). The body's equations are written about the
real CG: the forces' moments about the reference point less the CG lever's
(`r_cg x F`, gravity left out), the CG's velocity the reference point's
plus `omega x r_cg`. With an empty tank (or none) the lever is exactly zero
and that path is skipped: a car without fuel runs bit-identically to one
without a tank. Fuel burns in proportion to the indicated work (the Willans
line); the burned fuel leaves with the car's velocity (no thrust, no
recoil: the chassis stays put and the CG jumps by micrometres a step). With
a `[fuel.tank]` box the fuel's centre of mass sits half its level over the
tank's floor and its free surface sloshes under this step's specific force;
the sloshing moves the CG at `cg_rate`, the body is integrated about the CG
with velocity `v_ref + omega x r_cg + cg_rate`, and the reference point is
put back from the CG's new place: the CG keeps its momentum and the chassis
recoils as the fuel swings.

**Link load-transfer checks** (tests). What the springs do not carry of an
axle's lateral load transfer goes through the links: the lateral force that
reaches the body (tire force less what accelerates the unsprung masses) x
roll-centre height / (t/2), split over two wheels. Longitudinally the links
carry an axle's whole share of `M ax h / L` when the side-view force line
slope x (brake force less the unsprung inertia) equals it. For drive force
F at the wheel centre (radius R) the links carry
`((F - m_u ax) h_ic - F R) / l` per wheel, so all of `M ax h / L` when

```text
  h_ic = M (R + h l / L) / (M - 2 m_u)
```

## Consequences

Deliberate simplifications:

- Without 3D hardpoints the side view rotates about a fixed instant centre
  and bump steer is a constant rate.
- The spring is linear both ways down to the droop limit (set before it
  would come loose).
- With the linear kinematics or the front-view linkage a rear wheel's toe
  turns its heading but leaves its contact point.
- The springs' preloads are set for the `[mass]` car (or `[fuel] setup_l`),
  so fuel sits the car lower.
