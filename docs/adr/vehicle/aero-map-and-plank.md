# The aero map scales the fixed coefficients by ride height, yaw and roll, and skid blocks hold the floor off the ground

- Status: accepted
- Code: `crates/vehicle/src/aero.rs` (`AeroMap`, `AeroMap::factors`, `linear`, `bilinear`, `PlankParams`, `AeroAttitude`), `crates/vehicle/src/car.rs` (`Car::aero_attitude`, `Car::plank_force`)
- Issues: APE-187, APE-211, APE-236

## Context

The car file's `[aero]` gives reference coefficients: drag area (CdA) and
downforce area (ClA, -lift coefficient times area) at each axle [m^2], for
the car at its design ride height in straight air. A real car's downforce,
balance and drag move with ride height (heave and rake), yaw and roll. A
car that bottoms out must not sink through the road with the map held at
its edge.

## Decision

An optional `[aero.map]` scales each of the three coefficients by factors
looked up from the chassis state every step:

- **Ride height** at a front and a rear reference point (default: on the
  axles), the floor's height above the ground: bilinear in a grid of front
  x rear ride heights. Heave moves both, pitch moves them apart (rake), so
  the grid covers both.
- **Yaw**, the angle between the body's x axis and the air (no wind: the
  sideslip of the CG), and **roll** relative to the ground: each a curve
  against |angle|, linear between points. No yaw at a standstill, where it
  has no direction and no air.

The factors multiply. Front and rear downforce act above their axles, so
when the two factors differ the centre of pressure moves (the balance), not
only the total. Lookups hold the end values outside a grid or curve (no
extrapolation). Without a map every factor is 1.

The grid's factors are 1 at `ride_height`, the front and rear ride height
with the car at rest; validation checks that at rest the car sees exactly
the `[aero]` coefficients. The interpolation returns the table value
exactly at a grid point (`t == 0` takes the point, not the blend), so the
design ride height gives exactly 1.

Ride height is measured each step from the car's own state: the reference
point is a point of the body, `ride_height` above the ground with the car
at rest at its design ride height. The ground under it is sampled there
(one surface query per reference point, APE-211), and the height is taken
along that ground's normal. So it includes the tires' squash as well as the
suspension travel, and a crest between the axles brings the floor closer to
the ground than the axles' contact patches say (a dip, further). The
measure against the line through the front and rear contact-patch midpoints
is still reported (`AeroOutput::axle_line_height`) to compare.

**Plank.** An optional `[plank]` puts skid blocks under the floor. Each is
a stiff spring-damper against the ground under it (one surface query each),
pushing only, along the ground normal, with Coulomb sliding friction
smoothed below ~5 cm/s (`CREEP`), so a car resting on its plank creeps
rather than chatters. The skids' reported contact point is weighted by
friction power plus a small share of the push (`power + 1e-3 push + 1e-9`),
so a skid resting on the ground still says where it is, and one lifting out
of it pushes nothing.

**Plank wear** (APE-236) follows Archard's law: the volume lost is the wear
coefficient times the load times the distance slid, so each skid's face
recedes at

```text
  d(depth)/dt = k N v / A
```

(load `N`, sliding speed `v`, face area `A`, `k` in mm^3/(N m)). A worn
skid stands that much higher above the ground: it touches later, and the
floor runs that much lower before it does. What a skid has lost is measured
as real planks are after a session, against a rule-style limit when the car
file gives one.

## Consequences

- A car file without `[aero.map]` drives on the fixed coefficients.
- One extra surface query per reference point and per skid each step.
- Skids are kept in a fixed array of `PlankParams::MAX_SKIDS` (8) so the
  step allocates nothing.
