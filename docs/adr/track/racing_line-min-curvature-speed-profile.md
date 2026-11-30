# The robot's line is a minimum-curvature line and its speeds a two-pass profile on per-axle friction ellipses

- Status: accepted
- Code: `crates/track/src/racing_line.rs` (`RacingLine::minimum_curvature`, `solve_min_curvature`, `RacingLine::speed_profile`, `GripLimits`, `GripLimits::lateral_of`, `Fade`, `AxleGrip`, `MIN_LOAD`)
- Issues: APE-215, APE-232, APE-442, APE-508, APE-523

## Context

The robot driver needs a line round any track and the speed it can carry
along it, from the car's grip, power and drag, on hills and banking.

## Decision

**Line.** One lateral offset per centreline station, chosen to minimise
the sum of squared second differences of the horizontal line points (the
discrete integral of curvature squared), every offset inside the band
`[-w, w]` (the station's half width less an inset):

```text
minimise sum_j |p[j-1] - 2 p[j] + p[j+1]|^2,  p[j] = centre[j] + off[j] left[j],  |off[j]| <= w[j]
```

A convex quadratic programme with box constraints, solved by projected
successive over-relaxation, coarse to fine (32, 16, 8, 4, 2 m grids, then
the stations), so the long wavelengths Gauss-Seidel is slow on are
settled on the coarse grids. Minimum curvature is not minimum time (it
ignores where the car is power-limited), but it is the usual first
approximation and robust; `minimum_time` (APE-232) refines it.

**Speed.** The highest speed each point allows on a friction ellipse
(lateral grip against the line's curvature), then a forward pass
(traction and engine power, less drag) and a backward pass (braking plus
drag), each limited by the lateral grip the curvature already uses.
Twice round the lap so the passes wrap. Where the drive cannot hold the
speed (a long fast corner whose grip leaves the driven axle too little for
drag and cornering drag, or a climb at the top speed), the forward pass
lets the car slow (APE-520); it used to hold the speed it had.

**Cornering drag** (APE-460, APE-520). A cornering tire's force leans back
by its slip angle, and a bias-ply tire's rolling loss grows with the force
it carries (`hysteresis_force_share`), so where the power limits it the
forward pass takes

```text
a_y * (slip(share) + rolling_0 + rolling_2 v^2)
```

off the drive (`GripLimits::cornering_drag`, `Scrub`): `slip` is the axles'
slip angle (weighted by their weight share) at the share of the lateral
grip the corner uses, a curve of `SCRUB_POINTS` (0, 0.1 .. 1) the plan's
car measured; the rolling terms are the tires' speed-dependent rolling
resistance times their hysteresis share. Where grip limits it, the
friction circle already holds that force.

**Hills and banking.** Grade takes `g sin(grade)` off the forward pass
(uphill) and adds it to braking. The tires are pressed down by
`g cos(grade) + v^2 k_v` (k_v > 0 in a dip, < 0 over a crest), so every
grip limit scales with that load over `g`; the load never drops below
`MIN_LOAD` = 5 %. A corner banked into it by `b` (APE-508) presses the
tires down by `g cos(b) + v^2 k sin(b)` too, and asks of them only the
in-plane part of the turn, `v^2 k cos(b) - g sin(b)` (banking away: `b`
< 0), so with friction `mu` a bank holds
`v^2 k = g (sin b + mu cos b) / (cos b - mu sin b)`: on Zandvoort's 18 deg
banking at 1.5 g, 3.56 g where the earlier `mu + sin b` said 1.81 (the
car's physics already loaded its tires so; the plan left the F4 ~2.4 s
and the FF1600 ~2.7 s a lap at Zandvoort). Over a short crest the body's momentum
lifts it off its springs, so the tires unload `crest` times more than the
quasi-static `v^2 k_v` says.

**Axles** (APE-215). Each axle carries its share of the weight (pressed
down or lifted by the hills) plus its own downforce, which grows with
speed as the car squats (`downforce v^2 (1 + growth v^2)`). An axle's
grip is its load times the tires' friction at that load:

```text
friction(load) = 1 + sensitivity (load - 1)   (times static; sensitivity < 0 for real tires)
```

so doubling the load less than doubles the grip. Cornering takes each
axle's share of the lateral force (the weight's), so the axle with the
least grip for its share sets the limit. Accelerating moves
`transfer a / g` of the weight from the front axle to the rear, braking
the other way; each axle's ellipse takes its lateral share first, and
what is left drives (the driven axles) or brakes, and neither may leave
an axle without the grip for its lateral share.

**Fade** (APE-523). The lateral grip can fall with speed by a factor
the caller measures (`Fade`, at 20, 30 .. 60 m/s, linear between and
held beyond): the cornering limit, the ellipses' lateral share and the
cornering drag all take `lateral * fade(v)`. Braking and traction keep
their own grip; on a straight the fade does nothing.

**Brake balance** (APE-442). With `brake_front` set, the front axle's
share of the braking force is fixed by the brakes' balance; an axle
whose ellipse has little left after its lateral share (the rear,
unloaded by braking, into a corner) limits the braking. None: the axles
share it as their grip allows, an ideal balance no car's brakes give.

## Consequences

The profile is a prediction the robot plans with, not the car's physics;
its grip parameters are set by the caller (`drive`).
