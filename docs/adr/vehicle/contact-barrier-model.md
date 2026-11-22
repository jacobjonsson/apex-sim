# A car meets barriers as capsules against wall slabs with hysteretic penalty contact

- Status: accepted
- Code: `crates/vehicle/src/contact.rs` (`ContactShape::new`, `ContactParams`, `Wall`, `WallMap`, `nearest_on_wall`, `wall_forces`, `damping_in`, `loading`, `keep_deepest`, `WHEEL_TRAVEL`)
- Issues: APE-29, APE-178, APE-179, APE-181, APE-191, APE-318, APE-386, APE-398

## Context

The car must hit concrete, guard rails, tyre walls and fences, stop or
glance off, and never end up hooked in or through a barrier. The sim is
practice only, one car on the track (APE-386), so contact is car against
barriers alone.

## Decision

**Shape.** Each car is a handful of capsules (a segment swept by a sphere)
in its body frame, from the CG: the four wheels, each four capsules through
the hub in the wheel's plane, 45 degrees apart, as long as the tire is tall
and as wide as its tread (in plan the tire's stadium, from the side its
disc to within ~10 % of its radius; APE-181: a single capsule along the
ground left the tire's top and bottom thirds untouchable). Of a wheel's
touches on one wall only the deepest counts, so a disc pushes as one. Each
wheel's suspension at hub height, out from the body; the nose in two pieces
tapering forward; the tub and engine down the middle; the two sidepods.
Sizes come from the car's geometry and tires; the bodywork's from the
FF1600's (the drive tool's `car_model.rs` draws it to the same numbers).

**Forces.** Penalty contact: where a capsule overlaps a wall by `depth`
along the normal `n`, it gets a spring-damper force along `n` (never
pulling) plus friction against the sliding velocity at the contact point
(Coulomb, smoothed below `ContactParams::slip_speed`), at the contact
point, applied over the car's next step. The spring is hysteretic: full
stiffness while the overlap grows, the wall's `unload` of it while it
shrinks, blended over +-5 cm/s of closing speed so a steady push does not
chatter. The damper comes in over the first 2 cm of overlap (as Hunt and
Crossley's does), so a fast hit does not start with a jump in force. One
capsule's force is capped (`max_force`).

The wall's `unload` (APE-191): against concrete it is all the car's crush,
which stays crushed; a rail flexes, tyres and a fence give, and they spring
back, so a car is not held in them. The wall's numbers are its own and the
bodywork's crush together.

**Wheels are not bodywork** (APE-179). A wheel is its own spring, tyre and
suspension in series with what it meets (`wheel_stiffness`, default
2 MN/m), and gives back much more of what it took (`wheel_unload`, 40 %).
Past `WHEEL_TRAVEL` = 5 cm (APE-181) its rim and wishbones meet what it
hit: it is as hard as bodywork and crumples like it. A wheel's surface
turns: friction works against the sliding of the tread or sidewall, not the
hub. That surface velocity is tangent to the real tire, so it only enters
the sliding, never the closing speed (the capsule's normal is not the
tire's). The friction's torque on the wheel's spin is left out: a touch is
short and the tire's own grip dominates it.

**Barriers.** A barrier is a run of `Wall`s: vertical slabs standing on the
ground along a segment, so thick and so tall, each as hard and as damped as
what it is made of (APE-29). A capsule meets a wall where, seen from above,
it comes within its radius and the slab's half thickness of the segment and
its height range reaches the slab's: the push is horizontal, away from the
wall, with friction along it.

A wall pushes out to the side the car's CG is on (APE-178). Beside the wall
the distance is signed, positive on the CG's side of the wall's line, and
the normal is the line's towards the CG; so a capsule pushed past the
centre line in a hard hit is pushed back out the way it came, harder the
further it went, never on through. Beyond the wall's ends the distance is
to the end and the normal points away from it (round end caps, so a
polyline's joints are smooth).

**Broad phase** (APE-398). `WallMap` is a dense grid over the walls'
extent (8 m cells), each cell's wall ids ascending in one flat run, as the
track's triangle grid; no hashing in a step. Only a wall whose centre line
comes within the car's reach and its half thickness of the CG can touch it:
every point `x` of a capsule's axis is within the reach less the capsule's
radius `r` of the CG, and `nearest_on_wall` finds a touch only where `x` is
within `r` and the half thickness of the line, or beside the wall on the
far side of its line from the CG, where the line is no further from the CG
than `x` is. `near` returns ids in index order, the same set and order
wherever it is asked. Walls are picked by index, so a step need not collect
references (APE-318). Walls do not move, so a car against them needs
nothing from any other thread.

## Consequences

- In hard hits at 25 and 40 m/s into rails and fences the car ends on its
  own side, at most a wheel squashed against the barrier (under 10 cm).
- The bodywork capsules are the FF1600's; another body shape needs its own.
