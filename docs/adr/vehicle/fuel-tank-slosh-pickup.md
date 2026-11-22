# The fuel is a box tank whose free surface sloshes as a damped first mode, with a pickup that can run dry

- Status: accepted
- Code: `crates/vehicle/src/fuel.rs` (`TankParams`, `TankParams::slosh_omega`, `TankParams::starvation_g`, `Section`, `FuelInTank::slosh`, `FuelInTank::centre`, `FuelInTank::feed`)
- Issues: APE-189, APE-220

## Context

The fuel's level, its sloshing and a pickup that sucks air when the fuel
piles away from it change the car's mass distribution and can starve the
engine.

## Decision

**The tank.** `[fuel.tank]` makes the tank a box `length` (fore-aft) by
`width` by `depth` with its floor level in the chassis. The fuel fills it
to the level `h = volume / (length width)`, so its centre of mass sits
`h / 2` above the floor and drops as the tank empties. The floor is placed
so a full tank's centre of mass is `[fuel] height` (what APE-189 measured
the car with).

**Slosh.** The free surface is a plane with a slope along each axis of the
tank, `s = (s_x, s_y)` (rise per metre, positive: higher towards the front
/ left). Under a steady specific force `f` (what an accelerometer reads,
body frame) the surface lies normal to it. Each slope follows its steady
value as a damped oscillator at the tank's first sloshing mode (a
rectangular tank of length `L` filled to `h`, linear wave theory):

```text
s_steady = -(f_x, f_y) / f_z
omega^2  = (pi g / L) tanh(pi h / L)
s''      = -omega^2 (s - s_steady) - 2 zeta omega s'
```

with `zeta` the baffles' and foam's damping (`slosh_damping`). The
frequency falls as the tank empties (shallow-water waves are slow): a
0.55 m wide tank sloshes sideways at ~1.1 Hz full and ~0.4 Hz with 2 cm
left. The apparent gravity `f_z` is held at no less than 0.25 g, so it
does not vanish over a crest (the fuel lifting off the floor is not
modelled).

**Centre of mass.** Along each axis the fuel's section is the rectangle `L`
by `depth` below the line `z = c + s x`, clipped by the floor and the
ceiling, `c` set so it holds the fuel (`h L`); its area, moment and height
come in closed form from the integrals of the clipped line (solved for `c`
by a safeguarded Newton iteration). While the surface spans the floor and
stays under the ceiling the centroid moves `L^2 s / (12 h)` along and
`L^2 s^2 / (24 h)` up; steeper, the fuel is a wedge against the low wall,
then (with enough of it) climbs that wall to the ceiling, and the floor at
the other side runs dry. The two axes are taken one at a time and added
(exact while the surface spans the floor both ways). A brim-full tank
cannot slosh.

The car moves the sloshing fuel's mass with it (`Car` integrates about the
moving CG and lets the chassis recoil against the fuel, so the CG keeps its
momentum while the fuel swings); the liquid's own moments of inertia are
left out.

**Pickup and starvation.** The pickup sits at a point on the tank floor
(`pickup_back`, `pickup_left` from the floor's centre) and draws while the
fuel over it is deeper than `pickup_height`. A collector (`collector_l`: a
swirl pot, surge tank or a carburettor's float bowl and the line to it)
feeds the engine while the pickup sucks air, and refills at
`refill_l_per_s` once it is covered again. With the pickup uncovered and
the collector empty the engine starves: its combustion stops until fuel is
back, when it fires again if it is still turning fast enough (a bump start
in gear, or auto-start's cranking with the clutch free).

## Consequences

The slosh is followed only to a slope of 10 (`MAX_SLOPE`, a 10 g corner).
Below a slope of 1e-6 the surface counts as flat, where the closed forms
cancel. Fuel lifting off the floor over a crest and the liquid's own
inertia are outside the model.
