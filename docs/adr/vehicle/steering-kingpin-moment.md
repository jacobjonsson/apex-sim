# The moment about the steering axis is exact statics at the wheel's lowest point, which moves as the wheel turns

- Status: accepted
- Code: `crates/vehicle/src/steering.rs` (`KingpinGeometry`, `KingpinGeometry::moved`, `KingpinAxis::steer`, `KingpinAxis::moment`, `KingpinAxis::moment_of`, `KingpinAxis::patch_velocity`, `SteeredWheel::on_ground`)
- Issues: APE-72, APE-227

## Context

Textbooks list the steering-geometry effects one by one (Gillespie, ch. 8):
Fy x trail, Fx x scrub (torque steer, split-mu braking), and the
vertical-load moments from KPI and caster "jacking". Summing them
separately misses how they interact, and none of them says where the
contact patch goes when the wheel turns.

## Decision

**Geometry.** Each front upright turns about a steering axis through the
ball joints. At design ride height, in the body frame (ISO) with the
origin at the contact patch: caster `nu` tilts the axis rearward at the
top, KPI `lambda` inboard at the top, mechanical trail `t` puts its ground
point ahead of the patch, scrub radius `s` inboard (positive scrub). Trail
and scrub are given at the ground rather than derived from caster and KPI,
because the spindle and caster offsets decouple them.

**One formula.** Steering turns the wheel (a disc of loaded radius `R`) by
`delta` about the axis. The ground holds the wheel at its lowest point C.
The moment about the axis is exact statics:

```text
M = e . ((C - P) x F) + (e . n) Mz        F = Fx hx + Fy hy + Fz n
```

with `e` the axis direction, `P` its ground point, `n` the ground normal
and `hx`, `hy` the wheel's heading in the ground plane, all in the body
frame: with the body pitched or rolled the ground is not level in it
(APE-227). That one formula holds every textbook effect. By virtual work
the vertical part equals `Fz dC_z/d(delta)`, which the tests check.

**The patch moves, the car rises (APE-72).** C swings with the wheel about
the axis: the hub sits a spindle's length from the axis (at hub height,
scrub + R tan KPI inboard and R tan caster - trail ahead), so at the
FF1600's 25 deg lock the patch moves 22-31 mm fore-aft and up to 17 mm
sideways. KPI drops both wheels whichever way you steer (0.9 mm each at
lock); caster swings the hub down on the inside wheel and up on the
outside (at lock the inner drops 3.2 mm, the outer rises 1.7 mm: the car
leans out, loading the inside front and outside rear, the diagonal that
lifts a high-caster car's inside rear wheel). The car uses C, exactly as
`KingpinAxis::steer` gives it at any angle, as the corner's contact point:
the tire is squeezed by the drop, so the body really rises, and the tire
force acts where the patch is. C is the disc's lowest point towards the
ground's normal, not along the body's z (`SteeredWheel::on_ground`): there
a ground force along the normal passes through the spin axis, so it does
no work on the wheel's spin and its moment about the axis is exactly the
work of lifting the car through C.

That lift and the vertical moment are the same thing seen from the two
ends. Turning the wheel against it puts that work into the car's height
(and the springs' and tires' squeeze); letting go gives it back. Nothing is
added on top: the moment is still the one formula, with the loads the lift
itself sets (the diagonal from caster loads the wheel that lifts, so at
rest caster centres the wheel too).

**Patch velocity.** The upright moving about the axis also moves the
patch's material: at `delta'` it slides over the road at
`delta' e x (C - P)`, which the tire takes as slip velocity (at rest the
patch is dragged across the road as well as twisted). This differs from
C's own motion only along the wheel's heading (C rolls round the tire);
they share the vertical part. The suspension's generalised force uses the
same motion.

**Camber and travel.** Turning about a tilted axis cambers the wheel: with
positive caster both front wheels lean into the turn; the car uses that
camber. The axis is fixed in the upright, so at each travel
`KingpinGeometry::moved` carries it with the upright (camber change about
x, the side-view pitch about y, the contact patch's displacement) and
measures caster, KPI, trail and scrub again at the ground under the wheel.

## Consequences

Steering at rest lifts and rolls the car, and the rim feels the work of
that lift as self-centring. Every geometry effect follows from the
hardpoints and the tire's forces; none is tuned on its own.
