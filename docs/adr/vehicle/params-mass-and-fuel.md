# The weighed car's CG is the fixed reference point, the fuel a point mass on it, burned on a Willans line

- Status: accepted
- Code: `crates/vehicle/src/params.rs` (`MassParams`, `FuelParams`, `MassProperties`, `CarDefinition::mass_properties_at`, `CarDefinition::indicated_sfc`, `CarDefinition::fuel_position`)
- Issues: APE-189, APE-220

## Context

The fuel aboard changes the car's mass, CG and inertia as it burns and
moves. The car needs one fixed point in the chassis to integrate about, and
a fuel burn that behaves sensibly at part load, idle and on the overrun.

## Decision

**Reference point.** `[mass]` is the car as weighed: with its driver (if it
has one) and, when the file has a `[fuel]` tank, with that tank empty. Its
CG is the car's reference point (`Car::position`, the body frame's origin),
fixed in the chassis, so the fuel aboard moves the real CG away from it.
Without a `[fuel]` table the car weighs this always.

**Fuel as a point mass.** The fuel aboard is a point mass at the tank's
centre of mass, sprung, moving with the chassis (with a `[fuel.tank]` box
it sinks as the tank empties and sloshes, APE-220), its own moments about
that point left out (a few kg m^2 of liquid in a baffled bag). With `fuel`
kg at `r` from the reference point:

```text
CG moves fuel / (m + fuel) of the way to r
each moment grows by the reduced mass m fuel / (m + fuel)
  times its squared distance from that axis (parallel axes for both bodies)
```

The fuel adds no product of inertia: the axes stay the body's. With no fuel
(or no tank) the result is exactly the `[mass]` values.

**Burn.** Fuel burns in proportion to the work the combustion does on the
pistons: the brake work plus the engine's friction and pumping
(`[engine] friction`). One value of indicated specific fuel consumption
serves every speed and load (the Willans line). It comes from the tank's
BSFC at full throttle at peak power, what an engine dyno sheet quotes,
where the indicated torque is the curve's plus the friction:

```text
isfc = bsfc T / (T + friction)        [g/kWh -> kg/J: / 3.6e9]
```

So at part load and idle the engine burns more per unit of brake work, and
nothing on the overrun (fuel cut).

## Consequences

The car file's CG and inertias are the empty car's; a full tank's CG is
`[fuel] height` and its position comes from the file. The liquid's own
inertia is outside the model.
