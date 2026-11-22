# Boiling brake fluid is a compressible vapour volume the master cylinder must sweep first

- Status: accepted
- Code: `crates/vehicle/src/brakes.rs` (`FluidParams`, `AxleBrakeParams::boil`, `BrakeParams::hydraulics`, `PedalSensor`, `WET_WATER_PERCENT`, `BOIL_TAU`, `CONDENSE_TAU`, `VAPOUR_LATENT_HEAT`, `WATER_PERCENT_PER_YEAR`)
- Issues: APE-222, APE-238

## Context

Hot calipers boil their fluid: the pedal goes long and, past the master
cylinder's stroke, the pressure goes no higher. A load-cell pedal and a
travel pedal show that differently.

## Decision

A third node per corner, the caliper body with the fluid behind its
pistons, takes heat from the pads through the pistons and backing plates
(`caliper.to_pad`, more as the pads wear thin: less friction material
insulates them) and loses it to the air (`a + b v^0.8`).

Above the fluid's boiling point it boils: vapour builds in the caliper, a
volume that grows with how far past boiling the fluid is
(`vapour_cm3_per_kelvin`, up to the caliper's `fluid_cm3`), and condenses
again as it cools. The vapour follows the fluid's temperature closely as it
boils (`BOIL_TAU` = 0.5 s [est]) and goes back to liquid slowly once the
caliper has cooled (`CONDENSE_TAU`). The vapour is compressible, so the
master cylinder must sweep it away before the line pressure rises:

```text
  travel = (brake x full_pedal_cm3 + vapour) / swept      (at most 1)
  brake <= (swept - vapour) / full_pedal_cm3               (what reaches the pads)
```

with `swept` the master cylinder's bore times its stroke and
`full_pedal_cm3` the fluid a sound circuit takes at full pedal (hoses
swelling, seals, pads and calipers giving), both per axle; the vapour is
both of that axle's calipers'.

Boiling takes its latent heat from the caliper and condensing gives it back
(APE-238): `VAPOUR_LATENT_HEAT` = 1.1e6 J/m^3 [est], the vapour at about
atmospheric pressure (the line between stops): a glycol-ether fluid's
vapour (M ~0.16 kg/mol, ~3 kg/m^3 at 1 bar and 550 K) at ~370 kJ/kg, or the
water in a wet fluid (~0.45 kg/m^3 at 490 K) at 2.26 MJ/kg: both ~1 J/cm^3.
It changes the caliper by hundredths of a kelvin.

**Boiling point.** `[brakes.fluid]` gives the dry and wet equilibrium reflux
boiling points. Wet is at `WET_WATER_PERCENT` = 3.7 % water by volume, the
FMVSS 116 humidification test's. The boiling point falls linearly from dry
to wet over 0..=3.7 % water [est] and is held there. The fluid's age sets
the water: `WATER_PERCENT_PER_YEAR` = 2 % [est: DOT 4 in a sealed system,
~2 % a year: wet in under two years].

**The pedal's sensor** (APE-238). `brake` is what the driver's pedal
measures:

- Force (a load-cell pedal, and the robots; the default): `brake` is the
  push, so the pressure follows it until the stroke is used up. The long
  pedal shows only as `BrakeOutput::pedal_travel` and, on the floor, as the
  capped pressure: a rig pedal whose own travel is set by its elastomer
  cannot move further.
- Travel: `brake` is the pedal's position, the rig pedal's stop `reserve`
  (default 0.25) past a sound circuit's full pedal:

  ```text
  displaced = min(brake x (1 + reserve) x full_pedal_cm3, swept)
  brake    -> clamp((displaced - vapour) / full_pedal_cm3, 0, 1)
  travel    = displaced / swept
  ```

  A sound circuit gives full pressure at `brake = 1 / (1 + reserve)`; with
  vapour the brakes bite later in the pedal and less at its stop.

## Consequences

- Fluid boil needs each axle's `caliper`, `master_cylinder_stroke_mm` and
  `full_pedal_cm3`; without them the pedal passes through unchanged.
