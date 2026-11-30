# Surface grip is a dry value per material scaled towards a wet ratio by a quadratic wetness blend

- Status: accepted
- Code: `crates/track/src/lib.rs` (`Material::properties`, `Material::wet_ratio`, `wet_blend`, `material_table`, `DEFAULT_LINE_GRIP`, `LINE_WET_RATIO`), `crates/core/src/surface.rs` (`SurfaceProperties::wet_grip`), `crates/tire/src/tire.rs` (`Wet`), `crates/vehicle/src/wheel.rs` (`WheelState::contact`)
- Issues: APE-504

## Context

Each material needs a grip and rolling resistance, dry and wet, for a
racing tire on a circuit. There is no data for this tire on these
surfaces; the values are estimates from road and skid-test data.

## Decision

**Painted lines** [est]. Dry grip 0.9 of the asphalt: thermoplastic road
markings test ~10 % below the asphalt around them in pendulum (SRT/BPN)
skid tests; a racing tire's adhesion on the smooth paint is assumed to
suffer as much. Wet they keep 0.58 of it: wet markings test ~45-50 BPN
against ~60-65 for wet asphalt, so a wet line (0.9 x 0.58 = 0.52) is
~75 % of wet asphalt (0.70).

**Wet ratios** (fully wet grip over dry) [est, no data for this tire]:

```text
asphalt, paved run-off  0.70   treaded tire (the FF1600's Avon ACB10 races
                               in both) on a wet, not flooded track; road
                               tires keep about 0.6-0.75 of dry friction
lines                   0.58   (above)
kerbs                   0.85 -> 0.50
grass                   0.55 -> 0.30  (close to ice)
gravel                  0.45 -> 0.40  (drains; its stones roll wet or dry)
```

**Wetness blend** [est]:

```text
wet_blend(w) = 1 - (1 - w)^2
grip = dry * (1 - wet_blend(w) * (1 - wet_ratio))
```

The first film of water does most of the harm (it lubricates the
micro-texture the rubber keys into); deeper water adds less: a damp track
(w = 0.5) has gone 75 % of the way to fully wet. Standing water and
aquaplaning are not modelled. Rolling resistance does not change with
water.

**The tire's share of the wet loss** (APE-504) [est]. The wet ratios
above are for one reference tire, the FF1600's treaded cross-ply. A
slick has no tread to clear the water film and loses much more; a full
wet tire loses less. Each tire file carries `[wet] loss_scale` (1.0 by
default, the reference) and keeps

```text
tire grip = dry * wet_grip ^ loss_scale
wet_grip  = 1 - wet_blend(w) * (1 - wet_ratio)   (the reference tire's share)
```

The surface hands the tire `grip` (the reference tire's, `dry *
wet_grip`, as before) and `wet_grip` (1 in the dry) in its
`SurfaceProperties`, and the wheel takes
`grip * wet_grip ^ (loss_scale - 1)`. The scale works on the log of the grip kept, not on the loss
itself: `dry * (1 - s * loss)` goes below zero on wet grass (0.30 / 0.55
kept) for any s over 2.2, while the power law keeps every surface's grip
positive and ordered as the reference tire's, and leaves the dry
untouched for any scale. A slick at 2.5-3 keeps 0.41-0.34 of its dry
grip on fully wet asphalt (rain-tire testing puts slicks on a wet,
not flooded track at roughly a third to a half of dry, est), wet lines
0.26-0.20, wet grass 0.22-0.17; gravel, which drains, barely moves
(0.75-0.70 of its dry 0.45). At 1.0 the factor is `x ^ 0 = 1` exactly,
so the reference tire's numbers are the same bits as before (the FF1600
envelope). The power is one `libm` pow per wheel per step
(`apex_core::fmath`).

**Gravel** [est]: loose rounded stones (5-16 mm) deep enough to sink
into. They roll under the tread (grip 0.45, less than grass), and the
tire ploughs and sinks, which is what stops a car. Car tires on loose
sand and gravel see rolling-resistance coefficients of about 0.1-0.3
(Wong, Theory of Ground Vehicles); a trap is built to be the deep end,
0.25, so a car rolling in loses ~2.5 m/s^2 before its brakes. A
rear-drive car still drives out, just: ~0.6 of its weight on the driven
wheels x ~1.3 tire mu x 0.45 grip against 0.25 of all of it.

## Consequences

All of these are estimates; better data for wet grip or gravel would
replace them. Standing water would need a model of its own.
