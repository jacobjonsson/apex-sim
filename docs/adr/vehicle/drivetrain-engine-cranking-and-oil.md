# A dead engine feels passive cylinder gas forces, and catches by its mean cranking speed over a firing interval

- Status: accepted
- Code: `crates/vehicle/src/drivetrain.rs` (`Charge`, `CompressionParams`, `OilParams`, `StarterParams::fire_rpm`, `POLYTROPIC`, `LEAK_TIME`, `Drivetrain::step` engine state and idle governor)
- Issues: APE-244, APE-259, APE-273

## Context

Cranking, stalling, cold starts and an engine stopped in gear depend on the
cylinders' compression and on the oil's viscosity. The gas forces of a dead
crank must never put energy in, or a nudged crank swings itself up.

## Decision

**Stall and starting.** An engine dragged below ~30 % of idle dies and
stays dead (no fuel, no idle governor). The starter is a DC motor whose
torque falls linearly to zero at its free speed (an overrunning clutch
above that). A dead engine also bump-starts if the wheels drag it back
above half idle. Without fuel it dies at once and nothing brings it back.

**Compression** (`[engine.compression]`). Each cylinder of a four-stroke,
firing evenly every `720 / n` degrees, compresses its charge polytropically
from bottom dead centre (`POLYTROPIC` = 1.3: below air's 1.4 for the heat
it loses to the cold walls at cranking speed) and gets back all but `loss`
of that pressure on the way down. The step applies the gas torque averaged
over the angle the crank sweeps (gas work over the sweep divided by it), so
the work is right at any step size. Each closed cylinder carries its charge
(APE-273): its gauge pressure at volume `v` is

```text
  p = p0 (a (bdc / v)^n - b)
```

with `a` and `b` constant along a stroke, so the gas force is conservative
there. The air drawn in at bottom dead centre is `a = b = 1`; past the
compression's top dead centre both scale by `1 - loss` (heat to the cold
walls, blow-by); the leak past the rings and valves relaxes `a` towards
`b (v / bdc)^n`, the air's pressure at the piston's volume, as
`exp(-t / LEAK_TIME)`, `LEAK_TIME` = 0.5 s [est]. Each of these only takes
energy out of the gas (as the opening valves do at bottom dead centre), so
a dead crank's gas forces are passive: nudged at rest it stays put. An
engine stopped in gear holds its compression against the gearbox for about
a second (an engine turned slowly by hand bleeds its compression off in
about that); at cranking speed (a compression stroke in ~0.1 s) it loses
~15 %.

**Catching** (APE-259). A cranked engine catches as a cylinder reaches top
dead centre if the crank turned at `starter.fire_rpm` or more on average
over the firing interval before it, the stroke that drew in and compressed
its charge, not at the slowest point of the swing at top dead centre. A
petrol engine needs ~70-120 rpm (MAHLE, "Starters & Alternators: Design and
Function", RE 1 326), ~100 rpm as the usual rule. The first compression
from rest is slow over its interval and does not fire. A starter well under
the compression's peak (50 N m on the FF1600's ~90) is thrown back by each
compression and gets over only as it leaks, a mean of ~40 rpm: it never
catches.

**Oil temperature** (APE-244, `[engine.oil]`). Oil and coolant are one
lumped temperature, warm at the thermostat (90 degC) unless set cold. The
friction (measured warm) scales with the oil's viscosity,
`(nu(T) / nu(warm))^friction_exponent`:

- Viscosity: Vogel, `nu = a exp(b / (T + c))`, `c` 95 K above -273.15 degC
  (typical of mineral and semi-synthetic oils), through the datasheet
  values at 40 and 100 degC (default 95 / 14 mm^2/s, a typical 10W-40)
  [est].
- `friction_exponent` = 0.25: about twice the warm friction at 20 degC, as
  Sandoval and Heywood's model predicts for a cold engine
  (SAE 2003-01-0725), five times at -20 degC [est].
- `heat_capacity` = 60 kJ/K: ~4 l of oil, ~5 l of coolant, ~60 kg of iron
  [est].
- `heat_share` = 1: the coolant and oil take about as much heat as the
  indicated work at part load [est]. The engine warms on that, or on its
  friction's work when the wheels drive it.
- `cooling` = 8 W/K: a stopped engine's ~2 h time constant, ~50 degC two
  hours after a hot stop in 20 degC air [est]. Still air: the car's speed
  does not change it. A running engine makes more heat than it loses (the
  FF1600 idling: ~1.3 kW against ~0.6 kW), so it stays exactly warm.
- `fast_idle` = 0.005: the idle target rises by this share of `idle_rpm`
  per kelvin below warm, up to +60 % (+35 % at 20 degC, +50 % at -10 degC;
  road ECUs fast-idle a cold engine at ~1200-1500 rpm against ~800 warm)
  [est].

The idle governor is proportional, ~25 rpm droop, ~30 ms time constant.
Cold, the ECU fast-idles and lets the idle air valve open wider (same gain,
up to the thicker oil's friction times the warm limit), both exactly as
warm at the thermostat.

## Consequences

- The FF1600 starts down to -20 degC (mean 108 rpm cranking there) and not
  at -30 (39 rpm), as passenger cars' published limits of about -18 to
  -25 degC.
- The gas forces assume an infinitely long connecting rod and valves closed
  from bottom dead centre to bottom dead centre.
