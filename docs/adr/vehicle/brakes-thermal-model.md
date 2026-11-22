# Brake torque comes from the hardware, and each corner's disc and pads are lumped nodes stepped exactly

- Status: accepted
- Code: `crates/vehicle/src/brakes.rs` (`BrakeParams`, `AxleBrakeParams::torque`, `AxleBrakeParams::step`, `relax`, `BACKING_PLATE_MU`, `BACKING_PLATE`, `FRICTION_MATERIAL_HEAT_SHARE`)
- Issues: APE-188, APE-222, APE-238, APE-87

## Context

Brake torque, bias and fade follow from the hardware and the pads'
temperature. The thermal model must agree between 360 Hz and 1 kHz and stay
stable at any step, including with radiation dominant in a long stop.

## Decision

**Torque.** The car file's `[brakes]` describes the hardware. The pedal
(`brake` 0..=1 of full travel) pushes a balance bar with
`pedal.force x pedal.ratio`; the bar puts `balance` of that on the front
master cylinder and the rest on the rear's, so each axle's line pressure is
its push-rod force over its master cylinder's bore area. Each opposed
caliper clamps both faces of its disc with that pressure on its pistons
(the bores of one side):

```text
  T = brake x 2 x p_line x A_pistons x mu(T_disc) x r_eff
```

with `r_eff` the pads' centre of pressure from the hub axis. The front share
(the bias) follows from the sizing and the bar; it moves with temperature
when the two axles' pads are at different points of their curves. The
torque is the brake's capacity: the wheel applies it as a Coulomb clamp
(`Wheel::integrate_spin`), so a locked wheel's brake slips no more and heats
no more (the tire takes the energy). The compact form (`max_torque`,
`front_bias`) has constant friction and no temperatures.

**Temperatures.** Two lumped nodes per corner, disc and pad, each advanced
by an exact exponential step towards the temperature its links and heat
would hold it at (Gauss-Seidel, disc then pad, as the tires'
`apex_tire::thermal`), so the update is stable at any step and agrees
between 360 Hz and 1 kHz:

```text
  C dT/dt = P + sum G_j (T_j - T)    (neighbours held over the step)
  T' = T_inf + (T - T_inf) exp(-sum G dt / C),  T_inf = (P + sum G_j T_j) / sum G

  friction power x (1 - pad share) --> [disc] --to_disc-- [pad] <-- friction power x pad share
                   convection(v), radiation(T), to_hub --> air      convection(v): pads, pistons, caliper
```

- Friction power: the torque the brake applies times the disc's slip
  against the pads, |omega|, over the step (exactly the kinetic energy the
  brake takes from the wheel).
- Convection: `a + b v^0.8` [W/K] (turbulent forced convection over the
  disc and through its vanes), `v` the corner's speed over the ground.
- Radiation: `eps sigma A (T^4 - T_air^4)`, as a conductance
  `eps sigma A (T^2 + T_air^2)(T + T_air)` taken at the start of the step
  (exact for the linearised step, so still unconditionally stable): what
  holds an iron disc below ~800 degC in a long stop.
- Hub: conduction through the bell and wheel studs into the hub, upright
  and wheel, taken at air temperature. The heat flow is reported
  (`BrakeOutput::hub_heat`).

Pad friction is a curve of `mu` against the disc's temperature (the rubbing
faces': the pads' bulk lags behind), linear between points, held beyond the
ends: low when cold, a working window, fade above it. The pads' own node
drives the caliper's and their wear.

**Pad wear** (APE-222). Each pad loses friction material in proportion to
the friction energy through its brake, at a rate that climbs with the pads'
temperature (the binder breaks down above the window:
`pad.wear_mm_per_mj_by_temperature_c`). A pad worn to its backing plate
grips as steel on iron, `BACKING_PLATE_MU` = 0.2 at most [est: dry steel on
cast iron, 0.2-0.3], phased in over its last half millimetre. The backing
plate and shim behind the friction material, `BACKING_PLATE` = 3 mm [est],
still insulate the pistons when the pads are worn through. As the friction
material goes, so does its share of the pads' heat capacity
(`FRICTION_MATERIAL_HEAT_SHARE` = 0.5 when new [est: 2 x 12 mm of ~2.5 g/cm^3
material at ~1 kJ/(kg K) against the steel backing plates and pistons],
APE-238): worn pads heat faster.

## Consequences

- Every thermal number in the car files is an estimate ([est]): disc masses
  from their dimensions, heat transfer from flat-plate correlations, the
  friction curves the shape published for club and endurance racing pads.
- The hub and wheel are not heated by the brake; brake heat into the rim
  (APE-87) was evaluated and dismissed at ~40 W.
- Fluid boil and the pedal's sensor: `brakes-fluid-boil.md`.
