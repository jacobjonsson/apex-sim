# Tire temperature is three lumped nodes stepped exactly, scaling grip through lambda_mu

- Status: accepted
- Code: `crates/tire/src/thermal.rs` (`Thermal`, `Thermal::step`, `relax`, `Thermal::steady_state`, `Thermal::grip`, `Thermal::pressure_grip_of`, `HeatInput`)
- Issues: APE-87, APE-168, APE-208, APE-369, APE-383

## Context

Grip and pressure depend on how hot the tire is, at 360 Hz to 1 kHz with
no thermal measurement of an FF1600 tire (Avon ACB10) available.

## Decision

Three thermal nodes per tire:

```text
  slip power x share --> [surface] --G_sc--> [carcass] --G_cg--> [gas] --G_gr--> rim (= air)
                           |    |              |    ^
             convection(v) |    | road (Fz)    |    +-- rolling loss Crr Fz |v|
                           v    v              v convection(v), sidewalls
                          air  road           air
```

- Surface: the outer skin of the tread (~0.5 mm), heated by a share of
  the patch's friction power (`|Fx Vsx| + |Fy Vsy|`; the rest heats the
  road), cooled by the air (`a + b v^0.8`, flat-plate correlations), by
  the road it touches and into the carcass. It sets the grip. Road
  conductance scales with the square root of load (the contact length),
  or with the brush's adhering share of the patch when it knows it, and is
  zero off the ground.
- Carcass: the rest of the tread and the plies, heated by rolling
  hysteresis (`Structure::hysteresis_load`, APE-383) and from the surface;
  slow (minutes).
- Gas: the inflation air at constant volume, so p = p_set (T_gas / T_set).
- The rim is taken at air temperature: brake heat into the rim was
  evaluated in APE-87 and dismissed (~40 W).

Each node is advanced by an exact exponential step towards the
temperature its neighbours and sources would hold it at, Gauss-Seidel over
the three:

```text
  C dT/dt = P + sum G_j (T_j - T)  ->  relaxes to (P + sum G_j T_j) / sum G_j
                                       with time constant C / sum G
```

so the update is stable at any step and agrees between 360 Hz and 1 kHz.

Decomposition (APE-369): above `decomposition_temperature_c` the surface
rubber decomposes; the pyrolysis (endothermic, ~0.4 MJ per kg lost) and
the hot vapour carry the surplus heat away. Its rate grows as an Arrhenius
law, doubling every ~10 K, so within a few kelvin of the onset it carries
whatever the slip puts in. It is modelled as a stiff one-sided link to the
onset temperature, `decomposition_conductance`, only while the surface is
above it; a step that starts or ends above the onset is taken again with
the sink. A burnout's ~40 kW smokes a few kelvin over the onset instead of
settling near 1000 degC; nothing at racing temperatures reaches it.

Grip: MF lambda_mu (peak force, not stiffness) as a function of surface
temperature, an optimum window falling off quadratically on either side
(`window_grip_loss` at `cold_window` below / `hot_window` above, never
more than `max_grip_loss`), times a small loss for running off the optimum
hot pressure (quadratic, `pressure_grip_loss` at 20 % off). A brush tire
with a rubber friction law (APE-168) takes its temperature dependence from
the law and uses only the pressure factor; the window stays as the
regression target the law is compared with. Its slip heat is the slip
power, as the MF's (APE-208). West & Limebeer (2022) put 0.49 - 0.68 of
the slip power into a 0.5 mm surface skin; here `slip_heat_share` x
(1 - `slip_heat_to_carcass`) = 0.8 x 0.7 = 0.56.

## Consequences

Every number is an estimate [est]: rubber heat capacity and conductivity
from handbook values, convection from flat-plate correlations, the window
and its losses chosen to be conservative. The effect on lap time is kept
to a few per cent until a thermal measurement exists.
