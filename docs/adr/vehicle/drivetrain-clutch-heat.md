# The clutch is one lumped thermal mass heated by its slip power, and its torque capacity scales with the lining's friction at that temperature

- Status: accepted
- Code: `crates/vehicle/src/drivetrain.rs` (`ClutchParams::fade`, `ClutchThermalParams`, `Drivetrain::step`, `Drivetrain::clutch_temperature`), `crates/vehicle/src/brakes.rs` (`relax`, `by_temperature`)
- Issues: APE-464

## Context

A slipped clutch turns its torque times the slip speed into heat. Before
APE-464 that heat went nowhere: a clutch held its full capacity however
long it was ridden or however many clutch-dump launches were made in a
row. A real dry clutch heats on every slipped launch, and an organic lining
loses friction once hot, so it slips sooner.

## Decision

**Heat.** Each step the clutch makes

```text
  P = |T_clutch x (w_slip,start + w_slip,end) / 2|
```

with the slip speed engine minus input shaft, averaged over the step. It
goes into one lumped node (pressure plate, flywheel face, disc) of heat
capacity `C`, which cools to the ambient air through

```text
  h = cooling[0] + cooling[1] x |w_engine|^0.8
```

(the flywheel stirs the bellhousing air, as the brakes' convection grows
with road speed). The node is stepped by the brakes' exact exponential
`relax`, so it agrees between 360 Hz and 1 kHz and holds at any step.

**Fade.** The torque capacity is `max_torque x mu(T) / max(mu) x
engagement x ramp`, with `mu_by_temperature_c` the lining's friction
against temperature interpolated as the brake pads' is. `max_torque` stays
the capacity on the curve's flat top, so a clutch that never leaves it
drives exactly as before. The temperature at the start of the step sets the
step's capacity.

**FF1600 numbers** (`data/cars/ff1600_placeholder.toml`, all `est`):
1600 J/K, cooling 2 W/K + 0.075 W/K per (rad/s)^0.8 (~15 W/K at 6000 rpm,
~5 W/K at idle), an organic lining flat at 0.35 to 250 degC, 0.27 at
350 degC, 0.16 at 450 degC. A launch on the pedal heats it 21-25 K; five
in a row take it from 20 to 133 degC (the unit tests). The robot's laps
never leave the flat top, so lap and launch numbers do not move.

**State.** The temperature is drivetrain state; a car reset or placed
keeps it (as the oil's), a new car starts at the air. Without
`[clutch.thermal]` the clutch is the fixed-capacity one, and the state
digest leaves the field out (vehicle/car-state-digest.md).

## Consequences

- No lining wear yet: the thickness does not change and the clamp load does
  not move with wear.
- One node: a short hard slip heats the friction faces far above the
  lumped mean, so the fade comes later and more gently than a real clutch's
  surface would show.
- The temperature is in telemetry (`clutch_temperature`, `clutch_power`)
  and the HUD's driveline row, amber once the lining has faded at all, red
  below 85 % of its friction.
