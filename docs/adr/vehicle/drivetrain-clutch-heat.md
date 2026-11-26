# The clutch is one lumped thermal mass heated by its slip power, and its torque capacity scales with the lining's friction at that temperature

- Status: accepted
- Code: `crates/vehicle/src/drivetrain.rs` (`ClutchParams::fade`, `ClutchParams::capacity`, `ClutchThermalParams`, `Drivetrain::step`, `Drivetrain::clutch_temperature`, `Drivetrain::clutch_lining`), `crates/vehicle/src/brakes.rs` (`relax`, `by_temperature`, `interpolate`)
- Issues: APE-464, APE-469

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

**Wear** (APE-469). The lining loses

```text
  d(lining) = wear(T) x P x dt
```

each step, Archard's law as the brake pads': depth proportional to the
energy slipped, at a rate (`wear_mm_per_mj_by_temperature_c`) that climbs
steeply once an organic facing's resin cooks. The rate is read at the
temperature at the start of the step, as the fade is. `lining_mm` is the
wear allowance down to the rivets, both faces together; the lining stops
at zero. As it wears the pressure plate moves toward the flywheel and the
diaphragm spring's load follows its Belleville curve: a new clutch is set
just short of the peak, so the clamp first rises, then falls
(`clamp_by_wear_mm`, a ratio against wear in mm). The capacity is
`max_torque x fade(T) x clamp(wear) x engagement x ramp`, so the pedal
point where the clutch carries a given torque (the bite as the driver
feels it) moves with the clamp; the pedal's travel itself does not move
(a hydraulic release takes up the wear). Without `lining_mm` and the wear
curve together the lining is not modelled (`clutch_lining` is `None`), and
a wear curve without a clamp curve keeps the clamp at 1.

FF1600 (all `est`): 1.5 mm allowance; ~2e-13 m^3/(N m) over both faces of
the 184 mm disc (~280 cm^2) gives 0.02 mm/MJ to 200 degC, 0.08 at 300,
0.8 at 400, 2.5 at 450; clamp +7 % at 0.5 mm, +4 % at 1 mm, -12 % at the
rivets. A cool launch slips ~0.03 MJ and wears ~0.6 um, a few thousand
launches to the rivets; riding the clutch at full throttle past 350 degC
wears it through in under a minute (the unit tests).

**State.** The temperature and the lining are drivetrain state; a car reset or placed
keeps them (as the oil's and the pads'), a new car starts at the air
with a new lining. Without `[clutch.thermal]` the clutch is the
fixed-capacity one, and the state digest leaves the fields out
(vehicle/car-state-digest.md).

## Consequences

- The upshifts' short slips wear the lining a little on every lap, so a
  long session moves the clamp by a fraction of a per cent.
- The bite moves only through the clamp load; a cable release whose
  free play closes with wear is not modelled.
- One node: a short hard slip heats the friction faces far above the
  lumped mean, so the fade comes later and more gently than a real clutch's
  surface would show.
- The temperature and the lining left are in telemetry
  (`clutch_temperature`, `clutch_power`, `clutch_lining` in mm)
  and the HUD's driveline row, amber once the lining has faded at all, red
  below 85 % of its friction.
