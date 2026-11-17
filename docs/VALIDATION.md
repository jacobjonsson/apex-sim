# Validation: Formula Ford 1600

What the bundled FF1600 (`data/cars/ff1600_placeholder.toml`) is checked
against, where each number comes from, and what is still missing.

Every value in the car and tire files carries a tag:

- **[reg]** fixed by the class regulations
- **[pub]** published for a real FF1600 (manufacturer or a secondary listing)
- **[est]** our estimate. Plausible for the class, **not measured**

The targets live in `crates/vehicle/src/validation.rs` (`FF1600_TARGETS`).
`cargo test -p apex-vehicle validation` fails when the car leaves a band, and
`cargo run --release -p apex-chassis-rig` prints the table and exits non-zero
on a FAIL.

## Sources

| # | Source | Used for |
|---|--------|----------|
| S1 | Ford Motor Company, *Formula Ford 1600 Kent Technical Regulations*, published copy 22 Mar 2023 ([PDF via sbf.se](https://www.sbf.se/download/18.3824262719a1556a66b6e8d4/1761564835477/2023-FF1600-KENT-TECHNICAL-PUBLISHED-22.03.2023-1.pdf)) | Art. 10 wheels: 13 in steel, max rim width 5.5 in. Art. 11: max four forward gears plus reverse, ratios and final drive free, open differential only (torque-biasing, limited-slip and locked diffs prohibited), H-pattern gate (sequential-only mechanisms not permitted). Art. 13: min 420 kg without driver, 500 kg with driver. Appendix B: aerofoils prohibited, max width 185 cm. Appendix C: approved tyres Avon 6.0/21.0-13 front (spec 7317), 7.0/22.0-13 rear (spec 7319); Dunlop 160-535 13 front, 170-575 13 rear. Parts list: recommended red line 6800 rpm (steel crank) |
| S2 | BRSCC, *2023 National Formula Ford 1600 Championship Sporting & Technical Regulations*, 29 Mar 2023 ([PDF](https://brscc.co.uk/wp-content/uploads/2023/03/2023-National-Formula-Ford-Championship-Sporting-and-Technical-Regulations-PUBLISHED-29.03.2023.pdf)) | 5.13: control tyre Avon ACB10. 5.14: min 500 kg with fuel and driver in race kit, 420 kg without driver |
| S3 | Ford press release on the Kent engine and the Duratec FF engine, 2012 ([mirror](https://ophelia.sdsu.edu:8443/ford/03-03-2012/news-center/press-releases-detail/pr-legendary-kent-formula-ford-engine-31216.html)) | Kent 1600 for Formula Ford: 105 PS |
| S4 | Ray FF1600 car listing on iracebuddy.com ([page](https://iracebuddy.com/cars/ray-ff1600)) | Wheelbase 96.5 in, front track 60 in, rear track 59 in, 504 kg with an 80 kg driver, 116 hp, Hewland LD200, 10 in discs. **Secondary source** describing the car as modelled in iRacing; treat as a typical modern chassis, not a measurement |
| S5 | iRacing coaching notes for the Ray FF1600 ([GitHub](https://github.com/leonvanbokhorst/iracing-adaptive-coach/blob/main/cars/car-ray-ff1600.md)) | 116 hp at ~6500 rpm, 0-100 km/h ~6.0 s, ~232 km/h top speed. **Approximate figures from a sim-racing guide: low confidence** |
| S6 | lapmeta.com Ford F1600 entry ([page](https://lapmeta.com/de/model/412/ford-f1600)) | 115 hp, 0-60 mph 5 s. **Unsourced database: low confidence** |
| S7 | Motor Sport magazine, June 1985, "The Constructors: 5 Formula Ford 1600 engine builders" ([archive](https://www.motorsportmagazine.com/archive/article/june-1985/29/the-constructors-5-formula-ford-1600-engine-buil/)) | Context only: tuners add about 20 bhp to the standard Kent's 85 bhp, so race Kents sit near 105 bhp |

Chassis dimensions vary between makes and eras. The rules leave wheelbase
and track free, and a period Alexis was quoted (on an unsourced web page) at
about 2.32 m wheelbase and 1.37/1.40 m tracks. We model a modern car, so we
use S4.

## What changed (APE-13)

| Parameter | Before (placeholder) | Now | Tag |
|-----------|---------------------|-----|-----|
| Mass with driver | 560 kg | 500 kg | reg (S1, S2) |
| Roll inertia | 60 kg m^2 | 55 kg m^2 (scaled with mass) | est |
| Wheelbase | 2.30 m | 2.45 m | pub (S4) |
| Track front / rear | 1.30 / 1.30 m | 1.52 / 1.50 m | pub (S4) |
| Front tire radius | 0.265 m | 0.2667 m (6.0/21.0-13) | reg (S1) |
| Rear tire radius | 0.270 m | 0.2794 m (7.0/22.0-13) | reg (S1) |
| Rims | "wider rear" | 13 x 5.5 in both ends | reg (S1) |
| Brake capacity | 2400 N m | 2150 N m (scaled with mass) | est |

Unchanged but now sourced: open differential and H-pattern [reg, S1]; red
line 6800 rpm [reg, S1]; engine curve peaking at 80 kW (109 PS), between
Ford's 105 PS (S3) and the 110-116 hp listings (S4-S6); no aero downforce
[reg, S1].

## Brakes (APE-188)

The brakes are described as hardware (`[brakes]`, see
`crates/vehicle/src/brakes.rs`): pedal and balance bar, master cylinders,
two-pot opposed calipers on solid 254 mm iron discs (S4's 10 in [pub]),
club pads. No FF1600 brake drawing or pad data is published, so every
size, heat capacity, cooling coefficient and the friction curve is
**[est]**. The pedal force and balance bar are set so full pedal with the
pads in their window gives the 2150 N m, 60 % front that the car was
validated with, so the chassis-rig validation table is unchanged (`Car::new`, which the
validation uses, starts the brakes warm in the window: 100-0 km/h 34.00 m
before and after).

What is new and not validated: the pads' cold bite (0.37 at 20 degC
against 0.45 in the 200-550 degC window: 82 %) and fade (0.26 by 850
degC), and the discs' temperatures: 380-515 degC at the fronts over a
settled robot lap. A real car's disc temperatures (thermal paint or an IR
sensor) and its pad supplier's friction curve would replace them.

## Suspension hardpoints (APE-73)

The suspension is solved in 3D from hardpoints: both wishbones' chassis
pivot axes and ball joints and the tie rod (toe link at the rear), see
`crates/vehicle/src/suspension.rs`. No FF1600 hardpoint sheet, drawing or
setup sheet is published, so the FF1600's are **[est]**: built from its
front-view linkage and the linear kinematics (roll centres, swing arms,
side-view ICs, zero bump steer), which they reproduce exactly at ride
height, with the rack ends and toe-link brackets placed where the
bump-steer curves are flattest. `chassis-rig` prints the points. The
validation table above is unchanged (step-steer overshoot 13.54 ->
13.53 %).

What would replace them: a hardpoint sheet for a real chassis (Van
Diemen, Ray, Spectrum, Mygale) or a measurement of one on a jig, entered
as `[front.hardpoints]` / `[rear.hardpoints]` (points in the car's frame;
the loader checks the linear values and `[steering]` agree), and a
bump-steer and camber-gain gauge reading of the same car to check the
curves `chassis-rig` prints. The bump rubbers' hysteresis (0.15: a squash
loses ~24 % of its energy) is also **[est]**; a rubber's loading and
unloading curve from its maker would set it.

## Steering through the rack (APE-223)

Both cars steer through their rack: the pinion moves the rack, the rack
the tie rods' inner joints, so the gear's change with lock, the Ackermann
and the bump steer at lock come from the hardpoints. `[steering] ratio`
(on centre) and `ackermann` (at the lock) are derived and checked at load.
The rack travel (FF1600 62.5 mm per turn, AV-21 35.9) and the steering
arms are **[est]**: APE-73's arms (joint 110 / 120 mm inboard of the
patch) steered anti-Ackermann through the rack (-1.3 to -2.1), so the
arm's joint was moved outboard of the steering axis (26 / 17 mm) for the
files' 0.5 / 0.3, the rack ends re-placed for the flattest bump steer.
`chassis-rig` prints Ackermann (FF1600 43 % on centre to 50 % at lock)
and the gear per wheel (inside 8.0 -> 6.2, outside 8.0 -> 8.2). The
validation table is unchanged but for step-steer overshoot 13.20 ->
13.25 %. A real chassis's steering-arm and rack-end points, and its rack's
travel per turn, would replace them; a turn-plate reading of both wheels'
angles against the steering wheel would check the table.

## Suspension leftovers: sweep, compliance, rubber damping (APE-237)

All three are **[est]** and optional in the car file. The FF1600's front
wishbone pivot axes are swept 3 deg in plan view (front pivots inboard,
the frame narrowing to the footbox): anti-dive now falls in bump, 17.3 /
16.3 / 14.5 % at -22 / 0 / +40 mm (unswept 16.4 / 16.3 / 16.2). Compliance
steer and camber from rose joints, steel arms and the rack's mounts: front
0.03 deg/kN toe-out per kN pushing the tire inboard, 0.02 deg/kN under
braking, 0.04 deg/kN camber; rear 0.01 / 0.01 / 0.03 (AV-21 0.02 / 0.02 /
0.03 and 0.01 / 0.01 / 0.03; road cars on rubber bushes give ~0.1-0.3
deg/kN of toe). The bump rubbers damp with their rate, 50 N s/m as they
touch (AV-21 80), from a loss factor of ~0.2 at the wheel hop. The
validation table is unchanged but for the understeer gradient 0.36 ->
0.37 deg/g and step-steer overshoot 13.25 -> 13.30 %. A K&C rig (toe and
camber against lateral and longitudinal force at the patch), a hardpoint
sheet and a rubber's dynamic test would replace them.

## Steering stiffness: column, rack mounts, tie rods (APE-252)

**[est]**, optional (`[steering.stiffness]`, needs the rack). The column
twists, the rack shifts in its mounts and each tie rod stretches under
the kingpin moments' force along the rack, so the road wheels lag the
rim; the column still feels the moments' virtual work. FF1600: column
700 N m/rad (a 19 mm steel tube with two universal joints), rack mounts
1.0e7 N/m, tie rods 1.5e7 N/m each: 7.2 N m per degree at the rim, 0.28
deg of toe per 100 N m of one wheel's kingpin moment. AV-21: 1500 N m/rad,
2.0e7, 2.0e7 (7.9 N m/deg at the motor). The front `[front.compliance]`
toe that APE-237 had put on the rack's mounts moves here: FF1600 0.03 /
0.02 -> 0.01 / 0.01 deg/kN (lateral / braking), AV-21 0.02 / 0.02 -> 0.01
/ 0.01. On the 2 deg skidpad the FF1600's rack yields 0.13 mm, 0.09 deg
of road wheel (0.74 deg of rim): rim to wheel 8.38:1 against 7.99 rigid.
Understeer gradient 0.37 -> 0.53 deg/g (AV-21 0.34 -> 0.45), step-steer
yaw rate 24.2 -> 23.3 deg/s, overshoot 13.30 -> 13.01 %; the ramp-steer
torque peak stays 9.6 N m at 1.18 g. A steering-system stiffness test
(rim locked, a torque on each wheel about its kingpin; or the rim's angle
against the wheels' on turn plates under load) would replace them.

## Driveline: cranking, dogs, half-shafts (APE-75)

The Kent's cylinders now resist the starter (`[engine.compression]`):
1599 cc and four cylinders are **[pub]**; 9.0:1 (the road crossflows ran
9.0-9.2:1) and the 30 % of each compression lost by the expansion at
cranking speed are **[est]**. Against that the old 60 N m starter could
not crank the engine fast enough to catch, so the starter is now 120 N m
stalled and 0 at 350 rpm **[est]**, a ~1 kW pre-engaged motor through an
~11:1 ring gear: it cranks at 190-370 rpm and the engine fires ~0.14 s
after the button, idling after ~0.4 s (was 42 ms and 0.31 s on a flat
cranking speed). The dog faces' limit (80 J, H-pattern only), the side and
spider gears' inertia (0.002 kg m^2) and equal half-shafts are **[est]**.
The validation table above is unchanged.

What would replace them: a compression test and a starter current trace
(cranking speed against time) from a real Kent, a Hewland's dog and
differential drawings, and a logged clutchless shift.

## Front and all-wheel drive: torque steer and their targets (APE-218)

No front- or all-wheel-drive car is in the data. The FF1600 driven through
its fronts or all four wheels (`validation::layout_variant`, chassis-rig
`--layout fwd|awd`) is checked against targets of its own, **all [est]**:
no real car is behind them. The variant's front runs on a transverse
engine's half-shafts, 0.40 m left and 0.70 m right, through CV joints
(`[front.cv_joints]`): the inner joints 40 mm above the wheel centres, the
outer ones 30 mm inboard of them **[est]**. The joints' couple,
`T tan(beta/2)` (Seherr-Thoss, Schmelz and Aucktor, *Universal Joints and
Driveshafts*, 2006), is modelled exactly for ideal joints; the shaft
geometry is the estimate.

| Target | FWD band | AWD band | FWD | AWD |
|--------|----------|----------|-----|-----|
| 0-100 km/h (upshift 6500 rpm) | 6.5-10.5 s: traction-limited, ~0.45 g on 40 % front weight | 4.4-6.5 s: power-limited | 9.89 s | 5.23 s |
| Understeer change driving 0.25 g (ramp at 20 m/s) | +0.05-0.8 deg/g | 0-0.8 deg/g | +0.55 | +0.20 |
| Torque steer: mean rim torque holding the wheel straight, full throttle 0-100 km/h | 0.2-3 N m: `T tan(beta/2)` left less right at the traction limit, through the gear | 0.05-2 N m: the front's share of the drive | 0.68 N m | 0.48 N m |

Joint angles at rest 6.0 / 3.4 deg at the differential and 7.5 / 4.9 deg
at the hubs (static camber included), left / right. The column pulls right
(towards the long shaft) at -0.68 N m on average, 2.39 N m at its peak
(the launch); with equal shafts (0.55 m each) it is 0.00 N m: the two
sides' moments mirror each other exactly. A searched-for published rim
torque under full throttle for a real FWD car was not found.

What would replace them: a real FWD or AWD car's 0-100 km/h, its
manufacturer's half-shaft geometry, and a logged steering-torque trace at
full throttle in a straight line. The variants keep their estimated
bands, which check the code path on the FF1600.

## Tire data: what was searched, and why the MF coefficients are still estimates

The ticket asks for real Magic Formula coefficients. None could be found:

- **Avon / Dunlop** publish no force-and-moment data for the FF1600 control
  tires (ACB10 cross-ply), and no `.tir` file for them turned up.
- **FSAE Tire Test Consortium** (Calspan) data covers 13 in Hoosier/Avon
  FSAE tires of similar size (e.g. Hoosier 20.5x7.0-13 R25B, close to the
  7.0/22.0-13 rear). Its licence forbids redistributing the data, and it is a
  different construction and compound on a sandpaper belt, so even a fit to
  it would need scaling. Public repositories fitting it (e.g.
  [quantumllama/tire-modeling](https://github.com/quantumllama/tire-modeling))
  publish fitting code but no coefficients.
- Published MF sets (Pacejka's textbook, the Vehicle System Dynamics study of
  MF fitting by Ortiz et al., 2006) are for passenger-car radials.

So the MF coefficients stay hand-picked **[est]**: peak mu 1.40 lateral and
1.45 longitudinal at the nominal load, falling 0.04 per extra nominal load,
peak slip angle 6-7 deg, zero-slip trail 0.10 R0. Only the tire **sizes**
(and so the radii, gearing and trail length) are now from the rules. To
finish this, the tires need to be measured or fitted. A flat-track or
trailer test of an ACB10 front and rear at 3-4 loads, 2-3 cambers and race
pressures is enough for MF 5.2.

## Validation targets and results

Measured by `apex_vehicle::validation::measure` at 1 kHz (chassis-rig, 2026-11-12):

The car is measured as its `[mass]` weighs it: with driver, the fuel tank
(APE-189) empty, as ballasted to the minimum after a race. The rig gives
it no fuel, so the table is the same with the tank in the file.

| Target | Band | Basis | Result |
|--------|------|-------|--------|
| Mass with driver | 500-510 kg | reg (S1, S2) | 500 kg |
| Peak engine power | 75-87 kW | pub (S3 105 PS, S4-S6 110-116 hp) | 80.3 kW at 6500 rpm |
| 0-100 km/h (full throttle, upshift 6500 rpm) | 4.8-6.5 s | pub, low confidence (S5 ~6.0 s, S6 0-60 mph 5 s) | 5.23 s |
| Max steady lateral, ramp steer at 72 km/h | 1.2-1.5 g | est: no aero, mu 1.3-1.45 | 1.32 g |
| Understeer gradient, 0.1-0.4 g | 0-1.5 deg/g | est: stable club setup | +0.53 deg/g (steering stiffness, APE-252; +0.37 rigid) |
| Step steer 3 deg at 90 km/h, yaw rate 90 % rise | 40-150 ms | est | 64 ms |
| Step steer yaw rate overshoot | 0-30 % | est | 13.5 % |
| 100-0 km/h, full pedal | 26-36 m | est: v^2 / (2 mu g), mu 1.1-1.5 | 34.00 m |
| Mean decel 90-20 km/h, full pedal | 1.1-1.55 g | est | 1.13 g (fronts lock at full pedal) |

**Not validated, for lack of public data:** published skidpad g, step-steer
response, braking distances and lap times for a real FF1600. Lap records
exist but only for real circuits, and until APE-314 the sim ran on the
fictional Apex Park; Zandvoort is real, and checking the robot's lap there
(2:01.1) against published FF1600 times is open (APE-351). Top speed
(S5's ~232 km/h) depends on gearing, which is free and set per track. Ours
is club-circuit gearing at about 195 km/h on the limiter.

What would close the gap: a data-logger file (GPS + IMU, e.g. AiM/MoTeC)
from a real FF1600. Its steady-state cornering g, braking g and 0-100 km/h
would replace the [est] bands.

## Effect on handling and steering torque (before -> after)

chassis-rig:

- Max lateral 1.31 -> 1.32 g; understeer gradient +0.34 -> +0.36 deg/g.
  Grip is still set by the (unchanged) tire coefficients
- Roll gradient 1.28 -> 0.85 deg/g. The wider track and lighter car cut
  lateral load transfer at the 2 deg skidpad from 1418 N (0.56 g) to 1028 N
  (0.53 g). It still matches 2 m ay h / t within 0.2 %
- Step steer: yaw-rate overshoot 20 -> 13 %, rise 60 -> 64 ms. Steady yaw
  rate is unchanged (24.2 deg/s); the neutral-steer value fell to 30.6 deg/s
  on the longer wheelbase
- 0-100 km/h 5.62 -> 5.21 s (11 % lighter); top speed 189 -> 196 km/h
  (taller rear tire); 30-0 m/s full braking 37.3 -> 38.0 m, the fronts
  still lock at full pedal
- Robot lap of Apex Park 1:11.00 -> 1:10.33

Steering torque (what the wheel will feel):

- Ramp steer: peak 10.6 -> 9.3 N m (-12 %), still at 1.17 g, before the
  1.32 g grip limit, so the lightening that warns of the limit is kept.
  4.7 N m at 0.5 g and 8.7 N m at 1.0 g
- Replay of the logged 255 s session (`ffb-replay --variant new`), mean
  |torque at the wheel| in the 0-2 / 2-10 / 10-30 / 30-60 / 60+ km/h
  bands: 0.59 / 0.78 / 0.86 / 2.25 / 2.85 -> 0.33 / 0.84 / 0.98 / 2.05 /
  2.52 N m. That is about 10 % lighter at speed (lighter front axle) and
  lighter when parked (bore torque 0.52 -> 0.19 N m mean; the replay is
  open loop, so the parked path differs). Mid speeds are slightly heavier
- Hands-off at 100 km/h (`ffb-replay hands-off`, column on the FFB thread):
  settles in 0.79 s (was 1.19 s), 4 swings (was 6), 9.0 deg overshoot (was
  11.4)
