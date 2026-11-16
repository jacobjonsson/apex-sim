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
full throttle in a straight line. The first two now exist for one car, the
Golf GTI below (APE-250); the variants keep their estimated bands, which
check the code path on the FF1600.

## A real front-drive car: VW Golf VII GTI Performance (APE-250)

`data/cars/golf_gti_mk7.toml`: the 2013-2016 Golf GTI Performance (230
PS) with the six-speed manual, as auto motor und sport tested it in
04/2013, on the 225/40 R18 Bridgestone Potenza S001. Its targets are
`validation::GOLF_GTI_TARGETS`; `chassis-rig cars/golf_gti_mk7.toml`
prints the table, and `golf_gti_meets_every_validation_target` holds it.
Tags in the file: **[pub]** from the sources below, **[est]** ours.

| # | Source | Used for |
|---|--------|----------|
| G1 | auto motor und sport, technical data of its GTI Performance tests: "Supertest" ([page](https://www.auto-motor-und-sport.de/test/vw-golf-gti-performance-im-supertest-der-beste-golf-gti-aller-zeiten/technische-daten/)) and the 04/2013 test ([page](https://www.auto-motor-und-sport.de/test/vw-golf-gti-performance-gebrauchtwagen-check/technische-daten/)) | Six-speed manual 3.77 / 2.09 / 1.47 / 1.15 / 1.17 / 0.97, R 4.55, final drives 3.45 / 2.76; 1984 cc, 9.6:1; track 1538 / 1516 mm; 225/40 R 18 Y Potenza S001 on 7.5J x 18; Cd x A 0.32 x 2.21 m^2; lift 24 kg front and rear at 200 km/h; 2.50 turns lock to lock. Measured 0-100 km/h 6.2 s and 100-0 km/h 35.3 m: the pages' measurement tables did not load for us, these two figures are AMS's as quoted by fastestlaps.com ([test](https://fastestlaps.com/tests/f9lgnru1e8l1)), **secondary** |
| G2 | Volkswagen press kit, "New Golf GTI: overview" (2013, [page](https://www.volkswagen-newsroom.com/en/new-golf-gti-international-press-presentation-2976/new-golf-gti-overview-facts-in-key-words-3015)) | 169 kW / 230 PS; Cd 0.318; wheelbase 2631 mm; 50 l tank; turning circle 10.9 m; 0-100 km/h 6.4 s (manufacturer) |
| G3 | Volkswagen press kit, "Running gear: layout and electronics" (2013, [page](https://www.volkswagen-newsroom.com/en/new-golf-gti-international-press-presentation-2976/new-golf-gti-running-gear-layout-and-electronics-2988)) | Performance brakes 340 x 30 mm front, 310 x 22 mm rear, both vented; electronically controlled multi-plate front lock, up to 1600 N m; progressive steering 2.1 turns lock to lock (standard 2.75); MacPherson front, multi-link rear, 15 mm lower than a Golf |
| G4 | Car and Driver instrumented tests, read through search summaries of syndicated copies (the pages refused our fetches): 2017 GTI Sport manual ([page](https://autos.yahoo.com/2017-volkswagen-golf-gti-manual-224500478.html)) and the 2015 long-term GTI ([page](https://autos.yahoo.com/2015-volkswagen-gti-223500648.html)) | 2017: 0-60 mph 5.9 s, curb weight 3116 lb, 300 ft skidpad 0.94 g, 70-0 mph 154 ft. 2015: skidpad 0.93 g, 70-0 mph 156 ft. **Secondary** until read in full |
| G5 | auto-data.net, Golf VII GTI 230 hp (2017, [page](https://www.auto-data.net/en/volkswagen-golf-vii-facelift-2017-gti-2.0-tsi-230hp-27832)) | 350 N m at 1500-4600 rpm, 230 hp at 4700-6200 rpm. **Secondary listing** |
| G6 | Parts catalogues: left driveshaft 5Q0407271DD, 523 mm ([listing](https://partstall.ee/en/listing/vw-5q0407271dd-drive-shaft)); right driveshafts for the Golf VII at 816-817 mm ([listings](https://www.der-ersatzteile-profi.de/vw/golf/antriebswellen-g15)) | The half-shafts' overall lengths: a short left and a long right shaft, no intermediate shaft. Not for the GTI's own part numbers; joint centres are **[est]** from them |
| G7 | Supplier pages on dual-pinion electric power steering: ZF ([page](https://www.zf.com/products/en/cars/products_64259.html)), thyssenkrupp ([page](https://www.thyssenkrupp-automotive-technology.com/en/products-and-services/steering/steering-gears/)), Bosch Servolectric on a second pinion ([page](https://bosch-mobility.com/en/solutions/steering/electric-power-steering-servo-unit-on-a-second-pinion/)); a parts listing ties a Bosch EPSdp unit to the 2015-2019 Golf | Dual-pinion EPS: the motor drives the rack through a second pinion, rated to 13-15 kN at the rack. Which supplier built the GTI's is not confirmed |
| G8 | EPS literature: Zaremba, Liubakka and Stuntz, "Control and steering feel issues in the design of an electric power steering system", SAE 980255 (1998); Badawy, Zuraski, Bolourchi and Chandy, "Modeling and analysis of an electric power steering system", SAE 1999-01-0399; boost-curve patents US 6,282,472 and US 5,568,389 | The boost curve's form (a deadband narrower at speed, a gain rising with the driver's torque, falling with speed, capped at the motor's limit); the assist loop closing at its bandwidth times one plus the curve's slope; active damping for the return to centre. No production car's curve is published: the Golf's table is **[est]** |
| G9 | Robert Bosch GmbH, *Bosch Automotive Handbook*, the chapters on the antilock braking system, traction control and the electronic stability program (as we know them; **not re-read for APE-264**) | ABS: the control cycle on a high-friction surface (thresholds `-a`, `+a`, `+A` on the wheel's circumferential acceleration and `lambda1` on its slip; hold, dump, stepped rebuild), 4-10 control cycles a second, the reference speed built from the wheel speeds, select-low at the rear, the yaw moment build-up delay on split friction. ASR: engine intervention (throttle, ignition) and brake intervention on a spinning driven wheel. ESP: the reference yaw rate from a single-track model held to the road's friction; the outside front braked against oversteer, the inside rear against understeer. The method only: every threshold and rate in the Golf's tables is **[est]** |
| G10 | NHTSA, FMVSS No. 126, Electronic Stability Control Systems (49 CFR 571.126) | The sine-with-dwell test: 80 km/h, a 0.7 Hz sine of the steering wheel held 500 ms at its second peak, at 5 to 6.5 times (then up to 270 deg) the angle for 0.3 g in a slow ramp (13.5 deg/s); the yaw rate 1.00 s after the steer at most 35 % of its peak, 1.75 s after at most 20 %; 1.83 m sideways 1.07 s after the steer begins (cars up to 3500 kg) |
| G11 | ISO 14512, Passenger cars: straight-ahead braking on surfaces with split coefficient of friction, open-loop test method | The split-friction stop, held straight or with the driver's steering correction measured (the sim's driver: 12 deg of steering wheel per degree of heading, 1.2 per deg/s, after 0.2 s) |

**Estimates** (each tagged in the file): the CG height (0.52 m), the
weight split (61 % front), the inertias, every suspension rate and the
hardpoints (the strut drawn as a wishbone pair: the top mount on a long
notional arm), the steering's gear (14.0 on centre, the progressive
rack's curve to 11.0 and a 32 deg lock for VW's 2.1 turns: below), the calipers and booster (set for ~79 % front at equal
pressure), the pads, the engine curve between VW's two points, the
limiter (6700 rpm), the clutch, the front lock as a clutch-pack LSD
(preload 20 N m, ramp 0.35 on power, open on the overrun), the CV joints'
centres (inner joints 30 mm above the wheel centres, outer ones 90 mm
inboard of them: 0.44 / 0.73 m shafts at 5.0 / 3.0 deg at rest), and the
tire's Magic Formula (`tires/golf_gti_225_40r18.toml`: peak mu 1.08
lateral, 1.20 longitudinal at 4 kN; no data for the S001 is public).

**Driver aids (APE-264)**: the car's published stop and launch were made
with its ABS and traction control, so the sim has them too, with ESC
(`crates/vehicle/src/aids.rs`; `[brakes.abs]`, `[traction_control]` and
`[stability_control]` in the car file). They are a control unit sampling
its sensors every 10 ms and a hydraulic unit whose valves and pump move
the pressure only so fast, not ideal slip controllers: the ABS cycles each
wheel round its peak slip on G9's logic, against a reference speed built
from the wheel speeds (bounded by the accelerometer), the rears
select-low, with G9's yaw moment build-up delay on split friction;
traction control cuts the engine's torque past 10 % slip of the fronts
over the rears (ignition at once, the throttle through an 80 ms lag,
never below what the engine needs to idle) and below 40 km/h brakes a
front wheel spinning past its partner; ESC brakes the outside front or
the inside rear when the yaw rate leaves a single-track reference (the
car's 1.1 deg/g, held to 0.95 g, lagged 60 ms), and on a braked
split-friction stop takes pressure off the side the car turns to. Every
threshold, rate and gain is [est] (G9 gives the method, no maker its
numbers). The driver switches each in the drive tool's settings (all on
by default; the robots drive with all on), and a lamp each on the HUD
lights amber while it acts. Cars without the tables (the FF1600, the
AV-21) step bit for bit as before. Measured by `chassis-rig` (the driver
aids section) and held by the `golf_*` tests in `validation.rs`:

| | Aids on | Aids off |
|---|---|---|
| 100-0 km/h, full pedal | 37.30 m, 1.06 g 90-20 km/h; ABS 7.9 cycles/s on the front left, its pressure 0-100 % of full pedal, mean front slip 9.6 % (at 360 Hz physics: 37.43 m, 8.9 cycles/s) | 47.65 m: the fronts lock |
| 100-0 km/h, best constant pedal (`threshold_braking`) | 35.51 m (pedal 0.80, 1.14 g) | 35.77 m |
| 0-100 km/h, full throttle | 6.29 s | 7.39 s: the fronts spin |
| 0-100 km/h, the throttle at peak slip (`launched_acceleration`) | 6.27 s | 6.38 s |
| Split friction (1.0 left, 0.3 right) from 100 km/h, full pedal, wheel held straight | 58.4 m, heading +4.1 deg, 2.7 m sideways, peak yaw rate 5.9 deg/s | 98.0 m, spun (-99.5 deg, 197 deg/s) |
| The same, a driver steering against the yaw (G11) | 57.1 m, +0.3 deg, up to 102 deg of steering; ABS alone 57.3 m, -0.3 deg, up to 84 deg (held straight, ABS alone spins: +91 deg) | spun |
| Sine with dwell (G10), 0.3 g at 19.6 deg of steering wheel: yaw rate 1.00 / 1.75 s after, % of peak | 0 / 0 % at every amplitude from 5x (98 deg) to 13x (254 deg); 3.0-3.4 m sideways at 1.07 s | 76 / 48 % at 5x, 80 / 68 % at 6.5x, 55 / 41 % at 13x: fails |

The 4-10 cycles a second G9 gives came out once the wheel-speed signals
were filtered (15 ms, [est]): unfiltered, a tire's carcass ringing
against its rim at walking pace lifted the reference speed and the ABS
dumped the fronts to nothing for the last 20 km/h (40.4 m). Two changes to
G9's cycle were measured better on this tire and kept: only the slip
dumps (a deceleration past `-a` alone holds: as the pressure steps up
the wheel decelerates at several g until the tire's force has built over
its relaxation length, and dumping on that cycled at 22 Hz), and the
rebuild starts once the wheel is back under `lambda1` rather than when
its acceleration falls under `+a` (38.6 -> 37.3 m).

Also missing: XDS+ (ESC braking the inside front to sharpen the turn-in),
synchromesh (APE-266), the body's lift (the loader takes none), and a body
of its own (APE-267).

**Power steering (APE-265)**: `[steering.assist]` gives the car its
electric power steering (`AssistParams` in `crates/vehicle/src/steering.rs`):
a boost table of the assist against the driver's torque at five road
speeds (0-160 km/h), the motor's limit (100 N m at the rim, from G7's
13 kN on a ~0.13 m steering arm [est]), the loop's bandwidth (15 Hz [est])
and the motor as felt at the rim (inertia 0.01 kg m^2, friction 0.2 N m,
damping 0.3 N m s/rad, all [est]). The table is [est], set for a road
car's efforts (G8): about 3 N m at the rim parking and 3-4 N m in hard
cornering, nothing below 0.5 N m. The rack's torque is still the kingpin
moments' virtual work (`CarOutput::rack_torque`); the rim gets the
driver's share. `chassis-rig` prints the split and the assisted against
unassisted efforts, and `golf_power_steering_lightens_the_rim` holds them.
Before -> after (unassisted -> assisted, chassis-rig and `ffb-replay`):

| | Unassisted | Assisted |
|---|---|---|
| Rim torque at 0.5 g (ramp steer, 72 km/h) | 18.6 N m | 3.4 N m |
| Peak rim torque (0.87 g) | 26.3 N m | 4.1 N m |
| On centre at 100 km/h: torque at 0.1 g, gradient 0-0.1 g | 6.41 N m, 64.5 N m/g (1.08 N m/deg of rim) | 2.13 N m, 25.8 N m/g (0.44 N m/deg) |
| Parking (`ffb-replay parking`), turning out at 100 / 425 deg | 34.3 / 46.5 N m | 3.0 / 3.5 N m (+2.0 column losses) |
| Torque steer, full throttle 0-100: mean, peak | -1.67 N m, 23.2 N m | -0.83 N m, 6.9 N m |
| Kerb strip at 25 m/s, rim peak to peak | 11.0 N m | 7.7 N m |
| `ffb-replay hands-off` at 100 km/h from 10 deg (FFB thread) | never settles: 21 crossings, 39 deg residual | 7 crossings, 8.8 deg overshoot, settled in 1.77 s |

The rim never carries more than the rack would alone: the assist is held
between 0 and the rack's torque.

The progressive rack (below) raises the rack's torque at the rim towards
the lock when parking (46.5 -> 60.6 N m at the lock), so the 0 and 20 km/h
rows rise steeply past 3 N m of driver's torque (APE-278; VW paired the
rack with a stronger motor, G3). Parking, turning out at 100 / 200 deg /
the lock (375 deg): 3.10 / 3.47 / 4.06 -> 3.02 / 3.15 / 3.36 N m
(`golf_parking_stays_light_to_the_lock`). Nothing at 60 km/h and above
changed.

**Progressive rack (APE-274)**: the GTI's rack has a variable tooth
spacing, so its gear quickens towards the lock: 2.1 turns (380 deg) to the
end stop against 2.75 (500 deg) for the lesser Golfs' standard rack (G3).
`[steering.progressive]` (`ProgressiveRack` in
`crates/vehicle/src/steering.rs`) gives the gear against steering-wheel
angle; the rack's travel is its pitch integrated, and the road-wheel lock
stays `max_wheel_angle_deg`. VW publishes no ratios, so the curve is
[est]: 14.0 on centre to +-40 deg of rim, quickening (the pitch linearly)
to 11.0 at 220 deg and constant to the stop, which reaches the 32 deg lock
at 380 deg (2.11 turns; 2.49 at a constant 14.0). auto motor und sport's
data page lists 2.50 turns (G1); we take VW's figure for this rack. The
gear enters each wheel's d(kingpin angle)/d(rim), so the rack's torque at
the rim (and the assist's boost curve) sees it. `chassis-rig` prints the
gear and both wheels' angles against rim angle. Before -> after:

| | Constant 14:1 | Progressive |
|---|---|---|
| Rim angle at the lock, turns lock to lock | 448 deg, 2.49 | 380 deg, 2.11 |
| Gear at 0 / 80 / 160 / 240 deg of rim | 14.0 throughout | 14.0 / 13.2 / 11.85 / 11.0 |
| On centre at 100 km/h: torque at 0.1 g, gradient | 2.14 N m, 25.8 N m/g (0.435 N m/deg) | unchanged (inside the constant zone) |
| Ramp steer at 72 km/h: rim peak (unassisted) | 4.04 (26.3) N m at 0.87 g, 76 deg | 4.16 (27.8) N m at 0.89 g, 81 deg |
| Parking, driver's share turning out at 100 / 200 deg / the lock | 2.96 / 3.07 / 3.48 N m (425 deg) | 3.10 / 3.47 / 4.06 N m (375 deg) |
| Parking, rack torque at the rim at the lock | 46.5 N m | 60.6 N m |
| `hands-off` from 10 deg at 100 km/h (FFB thread) | 7 crossings, 8.8 deg, 1.77 s | unchanged |
| Validation | 10/10 | 10/10, every value unchanged |
| Robot, `drive lap 3` (Apex Park), laps 2 / 3 | 1:04.768 / 1:04.769, 3/3 valid | 1:04.768 / 1:04.768, 3/3 valid |

Measured by `apex_vehicle::validation::measure` at 1 kHz (chassis-rig,
2026-11-16), the car with driver and an empty tank, its aids on (APE-264;
before it, the stop and the launch were the best constant pedal and the
throttle at peak slip: 35.77 m and 6.38 s):

| Target | Band | Basis | Result |
|--------|------|-------|--------|
| Mass with driver, tank empty | 1400-1470 kg | pub (G4 1413 kg full, less fuel, plus 75 kg) | 1451 kg |
| Peak engine power | 165-173 kW | pub (G2 169 kW) | 169.8 kW |
| 0-100 km/h, full throttle (traction control) | 5.9-7.0 s | pub (G1 6.2 s, G2 6.4 s, G4 0-60 mph 5.9 s) | 6.29 s |
| Max steady lateral, ramp steer at 72 km/h | 0.88-1.00 g | pub (G4 0.93 / 0.94 g on a 300 ft skidpad, ~20 m/s) | 0.95 g |
| Understeer gradient, 0.1-0.4 g | 0.5-3.0 deg/g | est | +1.08 deg/g |
| Step steer yaw rate 90 % rise | 80-250 ms | est | 132 ms (135 without ESC: it trims the yaw overshoot) |
| Step steer overshoot | 0-30 % | est | 16.7 % |
| 100-0 km/h, full pedal (ABS) | 33-39 m | pub (G1 35.3 m; G4 70-0 mph 154-156 ft, ~37.5 m from 100) | 37.30 m (1.06 g 90-20 km/h) |
| Understeer change driving 0.25 g | 0.2-2.0 deg/g | est | +1.31 deg/g |
| Torque steer at the rim, full throttle 0-100 | 0.3-4.0 N m | est (no logged trace found) | 0.99 N m with the power steering and traction control (0.88 without traction control, 1.75 without either), pulling right (towards the long shaft); peak 4.9 N m during the launch (6.9 without traction control, 23.8 without either); 0.00 on equal shafts |

What would replace the estimates: a K&C or hardpoint sheet for the MQB
front strut and rear multi-link, an axle-load weighing of a GTI
Performance, a flat-track test of the S001 (or any 225/40 R18 summer
tire) for the MF, VW's half-shaft drawing (joint centres), and a logged
steering-torque trace at full throttle in a straight line.

The robot (`[robot] pace_g = 0.86`) laps every library track with all
three laps valid, Monza now too (APE-268: with the ABS it makes the
Roggia chicane). `drive lap 3`, lap 3 with the aids (APE-264; without,
APE-265's build): Apex Park 1:04.93 (1:04.77), Brands Hatch Indy 1:02.47
(1:02.40), Brands Hatch GP 1:59.93 (1:59.77), Cadwell Park 1:55.43
(1:54.91), Oulton Park Island 1:51.12 (1:50.59), Snetterton 300 2:31.25
(2:30.35), Monza 2:32.14 (invalid), Spa 3:14.43 (3:14.21): traction
control trims the exits.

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
exist but only for real circuits, and Apex Park is fictional. Top speed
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
