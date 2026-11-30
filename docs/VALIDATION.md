# Validation: Formula Ford 1600

What the bundled FF1600 (`data/cars/ff1600_placeholder.toml`) is checked
against, where each number comes from, and what is still missing.

Every numeric parameter of the car, tire and wheel files has a kind in
the car's provenance file, `data/provenance/ff1600_placeholder.toml`
(APE-370), which also holds the source registry (S1, S2, ... below):

- **[reg]** fixed by the class regulations
- **[pub]** published for a real car or part (manufacturer, datasheet,
  standard or a secondary listing)
- **[inf]** worked out from reg / pub values by stated arithmetic or
  physics (a tire's radius from its approved size)
- **[est]** our estimate. Plausible for the class, **not measured**
- **[feel]** set for how the car drives (APE-385): a physical term kept
  in its form, its value tuned on the wheel or on what the sim does with
  it, not measured or published (the single-seater ladder's cars are
  tuned for feel)
- **[model]** a modelling or numerical choice, no property of the real car
  (sample spacing, solver elements, the sim's sequential gearbox)

`cargo test -p apex-vehicle provenance` fails on a parameter without an
entry, an entry that resolves nothing, a reg / pub / inf entry without a
known source, or an inline tag in a data file (`# ... [est]` on a
parameter's line or its table header) that disagrees with the file.
`cargo run --release -p apex-chassis-rig -- provenance` prints the counts
and the sourced list (chassis-rig also prints it first on every run). At
APE-370: 479 parameters, **2 reg, 8 pub, 6 inf, 444 est, 19 model**. The
sourced ones: the mass (S1, S2), the red line (S1), the tire radii and
tread widths from the approved sizes (inf, S1), wheelbase and tracks (S4),
the Kent's cylinders and displacement (S10), the fuel's density (S8) and
the brake fluid's boiling points (S9). Everything else that shapes the
handling (tires, suspension, inertias, brakes, engine curve) is estimated.

The targets live in `data/targets/validation/ff1600.toml` (governed; APE-501
moved them out of code): each car's are `data/targets/validation/<id>.toml`,
the id being the car file's name without `_placeholder`, and the file's
`car` names the car file.
`cargo test -p apex-vehicle validation` fails when the car leaves a band, and
`cargo run --release -p apex-chassis-rig` prints the table and exits non-zero
on a FAIL.

Every car's table also measures the ramp steer at 50 m/s (180 km/h),
where downforce shows (`max_lateral_high_speed`; the FF1600, with none,
holds 1.27 g there against 1.31 g at 20 m/s), and its top speed at full
throttle from rest, upshifting 300 rpm short of its limiter (`top_speed`,
`validation::upshift_rpm`, APE-515). The FF1600's targets leave both
unbanded; the F4's (`data/targets/validation/f4.toml`, APE-509, every
band est from the spec sheet and the class) band them, and its report is
`cargo xtask validation --car f4` (`data/validation/f4.toml`).

## The validation report (APE-338)

```bash
cargo xtask validation [--car ID] [--envelope] [--reference] [--no-lap]
```

It judges every number a car's reference envelope measures (default the
FF1600; the last `cargo xtask envelope --car ID` run,
`out/envelope/<ID>/run-1`; `--envelope` runs
it first, `--reference` takes the approved reference's numbers) and a
robot lap at the car's full grip (`drive lap 3 --pace grip:1`) against
its lap-time band (`data/targets/<ID>.toml`). It writes
`out/validation/<ID>/report.md` and `report.json` and fails when a band
fails or a cited source does not resolve. A car with no
`data/validation/<ID>.toml` gets the metrics without behaviours; one
with no lap band gets no grip lap. Each metric gets:

- a **status**: *failing*; *validated* (inside a reg, pub, inf or
  measured band whose sources resolve and are not of low confidence);
  *weakly sourced* (a pub or reg band citing nothing that resolves, or
  only low-confidence sources: the 0-100 km/h listings); *plausible
  only* (inside an est band: plausible for the class, **not
  validated**); *set for feel*; *behaviour check* (a policy band: the
  scenario happened, upright); *unvalidated* (measured, no band);
- its **band** (the allowed tolerance), basis and where the band comes
  from, its **margin** (how far inside the band, as a share of its width
  from the nearer edge), and its **confidence**: high for regulations and
  manufacturers', datasheets' and standards' figures, medium for
  builders' and secondary listings and physics identities, low for
  estimates, untraced bands and sources that say so;
- its **sources**, traced to the registry (S1 ... with title and link)
  or to a file and heading: the S-ids its band's text names, or the
  `[[trace]]` entries in `data/validation/ff1600.toml` for bands whose
  files cannot cite the registry.

`data/validation/ff1600.toml` also lists the model's **behaviours** (mass,
engine, steady cornering, load transfer, yaw response, braking, tyre
forces, temperatures, kinematics, steering torque, kerbs, lap time,
drag, fuel, wet grip, contact) with the metrics that speak for each and
what data would close its gap. A behaviour is *validated* only when every
number it has is; one validated number among estimates makes it *partly
validated*; a behaviour with no band is listed as a gap. `cargo test -p
xtask validation` fails on a reg or pub band with no source that
resolves, a banded metric in no behaviour, or a pattern that matches
nothing.

At APE-338 (2026-11-27): of 550 metrics, 0 failing, 6 validated (mass,
peak power, the lap at full grip, 1:55.378 in 1:51.5-1:57.5, and the
three load-transfer identities), 3 weakly sourced (0-100 km/h), 26
plausible only, 13 behaviour checks, 502 unvalidated; of 16 behaviours one validated (mass), three
partly (engine, load transfer, lap time), four plausible only (cornering,
yaw response, braking, tyre forces), one checked by behaviour rules only
(kerbs) and seven with no band (temperatures, kinematics, steering
torque, drag, fuel, wet grip, contact).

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
| S8 | EN 228 unleaded petrol, quoted on a supplier's sheet for IS EN 228:2012 ([PDF](https://inverenergy.ie/wp-content/uploads/2019/11/Petrol.pdf)) | Density at 15 degC 720-775 kg/m^3: the fuel's 0.745 kg/l is its middle. The standard itself is sold by CEN members |
| S9 | Motul, *RBF 600 Factory Line* technical data sheet, 2025-09-11 ([PDF](https://azupim01.motul.com/media/motulData/DO/base/rbf_600_factory_line_en_za_motul_48100_20250911.pdf)) | Brake fluid: dry boiling point 312 degC, wet 205 degC (3 % water). Until APE-370 the car had 216 wet, from an older "RBF600 Competition" sheet |
| S10 | *Ford Kent engine*, Wikipedia ([page](https://en.wikipedia.org/wiki/Ford_Kent_engine)) | The 1.6 crossflow: 1599 cc, 81.0 x 77.6 mm, inline four (period listings give 80.96 x 77.62 mm) |
| S11 | Kent Formula Ford 1600 engine, racecarsdirect.com advert 68538 (Paul Simms), its dyno sheet "RPM, BHP and Torque Run 1", 23 Nov 2015 ([advert](https://racecarsdirect.com/Advert/Details/68538/kent-formula-ford-1600-engine)) | **Builder's dyno sheet**, a table: 107.69 / 106.71 / 102.8 / 99.86 / 93.98 / 84.68 lb ft at 4000-6500 rpm in 500 rpm steps, 107.37 bhp at 6000. Correction factor 0.979, standard not named |
| S12 | FF1600 Engine, racecarsdirect.com advert 149365, "FF1600 Crossflow Power Chart" ([advert](https://racecarsdirect.com/Advert/Details/149365)) | **Builder's power chart** (hp against rpm, 4000-6800), read to ~1 hp: 75 hp at 4000, 100.7 at 5100, 110 at 5900, 107 at 6250, 103 at 6800. No correction stated |
| S13 | FF1600 Engine, racecarsdirect.com advert 143203, "FF1600 Power Chart", same builder as S12 ([advert](https://www.racecarsdirect.com/Advert/Details/143203/ff1600-engine)) | **Raw dyno trace** (hp against rpm, 3000-6750), read to ~1-2 hp: 61-70 hp at 3200-3750, 78 at 4000, 98 at 5000, 105 at 6000, 108 peak at 6250, 100 at 6750. No correction stated |
| S14 | Minister Power, *Formula Ford 1600 Kent engine data page* ([page](http://www.bikerhouse.com/testsite/minister2011/Engine%20Data%20Pages/ff1600_kent_DataPage.php)) | Engine builder: maximum power at 6400 rpm, maximum torque at 4200 rpm (no values) |
| S15 | Swift Racing Cars, *SC92F 1600 Kent Technical Guide* (draft, 1990s) ([PDF](http://www.swiftcooper.com/uploads/6/8/2/8/6828352/swift_sc92f_technical_guide_draft.pdf)) | **Builder's manual, FF1600 Kent.** Springs at the spring 150 lb/in front (limits 130-250), 325 rear (200-350); no motion ratios. Front and rear bars, the rear reconnected once the track is dry; a 0.65-0.70 in rear bar with the stiff bellcrank hole. Sachs dampers "Front 90/28 0.13m/s, Rear 230/90 0.39m/s" (units not stated). Corner weights equal side to side (or 5 lb heavy on the inside front); front zero droop, rear 25 +-3 mm of droop; up to 2 mm toe-in per wheel at fast circuits. Its set-up sheet (ride heights, camber) is not in the PDF |
| S16 | Van Diemen / Group Four, *Formula Zetec - Formula Continental Users Manual* (RF98-RF03) ([scanned PDF](https://www.surfaceexploration.com/documents/zetec.pdf)) | **Importer's manual for the sister Formula Zetec car** (Van Diemen pushrod chassis, 2.58 m wheelbase, 2.0 Zetec). Suggested set-up with the driver and 3 gal of fuel, by tyre (Avon FC / Avon Z / Goodyear / Hoosier): ride height front 32 / 36 / 32 / 32 mm, rear 40 / 44 / 40 / 40; camber front 2 / 3.5 / 1.75 / 1.5 deg, rear 1.5 / 2.5 / 1.25 / 1; toe 2 mm out front, 3 mm in rear (both wheels); springs 400 front, 800 rear (900 Avon Z) lb/in; bars 5/8 in front at 50 %, 1/2 in rear at 5 mm. No weights, motion ratios or damper settings |
| S17 | "Achieving a Handling Balance, Formula Ford 1600", firmtec.wordpress.com, 12 Jul 2015 ([blog](https://firmtec.wordpress.com/2015/07/12/achieving-a-handling-balance-formula-ford-1600/)) | A racer's Mondiale M89S on ACB10s: 400 lb springs front and rear as delivered, then 425 rear and 450 front; both bars in their softest holes. **Secondary** |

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
club pads. No FF1600 brake drawing or pad friction data is published, so
the cooling coefficients and the friction curve are **[est]**; the disc and
pad sizes came from AP's Formula Ford caliper with APE-382 (below). The pedal force and balance bar were set so full pedal with the
pads in their window gave the 2150 N m, 60 % front that the car was
validated with (`Car::new`, which the validation uses, starts the brakes
warm in the window: 100-0 km/h 34.00 m before and after). APE-375 (below)
replaced the master cylinders, bar and pedal ratio with published sizes
and a balanced bar.

What is new and not validated: the pads' cold bite (0.37 at 20 degC
against 0.45 in the 200-550 degC window: 82 %) and fade (0.26 by 850
degC), and the discs' temperatures: 342-535 degC at the fronts (mean
449), 284-434 at the rears (mean 368), over settled robot laps of
Zandvoort (`drive lap 8`, laps 4-8; APE-382). The fluid's boiling points are Motul RBF 600 Factory Line's
(S9). A real car's disc temperatures (thermal paint or an IR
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

The FF1600 steers through its rack: the pinion moves the rack, the rack
the tie rods' inner joints, so the gear's change with lock, the Ackermann
and the bump steer at lock come from the hardpoints. `[steering] ratio`
(on centre) and `ackermann` (at the lock) are derived and checked at load.
The rack travel (62.5 mm per turn) and the steering arms are **[est]**:
APE-73's arms (joint 110 mm inboard of the patch) steered anti-Ackermann
through the rack (-1.3 to -2.1), so the arm's joint was moved 26 mm
outboard of the steering axis for the file's 0.5, the rack ends re-placed
for the flattest bump steer.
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
braking, 0.04 deg/kN camber; rear 0.01 / 0.01 / 0.03 (road cars on
rubber bushes give ~0.1-0.3 deg/kN of toe). The bump rubbers damp with
their rate, 50 N s/m as they touch, from a loss factor of ~0.2 at the
wheel hop. The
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
deg of toe per 100 N m of one wheel's kingpin moment. The front
`[front.compliance]` toe that APE-237 had put on the rack's mounts moves
here: 0.03 / 0.02 -> 0.01 / 0.01 deg/kN (lateral / braking). On the 2 deg
skidpad the FF1600's rack yields 0.13 mm, 0.09 deg
of road wheel (0.74 deg of rim): rim to wheel 8.38:1 against 7.99 rigid.
Understeer gradient 0.37 -> 0.53 deg/g, step-steer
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

## Engine torque curve from dyno sheets (APE-378)

The Kent's full-throttle torque curve was a hand-drawn shape (138 N m at
4500 rpm, 80 kW at 6500). Published race-FF1600 dyno data turned up in
three builders' sale adverts, the only full curves found: no magazine
test or builder's data page gives one (S7 and S14 give only the peak's
rpm; forum quotes of 99-117 bhp come without a curve). S11 is a table of
torque and power; S12 and S13 are power charts, read off to about 1 hp
and turned into torque, `T = P / omega`. From 4000 to 6500 rpm the three
agree within 7 N m of their mean at every point, and the curve is that
mean **[inf]**:

| rpm | S11 | S12 | S13 | Curve (N m) | Before |
|-----|-----|-----|-----|-------------|--------|
| 3500 | | | 134 | 134 | 125 (interpolated) |
| 4000 | 146.0 | 133.5 | 139.3 | 140 | 132 |
| 4500 | 144.7 | 136.1 | 142.8 | 141 | 138 |
| 5000 | 139.4 | 140.4 | 139.6 | 140 | 137 |
| 5500 | 135.4 | 133.9 | 132 | 134 | 133 |
| 6000 | 127.4 | 128.8 | 125 | 127 | 127 |
| 6500 | 114.8 | 114.9 | 111 | 114 | 118 |
| 7000 | | | | 100 | 105 |

The 7000 rpm point extends the 6000-6500 fall so that the limiter (6800)
sees S12 / S13's ~106 N m at 6750-6800. Below 3500 nothing is published
(S13 starts at 3000 with a transient), so 1000-3000 rpm stays **[est]**
(3000 raised 118 -> 128 N m to meet S13). Peak power is now 79.8 kW
(107 bhp) at 6000 rpm, where the sheets give 107-110 bhp at 5900-6250;
peak torque 141 N m at 4500 rpm (S14 says 4200). What remains uncertain: the
sheets' correction standards are not stated (S11 applies 0.979), the
charts may be in metric hp (1.4 % less torque), and engines differ by
builder and by dyno ("one dyno's 106 bhp is another's 110").

Before -> after (`cargo xtask ab main lap chassis-rig scenario:ff1600_launch`):

| | Before | After |
|-|--------|-------|
| Peak power | 80.3 kW at 6500 rpm | 79.8 kW at 6000 rpm |
| 0-100 km/h, validation (upshift 6500) | 5.22 s | 5.12 s |
| 0-50 / 0-160 km/h, chassis-rig | 2.62 / 11.51 s | 2.55 / 11.38 s |
| Top speed after 40 s | 196 km/h | 196 km/h |
| `ff1600_launch` 0-100 / 0-60 km/h | 5.126 / 3.005 s | 5.037 / 2.926 s |
| Zandvoort robot laps 1 / 2 / 3 (`drive lap 3`) | 125.66 / 121.70 / 120.86 s | 125.17 / 121.29 / 120.47 s |

The rest of the validation table is unchanged. Provenance: 2 reg, 8 pub,
7 inf, 443 est, 19 model (the curve est -> inf). A dyno run of a sealed
Kent from 2500 rpm, with its correction standard, would replace the low
end and settle the correction.

## Chassis set-up against published sheets (APE-379)

The FF1600's handling set-up values were checked against every published
FF1600 set-up sheet or builder's manual we could find. Only three are
usable: Swift's SC92F Kent guide (S15), Van Diemen's manual for the
sister Formula Zetec car (S16) and a racer's blog on a Mondiale (S17).
Nothing found in them could be entered: they give springs at the spring
but no motion ratios, bars by size and lever setting but no rates, and
no weights. So **no value changed** and every one stays **[est]**; the
provenance entries now cite what each was checked against.

| Parameter | Ours | Published | Verdict |
|-----------|------|-----------|---------|
| Weight on the front | 40 % | nothing (S15: equal corner weights side to side) | not found |
| CG height | 0.30 m | nothing | not found |
| Wheel rates | 35 / 40 kN/m (ride 3.2 / 2.75 Hz) | springs at the spring: S15 150 / 325 lb/in (26 / 57 kN/m: 2.8 / 3.3 Hz if the motion ratio were 1), S16 400 / 800, S17 400-450 / 400-425 | can't infer without a motion ratio; Swift's and Van Diemen's rear springs are about twice the front's, ours 1.14 at the wheel |
| Dampers | 1800 / 2700, 2000 / 3000 N s/m at the wheel | S15 Sachs "90/28 at 0.13 m/s" front, "230/90 at 0.39 m/s" rear, units not stated | can't compare |
| Anti-roll bars | front 10 kN/m, rear 5 kN/m since APE-380 (none before) | S16 5/8 in front at 50 %, 1/2 in rear at 5 mm; S15 rear bar connected in the dry; S17 both bars | rates not published; the rear is a 1/2 in bar's rate with assumed levers **[est]** (APE-380, below) |
| Static camber | -1.5 / -1.0 deg | S16 1.5-2 / 1-1.5 deg by tyre (Hoosier 1.5 / 1.0, Avon Z 3.5 / 2.5) | inside the sister car's baselines |
| Ride height | ~40 mm (bump rubbers' gap) | S16 32-36 front, 40-44 rear | not a parameter of the model (it follows from the geometry); the builders run 8 mm of rake |
| Toe | -0.107 / +0.154 deg a wheel (+ = in) since APE-381 | S16 2 mm out front, 3 mm in rear (both wheels); S15 up to 2 mm in per wheel | **[inf]** from S16 across the tire's diameter (APE-381, below) |
| Unsprung mass | 14 / 16 kg | nothing | not found |

Searched and not usable: formulaford.tech (Robby Bork Racing's set-up
notes, the domain is gone); forum threads on apexspeed, tentenths and
vcmc.ca that refused fetching (their search excerpts quote RF89 springs of
200 / 225 lb/in with a ~0.5 rear motion ratio, and "top US Formula Ford
runners" at 300 / 430 lb/in at the contact patch, unverified); the Mygale
M13-SJ manual (the winged EcoBoost car); a Reynard Formula Continental
post; a TU/e report (a Formula Student car). The Ray, Spectrum and modern
Van Diemen FF1600 set-up sheets are not public.

Before -> after: the validation table, the envelope's metrics and the
Zandvoort laps are unchanged (no value moved); the envelope reference is
re-saved for the provenance file's new SHA-256. What would close the gap:
a real FF1600 on corner-weight scales with a tilt test or a pendulum
for the CG, and a motion-ratio measurement (wheel against spring travel
on the jig), which would turn S15's springs into wheel rates **[inf]**.

### Brake balance and pedal (APE-375)

Published: Reynard's 83/84FF manual fits a 0.625 in master cylinder to
the front brakes and 0.70 in to the rear (S18; the 88F's front is 5/8 in,
S19); AP Racing's CP2505, the cast-iron two-pot caliper listed for
Formula Ford, has 41.3 mm pistons and takes a 254 x 7.1 mm disc (S20).
Ours had 5/8 in at both ends and the same front piston; the rear
cylinder is now 0.70 in **[pub]**. Not published for an FF1600: a
balance-bar setting, the pedal ratio, the pedal force and the rear
caliper. (The discs are 10 mm thick here: APE-382.)

The bar **[inf]** is set as a driver sets it, the fronts locking just
before the rears at the limit. Swept on the rig (100-0 km/h, the best
constant pedal in steps of 0.01, a strong pedal so the limit is in
reach): the rears lock first up to 52.8 % of the torque on the front, the
fronts from 53.9 %; the stop is shortest at 54.9 % (27.4 m, 1.45 g), a
bar of 0.41 with these cylinders. The old 60 % stopped in 31.1 m at its
best. The pedal ratio **[inf]** puts the limit at the 50 kgf (490 N)
that HP Academy gives as a race car's design pedal force (S21, a general
guide, 20-80 kg): 4.25:1 (3.5 [est] before), inside the 3:1-6.5:1 race
pedal boxes run. The full-pedal force stays the driver's hardest push,
557 N [est]: the limit is at 88 % of the pedal.

Before -> after (chassis-rig, `Car::new`'s warm brakes):

| | before | after |
|-|-|-|
| front share of the brake torque | 60.0 % | 54.9 % |
| line pressure at full pedal, front / rear | 51.0 / 47.5 bar | 49.0 / 56.3 bar |
| 100-0 km/h, best constant pedal (0.05 steps) | 31.12 m at 0.80, 1.26 g | 28.22 m at 0.85, 1.40 g |
| 100-0 km/h, full pedal | 34.01 m, 1.13 g | 35.25 m, 1.05 g |
| 30-0 m/s full pedal: first lock | FL at 245 ms | FL at 291 ms |
| `ff1600_braking` on Zandvoort's straight | 33.90 m, 1.14 g (full pedal) | 29.65 m, 1.32 g (pedal 0.85) |
| Zandvoort lap 3 (robot) | 2:00.485 | 2:00.484 |
| lap 3 discs front / rear, mean | 426 / 290 degC | 398 / 323 degC |

### Rear anti-roll bar (APE-380)

Every published set-up runs a rear bar in the dry, so the FF1600 has
one: 5.0 kN/m per wheel of left-right travel difference **[est]**. No
rate is published; it is a 1/2 in solid steel bar (S16's size): G J =
79 GPa x pi (12.7 mm)^4 / 32 = 202 N m^2, over an assumed 0.45 m between
its arms (448 N m/rad), 0.15 m arms and a 0.5 motion ratio from the
wheel: 448 x 0.5^2 / 0.15^2 = 5.0 kN/m. The front's 10 kN/m as a 5/8 in
bar with the same levers would be 12 kN/m. Before -> after: roll
gradient 0.87 -> 0.81 deg/g, ramp-steer grip 1.322 -> 1.326 g, skidpad
1.309 -> 1.314 g, step-steer overshoot 13.5 -> 12.6 % (rise 61 -> 62 ms);
the understeer gradient stays 0.61 deg/g (0.1-0.4 g, where the tires'
load sensitivity is too weak for the roll-stiffness split to move it);
Zandvoort lap 3 2:00.483 -> 2:00.485.

### Discs and pads (APE-382)

AP Racing's CP2505, the two-pot cast-iron caliper it lists for Formula
Ford, "suits Ø254mm x 7.1mm solid disc" (S20), and its pad is the
CP2195D38: 38.4 mm deep, 22.4 cm^2 (S26). The discs were 10 mm thick, 2.4
kg **[est]**. The mass is now **[inf]** from DBA's catalogue (S25): its
254 x 9.65 mm solid Formula Ford disc weighs 2.06 kg (its 248 x 7 mm one
1.45 kg), so 1.52 kg at 7.1 mm, 760 J/K at 500 J/(kg K) (1200 before).
That mass as a plain ring runs from 254 to 164 mm: 0.065 m^2 of faces and
rim to radiate and cool (0.074), the convection scaled with it **[est]**.
The pad centred on DBA's 42 mm swept band puts the effective radius at
106 mm (105 for 45 mm pads [est]). Pad wear per megajoule rises by 30 /
22.4 (the same Archard volume on a smaller pad).

| | before | after |
|-|-|-|
| 20 stops from 155 km/h, front disc peak (stop 20) | 707 degC | 766 degC |
| the same, friction / decel on stop 20 | 0.811, 0.898 g | 0.708, 0.806 g |
| wet fluid, worn pads: first stop with vapour, pedal on the floor from | 12 (1.2 cm^3), 13 | 11 (1.9 cm^3), 12 |
| Zandvoort lap 3, front / rear discs mean | 397 / 322 degC | 448 / 365 degC |
| laps 4-8, front / rear discs mean (range) | 405 (337-460) / 331 degC | 449 (342-535) / 368 degC |
| lap 8 front pad wear per lap | 58.9 um | 96.0 um |
| Zandvoort lap 3 / lap 8 (robot) | 2:00.48 / 1:59.30 | 2:00.47 / 1:59.29 |

AP lists the pad 10.5 mm thick without saying whether the backing plate is
in that; the model's 12 mm of friction material **[est]** stays.

### Static toe (APE-381)

The car file takes `static_toe_deg` per axle (+ = toe-in on both
sides), set with the tie rod at ride height: the linkage, bump steer and
compliance turn the wheel from it. The FF1600 has S16's baseline for the
sister Formula Zetec car, 2 mm out at the front and 3 mm in at the rear
over both wheels, turned into an angle across the tire's diameter (533 /
559 mm): 0.107 deg out a front wheel, 0.154 deg in a rear one **[inf]**.
Measured across the 13 in rim it would be about 1.6 times as much; S16
does not say where it measures. Before -> after: understeer gradient
0.53 -> 0.61 deg/g, step steer 63 -> 61 ms rise and 13.0 -> 13.5 %
overshoot, maximum lateral 1.323 -> 1.322 g, Zandvoort lap 3 2:00.473 ->
2:00.483.

## Tire temperatures against published windows (APE-374)

The FF1600's tires run cold at Zandvoort: on the robot's laps (`drive
lap 8`, air 20 degC, road 25 degC) the surface averages 40/45 degC front /
rear on lap 3 and 45/52 by lap 8, the bulk of the tread (the carcass
node) 40/46 and 49/56, still rising ~0.7 K a lap. Jacob's logged session
(141 s from cold) warms no faster than the robot's first lap.

Published:

| Source | Tire | Window |
|--------|------|--------|
| S22 Nova / Avon brochure 2025-26 | ACB10, compound A29 "very hard", for Formula Ford | 70-110 degC, best ~85-105 (read off the chart) |
| S23 Avon track tyre guide | Avon circuit tyres | grip 60-90 degC, not over 110; measured as bulk at the base of the tread, not the surface |
| S24 Formula Vee tyre pack | Dunlop CR82 club cross-ply | 65-90 degC, within 5 degC across the tread |

No pyrometer readings from an FF1600 on track were found, nor Avon's
ACB10 pressures (a forum snippet's "19 psi hot" could not be opened).

So our window (optimum 65 degC on the surface **[est]**) is ~30 K below
the ACB10's, and the model's tires run ~20-30 K below even the bottom of
the published one. The heat balance was checked against the racing-tire
thermal literature (Farroni et al.'s TRT model and others, by search):
they put the tread's forced convection at ~100 W/(m^2 K) (a Nu =
0.0239 Re^0.805 correlation) and the tire-road contact at 12,000-30,000
W/(m^2 K); ours are ~55 (1.5 + 0.8 v^0.8 W/K over 0.25 m^2 at 30 m/s) and
~830 (10 W/K over a ~0.012 m^2 patch). The cooling is not too strong, if
anything too weak: cutting the convection to a quarter would take the
bulk to 76/90 degC by lap 8, but against the published coefficients. The
missing part is heat input (the carcass's hysteresis under load and slip:
the model puts only rolling resistance and 24 % of the slip power into
the bulk), which no published data here pins down: APE-383.

With the published window and today's heat balance, the tires would sit
at the 8 % grip floor all session (robot lap 3 +0.09 s). Jacob chose to
keep the 65 degC window until APE-383 finds the heat; nothing changed in
the car. Sources S22-S24 are in the provenance file.

### Heat input against the literature (APE-383)

`drive lap` now prints each lap's heat budget per tire, front | rear:
what comes in (slip heat into the surface + into the carcass + rolling
hysteresis) and what leaves (air from the surface + from the carcass +
road + rim), from `Thermal::step`'s `HeatFlows`. On robot lap 8 before
APE-383: in 461 + 198 + 416 W, out 378 + 436 + 165 + 63 W at the front;
727 + 312 + 659 W in, 590 + 688 + 282 + 95 W out at the rear (about 1.1 and
1.7 kW, lost at ~39 W/K: a passenger tire on a motorway, ~1.4 kW of
rolling loss at ~25 K over the air, is about the same).

What the literature gives, and what it does here (lap 8, surface /
carcass, front | rear):

| change, each on top of the one above | lap 8, front \| rear | |
|-|-|-|
| before | 45/49 \| 52/56 degC | |
| Wong's bias-ply rolling resistance, as a constant 0.020 (S28) | 50/58 \| 57/68 | heat in |
| and TRT's tread convection, 2.2 x ours (S27) | 40/52 \| 46/62 | cooling |
| and the published road contact, ~110 / 140 W/K (ours 10 / 12) | 31/47 \| 33/54 | cooling |
| all of it at the grip limit (`--pace 1.35`) | 35/53 \| 38/62 | |

The published cooling is stronger than ours: TRT's forced convection on
the tread, h = (k/L) 0.0239 Re^0.805 with L = 1/(1/D + 1/W), is 7.0
v^0.805 W/(m^2 K) on the front (b = 1.79 W/K over its 0.25 m^2 against
our 0.8), and the tire-road contact of 12,000 W/(m^2 K) (Tremlett &
Limebeer; Cattani et al., Appl. Sci. 13(21) 11996, 2023: sqrt(lambda C v / FL) gives 13,900 at 35 m/s
over a 94 mm patch) in series with the 0.5 mm skin's own conduction is
~110 W/K at the front. With them the tires would run colder than they do.
No published heat term makes up the difference: the only fit with enough
carcass heat is West's to F1 telemetry (S27, Q2 = p2 u mc / D (...),
p2 from 0 to 0.0125 over the four tires), too loose to carry over. Jacob
chose to implement the heat terms the literature supports and keep the
cooling and the 65 degC window as they were:

- **Rolling resistance grows with speed** (`structure.rolling_resistance_speed`):
  Wong's fit to bias-ply car tires, fr = 0.0169 + 0.19e-6 V^2 (V in
  km/h, measured to 150; S28), 0.0169 + 2.46e-6 v^2 in m/s (0.012 at any
  speed before). It is drag too: the car loses the heat it makes.
- **The carcass loss works on the horizontal forces too**
  (`structure.hysteresis_force_share`): on Fz + 0.1 (|Fx| + |Fy|), Kelly &
  Sharp's carcass damping heat with Tremlett & Limebeer's anisotropy
  (k1 = k2 = 0.1, k3 = 1; S27), faded in over the first 1 m/s of rolling.
  Its scale is the rolling resistance.

Before -> after (robot, Zandvoort, air 20 degC, road 25 degC):

| | before | after |
|-|-|-|
| lap 3 tire surface / carcass, front \| rear | 40/40 \| 45/46 degC | 44/48 \| 51/57 degC |
| lap 8 | 45/49 \| 52/56 degC | 51/60 \| 59/72 degC |
| lap 8 rolling heat a tire, front \| rear | 416 \| 659 W | 765 \| 1243 W |
| lap 8 lowest thermal grip, front \| rear | 0.980 \| 0.988 | 0.987 \| 0.993 |
| lap 3 / lap 8 time | 2:00.476 / 1:59.295 | 2:00.959 / 1:59.499 |
| tire-rig warm-up, 2 deg at 25 m/s, 240 s (surface / carcass) | 47.3/44.3 degC | 50.9/51.2 degC |

The bulk is 11-16 K warmer by lap 8 but still under the ACB10's 70-110
degC (best 85-105): the window stays at 65 degC. At the grip limit
(`--pace 1.35`, where the robot leaves the track on most laps) its clean
laps 4-6 reach 62-69 / 75-83 degC in the bulk. The rest of the heat is
open (APE-385).

### Into the window, set for feel (APE-385)

Most of the missing heat was the robot: it drove at 1.1 g, 83 % of the
FF1600's 1.32 g. Driven at its grip (`drive lap --pace grip:1.0`, which
APE-442 made possible without leaving the track), the bulk reached 65 / 76
degC by lap 8: the rear inside the ACB10's 70-110, the front 5 K short,
and lap 3 at 52 / 60.

Brake heat into the rim and the gas (APE-87) is not it: the disc's 0.8
W/K into the hub holds a rim ~12 K over the air at a 400 degC front disc,
still colder than the tire, so it only sinks ~40 W less.

The rest is set for feel (the single-seater ladder's cars are tuned for
it; `[feel]`, a provenance kind since APE-385): the carcass loss's share
from the horizontal forces, `structure.hysteresis_force_share`, 0.1 (a
road tire's, S27) -> 0.8. A treaded racing tire's tall blocks and
high-loss compound deform under the horizontal forces nearly as much as
under the load; the heat goes where the car works its tires (corners,
braking, traction) and it is drag too, so the energy balances. Robot laps
at Zandvoort, air 20 degC, road 25 degC (bulk front / rear):

| | k 0.1 | k 0.8 |
|-|-|-|
| at its grip: lap 3 bulk | 52 / 60 degC | 61 / 75 |
| lap 5 | 61 / 71 | 71 / 89 |
| lap 8: surface, bulk | 56/65 \| 63/76 | 61/76 \| 73/96 |
| lap 8 hot pressure | 167 / 174 kPa | 174 / 186 |
| lap 8 lap time | 1:56.830 | 1:57.951 |
| default robot (1.1 g): lap 3 bulk | 48 / 56 | 56 / 71 |
| lap 8 bulk, lap time | 60 / 72, 1:59.922 | 71 / 91, 2:00.715 |

Driven at its grip, the rear is in the window by lap 3 and the front by
lap 5; the grip factor goes 0.976 / 0.982 on lap 1 to 0.996 / 0.998 by
lap 3. The rear's surface runs 8 K over the 65 degC optimum by lap 8 and
its hot pressure 13 % over 165 kPa, so its grip eases to 0.988: about 10
kPa less cold pressure at the rear would hold it (a setup choice, not
made here). The extra loss costs ~1.1 s a lap at the limit and ~0.8 s at
1.1 g; the robot's lap windows moved with it. Cooling and the window are
as before: the published cooling (TRT's convection, the road contact)
would need about three times the heat for an optimum at ~95 degC.

## Tire surface in a burnout (APE-369)

Held at full throttle against a fence, the FF1600's inside rear spins at
the limiter and takes ~70 kW of slip. The tire's surface skin, cooled
only by the carcass, the air and the road (~85 W/K), ran away by ~45 degC
a second and broke the 900 K invariant in 14 s. Rubber decomposes long
before: tire oils smoke from ~160-250 degC, whole-tire pyrolysis starts
at ~285 degC in thermogravimetry and SBR's main peak is ~470 degC
(Mettler Toledo's TGA note); the pyrolysis is endothermic (~0.41 MJ/kg of
tire, a 2015 kinetics study) and the smoke carries the heat away. A FLIR
camera on a road car's burnout read 19 -> 160 degC in 5 s (Engineering
Explained); no measurement of where a burnout's surface levels off was
found.

The surface now has a one-sided sink above `decomposition_temperature_c`
(285 degC **[est]**), `decomposition_conductance` W per kelvin over it:
5 kW/K **[model]**, the slope of a mass-loss rate that doubles every
~10 K (Arrhenius, E ~180 kJ/mol) at the ~70 kW a spinning rear can take.
`data/scenarios/wall_burnout.toml`: pinned at the limiter the surface
holds 291 degC; the peak, 306 degC, comes as the car spins into the fence
and its own kinetic energy slides off through the tires. Nothing at
racing temperatures reaches the onset: the laps, scenarios, rigs and
validation are bit-identical.

## Reference envelope v1 (APE-372)

The V1 car is frozen as a reference envelope,
`data/reference/ff1600_v1.toml` (governed). `cargo xtask envelope` runs
its cases headless and judges 376 named metrics against it: chassis-rig
(75, among them the validation table below), tire-rig front and rear (56
each), ffb-replay hands-off (22) and parking (17), `drive lap 3` at
Zandvoort (119: times, sectors, the rim torque per lap of APE-371, tire
and brake temperatures) and the four `ff1600_*` scenarios (31). The set-up
is frozen by SHA-256 (car, tires, wheels, this provenance file, the track
and the scenario specs) and so are the conditions: air 20 degC, road 25
degC, dry, no fuel, new pads, fresh fluid, tires and brakes at ambient,
the default robot. 22 metrics carry a band with its basis (the 9 targets
below and 13 scenario assertions) and fail outside it; the other 354 are
the V1 car's own numbers, a regression reference and not truth: a value
that moves needs review. `--twice` checks that two runs agree bit for
bit (they do: 0 of 376 differ).

APE-377 added a case, `lap_kerbs` (131 metrics): the same three laps on a
racing line that runs onto Zandvoort's kerbs (`drive lap 3 --kerbs 0.4`:
where there is a kerb the line's band widens so the wheels on its side go
up to 0.4 m past the asphalt's edge, at most half the kerb's width,
ramped in and out over 10 m at its ends). The default line keeps its
outer wheels 0.45 m inside the edge and never touches a kerb, so the
`lap` case's kerb split of the rim torque is empty; this one's is not.
Its kerb steps carry a policy band (at least one: the case happened).
518 metrics in all, 0 of 518 differ over `--twice`.

| `lap_kerbs`, laps 1 / 2 / 3 | |
|---|---|
| lap time | 2:06.644 / 2:02.705 / 2:01.907 (default line 2:06.438 / 2:02.522 / 2:01.748) |
| time with a front wheel on a kerb | 7.13 / 7.15 / 7.12 s |
| on kerbs: peak \|T\| | 14.79 / 15.09 / 15.90 N m |
| on kerbs: p99 / peak slew | 849 / 1238, 850 / 1248, 868 / 1273 N m/s |
| on kerbs: largest 10 ms step | 7.09 / 6.98 / 7.21 N m |
| on kerbs: spikes (> 5 N m in 10 ms) | 20 / 18 / 24 (the whole lap 20 / 18 / 25; default line 0) |
| closest to the limits; outermost tire | 0.96 m inside; 0.58 m past the edge (default 1.70 m; 0.16 m inside) |

The plan predicts the kerb line 0.23 s faster (1:59.219 against
1:59.453) but the robot laps it 0.16 s slower (APE-444): the speed plan counts a
kerb's grip and bumps as asphalt's.

APE-467 added a case, `manoeuvres` (30 metrics): `chassis-rig manoeuvres`,
the step steer, frequency response, steady state, load transfer, braking,
acceleration and tire peaks of docs/MANOEUVRES.md. Its 21 bands come
with the run (basis and source from `data/targets/manoeuvres/ff1600.toml`,
now a frozen input) and fail outside it; any of the 30 that moves needs
review, so a 1 Hz yaw phase going from 9.9 to 14 deg is no longer silent
while it stays in band. 549 metrics in all, 0 of 549 differ over
`--twice`; no other case moved.

## Lap time at Zandvoort (APE-351)

The FF1600's first target band, and the first of the single-seater
ladder's: a flying lap of Zandvoort's Grand Prix layout (4259 m, the
banked layout since 2020) by a quick driver. It lives in
`data/targets/ff1600.toml` (governed), one file per car, one `[[lap]]`
band per track, each tagged reg, pub, est or feel.

Published times: the Historic Monoposto Racing meetings at Zandvoort in
2023 run FF1600s in three divisions by age. Division 3 holds the late-80s
cars (Van Diemen RF87 / RF88), the closest to our car. Best laps from the
official timing sheets (Time Service BV, getraceresults.com, provisional
results "per class"):

| Meeting, session | Driver, car | Best lap |
|---|---|---|
| Summer Trophy, 14-16 Jul 2023, qualifying 1 | Haeckel, Van Diemen RF88 | 1:51.890 (137.0 km/h) |
| Trophy of the Dunes, 15-17 Sep 2023, race 1 | Haeckel, Van Diemen RF88 | 1:52.779 |
| Summer Trophy, race 2 | Haeckel, Van Diemen RF88 | 1:53.759 |
| Voorjaarsraces, 14-16 Apr 2023, race 2 | Leuber, Van Diemen RF88 | 1:54.862 |
| Summer Trophy, race 2 | Waalewijn, Van Diemen RF88 | 1:55.056 |
| Summer Trophy, qualifying 1 | Hauschulte, Van Diemen RF87 | 1:55.897 |
| Trophy of the Dunes, race 1 | Hauschulte, Van Diemen RF87 | 1:56.492 |
| Voorjaarsraces, race 2 | Hauschulte, Van Diemen RF87 | 1:57.286 |

Division 2 (late-70s and early-80s cars: PRS RH02, Van Diemen RF80,
Crosslé 32F) best 1:54.221 to 1:55.907, and Division 1 (Lotus 69F,
Merlyn Mk11A, late 60s) 1:58.883 to 2:00.574. The band, `[pub]`:
**1:51.5 to 1:57.5**, the Division 3 spread rounded out. A modern Kent
FF1600 driven by a national front-runner would sit at its fast end or a
little under it. The sheets do not give the tires or the weather.

The robot's laps (`drive lap 3`, 20 degC air, tires from ambient) are
robot pace, not driver pace:

| Run | Lap 3 | Its plan predicts |
|---|---|---|
| default, cornering at 1.10 g (0.832 of the car's grip, APE-438) | 2:00.761 | 1:59.499 |
| `--pace grip:1`, at the car's ramp-steer limit, 1.31 g | **1:56.459** | 1:54.000 |

The band judges the car at the second: `drive lap` prints the band and
where the best valid lap sits ("lap band at zandvoort: ..."; `lap_band_s`
in `--summary`), and `cargo test -p apex-drive` (the library track test)
drives the car at `--pace grip:1` and fails if its best lap of three
leaves the band. The default robot lap is 3.3 s over it, as it is meant
to be: it keeps a margin, and its robot lap window (`[[robot_lap]]` in
`data/targets/ff1600.toml`) is the regression check for it.

What the gap means. At the car's full grip the robot laps 1:56.459,
inside the band and 4.6 s off the fastest RF88; its plan for the same
grip, 1:54.000, sits in the middle of the band. So the car itself, as far
as one lap time can tell, is not too slow: the gap to a quick driver is
mostly how the robot drives it (2.5 s between its plan and its lap,
APE-459), then what the plan leaves out and a driver uses: the full width
of the track and the kerbs (the plan keeps its line 1.21 m inside the
edge; APE-444's kerb line is 0.2 s faster), trail braking into the
corners, and tires fully in their window (grip 0.997 / 0.985 of peak by
lap 3). Nothing here points at a fault in the car's model, so nothing is
tuned to the time. What would close it: the robot reaching its own plan
(APE-459), a lap by Jacob on the wheel, and, better than a lap time, a
logged lap of a real car (speed trace per corner).

## Validation targets and results

The manoeuvre suite (`chassis-rig manoeuvres`, docs/MANOEUVRES.md,
APE-337) goes further than these targets. It covers ISO 4138 steady
state, the ISO 7401 step steer and frequency response, load transfer
against Newton, and the tires' slip curves, each with its own band and
plots.

Measured by `apex_vehicle::validation::measure` at 1 kHz (chassis-rig, 2026-11-17):

The car is measured as its `[mass]` weighs it: with driver, the fuel tank
(APE-189) empty, as ballasted to the minimum after a race. The rig gives
it no fuel, so the table is the same with the tank in the file.

| Target | Band | Basis | Result |
|--------|------|-------|--------|
| Mass with driver | 500-510 kg | reg (S1, S2) | 500 kg |
| Peak engine power | 75-87 kW | pub (S3 105 PS, S4-S6 110-116 hp) | 79.8 kW at 6000 rpm (dyno-sheet curve, APE-378; 80.3 at 6500 before) |
| 0-100 km/h (full throttle, upshift 6500 rpm) | 4.8-6.5 s | pub, low confidence (S5 ~6.0 s, S6 0-60 mph 5 s) | 5.12 s (5.22 before APE-378) |
| Max steady lateral, ramp steer at 72 km/h | 1.2-1.5 g | est: no aero, mu 1.3-1.45 | 1.33 g |
| Understeer gradient, 0.1-0.4 g | 0-1.5 deg/g | est: stable club setup | +0.61 deg/g (steering stiffness, APE-252; static toe, APE-381; +0.44 rigid) |
| Step steer 3 deg at 90 km/h, yaw rate 90 % rise | 40-150 ms | est | 62 ms |
| Step steer yaw rate overshoot | 0-30 % | est | 12.6 % |
| 100-0 km/h, best constant pedal (APE-375) | 26-36 m | est: v^2 / (2 mu g), mu 1.1-1.5 | 28.22 m (pedal 0.85) |
| Mean decel 90-20 km/h, best constant pedal (APE-375) | 1.1-1.55 g | est | 1.40 g |

Until APE-375 the two braking targets judged the stop at full pedal
(34.01 m, 1.13 g with the fronts locking). With the bar balanced a
full-pedal stab past the limit locks all four wheels and measures the
tires sliding (35.25 m, 1.05 g); it is still measured, unbanded
(`validation.braking_distance_100`, `mean_braking_decel`).

**Not validated, for lack of public data:** published skidpad g, step-steer
response and braking distances for a real FF1600. The lap time at
Zandvoort has a published band (APE-351, "Lap time at Zandvoort" above). Top speed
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
