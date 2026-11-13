# Roadmap

Physics first. A sim is judged by how it feels, and rendering can wait until
there is something worth seeing.

First target car: a Formula Ford 1600-class single-seater. Open wheels, no
wings, so the suspension and tires are exposed. It has a manual H-pattern
gearbox and modest power, and it's honest to drive.

Target hardware: SIMAGIC Alpha EVO direct-drive wheelbase (DirectInput FFB,
1 ms sample period), PurrPRO Formula pedals, Windows. No VR.

## Phase 0: Foundations ✅ (started)
- [x] Cargo workspace, lints, release profile tuned for profiling
- [x] Deterministic fixed-step clock (integer ns accumulator)
- [x] Telemetry channels and recorder, CSV export
- [x] f64 vector math
- [x] Live telemetry streaming (APE-14, `apex_core::telemetry::stream`):
      `drive` and `drive preview` send every physics step (1 kHz, the log
      channels: 26 then, 34 since tire temperatures and pressures) over
      UDP to localhost:47474 (`--no-stream`, `--stream-port`). The physics
      thread only pushes into a 512-row single-producer ring (atomic
      stores, no lock, allocation or system call); a `telemetry` thread
      sends, and a full ring drops the row and counts it. Rows carry
      sequence numbers, so overflow and UDP loss show as gaps; the channel
      list is resent every second, so a plotter can join late.
      `drive preview` 20 s: 19 999 rows sent, 0 dropped, 0 lost;
      row + push 1.1-1.2 us per step; physics busy per loop p50 5-7 us,
      p99 17-21 us with or without streaming (run-to-run noise is larger
      than the difference); input -> force write p50/p99 2.07/3.27 ms either
      way. Tests: protocol round trip bit-exact, torn rows impossible under
      a racing producer, full ring drops without blocking, localhost loop
- [x] `tools/telemetry-plot`: live strip charts (D3D12 overlay), one strip
      per channel (`telemetry-plot steering_torque ffb_output ...`, default
      six), 10 s window, each pixel column drawn min to max so a one-sample
      spike at 1 kHz is never lost; stream/rate/received/lost status line;
      Space pauses. `--headless S` prints counts and min/max/last without a
      window (late join during `drive preview`: 4053 rows in 4.0 s, 0 lost,
      947 discarded before the schema arrived); `--shot` saves a PNG
- [x] Quaternion / rigid-body transform types (`apex_core::math`): `Quat`
      gains Shepperd matrix -> quaternion (`from_mat3`, every branch incl.
      180 deg), the log map (`to_rotation_vector`, shorter way round),
      `angle`/`angle_to` (atan2, resolves 1e-12 rad), `inverse`,
      `try_normalized`, `inverse_rotate`, `slerp`, and `integrate`
      (body-frame rate, `q * exp(w dt)`) / `integrate_world`. New
      `Transform` (rotation + translation): point/vector maps both ways,
      `inverse`, composition. Tests: matrix round trip worst 1.6e-15 rad over
      515 rotations; 10 000 steps of a constant 1 rad/s spin end 1.1e-14 rad
      from exact; coning motion integrated with the start-of-step rate is
      first order (1.27e-3 -> 6.35e-4 rad at dt 1 -> 0.5 ms), midpoint rate
      second order (3.6e-7 -> 9.1e-8); an hour at 1 kHz of random tumbling
      keeps |q| within 3.3e-16 of 1. The car already kept its orientation as
      a `Quat`; adopted where the arithmetic is identical (`Car::pose`,
      `Quat::integrate` in the step, autopilot, ffb-replay, render
      snapshot), and a test checks that bit for bit: chassis-rig stdout and
      all six CSVs byte-identical, `drive lap 2` still 1:11.427 / 1:10.346,
      ffb-replay output identical
- [x] Profiling hooks (APE-14, `apex_core::profile`, Tracy 0.14 via
      `tracy-client` 0.19): `profile_scope!`, `profile_frame!`,
      `profile_plot!`, behind apex-core's `tracy` feature (`drive
      --features tracy`), off by default. Off, the zone is a `()` and plotted
      expressions are never evaluated (tested); the default `drive.exe`
      contains no Tracy code (1.56 MB, no "tracy" string; 1.67 MB with it).
      On-demand and localhost-only when on. Zones: physics tick/sleep, pedal
      poll, car step; FFB tick, poll, write, sleep (+ output plot); render
      frame, swapchain wait, GPU fence, record, present; telemetry send.
      Frame marks per rendered frame, secondary per physics and FFB tick.
      `drive preview` with the feature and no profiler: all latency targets
      still pass (input -> force 2.07/3.24 ms)
- [ ] Profile a real session in the Tracy GUI on the rig (needs the 0.14
      profiler; not checked yet: no profiler on the dev machine)
- [x] Tracy zones inside the tire and drivetrain models (N11): `tire mf
      forces` (MF 5.2 combined slip), `tire thermal`, `tire contact` (carcass,
      slip, forces per wheel), `tire envelope`, `wheel spin`, `drivetrain
      step`, `drivetrain twist`; apex-tire now depends on apex-core for the
      macros. Off (default) they are `()`: the default `drive.exe` still has
      no "tracy" string, and chassis-rig (stdout + six CSVs), ffb-replay and
      `drive lap 2` (0:59.830 / 0:58.426) are byte-identical. On, with no
      profiler connected: `drive lap 2` steps in 2.52-2.53 s either way
      (121 k steps; the tire zones run once per wheel per step), and
      `drive preview` with the feature still
      passes every latency target (input -> force 2.08 / 3.32 ms)
- [x] FFB thread's final output on the live plot (N11): the stream gained
      lanes (protocol version 2: the reserved header field is the lane;
      version 1 still decodes as lane 0), each with its own channels, rate
      and single-producer ring. `drive` and `drive preview` hand lane 1's
      producer to the FFB thread (`FfbConfig::output_tap`), which pushes one
      row per tick after the write: `ffb_final` (after soft lock and column
      feel), its parts `ffb_physics` / `ffb_soft_lock` / `ffb_column`, wheel
      position and speed, whether it wrote and how long the write took,
      stale. Wait-free atomic stores; a full ring drops the row and counts
      it; output, writes and timing are untouched (a test checks final =
      parts, capped, and that flagged writes equal the thread's writes).
      `telemetry-plot` plots channels from any lane (`telemetry-plot
      ffb_output ffb_final ffb_soft_lock ffb_column`) and `--headless`
      reports each lane and the FFB tick interval. `drive preview` 20 s:
      19 845 FFB rows, 0 dropped, 0 lost; tick interval p50 1.03, p99 2.21
      ms. Same build before/after, 3 runs each: input -> force p50 2.07-2.08
      / p99 3.30-3.32 -> 2.08 / 3.28-3.32 ms, set -> write p50 1.53-1.55 ->
      1.54-1.56 ms, late ticks 260-323 -> 273-334 of ~19 900, writes
      15 095-15 184 -> 15 076-15 209 (all within run-to-run noise). Preview
      runs the FFB thread without soft lock or column (as before), so there
      `ffb_final` equals `ffb_physics`; on the rig they differ
- [x] Per-session latency summary file (N11, `latency::write_summary_csv`):
      `drive` writes out/drive/session_latency.csv next to session.csv,
      `drive preview` preview_latency.csv: one row per chain (input -> force
      write, set_torque -> write, input -> present, input -> vblank, present
      -> vblank) with count, mean / p50 / p99 / max ms, the target and
      PASS / FAIL / n/a. `drive` also prints FFB ticks now; preview prints
      the FFB thread's stats (it did not before)

## Phase 1: Headless vehicle dynamics
- [x] Magic Formula 5.2 tire baseline (pure + combined slip)
- [x] Slip relaxation length
- [x] Aligning moment Mz and pneumatic trail, pure and combined slip (MF 5.2)
- [x] Steering column torque: both front tires' Mz plus Fy x mechanical trail,
      over the steering ratio (`CarOutput::steering_torque`)
- [x] Feed it to the FFB thread: first drivable build (`tools/drive`)
- [x] Standstill steering effort: bore torque from contact-patch twist (damped
      torsional spring, friction limit (2/3) mu Fz r, relaxed by rolling)
- [x] Twist relaxation length from brush theory (turn-slip moment stiffness
      Ky a^2 / 3, ~2 cm). The first version guessed 0.1 m, which made bore
      torque a heavy viscous drag up to 60 km/h; found by replaying a logged
      session (`tools/ffb-replay`) and splitting column torque by source
- [x] No steering kick on reset with the wheel already turned
- [x] Re-tested on hardware after APE-8 (2026-11-12): parking weight, slow
      spins, kerbs and grass all good; `patch_radius` stays 0.035 m
- [x] Low-speed carcass wind-up limited by friction (it used to store metres
      of "deflection" in a slow spin and release it seconds later as a jolt;
      seen on hardware)
- [x] Kingpin geometry (`apex-vehicle::steering`): each front wheel turns
      about its own axis (caster 7, KPI 9 deg, trail 20, scrub 25 mm,
      placeholders). One exact statics formula, e . ((C - P) x F) + e_z Mz,
      gives Fy x trail, Fx x scrub and the Fz jacking moments; tests check
      the Fz part against the virtual work of lifting the car and the KPI
      centring against the spindle-offset estimate (within 5 %). Steering
      about the tilted axis cambers the wheels (caster leans both into the
      turn, +0.24 deg on the outer front at 2 deg steer). Each kingpin
      moment reaches the column through its own gear (Ackermann), checked
      by finite differences. chassis-rig after: 1.31 g, +0.34 deg/g,
      torque peak at 1.14 g (was 1.29 g, +0.36, 1.18 g)
- [x] Steering column model replaces the `ffb_damping` stand-in (now
      ignored in controls.toml): `[steering.column]` friction 0.3 N m
      (tanh over 0.3 rad/s), damping 0.5 N m s/rad at the car's wheel,
      scaled by `ffb_gain`. Tuned on hardware (2026-11-12): the first
      defaults (0.5 N m, 0.8 N m s/rad) felt heavy and too smooth; 0.3/0.5
      feel right and still settle hands-off (13 deg overshoot, 1.8 s). Rendered on the FFB thread (`ffb::ColumnFeel`):
      they need only the rim's own motion, stay on if physics stalls (but
      only on a fresh wheel speed: off for a tick whose poll failed), and
      delay limits how crisp friction can be (`ffb-replay hands-off`: a
      free rim flicked at 3 rad/s with a 0.05 rad/s friction band reverses
      68 times computed in physics, 0 on the FFB thread). Rack force stays
      in physics. Inertia (0.025 kg m^2 estimated) is not rendered: a
      direct-drive rim and rotor carry about that much already
- [x] Hands-off check (`ffb-replay hands-off`, 0.04 kg m^2 rim, gain 0.5,
      12 ms physics delay): let go at 10 deg and 100 km/h, the old
      stand-in (0.36 N m s/rad equivalent) and no damping both let the
      wheel run away; the column settles in 1.2 s (6 swings, 11.5 deg
      overshoot). Damping below ~0.5 N m s/rad does not settle. Placement
      barely matters for this ~3 Hz mode (0.9 s computed in physics)
- [x] Replay of the 255 s logged session (`ffb-replay`, old vs new):
      mean |torque| at the wheel 0.54/0.57/0.81/2.39/3.15 N m -> 0.58/
      0.79/0.88/2.29/2.88 N m in the 0-2/2-10/10-30/30-60/60+ km/h bands.
      Rack torque -9 % above 60 km/h (KPI/caster jacking 0.24 N m mean,
      mostly against the trail moment); column losses 0.09-0.15 -> 0.41-
      0.59 N m mean. rms difference 0.60 N m of 3.17
- [ ] Re-test on hardware: column friction/damping feel, hands-on return
      to centre, parking with KPI centring (then retune `[steering.column]`)
- [x] Steering axis follows the suspension (N2, `KingpinGeometry::moved`):
      the axis is carried with the upright (front-view camber change, side-
      view pitch about the anti-dive IC, contact-patch motion) and caster,
      KPI, trail and scrub are measured again at the ground each step. Front
      bump: +0.20 deg caster, +0.24 deg KPI, +0.9 mm trail per 10 mm
      (chassis-rig curve). Replay (`ffb-replay`, new): felt torque 3.21 ->
      3.19 N m above 60 km/h, the vertical (jacking) part 0.24 -> 0.26 N m;
      the same with `--linear`, so it is the axis tilt, not the linkage
- [ ] Contact-patch motion with steer, and body lift from steering
- [x] Wheel spin dynamics (`apex-vehicle::wheel`): carcass-deflection
      transient slip (well-defined at standstill, load-dependent relaxation
      lengths), Coulomb brake clamp, loaded/effective rolling radius, rolling
      resistance. Quarter-car checks: locks in 9 ms, 20 m/s stop in 20.0 m at
      the tire's sliding mu, held still afterwards; 360 Hz vs 1 kHz within 1 %
- [x] Deep-wheelspin slip cap revisited (APE-10): the carcass deflection
      still stops at kappa 1.5, but while it is held there (patch sliding)
      the force follows the true slip ratio (faded out below the low-speed
      threshold, capped at 50). The cap overstated deep wheelspin: rear
      tire at 1700 N gives 1647 N at kappa 1.5, 1490 N at 10, 1461 N fully
      sliding. A clutch dump at 6500 rpm now reaches kappa 6.7
- [x] 6-DOF chassis (`apex-vehicle::car`): rigid body, four corners (wheel
      rate in series with tire, bump/rebound damping, ARBs), Ackermann
      steering, rear drive through an open diff, brakes with
      bias, aero drag/downforce. Load transfer matches m a h / L and
      2 m ay h / t within 5 %; 360 Hz vs 1 kHz within 2 %
- [x] `tools/chassis-rig`: step steer, steering ramp, full braking,
      acceleration run (placeholder car then: 1.29 g max, +0.36 deg/g mild
      understeer with the wider placeholder rear tire; steering torque peaks
      at 1.18 g, before the grip limit; 0-100 km/h 5.3 s, 189 km/h top)
- [x] Placeholder rear tire (more load capacity and cornering stiffness);
      brake capacity 2400 N m so the fronts lock only near full pedal
- [x] Unsprung mass per corner (`apex-vehicle::car`): travel DOF on the
      tire spring under spring, damper and ARB; road input now goes through
      the damper. Wheel hop at 19-20 Hz, checked against the damped
      natural frequency
- [x] Double-wishbone kinematics (`apex-vehicle::suspension`), linearised
      about ride height: front/side-view instant centres give roll centres,
      camber gain, scrub, bump steer, anti-dive/-lift (outboard brakes) and
      anti-squat (half-shafts), applied by virtual work. Tire inclination is
      camber relative to the ground, so body roll reaches the tire. Checks:
      geometric transfer matches the roll centres; no suspension roll with
      roll centres at the (sprung) CG; 100 % anti-dive/-lift/-squat hold
      the pitch; chassis-rig prints camber curves and the measured split
- [x] Non-linear kinematics, bump stops and droop limits (N2,
      `apex-vehicle::suspension`): optional `[front.linkage]` /
      `[rear.linkage]` front-view hardpoints (ball-joint heights on the
      upright axis, wishbone lengths [est]); each wishbone points at the
      linear model's IC, so ride height is unchanged (rates equal to 1e-9;
      gentle cornering within 0.5 % on yaw rate, loads and 0.2 mm travel)
      and only the shape away from it is new. The four-bar is solved exactly
      each step (Newton on the lower arm, < 1e-13 m), side view rotates
      exactly about its IC. Front: camber gain -0.19 deg/10 mm at -20 mm,
      -0.23 at 0, -0.27 at +20; heave roll centre 60 / 35 / 10 mm above the
      ground at -20 / 0 / +20 mm; in roll it moves 52 mm across per 10 mm.
      Rear RC 96 / 70 / 44 mm. Progressive bump rubbers (rate doubles every
      8 mm, capped 10x) at 20 / 25 mm and droop limits at 22 / 30 mm
      (before the springs come loose) [est]. Measured: flat full braking
      dives 10.6 mm, short of the rubbers; chassis-rig kerb strip under
      braking 29.7 -> 29.0 mm peak, 381 N on the rubber for 33 ms; track
      replay of the logged session 0.24 s on rubbers on kerbs (0.01 s
      elsewhere), peak 311 N; a lifted car hangs at its droop limits.
      Robot lap 1:10.327 -> 1:10.322, validation table unchanged (step
      overshoot 13.49 -> 13.52 %)
- [ ] Side-view hardpoints (anti geometry that changes with travel), tie-rod
      hardpoint for a bump-steer curve, bump-rubber hysteresis, measured
      FF1600 hardpoints instead of [est]
- [x] Drivetrain (`apex-vehicle::drivetrain`): engine torque curve, friction,
      idle governor, rev limiter; Coulomb clutch solved exactly (lock/slip, no
      chatter); automatic clutch; 4-speed sequential with ignition cut and
      downshift blip; open diff. Tests: idle without creep, 0-100 km/h,
      limiter, top speed, clutch locked at cruise, engine braking, downshift
      without rear lock-up
- [x] Driveline compliance (APE-10): gear node (gearbox output, diff,
      shafts; 0.06 kg m^2) on one lumped torsional spring at the carrier
      (12 kN m/rad, 20 N m s/rad, placeholder: two ~25 mm half-shafts less
      joint compliance). Spring implicit and Coulomb clutch solved in closed
      form together, so still no chatter at any step. Shunt against
      road-held wheels matches sqrt(k / (Ie G^2 + Ig)) within 3 % (5.6 Hz
      in 1st, 13.8 Hz in 4th) at 1 kHz and 360 Hz. In the car the tires
      lower and damp it (chassis-rig tip-in: 6.9 Hz in 2nd vs 7.9 rigid,
      9.3 Hz in 3rd vs 10.6; shaft torque overshoot 26-28 %, longitudinal
      g overshoot 35 %, settled within 5 % in 0.13-0.18 s)
- [x] Transmission losses: 95 % mesh efficiency either power direction
      (power-flow direction picked from the clutch torque sign) plus spin
      drag 1 + 0.01 omega N m at the carrier. 6.2 % of engine power at
      180 km/h. 0-100 km/h 5.34 -> 5.62 s, top speed still 189 km/h, robot
      lap 1:10.57 -> 1:11.00
- [x] Limited-slip differential, optional (`[lsd]`: clutch-pack preload +
      power/coast ramps, solved like the clutch). Off on the FF1600, whose
      rules require an open diff. Test: one wheel unloaded, transfer sits
      at preload + ramp |Ts|; a locked LSD keeps the wheels together
- [x] Reverse gear (2.8, overall -10.9): sequential R-N-1 with down from
      1st and N only below ~1.4 m/s; chassis-rig: -11.5 km/h after 3.5 s
      at 30 % throttle. 7-segment shows r
- [x] H-pattern with a real clutch pedal: `Car::set_lever` each step; a dog
      box without synchromesh only engages with the clutch free (pedal
      past 95 % of the bite range) or the speeds across the dogs within
      300 rpm, otherwise it grinds in neutral (`grinding`). Clutch pedal
      bite range `pedal_travel` [0.3, 0.7]. Drive tool: optional
      `[shifter]` (`drive calibrate-shifter`, any device's buttons); a
      missing or failing shifter falls back to sequential, a missing clutch
      axis to the automatic clutch. Sequential + auto clutch unchanged for
      the robot
- [ ] Re-test on hardware: clutch pedal bite and launch, shunt feel on
      tip-in/tip-out, reverse; H-pattern once a shifter is connected
- [x] Stall (APE-10 review): the old instant restart at idle fed a clutch
      torque pulse each time the engine was dragged down, so braking to a
      stop in gear with the pedal released crept along at 2.6 m/s under
      full brake with 1.8 kN m shaft spikes. Now the engine dies below
      30 % of idle and stays dead while the clutch transmits; it restarts
      at idle (idealised starter; since N4 through the starter motor) once
      the clutch is free or in neutral, or bump-starts above half idle. Same stop: 0.00 m/s, shaft < 50 N m,
      at 1 kHz and 360 Hz. Status line shows STALL. Reverse on the
      H-pattern now has the same ~1.4 m/s lockout as sequential (dumping
      the clutch in R at 144 km/h gave a 3.4 kN m shaft spike)
- [x] Starter motor, gearbox input-shaft inertia, per-side half-shafts
      (N4, `apex-vehicle::drivetrain`, all [est]). Starter (`[engine.starter]`):
      DC-motor torque at the crank, 60 N m stalled falling to 0 at 500 rpm
      (overrunning clutch above), engine catches above 150 rpm and its
      governor takes it to idle. Auto-start (default on, `Car::set_auto_start`,
      `drive --no-auto-start`) cranks a dead engine once the clutch is free
      or in neutral, so the old "press the clutch and it restarts" path now
      goes through the starter: fires after 42 ms, idles after 0.31 s (was
      an instant jump to idle). Drive tool: S key or optional `starter = N`
      under `[buttons]` (by hand) cranks until it runs, at most 3 s; HUD and
      status line show CRANK; the robot presses it when stalled. In gear
      with the clutch in it turns the car on the starter (tested).
      Input shaft (`gearbox.input_inertia` 0.006 kg m^2: driven plate moved
      out of the engine, 0.12 -> 0.116, plus shaft and gears; `input_drag`
      in neutral): its own speed in neutral, rides on the gear node in gear
      (`Ig + G^2 Ii`), dogs judged on input-shaft vs gear-node speed, and
      engaging is an exact momentum exchange (`dog_impulse`). With the
      clutch floored a blip no longer helps the dogs and the input spins
      down on its drag (exact exponential, tested). 3 -> 2 at 4500 rpm,
      clutch floored, road-held rig: -1.25 N m s, 944 N m shaft spike (811
      at 360 Hz, same impulse). chassis-rig H-pattern 3 -> 2 at 90 km/h no
      blip: 2 -> 738 N m as the dogs go in, then 1559 -> 1493 N m as the
      clutch takes up, rear slip -0.193 -> -0.179; sequential upshifts at
      6300 rpm unchanged (peak 1684 -> 1669 / 1252 -> 1257 N m: the clutch
      ramp dominates). Shunt 6.9 -> 6.8 Hz in 2nd, 9.2 -> 9.1 in 3rd;
      0-100 km/h 5.21 -> 5.23 s, 100-0 33.94 -> 34.00 m.
      Half-shafts: each side its own twist (k/2, c/2 each); the LSD now
      holds the side gears together through the shafts' springs instead of
      locking the wheels rigidly, so a locked LSD in a turn winds the shafts
      up in opposite directions until it slips (at 0.167 s for 0.3 rad/s
      and 150 N m, as predicted; twist difference = capacity / (k/2)). With
      the FF1600's open diff the shafts stay equally wound, torques equal:
      no change. Robot laps 1:11.417 / 1:10.341 / 1:10.339 ->
      1:11.427 / 1:10.346 / 1:10.342; replay felt torque within 0.06 N m
      in every speed band, hands-off unchanged
- [ ] Driveline, next: unequal-length half-shafts and side/spider gear
      inertia, compression pulses while cranking (cranking speed is set by
      friction alone now), dog bounce-out at large mismatches, input rpm and
      dog impulse in the telemetry, a starter prompt in
      `drive calibrate-buttons`; hardware re-test of stall/restart and
      H-pattern shifts on the rig
- [x] FF1600 data from the class rules (APE-13, sources in
      docs/VALIDATION.md): 500 kg with driver, 13 x 5.5 in rims, Avon
      6.0/21.0-13 front and 7.0/22.0-13 rear (R0 0.2667 / 0.2794 m), open
      diff, H-pattern, 6800 rpm red line; wheelbase 2.45 m and tracks
      1.52/1.50 m from a published Ray FF1600 listing. Every value in the
      car and tire files is tagged [reg]/[pub]/[est]
- [x] Validation targets with tolerances (`apex-vehicle::validation`, test
      plus a PASS/FAIL table in chassis-rig): 80.3 kW (Ford 105 PS to
      116 hp), 0-100 km/h 5.21 s (listings ~5-6 s), 1.32 g ramp-steer
      limit, +0.36 deg/g, step-steer rise 64 ms / overshoot 13 %, 100-0 km/h
      33.1 m (all nine also pass with the manoeuvres run at 360 Hz).
      Effect of the new data: roll 1.28 -> 0.85 deg/g, yaw overshoot
      20 -> 13 %, steering torque peak 10.6 -> 9.3 N m (still at 1.17 g,
      before the limit), replayed session ~10 % lighter above 30 km/h,
      hands-off settles in 0.79 s (was 1.19 s), robot lap 1:11.00 -> 1:10.33.
      Now (after N2-N4, 2026-11-13; all nine still PASS): 0-100 km/h 5.21
      -> 5.23 s, step overshoot 13.49 -> 13.54 %, 100-0 km/h 33.10 ->
      34.00 m and mean decel 1.17 -> 1.13 g (locked fronts overheat, 0.03 g
      above the band floor). Centreline robot 1:11.398 / 1:10.327 ->
      1:11.427 / 1:10.346; the default racing-line robot 0:59.830 / 0:58.426
- [ ] Real Magic Formula coefficients for the FF1600 tires: no public
      force-and-moment data or .tir set exists for the Avon ACB10 (TTC data
      is FSAE-only and licence-restricted), so the MF terms stay estimates.
      Needs a tire test or a fit to logged data
- [ ] Validation against measured FF1600 handling (skidpad g, step steer,
      braking): none published; the lateral, step-steer and braking bands
      are estimates until a real car's logger file (GPS + IMU) replaces them
- [ ] Re-test on hardware with the APE-13 car: lighter steering at speed,
      faster hands-off return, roll and turn-in feel

## Phase 2: Input and force feedback
- [x] DirectInput device enumeration and axes (wheel, pedals)
- [x] Constant-force FFB stream at ~1 kHz (spike: `tools/ffb-spike`)
- [x] Verify on hardware (Alpha EVO, 2026-11-12): force sign correct (positive =
      +X); 1 kHz loop holds (p99 period 1.3 ms). **`SetParameters` blocks for
      ~1 ms (one USB frame) whenever the magnitude changes** and costs ~25 us
      when unchanged (the driver skips duplicates).
- [x] Therefore: FFB gets its own thread (`apex_platform::ffb`), paced by the
      blocking USB write. Physics publishes the latest torque through an
      atomic and never waits on USB. Safety policy on the FFB thread: output
      scale and cap (`max_output`, see Phase 3's FFB bar), ramp-in, zero
      force if physics stops updating for 50 ms.
- [x] `ffb_max_output` documented as what it does (N12, docs only, FFB
      thread unchanged): the docs, the config field and the `drive` banner
      called it a cap, but the policy multiplies the rack command (clamped
      to +-1) by it, and only the sum with the soft lock and column is
      clamped to +-`max_output`. So 0.8 means a full command gives 80 % of
      the base, a half command 40 %, and raising it strengthens the wheel
      without moving the clip point (that is `ffb_gain`). New test: targets
      0.25/0.5/0.9/1.0 come out as target x `max_output` (0.5/0.8/1.0)
      within 1e-15, and 1.5 as exactly `max_output`. README and the header
      `drive calibrate` writes into controls.toml say the same
- [x] Verified on hardware (`ffb-spike thread --stall-at 5`): 15001 ticks in
      15 s, 0 late, 0 errors; force writes only when the value changes
      (mean 626 us, max 1.13 ms); stale cut-off engaged 50 ms into a 1 s
      physics hang and recovered cleanly.
- [x] Soft lock rendered on the FFB thread (`ffb::SoftLock`) with passivity-
      sized damping. It used to live in physics, where ~12 ms of loop delay
      plus filtering made the end stop chatter at ~10 Hz (seen on hardware)
- [x] Steering column and rack model: rack force from tire Mz and the
      kingpin geometry, plus column friction and damping on the FFB thread
      (see Phase 1). Column inertia left to the rim (not rendered)
- [x] Latency measurement from input to physics to force (APE-12,
      `apex_core::latency`): every wheel poll on the FFB thread is stamped,
      physics stamps each torque with the older of the wheel and pedal
      samples it used (`set_torque_stamped`), and the FFB thread records
      input -> write returned and set_torque -> write returned (first write
      carrying each update) in lock-free histograms; `drive` prints them
      with PASS/FAIL against targets at the end of a session. Targets:
      input -> force write p50 <= 3 ms, p99 <= 5 ms; set_torque -> write
      p50 <= 2, p99 <= 3 ms. Device-free check: `drive preview` runs the
      same FFB thread on a simulated wheel (1 ms blocking writes, like the
      Alpha EVO): 2.08 / 3.30 ms (p50/p99, max 3.6), set -> write 1.58 /
      2.32 ms, as budgeted (wheel sample <= 1 ms old + 0.5 ms physics loop
      + <= 1 ms FFB tick + 1 ms write); a unit test runs it too
- [ ] Re-test on hardware: input -> force on the Alpha EVO (`drive`
      prints it on exit), then wheel-to-motor with a rim-mounted IMU or
      phone slow-motion if the software number looks right but feel lags

## Phase 3: Renderer v1
- [x] API: Direct3D 12 (`apex-render`). We are Windows-only through
      DirectInput anyway, and PIX is the best GPU debugger available
- [x] v1: lit boxes + procedural anti-aliased ground grid, fog, sRGB output,
      reverse-Z infinite projection, camera-relative f64->f32, latency-
      waitable swapchain (max latency 1), resize, borderless fullscreen (F11)
- [x] Cockpit and chase cameras; render thread separate from 1 kHz physics
      (latest pose shared, so the image is at most ~1 ms behind physics)
- [x] `drive preview`: device-free renderer check (240 fps on dev machine,
      still 240 with the V1-V4 car, cockpit and shadows: `drive preview 30`,
      7173 frames against main's 7190, input -> present p50 1.21 vs 1.28 ms,
      input -> vblank 5.03 vs 5.13 ms. Runs with `--shots` read 236-238:
      each PNG readback and encode stalls the render thread, so 14 shots
      cost about 75 frames over 30 s; compare fps without `--shots`)
- [x] Back-face culling (APE-11). Boxes and the ground quad wind counter-
      clockwise seen from outside and the projections do not mirror, so the
      pipelines declare counter-clockwise as front. D3D's default (clockwise)
      culled the ground and track and showed the inside of every box: caught
      in a `drive preview` screenshot, since a CPU test cannot know the
      GPU's rule. The track mesh was wound clockwise from above in every
      quad; `render_mesh` now winds each one from the side its normal points
      to. Tests: every cube face towards the eye is front-facing (and every
      one facing away is not) from four poses, under the symmetric and an
      off-axis side-screen projection; every Apex Park triangle winds
      counter-clockwise about its upward normal
- [x] MSAA (APE-11): 4x by default (`[display] msaa_samples`, the GPU's best
      at or below), resolved as sRGB (averaged in linear light) into a
      typeless texture and copied to the back buffer. 238 fps in
      `drive preview` with it, the same as before (vsync-bound)
- [x] Mesh pipeline and materials for moving objects (V1): meshes are
      uploaded once (`Renderer::add_mesh`) and drawn any number of times
      per frame as `MeshInstance`s, each with an f64 pose (made camera-
      relative before f32, like everything else) and a per-axis scale whose
      normals are corrected (inverse transpose). One `Material` for boxes,
      the track and meshes: base colour, roughness, specular (F0) and
      emissive. Diffuse is the old look exactly (specular 0); with specular
      a glossy layer goes on top (normalised Blinn-Phong sun highlight,
      sky/ground reflection blurred by roughness, Schlick Fresnel, metals
      tint it). `apex_render::mesh` builds the primitives the car needs:
      box, tube between two points, sphere, tire (sidewall bulge, shoulder,
      tread, bead seat), lathe and loft (smooth area-weighted normals,
      creases above 50 deg), with checks any assembled part can use
      (watertight edges, signed volume, normals unit and outward). Found
      in a screenshot: a roughness-1 highlight evaluated `pow(0, 0)` = NaN
      on the GPU and blackened every box face turned from the sun; the GPU
      smoke test (tests/meshes.rs) now looks at such a face. `drive preview
      --test-scene` puts the primitives on a plinth by the start line and,
      with `--shots`, photographs them from two fixed cameras. `drive
      preview` 239 fps before and after (238 with the test scene), input
      -> present p50 1.26 ms, input -> vblank 5.1 ms
- [x] Procedural FF1600 car (V2, `tools/drive/src/car_model.rs`): the box
      car is gone. Built from the car file: axle positions, tracks, tire
      sizes (13 in rims), loaded radius, caster and the suspension linkage.
      Lofted nose and tub with the cockpit opening, instrument cowl over the
      dash, radiator sidepods, engine cover, roll hoop clearing the helmet
      by 5 cm, bellhousing and gearbox, exhaust, rain light, mirrors, a
      driver (suit, helmet with visor). Wishbones, uprights and ball joints
      come from the front-view linkage (`CornerKinematics::linkage_points`,
      read-only, physics untouched), so they move with the travel; front
      pushrods turn rockers working inboard dampers, rear coil-overs are
      outboard, plus track rods (the rack slides with the steer),
      half-shafts and toe links. Wheels: tire with sidewall bulge and tread,
      five-spoke rim, brake disc; each rides on its travel, leans by its
      camber, spins, and the fronts steer about the steering axis (the hub
      swings round it). The `Snapshot` carries per-wheel travel, camber
      (static + kinematic, relative to the body), steer, spin angle and
      rate; the angle integrates the wheel speed over simulated time. Livery:
      one body colour, a white centre stripe, no numbers or logos. 40 k
      triangles in ~120 instances. Tests: every part closed with unit
      outward normals; tires and rims match the car file; the bodywork stays
      out of every wheel at full lock and +-40 mm, above the ground, inside
      the tracks and overhangs; the wheel pose follows steer, spin, travel
      and camber; a stepped car keeps every tire on the ground (cruising,
      cornering: rolled to the outside, braking: nose down); arms keep their
      length, pushrods theirs, dampers shorten in bump; GPU smoke test (paint,
      stripe, tire and helmet seen from above). `drive preview --shots` adds
      front, side, rear, front-wheel, top and in-corner chase views, waiting
      for the wheels to be steered, and prints the car's steer, pitch, roll
      and travel with each. `drive preview` 239 fps before and after; input
      -> present p50 1.24 -> 1.20 ms, input -> vblank 5.08 -> 5.04 ms
- [x] Cockpit (V3, `tools/drive/src/cockpit.rs`): a 10 in (251 mm)
      three-spoke steering wheel (suede rim, dished anodised spokes, hub,
      quick-release boss, yellow centre marker) on a column inclined 24 deg,
      turning with the steering-wheel angle, which the `Snapshot` now
      carries (the driver's input: counter-clockwise as the driver sees it
      when turning left). The box dash is gone: a panel on the cowl's back
      with a rev counter (needle over 0..8000 rpm, red from the rev limit),
      ten emissive shift lights (`shift_light_rpm`, all lit at the limiter),
      an emissive seven-segment gear digit and oil/charge lamps lit while
      the engine is stopped. Eye point unchanged (0.85 m up, 5 cm ahead of
      the helmet's centre) and 50 deg vertical FOV: the wheel is placed
      low enough that the whole dash shows over its rim and over the
      scuttle, and the road over the cowl, with both front wheels in view;
      the HUD stays on top. No head movement (left for the driver to opt
      into later). Tests: parts closed with unit outward normals; the rim's
      angle equals the steering-wheel angle (1e-12, either way, half turns)
      and turns anti-clockwise in the driver's image for left; wheel size,
      clearances and sight lines (road over the rim, every dash element
      over the rim and the nose); needle and lights follow the rpm; gear
      digit; GPU smoke test (marker found where the angle puts it, a
      quarter turn either way). `drive preview --shots` adds cockpit shots
      turned left and right as the robot drives and posed ones (rim at +90,
      -90 and 180 deg). `drive preview 20`: 238 -> 240 fps; input -> present
      p50 1.12 -> 1.21 ms, input -> vblank 4.96 -> 5.02 ms (run to run
      noise); `drive lap 1` unchanged (0:59.830)
- [x] Sun shadows (V4, `apex_render::shadow`): a shadow map of two 2048^2
      cascades along the sun, the first fitted around the car (3.5 m half
      width, 3.4 mm texels: wishbones, wheels, helmet and cockpit shadow the
      car and themselves), the second the track within 40 m (faded out over
      its last 20 %); `Scene::shadow_focus` says what they follow. Reverse-Z
      like the main view, centres snapped to whole texels in f64 world space
      (no shimmer as the car moves), matrices camera-relative. The depth
      pass draws back faces (every caster is closed): a lit face is a whole
      thickness from its stored depth, so no acne, while the far side still
      meets the ground at contact, so no peter-panning; a small slope-scaled
      bias and a 1.5-texel normal offset cover smooth normals at the
      terminator; no depth clip, so casters above a cascade are clamped, not
      lost. 3 x 3 bilinear PCF taps (4 x 4 texels). Shadow scales only the
      sun's share (diffuse and highlight), and the unlit ground keeps the
      ambient ratio. Casters culled per cascade by bounding sphere. On by
      default; `[display] shadows = false` or `--no-shadows` turns them off.
      GPU timestamps (`Renderer::gpu_times`, printed by `drive preview`):
      0.066 -> 0.103 ms per frame, the pass 0.031 ms; `drive preview 20`
      236 fps before, 236-237 with shadows, 240 with `--no-shadows` (all
      vsync-bound, 240 Hz); input -> present p50 1.11 -> 1.13-1.17 ms,
      input -> vblank 4.97 -> 4.96-5.00 ms; triple screen 237 fps. Tests:
      cascade maths (focus at the centre and half depth, reverse-Z towards
      the sun, orthonormal sun basis, 0.66 m shadow per metre of height,
      whole-texel moves, caster culling, bounding spheres); GPU smoke test
      (`tests/shadows.rs`: a cube's shadow by its base at 0.34 of the lit
      ground's linear light, its sunlit top unchanged, nothing with shadows
      off). `drive preview --shots` adds `preview_shadow.png`, from the
      sun's side with the shadow beyond the car; `drive lap 1` unchanged
- [ ] Mirror glass rendering (housings only so far), driver's arms and
      gloves, optional head movement from accelerations (off by default)
- [x] Triple-screen projection (APE-11, `[display.triple_screen]`, off by
      default, or `--triple`): the window is split into three columns, each
      with an off-axis frustum through that monitor's lit area as measured
      on the rig (lit width, gap between lit areas, eye distance, side
      angle; screen height from the pixel aspect). Bezels are skipped, not
      drawn over. Tests: a centred screen reproduces the symmetric
      projection; each screen's corners land on its viewport corners; a
      point in the bezel gap is outside both neighbouring frusta; flat rigs
      span 2 atan((1.5 W + gap) / d). Defaults (27 in 16:9, 18 mm gap,
      650 mm, 60 deg) give 157 deg across and 29 deg tall (109 deg flat).
      `span_all_monitors` makes F11 cover every monitor for three separate
      displays; with Surround/Eyefinity the driver's bezel correction must
      be off
- [ ] Re-test on hardware: triple-screen geometry on the real rig (straight
      lines across the bezels, horizon level across all three)
- [x] On-screen HUD (APE-11, `tools/drive/src/hud.rs`, `--no-hud`): lap
      number, current/last/best lap; gear, speed, rpm bar (dash colours),
      steering bar against the car's lock; clutch/brake/throttle bars; FFB
      bar against full scale (the FFB thread clamps the command to +-1
      and then scales it by `ffb_max_output`, so it clips at 1, not at the
      cap; the console CLIP flag now uses the same point), red while
      clipping (held 0.5 s so a single clipped step is visible) with the
      clipped share of the last ~10 s. The rpm bar turns yellow and red at
      the dash's 5th and 8th shift lights (shared `shift_light_rpm`). Drawn on the centre screen as rectangles with a built-in 5 x 7
      font (no textures). In `drive preview` the FFB bar shows what the
      configured wheel would get; nothing is sent to a device
- [x] `drive preview --shots DIR`: PNG screenshots (cockpit at 40 %, chase
      at 90 % of the run, more views of the car since V2) read back from
      the presented frame
- [x] Screenshots survive a resize (N12): `Renderer::resize` dropped a
      pending readback, so a resize (or F11) between rendering a shot and
      collecting it lost it. The preview collects right after rendering, so
      it could not hit this yet, but had it, it would have waited for the
      shot for the rest of the run and skipped every later `--shots`. The
      readback is its own buffer and the resize already waits for the GPU,
      so it is kept now, and the preview asks again if a shot ever comes
      back empty instead of waiting. GPU test (`apex-render`
      tests/screenshot.rs, real D3D12 device and window, skips without
      one): shot requested at 320 x 200, resized to 400 x 240, collected:
      320 x 200 (before the fix: lost); the next shot 400 x 240; a request
      made before a resize to 360 x 220 comes back at 360 x 220
- [x] Measure input-to-photon latency (APE-12): each physics snapshot
      carries its input stamp; the render thread logs it per present, and
      DXGI's frame statistics (present count, vblank QPC time) say at which
      vblank each frame was shown. Found and fixed: the render loop took
      the snapshot *before* blocking on the latency waitable, so every
      frame drew state a refresh old. Now `Renderer::wait_for_frame` comes
      first. `drive preview` at 240 Hz windowed: input -> present 4.98 ->
      1.31 ms p50 (p99 5.95 -> 2.03), input -> vblank 8.77 -> 5.04 ms p50
      (p99 9.77 -> 5.90), present -> vblank 3.7 ms. Targets: input ->
      present p50 <= 3, p99 <= 6 ms; input -> vblank p50 <= 3 ms + 1
      refresh, p99 <= 3 ms + 2 refreshes
- [ ] Re-test on hardware: input -> vblank on the rig's monitors (windowed
      and F11, single and triple), then vblank -> photon (scanout and the
      monitor's processing) with a camera or photodiode

## Phase 4: Track surface
- [x] `apex_core::surface::Surface`: ground height, normal and material under
      a point. The car measures suspension compression along the ground
      normal and puts tire forces in the ground plane; flat ground gives
      exactly the old results
- [x] Surface grip as MF 5.2 lambda_mu (scales peak force, not stiffness)
      and extra rolling resistance per material. Tests: braking scales with
      grip, grass drags, brakes hold on a 10 % slope and the car rolls down
      it at g sin(theta) less rolling resistance
- [x] `apex-track`: closed centreline spline (centripetal Catmull-Rom,
      elevation, banking) resampled every metre into cross-sections:
      asphalt with edge lines, kerbs on bends (ramped ends, rumble ridges),
      grass verge sloping to terrain; uniform-grid triangle lookup; asphalt
      and grass roughness from deterministic noise; render mesh; centreline
      queries; lap timer
- [x] First circuit: Apex Park (`data/tracks/apex_park.toml`), an original
      1.87 km club layout with 5 m of elevation, a banked sweeper, esses
      and a hairpin. `tools/track-info` prints corners and exports the
      centreline
- [x] Drive tool: track by default (`--proving-ground` for the old flat
      area), grid start, reset to the grid, lap timing; `drive lap` runs a
      robot driver headless (~250x real time then; 48x after the overnight
      physics, 2026-11-13: 121 s of racing-line laps in 2.54 s),
      `drive preview` shows it
- [x] Kerb check: riding the kerbs raises peak front load ~45 % but not to a
      spike (square kerb ends doubled it with point contact)
- [x] Smooth contact normals (interpolated vertex normals). Facet edges
      tilted up to 0.7 deg on the banked hairpin; crossing them at speed
      kicked the suspension, felt as rumble at the limit and bouncing the
      lightly loaded inside front off the road ~20 times a lap
- [x] Smooth surface heights: cubic along the track, linear across (the
      kerb and verge creases stay sharp). Flat facets kinked in slope by up
      to 0.013 every metre; with unsprung mass that rang the 19 Hz wheel
      hop and doubled column rumble near the limit (0.053 -> 0.013 N m per
      step after the fix)
- [x] Tire enveloping (`apex-vehicle::envelope`): Schmeitz's tandem
      elliptical cams in the wheel's plane, along its heading. Two
      super-elliptical cams (a_e = b_e = R0, c_e 1.8, `[enveloping]` in the
      tire file, all estimates) 0.8 x the static contact length apart
      (61/77 mm front/rear) rest on the road; effective height = their
      mean, effective slope = their difference. The road is sampled every
      ~2 cm at points fixed on the ground and each cam's rest height on that
      polyline is solved exactly, so an edge is climbed continuously, not
      in a 2 cm staircase. Heights are relative to the tangent plane under
      the patch, so planes pass through: flat ground, slopes, chassis-rig
      and the flat-ground `ffb-replay` are bit-identical to point contact
      (tested). Measured: a 20 mm square step rises from 0.116 m before
      the edge to 0.024 m after it (largest rise 0.29 mm per mm of travel;
      point contact: all 20 mm at once), peak front load 4585 -> 1587 /
      2700 / 4210 N at 2 / 5 / 20 m/s; bumps 50/100/200/500 mm long are
      felt at 0.56/0.75/0.86/0.97 of their height; sine roads keep
      0.31/0.70/0.93/0.98 of their peak-to-peak at 0.1/0.25/0.5/1 m. On
      Apex Park only the kerb ridges (0.5 m) are short enough to change:
      robot kerb lap ripple -7 to -8 % (rumble 0.202 -> 0.186 N m per
      step, front load >10 Hz 334 -> 307 N rms, peak 3056 -> 3037 N);
      `ffb-replay track` (new: the logged line on the track, path
      follower, 93 s replayed) kerb rack torque >10 Hz 2.27 -> 2.13 N m
      rms, front load ripple 305 -> 285 N. Robot lap unchanged (1:11.398);
      physics per loop p50 5-7 -> 16.6 us (~25 surface queries per tire),
      latency targets still pass
- [ ] Tire enveloping across the tread (lateral cams: driving along a kerb
      edge or the verge crease still meets a point), cams scaled with the
      live load, and parameters fitted to a cleat/step test
- [x] Terrain heightfield (`apex_track::Terrain`): off the track the ground
      was flat at z = 0, so the verge of an elevated section was an
      embankment. Now a heightfield is blended from the track's own edge
      heights (grass at the end of the flat verge, both sides, every 2 m):
      Shepard weights 1 / (d^2 + 10 m^2)^2 (a convex blend: no hills or pits
      beyond the edge heights), faded to z = 0 between 60 and 260 m
      from the track, sampled every 4 m and read back bicubic (height and
      slope continuous). The verge's outer edge sits on it. Apex Park
      (`track-info` prints both): steepest verge 40.3 -> 1.24 deg (inside of
      the hairpin; 95 % of verges under 24.5 -> 0.50 deg); terrain -0.03 ..
      5.20 m, steepest off the track 4.3 deg (between the esses and the
      infield straight, 2 m apart in height); verge meets terrain within
      1.1 mm. Asphalt and kerbs bit-identical (tested at 170 k points), flat
      grass heights identical; its normal no longer leans into the
      embankment (up to 23.1 -> 3.7 deg off its facet, the rest is banked
      grass meeting the verge). Robot laps unchanged (1:11.427, 1:10.346);
      `ffb-replay track` changes only where the follower runs onto the grass
      (one restart fewer). Render: terrain mesh (48 k vertices) drawn under
      the road; the ground plane still covers beyond it. `terrain = false`
      in the track file gives the old flat ground
- [x] Track limits, lap invalidation and sectors (N7, `apex_track::timing`).
      The track is the asphalt with its edge line (5.0 m either side on Apex
      Park; kerbs are beyond it). A tire is off when none of its tread
      touches it (tread widths 152/178 mm from the tire sizes, new optional
      `tread_width` in `[structure]`); the car is off when all four are, and
      that invalidates the lap (reason and where, each spell off counted;
      crossing the line on the grass invalidates the new lap). Invalid laps
      are timed and shown but count for neither the best lap nor the best
      sectors. Three sectors, lines interpolated between steps like the
      start/finish line (`sectors = [600, 1150]` in Apex Park, both on
      straights; default thirds); reversing over a sector line takes it
      back, a skipped one invalidates. HUD: sector strip under the lap panel
      (this lap white/green for a personal best, last lap dimmed), INVALID
      and the time in red; console and `drive lap` print splits, validity
      and the ideal lap. Robot laps unchanged (1:11.427 / 1:10.346 /
      1:10.342, all valid; sectors 18.195 / 22.172 / 29.975, most-inside
      tire never nearer than 4.34 m to the edge); on the left-kerb line
      (4.6 m) the outer tires go 1.14 m past the edge and the lap stays
      valid (inner tire 0.39 m inside); started 6.5 m left on the grass it
      is invalid from the line. Car physics untouched (the corner output
      gained its contact point)
- [ ] Track limits refinements: per-corner rules (e.g. exits only), a
      warning/penalty count instead of a hard invalidation, the previous lap
      invalidated when an excursion on the run to the line gains time,
      tread edges from the tire's actual footprint (camber, steer)
- [x] Painted lines and a wet track, first slice (N8, `[surface]` in the
      track file, all [est]). New `Material::Line` for the edge lines
      (0.2 m inside each asphalt edge) and the start/finish line (the first
      metre, across the asphalt), the same paint as rendered: dry grip
      `line_grip` 0.90 (road markings test ~10 % below asphalt). `wetness`
      0..1 (file, or `drive --wet W`) blends each material from dry to wet
      grip along 1 - (1 - w)^2 (the first film does most of the harm: damp
      0.5 is 75 % of the way); fully wet keeps asphalt 0.70 (a treaded tire
      on a wet, not flooded, track), paint 0.58 of its own (lines 0.52,
      kerbs 0.50), grass 0.30. Rolling resistance unchanged, no standing
      water. Real car, threshold braking 25 m/s to rest (best pedal, no
      ABS): asphalt 24.16 m (1.32 g), all four tires on the lines 27.74 m
      (x1.15; 1/0.9 = 1.11, the fixed brake bias suits the lower grip
      less), damp 33.27 m (x1.38), wet 36.67 m (x1.52), wet lines 48.89 m;
      grip-1 lines give exactly the asphalt stop. Dry default: robot laps
      1:11.427 / 1:10.346 / 1:10.342 unchanged at the ms (bit-identical up
      to the first tire on paint, the start/finish line; lap times -0.004
      / -0.048 ms; the robot never reaches the edge lines), flat
      `ffb-replay` bit-identical, chassis-rig untouched (flat asphalt).
      `ffb-replay track --lines` (new: grip-1 lines against painted) on the
      logged session: a tire on paint 3.4 s of 93 s, mean |rack torque|
      then 5.32 -> 5.04 N m (-5 %), one more restart where the follower
      lost the car (8 vs 7), the grip-1 column equals the old enveloping
      run exactly. Wet (`--wet`): the logged dry line at dry speeds,
      restarts 7 -> 20 (0.5) -> 30 (1.0), mean |torque| 5.30 -> 4.08 ->
      3.30 N m. Robot laps damp (`--wet 0.5 --pace 0.65`) 1:16.278 /
      1:15.229, valid; fully wet it loses the car even at 0.5 g (no
      traction control, full-pedal braking). Kerb detection in the robot
      and ffb-replay now asks `Track::material_at` (properties change with
      wetness); `track-info` and `drive lap` print grip by material
- [ ] Surface detail from data, next: bump maps; paint grip blended over
      the tread's share on the line instead of the patch centre; wetness
      varying along the track (puddles, a drying line) and in time;
      standing water and aquaplaning; water cooling the tires; a robot that
      can lap a fully wet track (traction, threshold braking); rendering a
      wet track
- [x] First track from public LiDAR data: Brands Hatch Indy
      (`data/tracks/brands_hatch_indy.toml`, `tools/track-import`). Inputs:
      the Environment Agency's LIDAR Composite DTM 2022 at 1 m (a
      2.1 x 2.0 km GeoTIFF cut from its WCS, OGL) and OpenStreetMap
      (`highway=raceway` ways of the lap, `landuse=grass` edges; ODbL), in
      git-ignored `data/raw/`. The importer projects the outline to the
      National Grid (Helmert + transverse Mercator, ~3-5 m; checked against
      the OS worked example), smooths it, moves it onto the middle of the
      mapped grass edges (up to 3 m) and takes the width from them (median
      11.3 m where both are mapped, 34 % of the lap; interpolated and
      smoothed elsewhere), fits a plane across the asphalt in the LiDAR at
      every metre for height and bank, and writes knots every 4 m plus a
      2 m heightmap (1.17 x 1.02 km, i16 cm, 0.6 MB) faded to its lowest
      point at the border. Track crate: a width per point (the edges,
      kerbs, track limits and the robot's racing-line band follow it) and
      `[heightmap]` terrain. Result: 1932 m (official 1944 m), 23.7 m of
      elevation (the 16 m drop through Paddock Hill, steepest 16.8 %,
      the climb to Druids), bank -3 .. +7.5 deg, 10.2-13.7 m wide. Robot:
      3/3 valid laps at 1.0 g (1:02.31 standing, 0:59.35 flying); at the
      default 1.1 g it can run wide over the Paddock Hill crest (the speed
      profile ignores grade). Apex Park unchanged (0:59.830). Preview
      239 fps
- [x] Hills in the robot's speed profile (`apex_track::racing_line`):
      grade along the line takes g sin(grade) off acceleration uphill and
      adds it to braking; vertical curvature scales every grip limit by the
      load (g cos(grade) + v^2 k_v, at least 5 %: less over a crest, more
      in a dip); banking into a corner adds g sin(bank) of lateral grip.
      Brands Hatch at the default 1.1 g: 3/3 valid (1:01.410, 0:57.103,
      0:57.103) where it ran wide over Paddock Hill before. Apex Park's
      banked corners make it a little faster: 0:59.830 / 0:58.426 ->
      0:59.619 / 0:58.210. Brands Hatch's start/finish line is now the
      OpenStreetMap `raceway=start-finish` node (it was estimated ~80 m
      early); driven on the rig and liked
- [x] Apex and exit kerbs (`Track::build`): a bend (smoothed curvature
      tighter than `kerb_radius`, held while tighter than twice it, bends
      the same way within 15 m joined) gets a kerb on the inside through
      the bend and one on the outside from its apex to 12 m past its end,
      instead of both sides throughout. `track-info` lists them per side.
      Robot laps unchanged on both tracks (it stays inside the edges)
- [ ] Imported tracks, next: kerbs where the real ones are (no open data
      has them: OpenStreetMap maps none at Brands Hatch and 3-5 cm kerbs
      are below the 1 m LiDAR's ~0.15 m accuracy; an optional kerb list in
      the track file would let them be placed by hand); crown and camber across
      the track (a cross-section, not one plane); sectors from the real
      timing lines; the exact OSTN15 datum shift; finer surface detail from
      the LiDAR point cloud; run-off, gravel and barriers from the map

## Phase 5: Advanced tires
- [x] Tire temperatures and pressure, first slice (N3, `apex_tire::thermal`,
      `[thermal]` in the tire files, all [est]): three lumped nodes per
      tire. Surface (outer 0.5 mm of tread, 260 J/K front) takes 80 % of
      the patch friction power |Fx Vsx| + |Fy Vy| (30 % of that straight
      into the carcass as tread hysteresis); carcass (7000 J/K) also takes
      the rolling-resistance power; air convection a + b v^0.8 on both,
      conduction to the road ~ sqrt(Fz); gas (40 J/K) between carcass and
      rim (rim at air temperature). Exact exponential step per node: 1 kHz
      vs 360 Hz within 1 % after 60 s, converges to the solved steady state
      within 0.01 K, energy balance closes. Pressure: ideal gas at constant
      volume, 140 kPa set at 20 degC -> +32.9 kPa at 60 degC (tested).
      Grip = MF lambda_mu (peak only, stiffness unchanged) x a surface
      window: optimum 65 degC, -5 % at 50 K below / 35 K above, quadratic,
      capped at -8 %; x a pressure term (-2 % at 20 % off 165 kPa hot).
      Conservative on purpose: no thermal data for the Avon ACB10.
      `Car::new` starts warm (grip factor exactly 1, so the validation is
      the warm car); `drive`/`preview`/`lap` start at ambient
      (`--ambient C`, `--track-temp C`, `--warm-tires`,
      `--no-thermal-grip`), a reset keeps the temperatures (so does
      `Car::place`), and the log and stream carry surface temperature and
      pressure per tire (34 channels, was 26).
      tire-rig `thermal.csv` (1500 N, 25 m/s, from 20 degC): 2 deg slip
      (1.1 kW) warms the surface 20 -> 47 degC and grip 0.953 -> 0.992 in
      4 min (carcass 44, 154 kPa); then 7 deg (at the Fy peak, 6 kW) puts
      the surface at 100-116 degC and Fy fades 2093 -> 1929 N (-8 %, grip
      at the 0.92 floor after 30 s); a straight cools the surface to
      44 degC in 60 s (carcass 62 degC, 166 kPa), and back at 2 deg it
      settles at 57 degC, grip 0.999. A locked wheel from 30 m/s heats its
      surface +89 K in 2.2 s (grip 0.92). chassis-rig ramp steer: max
      1.320 g warm, 1.291 g from 20 degC, 1.250 g from 5 degC; steering
      torque peak 9.31 -> 9.10 -> 8.86 N m (at 1.17 -> 1.14 -> 1.11 g), at
      0.5 g 4.67 N m in all three; 0.89 g skidpad from 20 degC: outside front
      surface 30 -> 45 degC in 5 min, grip 0.965 -> 0.989, torque
      7.84 -> 7.86 N m. Full braking locks the fronts and overheats them: 100-0
      33.10 -> 33.94 m warm (mean 1.17 -> 1.13 g, still in the band),
      33.71 m from 20 degC. Robot laps (0.8 g) from 20 degC: 1:11.417 /
      1:10.341 / 1:10.339 vs 1:11.392 / 1:10.322 / 1:10.322 isothermal
      (bit-identical with `--no-thermal-grip`); front surface 29 -> 35 degC
      mean, grip 0.963 -> 0.976; from 5 degC +0.057 s on lap 1. The robot
      plans fixed speeds, so lap time barely moves; at 1.1 g it is already
      marginal and spins at s ~1340 m with grip within 0.6 % of 1 (the
      near-limit test now runs isothermal). Replay (`ffb-replay --variant
      no-thermal --variant new|cold`): mean felt torque above 60 km/h
      3.19 vs 3.21 (warm) / 3.19 (20 degC) N m, within the open-loop drift
      (rms difference 0.74 N m between two runs 1 % apart in grip). Physics
      per loop in `drive preview` p50 19 us (was 16.6). After all the
      overnight items (2026-11-13): p50 24.8 / p99 55.1 us with the racing
      robot, 23.1 / 46.8 us with `--centreline`, vs 5.0 / 14.7 us on main
      before them (enveloping, linkage solve, thermal); every latency
      target still passes (input -> force 2.07 / 3.24 ms)
- [ ] Tire thermal, next: temperature- and pressure-dependent cornering and
      vertical stiffness (pressure only scales grip now), brake heat into
      the rim and gas, inner/middle/outer tread (camber), a hot spot for a
      locked wheel instead of the whole surface, HUD tire page, and real
      numbers (IR/pyrometer laps, TPMS) to fit the window and conductances
- [ ] Physical tire model (brush/ring), core, wear, rubbering, wet

## Phase 6: Audio
- [x] Procedural car sound (`apex-audio`), driven by physics every step and
      rendered on its own WASAPI thread (`apex_platform::audio`, shared
      mode, 48 kHz float, ~23 ms buffer, MMCSS "Pro Audio"). Neither side
      waits: physics publishes with `try_lock`, the audio thread keeps the
      last frame if the lock is busy; events shorter than a block (gear
      dogs, load spikes) travel as running totals. Engine: two firing
      pulses per rev ringing fixed exhaust resonances (pitch follows rpm,
      timbre stays), per-cylinder trim, limiter cuts in bursts of four,
      overrun pops, intake roar, starter whine. Gearbox: straight-cut mesh
      whine under load, dog clunk, grind rasp. Tires: squeal from contact-
      patch friction power (3-15 kW per tire; the robot at 1.1 g reaches
      3.4 kW at p99, a real slide 15-55 kW), rolling noise, kerb rumble at
      speed / 0.5 m, grass swish, thumps on load spikes. Wind quadratic in
      speed. Tests: firing line at rpm/30 Hz, louder with load and revs,
      limiter stutter, squeal threshold and panning, kerb ridge frequency,
      one clunk per shift, deterministic and bounded
- [x] `drive audio [SECONDS]` / `drive audio FILE`: a robot run or a recorded
      session to a WAV (156 s of session rendered in 1.3 s, peak 0.90);
      `--no-sound`, `--volume`. `drive preview 8`: 0 underruns, latency
      targets unchanged (FFB late ticks within run-to-run noise)
- [ ] Tune by ear on the rig: levels, squeal onset, engine timbre against
      recordings of a Kent-engined FF1600
- [ ] Sampled or physically modelled exhaust (waveguide), cockpit
      reflections, Doppler for other cars
## Phase 7: Netcode, AI, replays, UI, content tools
- [x] Deterministic input replays, first slice (N9, `tools/drive/src/
      replay.rs`, format documented there): the session's setup (car and
      track files, `--wet`, ambient, tire options, auto-start, the car's
      start state digest) and then, in order, every input that reaches the
      car: each 1 ms step's controls (XOR-coded against the previous step)
      and the commands between steps (reset, shifts, starter, H lever; the
      setters only when they change). Nothing else reaches the car, so
      nothing else is stored. `drive` records to out/drive/session.replay,
      `drive preview`/`drive lap` record the robot (it now sends starter and
      shifts through a `CarInputs` trait, so a recording wrapper sees them;
      lap times unchanged, 1:11.427 / 1:10.346). `drive replay FILE` plays
      it into a fresh car, rendered like the preview, no devices, no FFB
      (`--headless`, `--speed X`), and checks the end against the file's
      final `Car::state_digest` (new: FNV-1a over the Debug of all evolving
      state, `apex_core::digest`). Measured: `drive lap 2` (144 239 steps)
      replays headless to the same laps and sectors and an identical digest
      in 2.5 s; a 12 s preview replays bit-identical windowed and headless.
      Size 12.0 bytes per step for the robot (it modulates all three
      controls every step; 1.72 MB for 144 s), 8.9 in the track preview,
      2.2 on the proving ground, vs 33 raw. Tests: a recorded robot lap plus
      a reset plays back to an identical state (digest and full Debug
      rendering); a 1e-12 rad steering nudge in one step changes the digest
      (a 1-ulp nudge at 0.3 rad can vanish in the steering ratio); every op
      round-trips bitwise (-0.0, inf, clutch appearing and disappearing);
      files cut at every byte play to the last whole op, corrupt ones are
      errors; the header rebuilds the venue (wet track, 9 degC, options).
      `drive` itself records through the same calls but has not been
      driven on the rig with it yet
- [ ] Replays, next: record `drive` on the rig and replay it; a crash-safe
      file (written as it goes, not at exit); a digest of the track data in
      the header; seek/pause/scrub and a free camera; tighter coding (the
      robot's 12 bytes/step is mostly mantissa noise of smoothly varying
      values: ~43 MB per hour)
- [x] Robot driver on a racing line, first slice (N10,
      `apex_track::racing_line`, `tools/drive/src/autopilot.rs`). Line:
      minimum curvature (sum of squared second differences of the line
      points) with each station's offset inside the track half width less
      half the car's track and 0.45 m, solved by projected SOR coarse to
      fine (32 m .. 1 m grids, 170 ms for Apex Park); no feasible nudge
      lowers the objective (tested). On Apex Park: curvature energy -20 %,
      the esses' tightest radius 47 -> 199 m, the hairpins barely open
      (17.5 -> 17.2 m: the line trades a little there for the rest), 1839
      vs 1871 m long. Speeds: friction-ellipse forward/backward passes from
      the planned g (lateral and braking), rear-axle traction with load
      transfer, peak engine power less 10 % and drag. Controller: line
      curvature fed forward (0.12 s ahead, with the 0.36 deg/g understeer
      gradient) plus lateral (P + I over 60 m), heading and yaw-rate
      feedback over a 4 m + 0.25 s preview; pedals follow the profile
      0.15 s ahead with its deceleration fed to the brake, and ease off on
      a locking wheel or a rear sliding more than the front. Default pace
      1.1 g (`--pace`); the old robot is `--centreline` (`Autopilot::new`,
      unchanged: 1:11.427 / 1:10.346, the kerb/near-limit tests use it).
      `drive lap 2`: 1:11.427 / 1:10.346 -> 0:59.830 / 0:58.426 (profile
      predicts 56.1 s; the car accelerates slower than the power estimate),
      all laps valid, every tire on the asphalt throughout (outermost 0.06 m
      inside the edge), within 0.70 m of the line on flying laps. Clean at
      0.65 g wet (1:12.03) and 0.8-1.15 g (1:05.81 .. 0:57.57); at 1.2 g it
      spins at the hairpin on lap 1. `drive replay` of the racing lap is
      bit-identical; `drive preview` drives it too
- [ ] Robot, next: minimum-time line (the minimum-curvature line ignores
      where the car is power-limited), grade and banking in the speed
      profile, a measured power/traction model instead of the estimate,
      learning the profile from lap to lap, recovering from a spin
      (reverse, rejoin), opponents
