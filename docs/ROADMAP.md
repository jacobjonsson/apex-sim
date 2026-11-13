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
- [ ] Live telemetry plotting tool (stream channels from a running sim)
- [ ] Quaternion / rigid-body transform types
- [ ] Profiling hooks (Tracy)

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
- [ ] Steering column model (inertia, friction, damping) to replace the
      `ffb_damping` stand-in in the drive tool
- [ ] Proper kingpin geometry (caster, KPI, scrub) and column inertia/friction
- [x] Wheel spin dynamics (`apex-vehicle::wheel`): carcass-deflection
      transient slip (well-defined at standstill, load-dependent relaxation
      lengths), Coulomb brake clamp, loaded/effective rolling radius, rolling
      resistance. Quarter-car checks: locks in 9 ms, 20 m/s stop in 20.0 m at
      the tire's sliding mu, held still afterwards; 360 Hz vs 1 kHz within 1 %
- [ ] Revisit deep-wheelspin slip cap (kappa clamped at 1.5) once the
      drivetrain limits wheel speed
- [x] 6-DOF chassis (`apex-vehicle::car`): rigid body, four corners (wheel
      rate in series with tire, bump/rebound damping, ARBs), Ackermann
      steering, rear drive through an open diff, brakes with
      bias, aero drag/downforce. Load transfer matches m a h / L and
      2 m ay h / t within 5 %; 360 Hz vs 1 kHz within 2 %
- [x] `tools/chassis-rig`: step steer, steering ramp, full braking,
      acceleration run (placeholder car now: 1.29 g max, +0.36 deg/g mild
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
- [ ] Non-linear kinematics (hardpoints: migrating roll centres, camber
      curve shape), bump stops and droop limits
- [x] Drivetrain (`apex-vehicle::drivetrain`): engine torque curve, friction,
      idle governor, rev limiter; Coulomb clutch solved exactly (lock/slip, no
      chatter); automatic clutch; 4-speed sequential with ignition cut and
      downshift blip; open diff. Tests: idle without creep, 0-100 km/h,
      limiter, top speed, clutch locked at cruise, engine braking, downshift
      without rear lock-up
- [ ] Driveline compliance (shunt), transmission losses, LSD, reverse gear,
      H-pattern with a clutch pedal
- [ ] Validation: skidpad, step steer, straight-line acceleration and braking
      against published FF1600 data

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
      cap, ramp-in, zero force if physics stops updating for 50 ms.
- [x] Verified on hardware (`ffb-spike thread --stall-at 5`): 15001 ticks in
      15 s, 0 late, 0 errors; force writes only when the value changes
      (mean 626 us, max 1.13 ms); stale cut-off engaged 50 ms into a 1 s
      physics hang and recovered cleanly.
- [x] Soft lock rendered on the FFB thread (`ffb::SoftLock`) with passivity-
      sized damping. It used to live in physics, where ~12 ms of loop delay
      plus filtering made the end stop chatter at ~10 Hz (seen on hardware)
- [ ] Steering column and rack model: rack force from tire Mz and the steering
      geometry, plus column inertia and friction
- [ ] Latency measurement from input to physics to force

## Phase 3: Renderer v1
- [x] API: Direct3D 12 (`apex-render`). We are Windows-only through
      DirectInput anyway, and PIX is the best GPU debugger available
- [x] v1: lit boxes + procedural anti-aliased ground grid, fog, sRGB output,
      reverse-Z infinite projection, camera-relative f64->f32, latency-
      waitable swapchain (max latency 1), resize, borderless fullscreen (F11)
- [x] Cockpit and chase cameras; render thread separate from 1 kHz physics
      (latest pose shared, so the image is at most ~1 ms behind physics)
- [x] `drive preview`: device-free renderer check (240 fps on dev machine)
- [ ] Back-face culling (winding check), MSAA, real meshes and materials
- [ ] Triple-screen projection (per-screen frusta, bezel correction)
- [ ] On-screen HUD (speed, gear, inputs, FFB clip)
- [ ] Measure input-to-photon latency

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
      robot driver headless (~250x real time), `drive preview` shows it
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
- [ ] Tire enveloping: the contact is a single point, so bumps shorter than
      the contact patch are felt at full height
- [ ] Terrain heightfield: off the track the ground is flat at z = 0, so the
      verge of an elevated section is an embankment (~24 deg at 5 m)
- [ ] Track limits and lap invalidation; sectors
- [ ] Surface detail from data (bump maps, painted lines' grip, wet)
- [ ] First track from public LiDAR data

## Phase 5: Advanced tires
- [ ] Physical tire model (brush/ring), thermal (surface/carcass/core), wear,
      pressure, rubbering, wet

## Phase 6: Audio
## Phase 7: Netcode, AI, replays, UI, content tools
