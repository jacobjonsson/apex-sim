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
- [ ] Re-test parking-speed weight on hardware; `patch_radius` (0.035 m) is
      the knob if it is still too heavy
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
- [ ] Unsprung mass (wheel hop) per corner
- [ ] Suspension: double wishbone kinematics (roll centres, camber gain,
      anti-dive/squat); currently roll centres at ground, camber fixed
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
- [ ] High-resolution road surface and fast wheel contact queries
- [ ] Kerbs, bumps, surface types
- [ ] First track from public LiDAR data

## Phase 5: Advanced tires
- [ ] Physical tire model (brush/ring), thermal (surface/carcass/core), wear,
      pressure, rubbering, wet

## Phase 6: Audio
## Phase 7: Netcode, AI, replays, UI, content tools
