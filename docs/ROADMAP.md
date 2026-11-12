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
- [ ] Aligning moment Mz and pneumatic trail (needed for FFB)
- [ ] Wheel spin dynamics, rolling radius, rolling resistance
- [ ] 6-DOF chassis rigid body
- [ ] Suspension: double wishbone kinematics, springs, dampers, ARBs
- [ ] Drivetrain: engine torque map, clutch, gearbox, open/LSD diff
- [ ] Brakes, aero drag/lift
- [ ] Validation: skidpad, step steer, straight-line acceleration and braking
      against published FF1600 data

## Phase 2: Input and force feedback
- [x] DirectInput device enumeration and axes (wheel, pedals)
- [x] Constant-force FFB stream at ~1 kHz (spike: `tools/ffb-spike`)
- [x] Verify on hardware (Alpha EVO, 2026-11-12): force sign correct (positive =
      +X); 1 kHz loop holds (p99 period 1.3 ms). **`SetParameters` blocks for
      ~1 ms (one USB frame) whenever the magnitude changes** and costs ~25 us
      when unchanged (the driver skips duplicates).
- [ ] Therefore: FFB gets its own thread, paced by the blocking USB write.
      Physics publishes the latest torque through an atomic, never waits on USB.
- [ ] Steering column and rack model: rack force from tire Mz and the steering
      geometry, plus column inertia and friction
- [ ] Latency measurement from input to physics to force

## Phase 3: Renderer v1
- [ ] Vulkan (`ash`) or D3D12 (`windows`): decide after a spike
- [ ] Cockpit camera, triple-screen projection, frame pacing
- [ ] Render-state interpolation from physics

## Phase 4: Track surface
- [ ] High-resolution road surface and fast wheel contact queries
- [ ] Kerbs, bumps, surface types
- [ ] First track from public LiDAR data

## Phase 5: Advanced tires
- [ ] Physical tire model (brush/ring), thermal (surface/carcass/core), wear,
      pressure, rubbering, wet

## Phase 6: Audio
## Phase 7: Netcode, AI, replays, UI, content tools
