# apex-sim

A from-scratch, physics-first racing simulator in Rust.

See [docs/ROADMAP.md](docs/ROADMAP.md) for the plan and
[docs/CONVENTIONS.md](docs/CONVENTIONS.md) for units, axes and sign rules.
[docs/VALIDATION.md](docs/VALIDATION.md) lists where the car data comes from
and the handling targets it is checked against.

## Layout

| Path | What |
|---|---|
| `crates/core` | Fixed-step clock, vector math, telemetry recorder and live stream, latency histograms, Tracy profiling hooks (`tracy` feature) |
| `crates/tire` | Tire models (Magic Formula baseline, slip relaxation, lumped temperatures and pressure) |
| `crates/vehicle` | Vehicle dynamics: wheel + transient tire, drivetrain, suspension kinematics, steering (kingpin geometry, column), 6-DOF car with unsprung masses |
| `crates/track` | Tracks: centreline spline, surface geometry and materials, lap timing |
| `crates/render` | Direct3D 12 renderer (FFI, allowed `unsafe` like platform): MSAA, back-face culling, triple-screen frusta, 2D overlay, screenshots |
| `crates/platform` | OS layer (FFI, allowed `unsafe`): DirectInput, FFB thread, window, precise timing |
| `tools/tire-rig` | Headless tire test rig that writes telemetry CSVs |
| `tools/drive` | Drivable build: wheel + pedals + FFB + 3D view and HUD, on a track or the proving ground; records every session as a replay (`drive replay FILE`) |
| `tools/chassis-rig` | Headless handling tests: suspension kinematics and load-transfer checks, skidpad, step steer, steering ramp, braking, acceleration |
| `tools/ffb-replay` | Replays a logged drive through the physics and splits steering torque by source; hands-off release rig |
| `tools/track-info` | Track corners, elevation and a centreline CSV |
| `tools/telemetry-plot` | Live strip charts of the channels `drive` streams over localhost UDP |
| `tools/ffb-spike` | Wheel/pedal readout and 1 kHz force-feedback loop with timing stats |
| `data/` | Data-driven definitions: cars, tires, wheels, tracks |
| `docs/` | Design docs |

## Build and test

```bash
cargo test --workspace
```

```bash
cargo run --release -p apex-tire-rig
```

The rig prints peak forces and writes CSVs to `out/tire-rig/`.

Live telemetry: start the plotter, then the sim (either order works).

```bash
cargo run --release -p apex-telemetry-plot -- steering_torque ffb_output speed
cargo run --release -p apex-drive -- preview 30
```

Profiling with [Tracy](https://github.com/wolfpld/tracy) (profiler GUI
0.14.x): build with the `tracy` feature, which is off by default and
compiles the hooks away when off, and connect the profiler to localhost.

```bash
cargo run --release -p apex-drive --features tracy -- preview 30
```
