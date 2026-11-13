# apex-sim

A from-scratch, physics-first racing simulator in Rust.

See [docs/ROADMAP.md](docs/ROADMAP.md) for the plan and
[docs/CONVENTIONS.md](docs/CONVENTIONS.md) for units, axes and sign rules.

## Layout

| Path | What |
|---|---|
| `crates/core` | Fixed-step clock, vector math, telemetry recorder |
| `crates/tire` | Tire models (Magic Formula baseline, slip relaxation) |
| `crates/vehicle` | Vehicle dynamics: wheel + transient tire, drivetrain, suspension kinematics, 6-DOF car with unsprung masses |
| `crates/track` | Tracks: centreline spline, surface geometry and materials, lap timing |
| `crates/render` | Direct3D 12 renderer (FFI, allowed `unsafe` like platform) |
| `crates/platform` | OS layer (FFI, allowed `unsafe`): DirectInput, FFB thread, window, precise timing |
| `tools/tire-rig` | Headless tire test rig that writes telemetry CSVs |
| `tools/drive` | Drivable build: wheel + pedals + FFB + 3D view, on a track or the proving ground |
| `tools/chassis-rig` | Headless handling tests: suspension kinematics and load-transfer checks, skidpad, step steer, steering ramp, braking, acceleration |
| `tools/ffb-replay` | Replays a logged drive through the physics and splits steering torque by source |
| `tools/track-info` | Track corners, elevation and a centreline CSV |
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
