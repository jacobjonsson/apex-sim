# apex-sim

A from-scratch, physics-first racing simulator in Rust.

The plan and its history live in Linear
(<https://linear.app/apex-sim/team/APE/projects>): one project per area, each
with a "Roadmap history" document of finished work. See
[docs/CONVENTIONS.md](docs/CONVENTIONS.md) for units, axes and sign rules.
[docs/VALIDATION.md](docs/VALIDATION.md) lists where the car data comes from
and the handling targets it is checked against.

## Layout

| Path | What |
|---|---|
| `crates/core` | Fixed-step clock, vector math, telemetry recorder and live stream, latency histograms, Tracy profiling hooks (`tracy` feature) |
| `crates/tire` | Tire models (Magic Formula baseline, slip relaxation, lumped temperatures and pressure) |
| `crates/vehicle` | Vehicle dynamics: wheel + transient tire, drivetrain, suspension kinematics, steering (kingpin geometry, column), 6-DOF car with unsprung masses |
| `crates/track` | Tracks: centreline spline (with banking and a width per point), surface geometry and materials, terrain (generated or a measured heightmap), lap timing |
| `crates/audio` | Car sound synthesised from physics state: engine firing pulses through exhaust resonances, gear whine and clunks, tire squeal, kerbs, wind; WAV writer |
| `crates/render` | Direct3D 12 renderer (FFI, allowed `unsafe` like platform): MSAA, back-face culling, triple-screen frusta, sun shadows (cascaded shadow map, PCF), 2D overlay, screenshots, GPU timestamps; instanced meshes with materials and a procedural mesh toolkit (`mesh`: box, tube, sphere, tire, lathe, loft, `z_to`) |
| `crates/platform` | OS layer (FFI, allowed `unsafe`): DirectInput, FFB thread, WASAPI audio output, window, precise timing |
| `tools/tire-rig` | Headless tire test rig that writes telemetry CSVs |
| `tools/drive` | Drivable build: wheel + pedals + FFB + 3D view (a procedural FF1600 with moving suspension and wheels, a cockpit with a turning steering wheel and a working dash) and HUD, on a track or the proving ground; records every session as a replay (`drive replay FILE`); car sound live, or to a WAV with `drive audio` |
| `tools/chassis-rig` | Headless handling tests: suspension kinematics and load-transfer checks, skidpad, step steer, steering ramp, braking, acceleration |
| `tools/ffb-replay` | Replays a logged drive through the physics and splits steering torque by source; hands-off release rig |
| `tools/track-info` | Track corners, elevation and a centreline CSV |
| `tools/track-import` | Builds a track and its heightmap from LiDAR terrain and an OpenStreetMap outline |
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

Wheel and pedals are set in `config/controls.toml` (`drive calibrate`
writes it). Two keys set the steering force:

- `ffb_gain`: the rack command is the car's steering torque x `ffb_gain`
  / `base_max_torque_nm`, and it clips at 1 (full scale). The column
  friction and damping go through the same gain.
- `ffb_max_output`: scales the rack command, so a full command gives this
  share of the base's peak (0.8: 80 %, a half command 40 %), and caps the
  total with the soft lock and column feel at the same share. Raising it
  makes the wheel stronger but does not move the clip point. The column
  feel is not scaled by it, so `ffb_gain` 1.0 gives true N m at the rim
  for the rack only with `ffb_max_output` 1.0.

## Tracks

- `tracks/apex_park.toml` (the default): an original 1.9 km club circuit.
- `tracks/brands_hatch_indy.toml`: the Brands Hatch Indy circuit, built by
  `track-import` from public data: Environment Agency 1 m LiDAR terrain
  (Open Government Licence) and an OpenStreetMap outline (ODbL; the track
  file and its `.height` file are under the ODbL). Approximate, not a
  survey: see the notes at the top of the file.

```bash
cargo run --release -p apex-drive -- preview 60 --track tracks/brands_hatch_indy.toml
```

To rebuild it, fetch the inputs (the commands are in
`data/tracks/import/brands_hatch_indy.toml`) into the git-ignored
`data/raw/brands_hatch/`, then:

```bash
cargo run --release -p apex-track-import -- data/tracks/import/brands_hatch_indy.toml
```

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
