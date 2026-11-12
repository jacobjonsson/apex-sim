# apex-sim

A from-scratch, physics-first racing simulator in Rust.

See [docs/ROADMAP.md](docs/ROADMAP.md) for the plan and
[docs/CONVENTIONS.md](docs/CONVENTIONS.md) for units, axes and sign rules.

## Layout

| Path | What |
|---|---|
| `crates/core` | Fixed-step clock, vector math, telemetry recorder |
| `crates/tire` | Tire models (Magic Formula baseline, slip relaxation) |
| `crates/vehicle` | Vehicle dynamics: wheel spin + transient tire (chassis next) |
| `crates/platform` | OS layer (the only crate with `unsafe`): DirectInput, FFB, precise timing |
| `tools/tire-rig` | Headless tire test rig that writes telemetry CSVs |
| `tools/ffb-spike` | Wheel/pedal readout and 1 kHz force-feedback loop with timing stats |
| `data/` | Data-driven definitions (tires, wheels; later cars and tracks) |
| `docs/` | Design docs |

## Build and test

```bash
cargo test --workspace
```

```bash
cargo run --release -p apex-tire-rig
```

The rig prints peak forces and writes CSVs to `out/tire-rig/`.
