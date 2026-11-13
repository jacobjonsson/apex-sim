# CLAUDE.md

Working rules for Claude sessions in apex-sim, a physics-first racing
simulator in Rust. Start with [README.md](README.md) for the crate layout.

## Read first

- [docs/ROADMAP.md](docs/ROADMAP.md): the plan, what is done, what is next
- [docs/CONVENTIONS.md](docs/CONVENTIONS.md): units, axes and sign rules.
  Follow them in all physics code.

## Rules

- **Commit only when asked.** Leave changes uncommitted unless the user says
  to commit.
- **Never run force feedback while nobody is holding the wheel.** A direct
  drive wheel can spin hard and hurt someone or damage itself. Do not run
  `drive` (the driving mode), `drive calibrate*` or `ffb-spike` yourself.
  Test with tools that touch no devices:
  - `cargo run --release -p apex-drive -- preview [SECONDS]`: renderer
    check, a robot drives
  - `cargo run --release -p apex-drive -- lap [LAPS]`: headless robot laps
  - `cargo run --release -p apex-ffb-replay`: replays a logged session
    (`out/drive/session.csv`) and splits steering torque by source
  - `cargo run --release -p apex-drive -- audio [SECONDS]`: the car's
    sound to `out/audio/robot.wav` (or `audio FILE` for a replay)
  - `chassis-rig`, `tire-rig`, `track-info`: headless rigs
  - `track-import`: rebuilds an imported track from the files in
    `data/raw/` (downloading new source data needs the user's OK)
- **`unsafe` only in `crates/platform` and `crates/render`.** The workspace
  denies `unsafe_code`; only those two FFI crates opt back in. Keep their
  unsafe surface small. Put everything else in safe code.

## Build and test

```bash
cargo test --workspace
```

```bash
cargo clippy --workspace --all-targets
```

The project targets Windows (DirectInput, Direct3D 12).
