# apex-sim

A from-scratch, physics-first racing simulator in Rust.

The plan and its history live in Linear
(<https://linear.app/apex-sim/team/APE/projects>): one project per area, each
with a "Roadmap history" document of finished work. See
[docs/CONVENTIONS.md](docs/CONVENTIONS.md) for units, axes and sign rules,
and [docs/ARCHITECTURE.md](docs/ARCHITECTURE.md) for the data-oriented rules
code that runs every step, frame or audio buffer follows.
[docs/VALIDATION.md](docs/VALIDATION.md) lists where the car data comes from
and the handling targets it is checked against.

## Layout

| Path | What |
|---|---|
| `crates/core` | Fixed-step clock, vector math, telemetry recorder and live stream, latency histograms, Tracy profiling hooks (`tracy` feature) |
| `crates/tire` | Tire models (Magic Formula baseline; `brush`: a discretised brush on a flexible carcass whose base twists, stretches and bends (slip stiffness saturating with load) and follows camber, opt-in with `--tire-model brush`, fitted to the MF over a load range by `brush_fit` or to the tire file's `[targets]` by `target_fit` (`targets`), with a rubber friction law in sliding speed, temperature and flash heating, `friction`; lumped temperatures and pressure) |
| `crates/vehicle` | Vehicle dynamics: wheel + transient tire, drivetrain, suspension kinematics, steering (kingpin geometry, column; a driven front's CV joints, their couple steering the car on power: torque steer), 6-DOF car with unsprung masses and a fuel load that moves its mass, CG and inertia (`fuel`: the fuel in a box tank, sinking as it empties, sloshing as a damped mode, and a pickup that sucks air and starves the engine); brakes from pedal to line pressure to clamp, pad friction against disc temperature, each corner's disc, pad and caliper heating and cooling, the fluid boiling past its boiling point (a long pedal, then the floor) and the pads wearing with their temperature (`brakes`); a road car's driver aids (`aids`: ABS on a hydraulic unit with rate-limited valves, cycling each wheel round its peak slip; traction control cutting the engine and braking a spinning wheel; ESC braking one wheel to a single-track reference yaw rate); barrier contact (`contact`: capsules for the wheels, nose, tub and sidepods against the track's walls, penalty spring-damper with friction) |
| `crates/track` | Tracks: centreline spline (with banking and a width per point), surface geometry and materials, terrain (generated or a measured heightmap), the pit lane (`[pit_lane]`: drivable asphalt from its entry on the lap to its exit, the lap's verge stopping at the pit wall beside it), lap timing, a geometry and surface validator (`validate`: welded-mesh topology, inverted triangles, folds, cracks, slivers, width / bank / grade jumps, drawn against felt heights, each finding placed with its severity), scenery (`scenery`: barriers, buildings, grandstands and trees from the track's scenery file, plus guard rails, tyre walls, the pit wall and garages along the pit lane, start gantry, marshal posts and braking boards placed from the track itself; `horizon`: the far land beyond the track's ground, measured where the scenery file names a far file (`far`: coarse LiDAR ground and canopy, OpenStreetMap land use, hedges, buildings and major roads, kilometres out; the canopy split into woods and the trees standing alone or in lines), else fields, hedgerows and woods on made-up hills out to 6 km) |
| `crates/anim` | Skeletal animation (GitHub issue 9): skeletons (joints in any order, evaluated parents first) and poses, world and skinning transforms, look rotations, two-bone IK, swing-twist, and `curl`, which closes a chain of phalanges round a cylinder until each touches it |
| `crates/audio` | Car sound synthesised from physics state: engine firing pulses through exhaust resonances, gear whine and clunks, tire squeal, kerbs, wind, the plank scraping the road; WAV writer |
| `crates/render` | Direct3D 12 renderer (FFI, allowed `unsafe` like platform): shaders compiled to DXIL (shader model 6.0) when the crate is built, by the pinned DXC (`build.rs`, `dxc.toml`, `dxil.rs`: one variant per MSAA sample count, nothing compiled or converted at startup), the driver's pipelines kept between runs (`pipeline_cache`); metallic-roughness PBR (GGX, clearcoat; woven carbon fibre and clear glass), a physically based sky (`atmosphere`: Rayleigh, Mie and ozone scattering with multiple scattering; `sky`: sun position, haze and a cumulus layer that casts shadows) lighting and reflecting on everything (prefiltered cubemap and SH irradiance, built on the CPU) and seen through aerial perspective, HDR with auto exposure (metered on the GPU, adapting over seconds) and ACES tone mapping, half-resolution SSAO, screen-space reflections on wet ground, MSAA, back-face culling, triple-screen frusta, sun shadows (three cascades out to 400 m, PCF), 2D overlay (rectangles, and antialiased rounded boxes, lines, arcs and gradients) with a vector font (`font`), screenshots, per-pass GPU timestamps, one track swapped for the next in place (`clear_track`, `remove_meshes`; `resources` and `video_memory` show what is held); skinned meshes (`skin`, `skin_gpu`: up to four joints a vertex, linear or dual-quaternion blending, skinned on the GPU by a compute pass into a vertex buffer every pass draws); instanced meshes with materials and a procedural mesh toolkit (`mesh`: box, tube, sphere, tire, lathe, loft, `z_to`; `lathe_uv`, `loft_uv` with texture coordinates in metres); textured meshes in glTF's metallic-roughness layout (`mesh_textures`: colour, occlusion-roughness-metalness and normal images as texture arrays, mipmapped and block-compressed to BC3/BC5, normals with +y up the image as Blender exports them) and a glTF 2.0 reader for them (`gltf`: `.glb` nodes, meshes, metallic-roughness materials with Blender's clearcoat, emissive strength and transmission extensions, emissive images, alpha masks (cut out, in the shadows too), alpha blending (sorted with the glass) and double-sided faces, and their PNG and JPEG images, in the sim's axes); procedural surface textures (`texture`: asphalt, kerb concrete, grass, soil; mipmapped, anisotropic, no visible tiling; the albedo block-compressed to BC3 at load, `bc`), or photo-scanned CC0 sets in their place (albedo, normal, roughness, AO, height; read by PNG and JPEG decoders, `png` and `jpeg`), with per-surface detail, a track map (rubber), a ground map (terrain normals and sky visibility) and decals (skid marks); foliage shading, leaf cards (faced to the eye, cut to leaves per MSAA sample, the sky showing between them; in the shadow map too) and see-through chain-link fence fabric; per-view frustum culling and per-mesh distance ranges (levels of detail) for static scenery; effects (`effects`, `particles`): a wet track (darker, glossier, puddles with rain rings, the rubbered line drying first), rain streaks, drops on the visor, particles (spray, mist, dust, grass clippings, tire smoke) lit per particle, sparks off a scraping plank (burning titanium glowing as a black body, drawn as streaks) and softened against the scene, rear-view mirrors drawn from the camera's reflection, the blur of turning spokes, hot parts glowing as a black body does (`blackbody`: Planck through the CIE colour matching functions, in the renderer's units); quality options (`RenderOptions`: shadow map size, anisotropy, how far the scenery keeps its detail), GPU time per pass with the frame's percentiles, draw and triangle counts; the D3D12 debug layer only on request (`APEX_D3D12_DEBUG=1`, or `gpu` for GPU-based validation too), its warnings and errors printed to stderr |
| `crates/platform` | OS layer (FFI, allowed `unsafe`): DirectInput, FFB thread, WASAPI audio output, window, precise timing, a machine-wide GPU lock (`gpu_lock`: a named mutex the preview, bench, menu-preview and GPU tests take turns on across processes; `drive` never waits on it but marks itself running, so a run beside it says its timings are unreliable) |
| `tools/tire-rig` | Headless tire test rig that writes telemetry CSVs; compares the brush with the MF within its fitted load range; its quarter car carries the static load of the tire's axle (`--car`, the FF1600 by default); `tire-rig report` checks the brush against the tire file's `[targets]` (pass / fail, `out/tire-rig/<tire>/report.txt`) and `tire-rig fit` fits it to them (or to the MF when there are none); `tire-rig fit-brush` fits a `[brush]` section's geometry to a tire's MF over a load range, then `tire-rig fit-friction` its friction law's Tg and scale |
| `tools/drive` | Drivable build ([docs/DRIVE.md](docs/DRIVE.md): commands, options, keys): wheel + pedals + FFB + 3D view (a procedural FF1600 with moving suspension and wheels: the wishbones between their 3D chassis pivots and ball joints, the tie rods and toe links to the rack and chassis, as the linkage solves them, a cockpit with a turning steering wheel, a working carbon dash and the driver's arms on the wheel, `arms.rs`; optional head movement from the g-forces, `head.rs`) and HUD, on a track or the proving ground, with the rubbered-in racing line, LiDAR-shaded terrain and skid marks, and the circuit scenery (`scenery.rs`: barriers, buildings, grandstands, pits, a start gantry with working lights, marshal posts, braking boards, trees by species and season, with leaf cards near, in three levels of detail; the far land in `horizon.rs`, its villages and roads in `villages.rs`); records every session as a replay (`drive replay FILE`); car sound live, or to a WAV with `drive audio`; the wheels' spray, dust, grass and smoke and the plank's sparks (`effects.rs`), rain (`--rain`), working mirrors and blurred spokes at speed; the car (`car_model.rs`: ~140 draws, one level of detail: the one car is never small in the picture, APE-388), or the model its car file names (`[visual] model`, `visual.rs`: a `.glb` whose body, wheels, steering wheel, mirrors and eye replace the procedural car's; no bundled car has one now), the car in its own original livery printed into its texture (`livery.rs` over the atlas and its bake in `skin.rs`): the stripe, its race number on roundels on the nose and sidepods, invented sponsors, the driver's helmet design and suit (livery shoulders and piping, seams, chest badges, the sponsor across the back; a HANS yoke, visor seal and peak, a chin bar), panel seams with fasteners, and the tires' maker and size on their sidewalls; wear that builds over a session (`wear.rs`, per physics step, so a replay wears the same: rubber marbles on the sidepods, grime low down and wet, stone chips on the leading edges, spray marks, brake dust on the rims; masks in the livery atlas, `fixtures ff1600_worn`); quality presets low/medium/high (`quality.rs`) and a GPU budget the preview fails on; photo-scanned texture sets (`textures.rs`, `data/textures/manifest.toml`: `drive textures`, `textures fetch` asks before downloading to `data/raw/textures`, `textures standin` for stand-ins, `--textures DIR|none`); practice only, one car on the track (APE-386: races, qualifying and robot opponents went); practice starts in the pit lane (`Track::pit_start`: a pit box past the start/finish line, so the drive out is an out-lap; a reset goes back there); the robot that drives the headless and preview modes put back on the track by a marshal (`marshal.rs`) when it is stuck after a spin or an off; pause (P), restart (F5) and TV cameras (`tv.rs`: posts along the track that follow and zoom on the car; C cycles cockpit, chase and TV, `--camera tv`), in replays too; the track's barriers as walls you can hit (`walls.rs`: guard rails, tyre walls, concrete, fences, each as hard as it is), contact felt as a capped kick in the steering and heard as a crunch or a scrape and `drive bench`, the preview on triple screens once per preset; the front end (`drive menu`; `menu/`, `frontend.rs`): main menu, track select with the layout map and credits and the practice session (fuel, brake pads, brake fluid), car select with its specs, settings written back into the config, controls calibrated from every connected device (`menu/calibrate.rs`: the wheel, pedals, buttons, shifter and menu buttons, step by step, reviewed before saving), on the keyboard or the wheel's hat and buttons, over the highlighted track (built on a worker thread as the list scrolls, swapped into the one renderer when ready) (`drive menu-preview --shots DIR` photographs every screen without devices); visual regression fixtures (`drive fixtures NAME|all|list`, `fixtures.rs`, `data/visual/fixtures.toml`: the FF1600 and Zandvoort scenes at a fixed camera, clock, weather, settings and size, the car parked and the physics in lockstep, with their diagnostic buffers (depth, normals, albedo, material, shadow, occlusion, object; `apex_render::Diagnostic`) and a manifest of the GPU and driver; `--twice` checks two runs agree); named headless scenarios (`drive scenario NAME|all|list`; `scenario/`: a barrier hit, a spin recovery), each with its checks, scenarios x seeds on every core, and an event trace per run (`trace.rs`: the robot's decisions with their reasons, barrier hits as episodes, the marshal, spins, offs) in `out/scenario/<name>/<seed>.trace`; `--set K=V` tries a parameter (a scenario's, `contact.*`) without editing code; scenarios written as data (`data/scenarios/*.toml`, `scenario/spec.rs`, docs/SCENARIOS.md: car and track, start, an input timeline, the weather, assertions over car 0's telemetry each with its band's source; FF1600 launch, braking, skidpad and kerb), their telemetry as CSV |
| `tools/chassis-rig` | Headless handling tests: suspension kinematics and load-transfer checks, skidpad, step steer, steering ramp, braking, acceleration, torque steer; driver aids (ABS stop and its cycle rate, launch, split-friction stop, FMVSS 126 sine with dwell, each with the aids on and off); `--layout fwd|awd` for the car driven through other wheels, with its own (estimated) validation targets; `chassis-rig manoeuvres`: the manoeuvre suite (steady state, step steer, frequency response, load transfer, braking, acceleration, tire curves) judged against sourced bands, with SVG plots and `report.md` (docs/MANOEUVRES.md) |
| `tools/ffb-replay` | Replays a logged drive through the physics and splits steering torque by source; hands-off release rig; `end-stop`: the soft lock held by a simulated hand in closed loop; `signal`: the FFB output on a virtual wheel, checked against injected faults |
| `tools/track-info` | Track corners, elevation and a centreline CSV |
| `tools/track-import` | The importer, a library the track editor runs (`track-editor fetch`, `build`): fetches (after asking) and builds a track, its heightmap, its pit lane (the OpenStreetMap pit-lane ways from the lap back to it) and its scenery from LiDAR terrain and surface models and OpenStreetMap |
| `tools/track-editor` | A local web editor for imported tracks (`track-editor serve`, http://127.0.0.1:8417; docs/TRACK_EDITOR.md): the built track over its aerial photo and LiDAR layers (tiles drawn from the raw rasters), hand fixes to edges, centreline, kerbs, run-off, barriers, stands and the start line saved to `data/tracks/edits/<id>.edits.toml` (every build applies them), notes pinned on the map, preview builds into `out/` with their summary and before/after, robot laps on the preview, apply to `data/` behind a confirmation, a wizard that imports a new circuit; the same from the command line for agents (`build`, `fetch`, `new`, `render`, `notes`, `note`, `edits`, `preview`, `lap`, `geometry`), the pictures as PNGs to Read |
| `tools/telemetry-plot` | Live strip charts of the channels `drive` streams over localhost UDP |
| `tools/props` | Property and metamorphic tests of the car's physics (`props run all`, docs/PROPERTIES.md): seeded random cases on the flat proving ground, the invariants (`apex_vehicle::invariants`: finite state, physical bounds) every step, mirror, translation, rotation, coasting, braking, free fall and standstill relations under stated assumptions, shrinking a failure to a minimal case file with its step and state; kept cases in `data/props/cases` |
| `tools/evidence` | The shared verification result schema (`apex-evidence`, docs/VERIFICATION.md): pass / fail / needs_review, provenance, metrics with units and threshold sources, evidence with SHA-256, rerun commands; written by `xtask verify` and `drive scenario`, read by `cargo xtask report` |
| `tools/xtask` | `cargo xtask verify`: the comment ban, clippy, tests, robot laps and the preview in one command, `out/verify/summary.json` (the shared result schema) and a table; `cargo xtask report [PATH]` reads any result; `--perf` adds the bench and perf previews and gates their timings against the machine's baseline (`data/perf/baseline.toml`, `--save-baseline`) and a preview at the Nürburgring held to the GPU budget; `--quick`, `--only`, `--track`. `cargo xtask ab BASE_REF [RUN ...]`: the same runs (`lap`, `preview`, `bench`, `perf`, `scenario`, `chassis-rig`, `tire-rig`, `parking`) on a base commit and on the working tree, before -> after tables in `out/ab/<id>/ab.md` and `ab.json`, shot diffs; base builds cached per commit in `%LOCALAPPDATA%\apex-sim\ab`. `cargo xtask sensitivity`: each FF1600 car, tire and wheel parameter -/+10 % one at a time, ranked by how much it moves the lap time and the validation targets, with its provenance kind (`out/sensitivity/`). `cargo xtask validation`: the FF1600's model-validation and uncertainty report, every envelope number judged as validated, weakly sourced, plausible only (an estimate's band), a behaviour check or unvalidated, with its band, confidence and traced sources, and the model's behaviours with the gaps (`out/validation/`, docs/VALIDATION.md). `cargo xtask dxc [fetch [--dry-run]]`: the pinned DirectX Shader Compiler apex-render builds its shaders with (where it is looked for, and its download). `cargo xtask comments count|check|ratchet|list|strip|same-code|adr-index`: the comment ban, its per-file budget (`data/verify/comment_budget.toml`, only goes down) and the tools the `/delete-comment` skill sweeps with |
| `tools/shots` | Screenshot tool for agents, no Python: crop and zoom, side by side (same detail of each, labelled), diff heat maps with numbers, contact sheets; `shots fixtures`: two `drive fixtures` runs compared image by image and buffer by buffer (identical, within the base's own rerun noise, or changed; base / now / heat map, mask, PSNR, SSIM, the suspected render pass); `shots score`: the pictures that changed judged by blind, calibrated graders (models or a person) per docs/VISUAL_SCORING.md, a deterministic failure never outvoted; one PNG out, at most 2,000 px |
| `tools/ffb-spike` | Wheel/pedal readout and 1 kHz force-feedback loop with timing stats |
| `tools/blender` | Scripted Blender cars (Python, not a crate): Cycles renders of the FF1600, and the driver's skinned arms (`driver_rig.py`: suit sleeves and gloves from Blender's CC0 human base meshes on an 18-bone-a-side skeleton, `data/visual/driver_arms.glb`), the game model exporter (`game_model.py`: reduced to a triangle budget, its materials baked into one set of images per part group, written as `.glb` for `[visual] model`) |
| `data/` | Data-driven definitions: cars, tires, wheels, tracks |
| `docs/` | Design docs |

## Build and test

The renderer's shaders are compiled when `apex-render` is built
(`crates/render/build.rs`, APE-404), by a pinned release of Microsoft's
DirectX Shader Compiler (`crates/render/dxc.toml`). It is not in the
repository; fetch it once per machine (32 MB, into
`%LOCALAPPDATA%\apex-sim\dxc`, shared by every checkout and worktree):

```bash
cargo xtask dxc fetch --dry-run   # lists the download
cargo xtask dxc fetch
```

```bash
cargo xtask test
```

`cargo xtask test` is `cargo test --workspace` with the test binaries
run side by side (8 at a time, the slowest first; the GPU tests one after
another, as they queue on the machine-wide lock anyway): about 45 s on
the 9800X3D against 97 s. `-p PKG`, `--jobs N`, `-- FILTER` (passed to
every binary); `cargo test` works as ever.

```bash
cargo run --release -p apex-tire-rig
```

The rig prints peak forces and writes CSVs to `out/tire-rig/`.

To drive, start the sim at its front end (`drive menu`):

```bash
cargo drive
```

`make drive` does the same where GNU make is installed (`choco install
make` on Windows). Options go after it (`cargo drive --gain 0.35`,
`make drive ARGS="--gain 0.35"`).

Wheel and pedals are set in `config/controls.toml`. The front end's
Controls screen calibrates them (wheel, pedals, wheel buttons, H-pattern
shifter, menu buttons; read shared, no force feedback) and writes it, as
`drive calibrate`, `calibrate-buttons`, `calibrate-shifter` and
`calibrate-menu` do from the console. Two keys set the steering force:

- `ffb_gain`: the rack command is the car's steering torque x `ffb_gain`
  / `base_max_torque_nm`, and it clips at 1 (full scale). The column
  friction and damping go through the same gain.
- `ffb_max_output`: scales the rack command, so a full command gives this
  share of the base's peak (0.8: 80 %, a half command 40 %), and caps the
  total with the soft lock and column feel at the same share. Raising it
  makes the wheel stronger but does not move the clip point. The column
  feel is not scaled by it, so `ffb_gain` 1.0 gives true N m at the rim
  for the rack only with `ffb_max_output` 1.0.

The wheel's dash and rev lights (Simagic FX PRO via SimPro Manager, or a
SimHub dash) work while `drive` runs: it publishes its telemetry as
Assetto Corsa's shared memory and starts a stand-in `out/dash/acs.exe`,
which those programs look for. SimPro shows the session as Assetto Corsa.
Turn it off with `[dash] enabled = false` in `config/controls.toml` or
`--no-dash`.

## CI

Changes reach `main` by a local merge once `cargo xtask verify` passes
on the PC (no pull requests; CLAUDE.md, "Verify a change"). GitHub
Actions (`.github/workflows/ci.yml`) checks each push to `main`, and any
PR, on two Windows runners and a Linux one side by side:

- **Tests and references**: `cargo xtask verify --only test`, the
  workspace's tests and the governed references (`refs`).
- **Clippy, envelopes, scenarios and properties**: `cargo xtask
  verify --only clippy`, `cargo xtask envelope --car ID` for every car
  with a reference (`.github/scripts/envelopes.sh`), `drive scenario all
  --seeds 4` and `apex-props run all`. Each step runs even when the one
  before it failed.
- **Linux headless tools**: `cargo xtask verify --only clippy,test,lap`,
  `drive scenario all --seeds 4` and every car's envelope on Linux, so
  the build off Windows doesn't rot ("Working without the PC" below).

Each check writes its `cargo xtask report` to the run's summary page and
uploads its `out/` results as the run's artifacts. Exit 3, needs review
(a baseline, band or reference changed or missing), fails the check with
"needs review": Jacob approves such a change before it merges.

CI does not run the preview shots, the bench or the perf gate (they need
a GPU and a fixed machine), nor the slower suites: the long-run scenario
suite (`cargo xtask verify --long`), `cargo xtask envelope --twice` and
more property cases (`apex-props run all --cases 400`). Run those on the
PC.
docs/adr/workspace/ci-workflows.md has the reasons.

## Working without the PC

The physics, the robot and the rigs build and run on Linux and macOS
(a cloud sandbox, a MacBook). Anything that opens a window, the GPU, the
wheel or the sound card needs the Windows PC (APE-387).

| | Windows PC | Linux, macOS |
|---|---|---|
| `cargo xtask test`, `cargo clippy --workspace --all-targets` | yes | yes (the GPU, window and DirectInput tests are Windows-only) |
| `drive lap`, `scenario` (and `long`), `campaign`, `tracks`, `textures`, `audio`, `replay FILE --headless` | yes | yes |
| `chassis-rig`, `tire-rig`, `ffb-replay`, `track-info`, `apex-props`, `apex-shots`, `track-editor` | yes | yes |
| `cargo xtask envelope`, `ab ... lap scenario chassis-rig tire-rig parking trajectory`, `sensitivity`, `validation` | yes | yes |
| `cargo xtask verify` | every step | comments, clippy, tests, `lap 3` and `--long`, `--envelope`; the preview shows as skipped (needs Windows/D3D12); `--perf` is refused |
| `drive` (driving), `calibrate*`, `menu`, `menu-preview`, `preview`, `bench`, `fixtures`, `replay` with a window, `ffb-spike`, the `telemetry-plot` window | yes | no: `drive` says it needs Windows |

The numbers are the same bits as on Windows: the simulation's `sin`,
`exp`, `powf` and the other transcendental functions come from the
pure-Rust `libm` crate (`apex_core::fmath::PortableMath`), not the
system's C library (APE-487). So the envelope and the exact-digest tests
are judged in full on every system, and the reference may be re-saved on
any of them.

`apex-render` needs no DXC off Windows: its build skips the shaders.
`data/raw` is only needed to import tracks and fetch textures; the
library tracks and the tests read the committed `data/tracks`.

## Builds for agents

Agents work in git worktrees (`.claude/worktrees/`, `~/.t3/worktrees/`),
each with its own empty `target/`. What helps them, measured on the Ryzen 7
9800X3D (16 threads) with other agents building alongside, so as a spread:

| Build | Before | After |
|---|---|---|
| `cargo build --release -p apex-drive`, new worktree | 64-82 s | 60-75 s with a warm sccache; 31-32 s with `--profile fast-release` |
| The same after a change in `tools/drive` | 36-43 s | 4.6-5.8 s with `--profile fast-release` |
| `cargo test --workspace --no-run`, new worktree | 44-80 s | 34-37 s with a warm sccache |
| `cargo test --workspace`, nothing to build | 289 s (2026-11) | 97 s (2026-11-20); 45 s with `cargo xtask test` |

- **`--profile fast-release`** (in `Cargo.toml`): release without LTO, with
  16 codegen units and incremental builds, in `target/fast-release/`. Use
  it in place of `--release` while iterating
  (`cargo run --profile fast-release -p apex-drive -- lap 3`). The physics
  is the same (`drive lap 3` prints the same laps); it runs about 25 %
  slower (21x real time against 27x), so measure performance (`bench`,
  FFB timing, lap-time throughput) with `--release`. `release` itself is
  unchanged: thin LTO and one codegen unit, for the shipped sim. In
  `release`, 41 s of a 64 s cold build is the `drive` binary's LTO and
  codegen, which nothing below can cache.
- **sccache, opt in once per machine**: `powershell -ExecutionPolicy Bypass
  -File scripts/setup-build-cache.ps1` installs sccache if it is missing
  and sets `rustc-wrapper = "sccache"` in your user-level
  `~/.cargo/config.toml` (`-Remove` undoes it). Nothing in the repository
  names sccache, so other machines and CI build with plain cargo. The gain
  is small: sccache keys each compile on its working directory, so across
  worktrees only the registry crates (`windows`, `serde`, `toml`, ...) hit.
  Our own crates and binaries and incremental (dev profile) builds are
  compiled again. Filling an empty cache costs about 12 s once.
- **Tried and not kept**: `rust-lld` as the linker made no measurable
  difference (release 42-45 s against 36-43 s, an incremental test build
  4.2 s against 4.1-4.4 s). A shared `CARGO_TARGET_DIR` would let only one
  agent build at a time (cargo locks it), and branches would keep
  invalidating each other's artifacts. Seeding a new worktree's `target/`
  from the main checkout saves no more than sccache, because a fresh
  checkout's files are newer than the copied artifacts and our crates
  rebuild anyway.
- **`cargo test` is mostly the tests running** (measured 2026-11-20):
  451 s of test time over ~40 binaries, which `cargo test` runs one after
  another (97 s); `cargo xtask test` runs them side by side (45 s, bound
  by the CPU: the same at 4, 8 or 16 at a time). Two thirds of it is
  `drive`'s robot laps at Zandvoort (302 s; the longest test 25 s), and
  in a lap 63 % of the physics step is the ground under the tires
  (`surface` in `drive lap`'s phase table: the tire envelope's ~160
  track lookups a step). Building our crates at opt-level 3 changes no
  test's time (447 s against 451 s): they already run near release
  speed.
- **`.claude/settings.json`** (Claude Code project settings): Python prints
  UTF-8 (`PYTHONUTF8`, `PYTHONIOENCODING`; the console's cp1252 crashed on
  `−` and `→`), common safe commands run without asking (cargo
  build/test/clippy, the device-free tools, read-only git, `git add` and
  `commit`), and `drive` itself, `drive menu`, `drive calibrate*`,
  `ffb-spike` and `git push` are denied. These rules match command text,
  not programs. They are a guard, not a sandbox.

## Videos

`drive preview` records a robot lap as an MP4 without touching a device
(APE-352). Each frame is piped raw into ffmpeg (`winget install
Gyan.FFmpeg`; found on the PATH or in winget's folder, or name it with
`--ffmpeg PATH` or `APEX_FFMPEG`), in lockstep with physics at 60 frames
per simulated second, so the video plays at real speed however slowly it
is drawn. `--clip FROM,TO` keeps only that stretch of simulated time and
ends the run there. The FF1600's flying lap of Zandvoort, from the
cockpit, 2 s either side of the line:

```bash
cargo run --release -p apex-drive -- preview 251 --track zandvoort --camera cockpit --size 1920x1080 --video out/video/zandvoort-lap.mp4 --clip 124.5,250.5
```

That is 7,561 frames (126 s, H.264 at CRF 18, about 425 MB), drawn in about
65 s. `--camera chase|tv` for another view (the preview no longer switches
to chase halfway when recording), `--no-hud` without the HUD, `--fps N`
another rate. `--frames DIR` writes the frames as `frame_000000.png` ...
instead (or as well): 8 MB each at 1920x1080, so give it a `--clip`; turn
them into a video with `ffmpeg -framerate 60 -i DIR/frame_%06d.png -c:v
libx264 -crf 18 -pix_fmt yuv420p lap.mp4`. To find a lap's line, `drive lap
2 --track zandvoort` prints the same lap times as the preview's robot
(at Zandvoort its timer starts 1.45 s into the run, so lap 1 ends at
126.8 s and lap 2 at 248.3 s).

## Tracks

The track library, `data/tracks/library.toml`, lists every track with its
id, display name, layout, length, country, credits and licence. Every tool
(`drive`, `drive preview`, `drive lap`, `drive audio`, `track-info`,
`ffb-replay track`) takes `--track ID` (`track-info ID`); a track file
relative to `data/` (`--track tracks/zandvoort.toml`) still works.
`drive tracks` lists the library (it touches no devices). A track needs
an entry there to be picked by id: an import (`track-editor build --apply`) writes the
track's entry itself (from the recipe's `[library]` table: venue, layout,
country, a note), with the built length and credits and licence for the
data it used, replacing only that entry.
Replays record the track's id and
a digest of its data (track file and heightmap), and `drive replay` warns
when the track has changed since.

`cargo test --workspace` (and so CI) checks every track in the library:
it loads, its asphalt never meets another part of the lap, its centreline
is asphalt all the way round (`every_library_track_is_sound` in
`crates/track`), and the robot drives `drive lap 3`'s three laps on it, all
valid, with lap 2 inside the car's robot lap window for that track and
lap 3 no slower (the robot learns its speeds lap to lap)
(`every_library_track_has_a_valid_robot_lap` in `tools/drive`, a few
seconds per track and car). The windows are per car: `[[robot_lap]]`
(`track`, `lap_s = [fastest, slowest]` s) in the car's targets file,
`data/targets/<car>.toml`, and the test drives every car whose targets
file has any. A new track needs a window for each such car: run `drive
lap 3 --car FILE --track ID` and put about +-0.5 s around lap 2. A change
that is meant to alter the robot's laps updates the windows.

## Cars

Each file in `data/cars` is a car; `drive`, `drive preview`, `drive lap`,
`drive bench` and `drive audio` take `--car FILE` (relative to `data/`),
the menu's car screen lists them all, and `chassis-rig FILE` runs its
handling tests on one (validation table for a car with targets,
`validation::car_targets`, `data/targets/validation/<car>.toml`).
`cargo xtask envelope|validation|sensitivity --car ID` judge one car
(ID the file's name without `_placeholder`; default `ff1600`).

- `cars/ff1600_placeholder.toml`, the default and the only car: a
  Formula Ford 1600, no wings (sources in docs/VALIDATION.md).

A car's aero is `drag_area` (drag through the CG, or at `drag_height`),
and `downforce_front` / `downforce_rear` (C_L A at each axle, pressing
along the body's -z), all three at the design ride height. An optional
`[aero.map]` scales them with the front and rear ride height the car
measures each step over the ground under each reference point, and with
yaw and roll, so the balance moves too
(`crates/vehicle/src/aero.rs`; `chassis-rig` prints it).
No bundled car uses the map or the plank now. An optional `[plank]` puts skid blocks under the
floor: stiff spring-dampers with friction against the ground, so a car
that bottoms out rests and scrapes on them (`drive lap` prints the lowest
ride heights and plank touchdowns). The skids wear by Archard's law
(`wear_mm3_per_n_m`, `skid_area_mm2`): a worn skid stands higher, and
`drive lap` prints each skid's wear per lap against `wear_limit_mm`. The
scrape is heard (`drive audio` lists each one) and throws titanium
sparks. An optional `[robot] pace_g` sets the lateral g the
reference robot plans for in that car (default 1.1; `--pace G` overrides
it, and `--pace grip[:SHARE]` plans at a share of the car's own grip, its
ramp-steer limit, 0.832 by default: 1.1 g in the FF1600, more in a car
with more grip, APE-438), and the robot's speed plan counts the downforce
(at the design ride height).

A car drives its rear wheels unless `[driveline]` says `layout = "front"`
or `layout = "all"` (`crates/vehicle/src/drivetrain.rs`). `[lsd]` is the
driven axle's limited-slip differential (with all-wheel drive the rear's;
the front's is `[front_lsd]`), and all-wheel drive needs a centre
differential or coupling:

```toml
[centre_diff]
front_share = 0.4    # open split to the front (0 = rear, front on demand)
preload = 50.0       # clutch pack across the two axles [N m], optional
power_ramp = 0.3     # plus this share of the input torque (coast_ramp off power)
viscous = 0.0        # viscous coupling [N m s/rad], optional
front_ratio = 0.957  # front final drive / rear's: matches smaller front tires
# locked = true      # a solid centre; front_stiffness / front_damping: front shafts
```

`chassis-rig FILE --layout fwd` (or `awd`) runs a car's tests driving
other wheels, built in code; `Car::driven_wheels` tells callers which.

An optional `[fuel]` tank (APE-189) holds `capacity_l` of fuel at
`density_kg_per_l`, its centre of mass `from_front_axle`, `height` (and
`left`) at design ride height, burned at `bsfc_g_per_kwh` (full throttle
at peak power; a Willans line elsewhere). With it `[mass]` is the car with
the tank empty, and the fuel aboard moves the mass, CG and inertia
(`crates/vehicle/src/params.rs`, `MassProperties`); dry, the engine
starves. A car carries fuel only when given it (`Car::set_fuel`):
`--fuel L|full` sets it, and without it practice, `drive lap` and
`chassis-rig` run the car as weighed, so their reference numbers stand.
The front end's session sets the fuel too (Fuel: none, or a share of the
tank).

`[fuel.tank]` (APE-220, `crates/vehicle/src/fuel.rs`) makes the tank a box
(`length`, `width`, `depth`): the fuel's centre of mass sits half its
level over the floor (a full tank's at `height`), its surface sloshes at
the tank's first mode with `slosh_damping`, and the pickup
(`pickup_back`, `pickup_left`, `pickup_height`) sucks air when the fuel
piles away from it; a `collector_l` (refilled at `refill_l_per_s`) feeds
the engine until it is empty, then the engine cuts. `[fuel] setup_l` sets
the springs' preloads for that much fuel aboard (0: as weighed);
`refuel_l_per_s` is the pit-stop rate (`Car::refuel`). `chassis-rig`
prints the sloshing frequencies and the g at which the pickup starves at
each level.

`[brakes]` (APE-188, `crates/vehicle/src/brakes.rs`) describes the
hardware: `[brakes.pedal]` (`force` at full pedal, leverage `ratio`, the
balance bar's front share `balance`), and per axle `[brakes.front]` /
`[brakes.rear]` (`master_cylinder_mm`, the caliper's `pistons_mm` on one
side, `effective_radius`), each with a `disc` (heat capacity, convection
`a + b v^0.8`, radiation, conduction to the hub) and `pad` (heat capacity
and share, `mu_by_temperature_c`: the friction curve, cold bite, window,
fade). Torque is `brake x 2 x p_line x A_pistons x mu(T_disc) x r_eff`;
the disc and pad temperatures follow the friction power. `Car::new`
starts the brakes warm (in their window); `drive` and its modes start them
at ambient (`--warm-brakes` starts them in their window, `--warm-tires`
the tires at their optimum), and telemetry carries `brake_disc_*`,
`brake_friction_*`, `brake_caliper_*`, `brake_pad_*` and
`brake_pedal_travel_*`. Optional (APE-222): `[brakes.fluid]` (dry and wet
boiling points, `water_percent` taken up, vapour per kelvin over boiling)
with each axle's `caliper` node (heat capacity, conduction from the pads,
convection, fluid volume) and its circuit (`master_cylinder_stroke_mm`,
`full_pedal_cm3`): boiling fluid lengthens the pedal and, once the stroke
is used up, caps the line pressure; and pad wear (`pad.thickness_mm`,
`pad.wear_mm_per_mj_by_temperature_c`), worn through to steel on iron.
Across sessions (APE-238): `drive` keeps the pads it ends with in
`out/drive/brakes.toml` (`--pads carried`, or Brake pads "Carried over"
on the track screen, starts on them; `--pads MM` on pads that thick), the
fluid's age sets its water (`--fluid-age MONTHS`, Brake fluid on the track
screen), boiling takes its latent heat from the caliper and worn pads hold
less heat. The HUD shows each axle's caliper and pad, the pedal's travel
and a warning (calipers hot, fluid boiling, pedal on the floor, pads low);
the wheel dash gets `padLife` and `brakePressure`; telemetry adds
`brake_vapour_*`. On a load-cell pedal, the setting Long brake pedal ("As
travel", `brake_long_pedal` in the config) reads the pedal as its travel,
so the vapour takes up the top of it. `drive lap` prints each lap's brake
energy, hottest pads and calipers, longest pedal and wear; `chassis-rig`
the fade test with the calipers, the same with wet fluid and worn pads (and
on a travel pedal), and a heat soak. The renderer
draws the discs glowing as hot iron does (`apex_render::blackbody`). The
compact form, `max_torque` and `front_bias` alone, is constant friction
without temperatures (the brakes before APE-188).

```toml
[brakes.pedal]
force = 557.09   # N at full pedal
ratio = 3.5
balance = 0.51783
[brakes.front]
master_cylinder_mm = 15.875
pistons_mm = [41.275]
effective_radius = 0.105
master_cylinder_stroke_mm = 25.4
full_pedal_cm3 = 2.0
[brakes.front.disc]
heat_capacity = 1200.0
convection = [0.7, 0.65]
radiating_area = 0.074
emissivity = 0.55
to_hub = 0.8
[brakes.front.pad]
heat_capacity = 200.0
to_disc = 1.5
convection = [0.15, 0.06]
heat_share = 0.08
mu_by_temperature_c = [[20.0, 0.37], [200.0, 0.45], [550.0, 0.45], [750.0, 0.33]]
thickness_mm = 12.0
wear_mm_per_mj_by_temperature_c = [[100.0, 0.04], [300.0, 0.05], [500.0, 0.5], [700.0, 4.0]]
[brakes.front.caliper]
heat_capacity = 300.0
to_pad = 1.5
convection = [0.2, 0.06]
fluid_cm3 = 10.0
[brakes.fluid]
dry_boiling_point_c = 312.0
wet_boiling_point_c = 216.0
vapour_cm3_per_kelvin = 0.15
# [brakes.rear] likewise
```

- `zandvoort` (the default, and the only track since APE-314): Circuit
  Zandvoort, the 4.26 km Grand Prix circuit, built by the importer (`track-editor build`) from
  public data: AHN4 0.5 m LiDAR ground and surface models via PDOK (CC0),
  asphalt edges from PDOK's 2024 aerial photo (CC BY 4.0) and an
  OpenStreetMap outline (ODbL; the track file and its `.height` file are
  under the ODbL). The banking (Hugenholtzbocht, Arie Luyendykbocht) is
  measured. Approximate, not a survey: see the notes at the top of the
  file. Its kerbs, gravel traps and paved run-off are measured in the
  aerial photo (APE-354, APE-356), its barriers are OpenStreetMap's checked
  against the surface model (APE-357), its far land is coarse AHN4 out to
  the North Sea (APE-355), and its trackside (the 2024 race's grandstands
  and hospitality buildings traced on the photo, the pit building, the
  dunes' sand, marram grass and scrub) is measured too (APE-359).

```bash
cargo run --release -p apex-drive -- tracks
cargo run --release -p apex-drive -- preview 60 --track zandvoort
```

To rebuild it (its recipe is `data/tracks/import/zandvoort.toml`), fetch
the inputs into its git-ignored `data/raw/` folder (`fetch` builds the
terrain service's requests (AHN4 via PDOK here; the Environment Agency,
Regione Lombardia and Wallonia sources are still there for other
recipes), the aerial photo's tiles and the Overpass query from the
recipe's bbox, shows each file's name, URL and estimated size and asks
before downloading; `--dry-run` only shows, `--force` fetches files
already on disk again), then build. The track editor is the one way to
import or rebuild a track (APE-435; `tools/track-import` is the importer's
library, which it runs): `build` makes a preview into
`out/track-editor/<id>/preview/` and leaves `data/` alone; `--apply` builds
into `data/` (Zandvoort's files are the FF1600 envelope's frozen inputs:
only with Jacob's OK):

```bash
cargo run --release -p apex-track-editor -- fetch zandvoort --dry-run
cargo run --release -p apex-track-editor -- fetch zandvoort
cargo run --release -p apex-track-editor -- build zandvoort
cargo run --release -p apex-track-editor -- build zandvoort --apply
```

A new circuit is easiest from the editor's import wizard in the browser
(`track-editor serve`, New track), or its steps from the command line:
`track-editor new search NAME`, `new raceways --bbox ...`, `new sources
--at LAT,LON`, `new recipe ID ...` (docs/TRACK_EDITOR.md). By hand, a new recipe needs a `bbox` ([south, west, north, east]), a `raw` folder,
the OpenStreetMap node of the start/finish line (`start_node`, the node
tagged `raceway=start-finish`, or one placed by hand where none is, as at
Zandvoort), a layout hint and options; see the Zandvoort recipe. The
importer walks the connected raceway ways from that node
until they close the lap, leaving out pit lanes and disused or unpaved
ways; the hint picks the layout where loops branch (`via` / `avoid`: way
names or ids; `pick = "shortest"` (default) or `"longest"`). It prints the
ways it chained and the other loops it found. A recipe can still list the
way ids itself (`ways`, with `start = [lat, lon]`). Where OpenStreetMap
maps too few grass edges to measure the width (under 10 % of the lap with
both sides mapped), the build needs `width` (metres) in the recipe and uses
that one width. Where two parts of a lap run side by side (the two legs of
Zandvoort's Hans Ernst chicane), each part's verge stops halfway across
the grass between their kerbs.
Where something other than the road (an earth bank, a pit lane at another
height) falls under the surface fit, the importer refits that station on
the dominant plane and says how many it refitted.

With `photo = true` (Zandvoort, APE-316) the asphalt edges are measured in
the aerial photo (`tools/track-import/src/photo.rs`), else taken from the
mapped grass. With `intensity = true` (for Environment Agency terrain;
the old English tracks used it), the asphalt edges
come from the Environment Agency's National LIDAR Programme intensity (1 m,
OGL): asphalt returns little of the laser and grass, paint and kerbs much
more, so the edge is the middle of that step across the track. `fetch` asks
the Environment Agency's survey catalogue which 5 km tiles cover the bbox,
downloads the latest survey of each (a ~40 MB zip) and unzips it to
`intensity_<tile>_<year>.tif` (the year goes into the credits). Where the intensity shows no clear edge, the mapped
grass edge is used. Measured this way the English tracks were 8-10 m wide
(typical), about 1 m narrower than the grass edges made them: OpenStreetMap's
grass starts beyond the kerb.

Every build also writes diagnostics, to `out/track-import/<track>/` (with
`--apply`; a preview to its folder's `diagnostics/`): an
overlay of the mapped edges, the outline and the built track on the LiDAR
relief (`overlay.png`), the same on the intensity when the recipe uses it
(`intensity.png`), elevation, bank and width along the lap
(`profile.svg`), and a checklist (`report.txt`: loads, no self-overlap,
centreline on asphalt, length, heights, grade, bank, width, LiDAR
coverage). A failed check makes the build exit with an error; look at the
overlay before trusting a new import.

The build also writes the track's scenery, `data/tracks/<track>.scenery.toml`
(next to the track file; same licences), when the recipe's surface model and
features are on disk (`fetch` downloads both: the terrain source's surface
model over the terrain's box, AHN4's 0.5 m DSM at Zandvoort, and an
Overpass query for `barrier` and `building` ways). Trees are the local maxima of the
canopy height (surface minus ground), buildings the OpenStreetMap footprints
at their LiDAR roof height (plus smooth raised patches the map lacks),
barriers the mapped walls, guard rails, tyre walls and fences, each checked
against the surface model (present, moved onto it, or missing; a debris fence
on a solid ridge stands on a guard rail or wall) and solid only where a car
leaving the track can reach it (APE-357: `barriers.txt` lists every way and
`barriers.png` shows the recipe's `barrier_closeups`; with `barriers =
"measured"` the ridges the surface model shows that are not mapped are added
too). `scenery.png` in the diagnostics shows them on the canopy height.
A recipe's `[[stand]]` tables add the grandstands and big buildings that
OpenStreetMap lacks, traced on the aerial photo (Zandvoort's race-week
stands are not in the winter surface model either): their height from the
surface model where it shows them, else estimated (`stands.txt`,
`stands.png`: the photo with a 10 m grid in the track frame for tracing).
With the photo, the build also measures what covers the ground (APE-359):
bare sand, marram grass, scrub, paving or lawn, pixel by pixel, on a 2 m
grid over the heightmap (`<track>.ground`, named in the scenery file;
beyond the photo, the far land's land use; `cover.png`, `cover.txt`). The
sim adds what it places from the track itself (guard rails and tyre walls
along the verges where nothing is mapped, unless the barriers are measured,
the pit wall and lane, start gantry, marshal posts, braking boards;
procedural woods for a track without a scenery file); `cargo test` checks
every library track's scenery keeps off the track.

A recipe's `[far]` table (12 x 12 km round its start line; Environment
Agency terrain, or AHN4 for Zandvoort: APE-355) adds the
far land kilometres round the circuit (`grid`: a
National Grid box; `cell`: 10 m; `output`: the far file, shared by layouts
of one venue). `fetch` asks the Environment Agency WCS for the same DTM and
first-return DSM scaled down to `cell` on the server (`SCALESIZE`; each
download stops at 3x its estimate, should the server send the 1 m grid
instead) and Overpass for the land use, woods and hedges over the box, and
for its building footprints (bare geometry) and major roads (motorway,
trunk, primary, secondary); `fetch --far` fetches only these. For a 12 x 12
km box that is ~9.4 MB each for the DTM and DSM, 3-9 MB of land use and
3-8 MB of buildings and roads. The build writes `data/tracks/<output>.far.toml`
and its samples `<output>.far` (20 m: the ground, the canopy, the land use;
then a block per building, its rectangle and roof height from the LiDAR or,
where that shows none, its size; the hedges and their trees from the canopy
and the roads with their widths in the `.toml`; on the National Grid, same
licences), names it in the track's scenery file with the track's frame, and
draws `far.png` (land use on the hills, canopy darker, roads grey, buildings
brick red, hedges black, their trees red, the circuit white) and `far.txt`
in the diagnostics. The far land is drawn only: it is not in the track's
data digest.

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
