# Visual fixtures are named scenes rendered with the car parked and the physics in lockstep, so two runs on one machine agree bit for bit

- Status: accepted
- Code: `tools/drive/src/fixtures.rs` (the spec, `Sequence`), `tools/drive/src/app/fixtures.rs` (`shoot`, `plan`, `place`, `place_between`, `track_camera`, the manifest), `tools/drive/src/app/display.rs` (`Hold`); `data/visual/fixtures.toml`; `crates/render/src/lib.rs` (`AdapterInfo`, `driver_version`), `crates/render/src/d3d12.rs` (`Renderer::adapter_info`)
- Issues: APE-339, APE-340, APE-496

## Context

The preview's shots follow a robot round the lap: good for seeing the
renderer at work, poor for comparing two builds, because a change to
the car's physics or the robot moves every shot. A visual regression
needs the same picture of the same scene, every run, so that any
difference is the renderer's.

## Decision

- **Scenes are data** (`data/visual/fixtures.toml`): where the car
  stands (lap distance, offset, steering), the camera (an orbit round
  the car, the cockpit, or a camera on the track's ground looking at a
  point on it), the clock (date and local time at the track), the
  weather (clouds, visibility, rain, the track's wetness), the settings
  (quality preset, textures, exposure) and the size in pixels.
- **Nothing a machine or a user sets leaks in.** The display settings
  are the defaults (`render_only_config(None)`, not the user's
  `controls.toml`); textures default to `none` (the procedural surfaces:
  photo-scanned sets live in `data/raw`, fetched per machine); the HUD
  and sound are off; exposure is fixed unless a scene asks for auto.
- **The car is parked, not driven.** It is placed at its spot, brakes
  full on, steering held, and stepped for `settle` seconds (1 s: it
  sinks onto its springs) with the physics in lockstep with the frames
  (`--repeatable`'s machinery: 250 frames a simulated second), so every
  frame shows the same state on every run, however the threads are
  timed. The shot is taken at simulated time `settle`.
- **Seed.** A parked car, no robot and no particles leave nothing
  random to seed: the scene is deterministic by construction, and the
  spec has no seed to set.
- **The manifest** records every setting of every scene, the size and
  MSAA used, the sun's elevation, the frames rendered, the SHA-256 of
  each file, and the GPU: its name, PCI vendor and device ids and the
  user-mode driver version (`CheckInterfaceSupport(IDXGIDevice)`'s
  64-bit value as four 16-bit words, as Windows shows it).
- `--twice` renders every scene again and compares file by file.
- **Buffers.** Each scene shoots its `buffers` (all by default: the
  picture, then depth, normals, albedo, material, shadow, occlusion,
  object; ADR render/shaders-diagnostic-buffers.md) on consecutive frames
  of the parked car, the picture first, so it is the same frame with or
  without them. `shots fixtures` compares two runs (ADR
  shots/fixtures-compare.md).
- **Sequences** (APE-496). A scene with `sequence = { frames, dt,
  speed | turn_deg_s }` also shoots `frames` beauty pictures in a row
  (`frame_00.png` ..), for the scoring's temporal category. Only the
  camera moves: a track camera and its target slide along the lap at
  `speed`, an orbit camera turns round the car at `turn_deg_s`; the car
  stays parked, so the frames stay deterministic by the same argument
  as the stills. `dt` must be a whole number of the lockstep's 4 ms
  frames, and each frame is taken on its own render frame (its shot is
  due half a frame before it, so float rounding cannot move it). The
  sequence starts after the stills, and **every render frame** from 8
  before the first sequence frame to the last one draws from the moving
  camera (`DisplayArgs::hold`, a view per render frame, looked up by
  index in the render loop), not only the frames that are saved: what
  keeps a history across frames (SSR's) sees the camera's real path, as
  in play, instead of a jump from the default camera each time. The
  moving track camera interpolates between the track's stations
  (`place_between`); the stills keep `place`'s nearest station, so
  adding a sequence changes no existing picture. The manifest lists the
  frames as files (`buffer` `frame_NN`, their time and render frame),
  so `--twice` and `shots fixtures` compare them like any buffer.

## Consequences

- On this PC (GeForce RTX 5070 Ti, driver 32.0.16.1742) all eight
  scenes, every buffer (64 images), agree bit for bit between two
  runs, auto exposure included (~3.7 s a scene with the startup).
- Across GPUs or drivers pictures will differ in rounding: compare a
  run against a reference from the same adapter and driver (the
  manifest says which), and judge differences with tolerances (APE-340).
- The sequence `zandvoort_straight_pan` (8 frames 32 ms apart, 15 m/s,
  1280x720) agrees bit for bit between two runs on this PC, all 16
  images (4.9 s with the startup).
- A scene that needs the car to move (sparks, spray, motion blur, the
  wheels turning) is not a fixture yet: it would need a scripted,
  seeded drive instead of a parked car. A sequence moves only the
  camera.
