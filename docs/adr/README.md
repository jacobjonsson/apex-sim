# Architecture decision records

The code carries no comments (APE-443; `cargo xtask comments check`,
CLAUDE.md "Rules"). A decision a reader cannot see in the code goes here
instead: an important, non-obvious choice, with the physics, numbers,
sources and the reason behind it.

One directory per crate or tool (`vehicle/`, `tire/`, `render/`, `drive/`,
...). One file per decision or tightly bound group of decisions, named
`<module>-<topic>.md` after the source module it governs
(`vehicle/brakes-thermal-model.md` for `crates/vehicle/src/brakes.rs`).
The index below lists them all.

## When to write one

- A model or method chosen over an alternative (an exact exponential
  step over explicit Euler; a brush tire over a Magic Formula).
- An equation, a constant or a parameter whose source or derivation is
  not in the code: the paper, the measurement, the APE issue.
- A rule the code must keep that the types do not enforce: an order of
  updates, determinism, a frame or sign that differs from
  docs/CONVENTIONS.md, a thread an object must stay on.
- A platform or driver quirk the code works around on purpose.

Not here: what the code already says (names, types, signatures), history
("it was X before"), and shortcuts meant to be fixed: those are APE
issues.

## Template

```markdown
# <The decision, as one plain sentence>

- Status: accepted
- Code: `crates/vehicle/src/brakes.rs` (`Brakes::step`, `BrakeParams`)
- Issues: APE-188, APE-222

## Context

What forces a decision: the physics, the constraint, what was measured.

## Decision

What the code does and why: equations, numbers with units, sources.

## Consequences

What follows: the limits it sets, what it costs, what would change it.
```

Status is `accepted` or `superseded by <file>`. When the code changes a
decision, change its record in the same commit.

## Index

### audio

- [The car's sound is synthesised from physics state, not sampled](audio/audio-procedural-synthesis.md)
- [Each car's engine voice is data in its car file, read once into fixed arrays](audio/audio-engine-voice.md)
- [The synth's DSP blocks are deterministic f32 parts chosen to sweep without clicks](audio/dsp-building-blocks.md)

### blender

- [Baked occlusion is weakened under the sim's SSAO, and decals keep their triangles when parts are reduced](blender/game_model-bake-and-reduce.md)
- [The track scene turns the HDRI by its measured sun position](blender/kit-hdri-sun.md)

### chassis-rig

- [The chassis rig prints toe, compliance and pivot sweep with their own signs](chassis-rig/chassis-rig-printout-signs.md)
- [The chassis rig runs fixed handling tests whose set-ups stand in for real procedures](chassis-rig/chassis-rig-test-procedures.md)

### core

- [The fixed-step clock counts integer nanoseconds and drops time it cannot catch up](core/clock-fixed-step.md)
- [Run digests are FNV-1a 64 over a value's Debug rendering](core/digest-fnv1a.md)
- [The simulation takes sin, exp, powf and the other transcendental functions from libm, not the C library](core/fmath-portable-transcendentals.md)
- [Latency is measured as two stamped chains against fixed budgets](core/latency-chains-and-targets.md)
- [Orientations are unit quaternions integrated by the exponential map](core/math-rotations.md)
- [Physics step phases are timed exclusively, in every build, off by default](core/phase-step-timing.md)
- [Tracy hooks compile to nothing unless apex-core's tracy feature is on](core/profile-tracy-hooks.md)
- [Headless rigs write their key numbers as a byte-stable JSON file](core/rig_summary-json-file.md)
- [Live telemetry goes over localhost UDP from lock-free per-lane rings](core/stream-wire-format.md)
- [Ground queries pick the highest surface near the wheel, and height matches contact bit for bit](core/surface-ground-queries.md)
- [The real-time CSV log never waits, and allocates only when its writer starves](core/telemetry-csv-recorder.md)

### drive

- [The driver's arms are two-bone IK to hands that shuffle round a round rim, or hold a wheel's grips, as a function of the steering angle alone](drive/arms-hand-shuffle-ik.md)
- [The robot measures its car before it plans, and plans its speeds from that car's grip, drive and drag](drive/autopilot-car-feel-and-plan.md)
- [The robot's line may run onto a kerb: its band widens only where there is one, ramped at the kerb's ends, and is the default line to the bit without kerbs](drive/autopilot-kerb-line.md)
- [The racing robot steers by feedforward curvature with damped path feedback, and drives its pedals from the plan with traction and lock control](drive/autopilot-racing-controls.md)
- [The robot driver has a racing-line mode and a centreline mode, turns itself round after a spin, and learns its speeds lap to lap](drive/autopilot-robot-driver.md)
- [A car's drawn body is a data file of parts, and its driver and cockpit move with it as one block](drive/body-data.md)
- [Front-end calibration sees only device polls and takes buttons on a press](drive/calibrate-front-end.md)
- [The drawn car is built once in a ground frame at one level of detail, sized from the car file, and prepared off the render thread](drive/car_model-ground-frame-and-detail.md)
- [The clutch is the largest of a pedal, a master paddle and a bite paddle scaled to the bite point, read from the rim through the FFB thread](drive/config-clutch-paddles.md)
- [The wheel's force is the car's rim torque times the rig's gain and the car's scale over the base's peak, clipped at a command of 1 and then scaled by the output cap](drive/config-ffb-scaling.md)
- [The sky follows the track's place and the clock, rain overcasts it and shortens the view, and the picture is graded to match photographs](drive/config-sky-and-grade.md)
- [The wheel's dash is fed by posing as Assetto Corsa: its shared-memory pages and a stand-in acs.exe](drive/dash-assetto-corsa-shared-memory.md)
- [A screenshot with its own camera is drawn with one symmetric projection, never split over the triple screens](drive/display-shot-projection.md)
- [The front end is laid out on a 1920 x 1080 grid in one restrained style](drive/draw-front-end-style.md)
- [The drive binary checks its whole command line before it opens any device](drive/drive-process.md)
- [What the wheels throw is emitted from the car's state on the simulation's clock, within a budget, and the plank's sparks follow its wear](drive/effects-particle-budget-and-sparks.md)
- [Visual fixtures are named scenes rendered with the car parked and the physics in lockstep, so two runs on one machine agree bit for bit](drive/fixtures-visual-regression.md)
- [The front end opens every game controller shared, never for force feedback, and drops the devices before DirectInput](drive/front_end-shared-devices.md)
- [The front end builds each backdrop on a worker thread and the render thread only swaps it in](drive/frontend-backdrop-worker.md)
- [The driver's head is a stiff, well-damped mass on a spring, pushed by the specific force, on the display only](drive/head-neck-model.md)
- [The far land is low batched meshes faded by the haze, with skirts over level-of-detail cracks, hazy crowns for woods and no shadows of its own](drive/horizon-far-land.md)
- [A DirectInput hat reads hundredths of a degree and is centred at 0xFFFF in its low word](drive/input-wheel-menu.md)
- [The robot learns a speed factor per 50 m stretch from what it saw there each lap](drive/learn-speed-factors.md)
- [barrier_hit_25 picks a tight bend that is not steeply banked](drive/list-barrier-hit-site.md)
- [Liveries are invented two-colour schemes painted in the car's own coordinates](drive/livery-design.md)
- [The marshal puts the robot back only after it has given up getting going itself](drive/marshal-rescue.md)
- [The car menu lists the cars up the ladder and starts on the last car driven](drive/menu-car-choice.md)
- [Only the driver's own sessions write the brake pads they end with](drive/pads-carried.md)
- [The preview times input to force against a simulated wheel, and its run starts with the render loop's first frame](drive/preview-latency-run.md)
- [The GPU may take half a 240 Hz frame at the 99th percentile, split into per-pass shares](drive/quality-gpu-budget.md)
- [The render loop takes the newest physics state after the swapchain wait, times shots on its own clock, and measures input to photon with DXGI's frame statistics](drive/render_loop-latency-and-clock.md)
- [A replay stores only the setup and the per-step inputs, XOR-coded, and ends with the car's digest](drive/replay-format.md)
- [The sim's driver has skinned arms and gloves on a skeleton the arms' IK drives, built from Blender's CC0 human base meshes](drive/rig-skinned-driver.md)
- [Scenarios step their car as drive lap does, and a run gives the same trace to the byte](drive/scenario-determinism.md)
- [The render snapshot smooths the driver's specific force and measures skids in energy per metre](drive/scene-render-snapshot.md)
- [Static scenery is batched in 120 m patches, and trees switch level of detail a patch at a time](drive/scenery-batching-and-trees.md)
- [Physics renders the rack's torque and the FFB thread the end stop and column, in device units where + is right](drive/session-ffb-threads.md)
- [The settings screen edits config/controls.toml as text, line by line](drive/settings-config-in-place.md)
- [Under --repeatable the preview's physics steps in lockstep with the frames, four 1 ms steps a frame](drive/shared-repeatable-lockstep.md)
- [A car's texture atlas stores the point of the car each texel shows, so paint is placed in metres](drive/skin-texture-atlas.md)
- [A spec's lane holder adds an integral to pure pursuit, and the kerb lane stays on the asphalt before the kerb](drive/spec-lane-holder.md)
- [drive lap judges the rim torque faded in as the FFB thread does, and counts a 5 N m change in 10 ms as a spike](drive/steer_stats-torque-metrics.md)
- [The step meter times one physics step in seven and counts allocations every step](drive/step_meter-sampled-phase-clock.md)
- [Ground sky visibility is cosine-weighted, and skid marks start at 400 J/m](drive/surface-maps-and-skids.md)
- [New telemetry channels are appended, and no new name starts like a column a reader finds by prefix](drive/telemetry-channel-order.md)
- [Photo-scanned textures are optional downloads, checked by hash, and the procedural ones stay without them](drive/textures-scanned-sets.md)
- [The event trace is a per-thread sink, off by default, that only reads and never allocates per step](drive/trace-event-sink.md)
- [The preview records at a fixed simulated frame rate into ffmpeg, with even sizes and BT.709](drive/video-recording.md)
- [Far-land buildings and roads follow the ground of their own level of detail](drive/villages-far-land.md)
- [A car's glTF model is read by node names, in the car's ground frame, with one level of detail](drive/visual-gltf-model.md)
- [Barriers are hard, damped walls per material: concrete stays crushed, rails, tyres and fences spring back](drive/walls-barrier-response.md)

### evidence

- [Evidence formats UTC dates with Howard Hinnant's days-to-civil algorithm](evidence/evidence-civil-date.md)
- [Evidence hashes with its own SHA-256 rather than a dependency](evidence/sha256-in-house.md)

### ffb-replay

- [ffb-replay replays a session open loop and splits the rim torque by physical source](ffb-replay/ffb-replay-open-loop-replay.md)
- [ffb-replay signal runs the FFB thread's own policy on a virtual clock and judges the output against injected faults](ffb-replay/signal-virtual-wheel.md)
- [Track replay drives the recorded line with a path follower, not the recorded steering](ffb-replay/track-path-follower.md)

### ffb-spike

- [The FFB spike caps its force, cuts out past 0.3 of lock and runs physics apart from the wheel's 1 kHz loop](ffb-spike/ffb-spike-safety-and-threading.md)

### platform

- [Heap allocations are counted per thread by an opt-in global allocator in apex-platform](platform/alloc_count-counting-allocator.md)
- [Audio goes out through an event-driven WASAPI shared-mode stream on its own thread](platform/audio-wasapi-stream.md)
- [Force feedback is one infinite constant-force effect on DirectInput 8](platform/dinput-direct-input.md)
- [The wheelbase is driven from its own 1 kHz thread through latest-value atomics](platform/ffb-output-thread.md)
- [The FFB thread owns the safety policy, so the wheel is safe even if physics hangs](platform/ffb-safety.md)
- [The soft lock and the column losses are rendered on the FFB thread](platform/ffb-soft-lock-and-column.md)
- [GPU-measuring runs take turns through a Windows named mutex; drive never waits](platform/gpu_lock-machine-wide-mutex.md)
- [Shared-memory dash telemetry is written unsynchronised; formats carry a packet counter](platform/shared_memory-torn-writes.md)
- [kHz loops sleep on a high-resolution timer, then spin the last 250 us](platform/timing-hybrid-sleep.md)
- [One Win32 window per process, allowed past the desktop's size](platform/window-one-per-process.md)

### render

- [The sky and the haze come from a physically based atmosphere evaluated on the CPU, in tables the shaders read with the same formulas](render/atmosphere-hillaire-bruneton.md)
- [Textures are block-compressed on the CPU at load time by our own BC encoder](render/bc-cpu-block-encoder.md)
- [Hot surfaces glow by Planck's law, not by a tuned colour ramp](render/blackbody-thermal-glow.md)
- [The shaders are compiled to signed DXIL by build.rs with a pinned DXC, never at startup](render/build-dxil-at-build-time.md)
- [The D3D12 debug layer is off unless APEX_D3D12_DEBUG asks for it, in test builds too](render/d3d12-debug-layer.md)
- [Nothing a frame in flight reads is changed or freed under it; nothing waits for it either](render/d3d12-frames-in-flight.md)
- [The caller waits on the swapchain's latency waitable before sampling the state to draw](render/d3d12-presentation-latency.md)
- [The renderer's formats, descriptor tables and constant layouts follow fixed rules shared with the shaders](render/d3d12-resources-and-descriptors.md)
- [Static meshes are kept as columns in draw order, and a view draws near to far](render/d3d12-scene-lists.md)
- [A screenshot frame is copied, never presented; a video capture frame is presented](render/d3d12-screenshots.md)
- [The renderer starts by doing its CPU work, the device and the pipelines side by side](render/d3d12-startup.md)
- [Front faces are counter-clockwise on screen, and depth is reverse-Z with an infinite far plane](render/d3d12-winding-and-reverse-z.md)
- [Auto exposure follows a trimmed scene key, makes up part of a change in light, and can run on frame time](render/exposure-metering.md)
- [The front end's font is our own stroke font, defined by a small path language](render/font-vector-strokes.md)
- [glTF models are read by our own reader and turned into the sim's axes on reading](render/gltf-reader-axes.md)
- [GPU frame statistics count screenshot frames apart](render/gpu-stats-screenshot-frames.md)
- [Photo-scanned textures are decoded by our own JPEG decoder](render/jpeg-decoder.md)
- [Procedural mesh builders return closed, outward-wound meshes with creased normals](render/mesh-builders.md)
- [Textured meshes use glTF's metallic-roughness image layout, as texture arrays](render/mesh_textures-gltf-layout.md)
- [The 2D overlay draws rectangles and signed-distance shaped quads, with no textures](render/overlay-sdf-quads.md)
- [Particles are simulated on the CPU as clouds moving through still air with quadratic drag](render/particles-cpu-simulation.md)
- [Pipelines are kept on disk as the driver's cached blobs, not in a D3D12 pipeline library](render/pipeline_cache-driver-blobs.md)
- [PNG is read and written by our own minimal codec](render/png-codec.md)
- [The renderer is built for latency, precision far from the origin, and a grade that leaves the light alone](render/render-design-choices.md)
- [Detail kinds read their parameters from detail_params and the vertex uv by a fixed encoding](render/render-detail-params.md)
- [The track-replacement GPU tests run one at a time](render/replace-serial-gpu-tests.md)
- [Each sample is tone mapped with ACES before the resolve, lamps keep their hue, and the image is graded and dithered](render/shaders-composite-tonemap.md)
- [A frame can be drawn as one diagnostic buffer instead of the picture, through the same passes, switched by one frame constant](render/shaders-diagnostic-buffers.md)
- [Lit meshes are drawn in groups, each with a specialised pixel shader entry point written for DXC's codegen](render/shaders-entry-points-compile.md)
- [Trees are leaf cards up close, cut crowns between and hazes far off, with coverage hashed where they stand](render/shaders-foliage.md)
- [A frame runs its passes in a fixed order over a camera-relative HDR scene whose alpha carries what the later passes need](render/shaders-frame-pipeline.md)
- [Surfaces are lit by metallic-roughness PBR from the sun and a prefiltered sky](render/shaders-lighting-model.md)
- [Carbon weave, brushed metal and textured meshes are shaded without per-vertex tangents](render/shaders-materials.md)
- [Particles, rain, spoke blur, glass, visor drops and mirrors are drawn only where they show, from formulas the CPU and shaders share](render/shaders-particles-rain.md)
- [Ambient occlusion and wet-ground reflections are marched in screen space from a half-resolution depth copy, the reflections reusing the last frame's](render/shaders-ssr-ao.md)
- [Track and ground surfaces are shaded from tiling world-mapped texture arrays, scans optional, without visible repetition](render/shaders-surface-detail.md)
- [Wet ground darkens early, holds standing water in low spots and ripples in the rain](render/shaders-wet-ground.md)
- [The sun's shadow map has three reverse-Z cascades fitted round the car, drawn from closed casters' back faces and read with a 3x3 PCF](render/shadow-cascades.md)
- [Skinned meshes are skinned on the GPU by a compute pass that writes a vertex buffer every other pass draws](render/skin-gpu-compute.md)
- [The sky lights the scene through a prefiltered cubemap and SH9, and its clouds are a model the shaders repeat](render/sky-environment-and-clouds.md)
- [The sun's position comes from the Astronomical Almanac's formula and a fixed table of time zones](render/sun-solar-position.md)
- [Meshes and textures go to GPU memory on a copy queue from any thread, through a bounded staging buffer](render/upload-copy-queue.md)

### shots

- [shots writes its PNGs with its own compressing encoder](shots/encode-compressing-png.md)
- [Fixture runs are compared image by image against the base's own rerun, and a scene's suspected pass is the earliest buffer that changed](shots/fixtures-compare.md)
- [Changed fixture pictures are judged by blind, calibrated graders, and no vote overrides a deterministic failure](shots/score-blind-calibrated-graders.md)
- [shots holds its output to 2,000 px on the long side](shots/shots-output-size.md)

### telemetry-plot

- [Strip charts draw each pixel column as the min-max bar of its samples](telemetry-plot/plot-min-max-columns.md)

### tire

- [The brush's base twists, stretches and bends so slip stiffness saturates with load](tire/brush-base-shape.md)
- [Each brush cell's friction limit is set once per step, and its heat is the slip power](tire/brush-friction-and-heat.md)
- [The physical tire is a discretised brush on a flexible carcass, stepped semi-Lagrangian](tire/brush-model.md)
- [The brush is tuned to the Magic Formula, which stays the regression oracle](tire/brush_fit-tuning-to-mf.md)
- [Brush cells follow Persson's rubber friction law with flash heating and a sliding history](tire/friction-rubber-law.md)
- [The baseline tire is a Pacejka MF 5.2 subset with TNO coefficient names](tire/mf-magic-formula-subset.md)
- [The brush is fitted to its targets sequentially, one parameter per target](tire/target_fit-sequential-fit.md)
- [A tire file states its targets, measured on the brush in steady pure slip](tire/targets-tire-file-targets.md)
- [Tire temperature is three lumped nodes stepped exactly, scaling grip through lambda_mu](tire/thermal-lumped-nodes.md)
- [Rolling radius, patch twist relaxation and bore torque follow brush theory](tire/tire-radii-and-twist.md)
- [Rolling loss grows with speed squared and works on the horizontal forces too](tire/tire-rolling-loss.md)

### tire-rig

- [The tyre rig judges the brush against the Magic Formula and measures relaxation by mean delay](tire-rig/tire-rig-brush-against-mf.md)

### track

- [A hairpin whose asphalt reaches past its centre fans its inside round one point, so it keeps its painted width](track/bends-fan-inside.md)
- [A cross-section stops short of where it would meet a neighbouring one, so tight bends keep their width and inside run-off without folding](track/bends-fold-limits.md)
- [The ground casts shadows through a coarse caster that never rises above the ground drawn](track/caster-ground-shadow-caster.md)
- [Measured far land is a drawn-only grid file on its source's datum, shared by a venue's layouts](track/far-measured-far-land-format.md)
- [The land beyond a track's ground is measured where a far file exists and made up from noise elsewhere](track/horizon-far-land-model.md)
- [The minimum-curvature line is refined towards minimum time by local bumps with an incremental speed profile](track/min_time-local-bump-refinement.md)
- [The nearest station is found from columnar centres with a grid and a proven narrow window, equal to the plain scan, and the lap distance is continuous between stations](track/nearest-station-lookup.md)
- [The robot's line is a minimum-curvature line and its speeds a two-pass profile on per-axle friction ellipses](track/racing_line-min-curvature-speed-profile.md)
- [Scenery is measured where the scenery file has it and placed from the track's geometry everywhere else](track/scenery-sources-and-placement.md)
- [The centreline is a closed centripetal Catmull-Rom spline resampled at even arc length](track/spline-centripetal-catmull-rom.md)
- [The ground is drawn in 4 m cells, split down to 0.5 m only where a cell misses the felt ground](track/terrain_mesh-refined-ground-cells.md)
- [Without measured ground, the terrain is a Shepard blend of the track's edge heights fading to z = 0](track/terrain-blended-heightfield.md)
- [Laps are timed at interpolated line crossings, with track limits judged on all four tires' tread](track/timing-sectors-and-track-limits.md)
- [The surface a tire feels is smoothed across facet edges, picked by rank, and queried bit for bit the same way](track/track-contact-surface-smoothing.md)
- [A track is built from a closed centreline into cross-sections every metre, with rules for kerbs, run-off, the pit lane and overlapping parts](track/track-geometry-and-materials.md)
- [Surface grip is a dry value per material scaled towards a wet ratio by a quadratic wetness blend](track/track-surface-grip.md)
- [A track's meshes and surfaces are checked by welding the render mesh, judging each defect against a band, and comparing the drawn height with the felt height](track/validate-geometry-and-surface-checks.md)

### track-editor

- [The software rasterizer draws lines as exact capsules and polygons by signed-area accumulation](track-editor/draw-rasterizer.md)
- [The edits' unsaved state is compared on their wire form with sorted keys](track-editor/edits-unsaved-fingerprint.md)
- [The browser applies elevation edits with the importer's own maths](track-editor/elevation-browser-mirror.md)
- [Findings run on plain station arrays, with thresholds tuned for tens of findings a track](track-editor/findings-detectors.md)
- [A recorded lap is timed by crossings of the unwrapped lap distance, and its height judged after its own datum](track-editor/recorded-lap-check.md)
- [The note watcher runs headless Claude Code with a dollar cap, a time limit and no way to apply](track-editor/watch-agent.md)
- [The point index searches rings of cells with a bound that ends for any query point](track-editor/geometry-point-index.md)
- [The editor's HTTP server is a small std::net server, one request per connection, on loopback only](track-editor/http-server.md)
- [A job's files are its own, its summary decides its status, and its event goes out before its state](track-editor/jobs-runs.md)
- [Map tiles are coded by the editor's own baseline JPEG and fixed-code PNG encoders](track-editor/jpeg_enc-tile-encoders.md)
- [The map and the profiles draw at the screen's resolution, not the track's](track-editor/overlays-level-of-detail.md)
- [The painted line is found by luma contrast and width measured in PDOK's photo](track-editor/trace-line-thresholds.md)
- [The command line prints through outln!, which ends quietly when stdout is a closed pipe](track-editor/util-stdout-closed-pipe.md)
- [The 3D view takes the keyboard focus when it opens](track-editor/view3d-keyboard-focus.md)
- [A new recipe's far land is a 12 km square on the source grid, as written by hand for the other tracks](track-editor/wizard-far-land.md)
- [The wizard's recipe form is drawn once and updated in place while typing](track-editor/wizard-form-focus.md)
- [The wizard's lap uses a local projection and names ways only when all run forwards](track-editor/wizard-logic-lap.md)
- [The wizard handles Overpass's busy answers and Nominatim's box order on purpose](track-editor/wizard-osm-services.md)

### track-import

- [Barriers are OpenStreetMap's ways checked against narrow ridges in the LiDAR surface](track-import/barriers-detection.md)
- [Dips and spikes in the lap's heights are bridged where they stand off a running median](track-import/build-despike.md)
- [An asphalt edge is the half-way crossing of the step from dark asphalt to its brighter border](track-import/build-intensity-edges.md)
- [A track is built from a smoothed OpenStreetMap outline, measured asphalt edges and a plane fitted to the LiDAR](track-import/build-pipeline.md)
- [On a long straight the asphalt edges are straight lines fitted to the photo's edge hits](track-import/build-straight-edges.md)
- [The road surface is fitted robustly, and its cross-section as a piecewise-linear profile](track-import/build-surface-fit.md)
- [The width is capped where a bend would fold the track's inside](track-import/build-tight-bends.md)
- [A Copernicus file that S3 answers 403 for is open sea, as one it answers 404 for](track-import/copernicus-s3-missing-tiles.md)
- [The ground's cover is sorted from the aerial photo's colours, and beyond it from the far land's land use](track-import/cover-classification.md)
- [The ground under bridge decks the lap crosses is filled from the surface model](track-import/decks-bridge-decks.md)
- [Diagnostic PNGs are written with stored deflate blocks, without a dependency](track-import/diagnostics-png-stored.md)
- [The edits file is written in one fixed layout so the editor's saves diff cleanly](track-import/edits-file-layout.md)
- [The far land is measured from coarse ground and surface grids and OpenStreetMap's land use](track-import/far-land-model.md)
- [Far land from one surface model takes its woods from the land use, measured against the track's LiDAR](track-import/far-surface-model.md)
- [Downloads go through the system curl with a generic User-Agent, retried on busy answers and checked before they land](track-import/fetch-downloads.md)
- [Gaps in a raster are filled by pull-push](track-import/geotiff-fill-holes.md)
- [The GeoTIFF reader handles the CRS keys, predictor and LZW codes the way the sources actually write them](track-import/geotiff-format-quirks.md)
- [OpenStreetMap is put on the terrain's grid with Helmert shifts and textbook projections, not the national correction grids](track-import/grid-projections.md)
- [The JPEG decoder follows libjpeg's defaults where they show in the pixels](track-import/jpeg-libjpeg-match.md)
- [Kerbs are found in the aerial photo as paint beside white along the asphalt's edge](track-import/kerbs-photo-measurement.md)
- [The lap is the loop of raceway ways from the start/finish node that a layout hint picks](track-import/lap-finding.md)
- [A build rewrites only its own track's block in the library](track-import/library-upsert.md)
- [The asphalt's edges are found in a warmth-and-brightness band of the aerial photo](track-import/photo-asphaltness.md)
- [Generated files keep the words "track-import" in their header so a rebuild is byte for byte the same](track-import/pipeline-generated-header.md)
- [The pit lane is OpenStreetMap's longest pit chain between lap nodes, kept clear of the lap and the garages](track-import/pit-lane.md)
- [Wallonia's terrain is fetched as rows of heights from its profile service](track-import/profile-wallonia.md)
- [Run-off is measured in the aerial photo as gravel or paving reaching out from the kerbs](track-import/runoff-photo-measurement.md)
- [The scenery's buildings and trees are measured in the LiDAR canopy height](track-import/scenery-measurement.md)
- [Grandstands are traced on the aerial photo in the recipe and checked against the surface model](track-import/stands-traced.md)
- [French terrain is asked for on UTM 31N, and national sources are matched in a fixed order](track-import/terrain-sources.md)
- [A circuit no national source holds gets its time zone from rough boxes](track-import/zones-time-zones.md)

### vehicle

- [The aero map scales the fixed coefficients by ride height, yaw and roll, and skid blocks hold the floor off the ground](vehicle/aero-map-and-plank.md)
- [Driver aids are a sampled control unit and a rate-limited hydraulic modulator, not ideal slip controllers](vehicle/aids-abs-tc-esc.md)
- [Boiling brake fluid is a compressible vapour volume the master cylinder must sweep first](vehicle/brakes-fluid-boil.md)
- [Brake torque comes from the hardware, and each corner's disc and pads are lumped nodes stepped exactly](vehicle/brakes-thermal-model.md)
- [Suspension and steering compliance follow the forces with a 5 ms lag, stepped by backward Euler](vehicle/car-compliance.md)
- [A contact's kick on a front wheel joins the kingpin moments, its rim torque capped](vehicle/car-kingpin-kick.md)
- [The car is a 6-DOF rigid body about its real CG with unsprung masses along their travel](vehicle/car-model.md)
- [The state digest hashes the car's old Debug text, so replays recorded before the parameter split still check](vehicle/car-state-digest.md)
- [A car meets barriers as capsules against wall slabs with hysteretic penalty contact](vehicle/contact-barrier-model.md)
- [A stuck clutch holds to its sticking capacity, and a slipping one passes its sliding capacity at its slip speed](vehicle/drivetrain-clutch-friction.md)
- [The clutch is one lumped thermal mass heated by its slip power, and its torque capacity scales with the lining's friction at that temperature](vehicle/drivetrain-clutch-heat.md)
- [The whole driveline is solved in closed form each step, implicit in the shafts' springs](vehicle/drivetrain-driveline-solve.md)
- [A dead engine feels passive cylinder gas forces, and catches by its mean cranking speed over a firing interval](vehicle/drivetrain-engine-cranking-and-oil.md)
- [A running engine's firing pulses swing about the torque curve's mean, and the ECU reads the mean speed](vehicle/drivetrain-firing-pulses.md)
- [A turbo is one lumped boost state that lags an exhaust-flow target, capped by the wastegate at the torque curve's full boost](vehicle/drivetrain-turbo.md)
- [Dog engagements are plastic impacts that bounce or ratchet above an energy limit, and flat shifts go through the closed clutch](vehicle/drivetrain-gearbox-dogs.md)
- [The tire feels the road through Schmeitz's tandem elliptical cams on samples fixed to the ground](vehicle/envelope-tandem-cam-enveloping.md)
- [The fuel is a box tank whose free surface sloshes as a damped first mode, with a pickup that can run dry](vehicle/fuel-tank-slosh-pickup.md)
- [The invariant check reads fixed name tables and builds text only for a violation](vehicle/invariants-allocation-free-check.md)
- [The weighed car's CG is the fixed reference point, the fuel a point mass on it, burned on a Willans line](vehicle/params-mass-and-fuel.md)
- [The car file's steering values must agree with its hardpoints, and static toe is toe-in on both sides](vehicle/params-steering-and-toe.md)
- [Every data-file leaf resolves to the most specific provenance key pattern, and inline tags must agree](vehicle/provenance-key-resolution.md)
- [Torque steer comes from the half-shafts' constant-velocity joints, each passing its torque along the bisector of its shafts](vehicle/steering-half-shaft-torque-steer.md)
- [The moment about the steering axis is exact statics at the wheel's lowest point, which moves as the wheel turns](vehicle/steering-kingpin-moment.md)
- [The column carries the kingpin moments' virtual work through the rack's gear, with compliance, assist and smoothed friction](vehicle/steering-rack-and-column.md)
- [Bump rubbers are progressive with rate-independent hysteresis and faded-in damping; the droop stop only pulls](vehicle/suspension-bump-stops-droop.md)
- [Suspension kinematics are a linear instant-centre model, refined by a front-view four-bar or a 3D linkage that agrees with it at ride height](vehicle/suspension-kinematics.md)
- [The validation manoeuvres stand in for driver, ABS and standard tests the sim cannot run as published](vehicle/validation-manoeuvre-methods.md)
- [The wheel couples spin to the tire through a carcass-deflection transient, integrated exactly, with Coulomb clamps for brake and rolling resistance](vehicle/wheel-transient-slip-and-spin.md)
- [A car turned over rests on its roll hoop, front roll bar, nose and gearbox, as points pushed out of the ground](vehicle/rollover-structure.md)

### workspace

- [Dev builds optimise dependencies fully, and release keeps line tables for profilers](workspace/cargo-build-profiles.md)
- [Tracy is pinned to the 0.19 client, triple_buffer is taken under MPL-2.0, and libm's results are part of the reference](workspace/cargo-dependencies.md)
- [CI checks the sim on every pull request, on two Windows runners, and leaves the slow suites to the PC](workspace/ci-workflows.md)

### xtask

- [A/B runs alternate sides, fall back to printed numbers, and judge shots against the base's own noise](xtask/ab-runs.md)
- [The A/B trajectory run replays the base's tape on both sides and reports the first step that differs](xtask/ab-trajectory.md)
- [An A/B base is a plain copy of the commit in one machine-wide cache, written through a private index](xtask/base-cache.md)
- [The A/B matches printed numbers by their line's template and reads old bases as they were](xtask/compare-metric-matching.md)
- [The pinned DXC is unpacked beside its place and renamed in when complete](xtask/dxc-install.md)
- [The envelope hashes frozen inputs with committed line endings and compares references without the trailing newline](xtask/envelope-input-digests.md)
- [Each car's envelope, validation report and sensitivity come from files named by its id, and a saved reference's header fixes its cases](xtask/envelope-per-car.md)
- [The perf gate's tolerances come from the spread measured between runs on an unchanged tree](xtask/perf-gate-tolerances.md)
- [The refs check reads both registries, so dropping a reference from the list does not hide a change to it](xtask/refs-registry-union.md)
- [cargo xtask test runs the test binaries side by side, slowest first, the GPU tests in one lane](xtask/run_tests-parallel-binaries.md)
- [Sensitivity is a central elasticity per parameter, with the lap ranked only when its response is a slope past a noise floor](xtask/sensitivity-method.md)
- [Verify --perf previews the Nürburgring too, judged against the GPU budget only](xtask/verify-hills-step.md)
- [Verify runs from an uncanonicalized root, checks references last, and reports the GPU budget rather than gating it](xtask/xtask-verify.md)
