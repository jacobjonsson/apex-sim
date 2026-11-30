# drive

Drivable build: the car on a track (or the flat proving ground), driven
with your wheel and pedals, felt through force feedback, seen through the
Direct3D 12 renderer. Practice only: one car on the track, yours (or
the robot's in the headless and preview modes); races, qualifying and
robot opponents went (APE-386).

This is `drive`'s manual (APE-443: it was the header of `tools/drive/src/main.rs`).
`drive --help` prints the short usage.

## Commands

```text
  drive calibrate [DEVICE]   detect pedal axes, write config/controls.toml
                             (DEVICE: part of the pedals' name, default
                             "pedal")
  drive calibrate-buttons    detect shift paddles, reset, starter and pause
                             buttons
  drive calibrate-shifter    detect an H-pattern shifter's gear slots
  drive [options]            drive
  drive preview [SECONDS]    renderer check: no devices, a robot drives;
                             prints input-to-force (simulated wheel) and
                             input-to-photon latency against the targets,
                             and the GPU's time per pass against its
                             budget (half a 240 Hz frame at the 99th
                             percentile, see quality.rs): over it, the
                             run fails (exit code 1)
  drive bench [SECONDS]      the preview (default 20 s) on triple
                             screens (5760x1080 unless --size), once per
                             quality preset, low to high, under a June
                             afternoon's sun and January's low one
                             (`--skies all` adds a summer evening's;
                             --date, --time or --sun: that sky alone):
                             a table of fps, GPU per pass, draws and the
                             budget, also in out/drive/bench.csv; fails
                             if any preset is over budget. `--lap`: each
                             run a whole lap instead (the robot's slowest
                             in the library and the start), timed in 2 s
                             stretches too: where on the lap each preset
                             and sky is slowest, the high preset's
                             stretches side by side, all in
                             out/drive/bench_lap.csv
  drive lap [LAPS]           headless: the robot drives laps, as fast as
                             the CPU allows, and reports lap and sector
                             times and whether each lap is valid, and
                             per lap the rim torque the FFB would get
                             (peak, p99, slew, 10 ms steps, spikes; on
                             kerbs apart; app/steer_stats.rs, APE-371)
  drive audio [SECONDS]      the robot drives SECONDS (default 70) headless
                             and its sound goes to out/audio/robot.wav
  drive audio FILE [SECONDS] a recorded session's sound to a WAV file
                             (--record sets the WAV path for both)
  drive tracks               lists the track library (data/tracks/
                             library.toml) and exits: no devices
  drive scenario NAME|all|list   named headless scenarios (a barrier
                             hit, a spin, and the specs in
                             data/scenarios), each checked, scenarios x
                             seeds (`--seeds N`) on `--jobs N` threads,
                             with an event trace per run (the robot's
                             recoveries, barriers, the marshal) under
                             out/scenario/<name>/<seed>.trace (`--trace
                             PATH`); `--set K=V` a parameter. No window,
                             no GPU, no devices (app/scenario.rs,
                             scenario/, trace.rs)
  drive fixtures NAME|all|list   visual regression fixtures (APE-339):
                             the named scenes in data/visual/fixtures.toml
                             (where the car stands, the camera: orbit,
                             cockpit or a camera on the track, the clock,
                             weather, quality, textures, exposure, size),
                             each rendered with the car parked and the
                             physics in lockstep with the frames, to
                             out/fixtures/<name>/beauty.png and its
                             diagnostic buffers (`buffers`, all by
                             default: depth.png, normals, albedo,
                             material, shadow, occlusion, object; motion
                             vectors are not available), a scene with a
                             `sequence` also frame_00.png .. (frames in
                             a row, the camera moving at a fixed clock,
                             APE-496), and
                             out/fixtures/manifest.json (every setting,
                             the GPU, its vendor and device ids and
                             driver version, each file's SHA-256).
                             `--twice` renders them all again into
                             out/fixtures/twice/ and says, per file,
                             whether the two are identical bit for bit
                             (or by how much they differ); `--out DIR`,
                             `--file SPEC`, `--model FILE` (a car model,
                             as `--model` below, for every scene). A window and the GPU (it
                             queues on the GPU lock), no devices
                             (app/fixtures.rs, fixtures.rs)
  drive textures            lists the photo-scanned texture sets
                             (data/textures/manifest.toml) and whether
                             they are fetched; `textures fetch
                             [--dry-run] [SET...]` lists their downloads
                             and asks before fetching them; `textures
                             standin [DIR]` writes stand-ins made from
                             the procedural textures (textures.rs)
  drive menu                the front end (`frontend.rs`, `menu/`):
                             main menu, track, car, settings and
                             controls, over the chosen track; Drive
                             starts `drive` on the chosen track and car.
                             The cars are listed up the ladder (by
                             power); the menu starts on the last car
                             driven (`car = ...` in config/controls.toml,
                             written on Drive), else the FF1600.
                             Reads every game controller (shared, no
                             force feedback) while the menus are up: the
                             wheel's buttons and hat drive them, and the
                             Controls screen calibrates the wheel,
                             pedals, clutch, buttons, shifter and menu
                             buttons
                             as the calibrate commands below do
  drive menu-preview         the front end with no devices; settings
                             go to a copy, out/menu-preview/
                             controls.toml. `--shots DIR`: walks through
                             every screen by itself, photographs each,
                             then again on triple screens (`--triple`:
                             only that). `--test-library`: 20 tracks
                             and 8 cars (the library's, repeated), for
                             lists that scroll and a car change
  drive calibrate-menu       detect wheel buttons for the menus
                             (`[menu_buttons]`; a hat works without)
  drive replay FILE          plays a recorded session back, rendered like
                             the preview: no devices, no force feedback.
                             Checks that it ends bit-identical to the
                             recording (`--headless`: no window, as fast
                             as the CPU allows; `--speed X`: X times real
                             time; `--trajectory OUT`, headless only:
                             every step's position, attitude, tire,
                             suspension, steering and powertrain values
                             to OUT, for `cargo xtask trajectory` and
                             `cargo xtask ab trajectory`). `--camera tv` starts on the TV
                             cameras, `chase` behind the car (any
                             mode); C cycles cockpit, chase and TV
                             cameras, P pauses, F5 plays it again from
                             the start
```

The command comes first, then the options. Anything else on the command
line (an unknown command or option, a stray argument, an option's
missing or bad value) is an error: drive prints it with a short usage
(also `drive --help`) and exits before opening anything (APE-158).

## Options

```text
Options: --car FILE    relative to data/, default cars/ff1600_placeholder.toml
         --track TRACK a track library id (`drive tracks` lists them,
                       e.g. zandvoort) or a track file relative
                       to data/ (tracks/zandvoort.toml); default
                       the library's first track, zandvoort
         --proving-ground   the flat proving ground instead of a track
         --gain F      override ffb_gain from the config
         --triple      triple-screen projection (geometry from
                       [display.triple_screen] in the config, or defaults)
         --quality Q   low, medium or high (default; [display]
                       quality): the renderer's costlier settings
                       together (see quality.rs); replaces the config's
                       own msaa_samples, shadows and ambient_occlusion
         --msaa N      MSAA samples (1 = off), overrides [display]
         --no-hud      hide the HUD
         --no-shadows  no sun shadows, overrides [display]
         --no-ao       no ambient occlusion, overrides [display]
         --no-auto-exposure   the fixed midday exposure instead of one
                       that follows the light, overrides [display]
         --head-movement   the driver's eye moves and tilts a little with
                       the g-forces (a damped neck, head.rs): [display]
                       head_movement, off by default
         --date D      the day, MM-DD or YYYY-MM-DD, and
         --time HH:MM  the local time at the track: the sun is where it
                       is then, seen from the track's place in the
                       library (the default track's for the proving
                       ground); override [display.sky]; default 06-20
                       14:00
         --sun E,B     the sun E deg above the horizon at bearing B deg
                       (clockwise from true north) instead
         --clouds C    share of the sky in cloud, 0 (clear) .. 1,
                       overrides [display.sky]; default 0.25
         --visibility KM   how far the haze lets you see [km],
                       overrides [display.sky]; default 30
         --rain R      rain falling, 0 (none) .. 1 (heavy), overrides
                       [display.sky]; default 0. Drawn only (streaks,
                       rings in the puddles, drops on the visor in the
                       cockpit): grip comes from --wet. It brings cloud
                       (at least 85 %) and shortens the visibility
         --size WxH    initial window size, default 1600x900
         --shots DIR   preview only: save PNG screenshots of the cockpit
                       (from 40 % of the run) and chase view (at 90 %),
                       the car from the front, side, rear and its front
                       wheel (52-86 %), that wheel's brake disc from
                       inboard (80 %), and the chase view and the car
                       from above in a tight corner after 55 %; all but
                       the 90 % one wait a little for the wheels to be
                       steered; the cockpit with the steering wheel
                       turned left and right, and posed at +-90 and
                       180 deg (20-24 %); the hands on the rim from
                       above the nose, posed at 0, 90 and 180 deg
                       (27-31 %); the car from the sun's side
                       with its shadow beyond it (45 %); the left
                       mirror from the driver's eye (35 %); on a track,
                       the scenery from its own cameras: the start
                       lights from the grid (4.4 s in, four columns
                       lit), the pits, a tight bend's barriers and the
                       circuit from above (10-14 %). Replay: the
                       car from behind and above just after each of the
                       session's hardest slides (up to 6, with their
                       skid marks in front of the camera)
         --repeatable  preview: the same frames every run, for pixel
                       diffs of --shots between builds (APE-148): the
                       physics steps in lockstep with the frames (4 ms
                       of simulated time each, 250 a simulated second)
                       instead of keeping up with the clock, so every
                       shot is taken at a fixed simulated time; the
                       exposure adapts by that step per frame, the
                       spokes' blur takes it as the shutter, and the
                       first frame waits for the track's ground and
                       rubber maps. The run takes as long as its frames
                       do (about real time at 240 Hz); its latency
                       figures mean nothing
         --video FILE  preview: record the view as an H.264 MP4 (APE-352):
                       each frame is piped raw into ffmpeg (on the PATH,
                       or --ffmpeg PATH, or APEX_FFMPEG), in lockstep
                       with physics at --fps (default 60) frames per
                       simulated second, so it plays at real speed
                       however slowly it was drawn. Implies
                       --repeatable; the camera stays as --camera puts
                       it (no switch to chase halfway). --size sets the
                       frame, --no-hud hides the HUD
         --frames DIR  preview: the same frames as PNGs, DIR/frame_000000.png
                       ... (8 MB each at 1920x1080: give --clip)
         --clip FROM,TO   with --video or --frames: only the frames from
                       FROM to TO s of simulated time; the run ends at TO
         --textures DIR   photo-scanned texture sets from DIR (default
                       data/raw/textures, where `drive textures fetch`
                       puts them; out/textures/standin for the
                       stand-ins); `none`: the procedural textures.
                       Layers without a set stay procedural
         --model FILE  draw the car from a glTF model (.glb) in place
                       of the car file's `[visual] model`, without
                       editing the car file (a frozen envelope input);
                       `none`: the procedural car. The model's nodes
                       and what the sim still draws: docs/adr/drive/
                       visual-gltf-model.md. A file that is not there
                       is warned of and the procedural car drawn
         --skies S     bench: the skies to run each preset under, a
                       list of june (06-20 14:00), january (01-15
                       14:00) and evening (06-20 20:00), or all;
                       default june,january
         --lap         bench: each run a whole lap, timed by stretch
         --gpu-budget MS   preview/bench: the GPU's budget per frame at
                       the 99th percentile [ms] (default 2.083: half a
                       240 Hz frame); each pass gets its share
         --count-pixels   preview/bench: count the pixels each of the
                       scene pass's draw groups shades (they are timed
                       anyway: cars, crowns, scenery, track, terrain,
                       far land, leaves, ground, sky); the counting
                       stalls the GPU between groups, so their times
                       and the scene pass's (~0.2 ms more) are not fair
         --test-scene  the procedural mesh primitives on a plinth left
                       of the start line, with brake discs glowing at
                       400-1000 degC (renderer check; with --shots
                       the preview also shoots them from fixed cameras
                       at 5 %, 8 % and 9 % of the run)
         --fuel L      the car's fuel at the start, L litres or
                       `full` (APE-189), burned as the engine works
                       (the tank in the car file's [fuel]; dry, the
                       engine starves). Without it the car carries
                       none: the car as its [mass] weighs it, never
                       running dry (`drive lap`'s reference laps too)
         --damage      barrier hits bend the car (APE-31): a wheel hit
                       harder than 60 kN bends its toe (up to 4.6 deg);
                       off by default. R (or the wheel's reset button)
                       puts the car back on the track where it is,
                       damage and tires kept
         --ambient C   air temperature [degC], default 20; the tires
                       and brakes start at it (cold), pressures as set
                       cold
         --track-temp C   road temperature [degC], default air + 5
         --warm-tires  start with the tires at their optimum instead (as
                       after an out-lap)
         --warm-brakes start with the brakes in their pads' window
                       instead (as after an out-lap; APE-222)
         --cold-engine your engine starts off and cold, its oil and
                       coolant at the air's temperature (APE-259; warm
                       and idling by default): the starter (or
                       auto-start, clutch pressed or in neutral)
                       cranks it slower through the thick oil, it
                       fast-idles and pulls less until it warms
         --pads P      your car's brake pads at the start (APE-238):
                       `new` (the default), `carried` (what the last
                       `drive` session with this car ended with, kept
                       in out/drive/brakes.toml, `pads.rs`; new if
                       none) or a thickness in mm, all four. `drive`
                       writes the pads it ends with either way; the
                       robot always starts on new pads
         --fluid-age M the car's brake fluid M months old (APE-238):
                       it takes up water (2 % a year) and boils lower,
                       from the dry boiling point to the wet one in
                       under two years; default the car file's
                       `[brakes.fluid] water_percent`
         --no-thermal-grip  temperatures tracked but grip unaffected
         --tire-model M   mf (default) or brush: the brush tire model
                       (apex_tire::brush, APE-167) on cars whose tire
                       files have a [brush] section
         --wet W       track wetness, 0 dry .. 1 fully wet (overrides
                       `[surface] wetness` in the track file, default 0):
                       grip falls by material, see apex_track::wet_blend;
                       drawn darker and glossier, with puddles, spray and
                       mist off the wheels
         --no-auto-start   a stalled engine restarts only on the starter
                       (S key or the wheel's starter button); default:
                       it cranks by itself once the clutch is pressed
                       or the box is in neutral
         --pace G      preview/lap: the robot plans corners (and, on
                       the racing line, braking) at G (default on the
                       racing line: the car's [robot] pace_g, else 1.1;
                       0.8 on the centreline)
         --pace grip[:SHARE]  preview/lap: at SHARE (default 0.832) of
                       the car's own grip, its ramp-steer limit at
                       72 km/h (chassis-rig's max lateral), so a car
                       with more grip is driven faster (APE-438)
         --kerbs M     preview/lap: the racing line runs onto the kerbs,
                       the wheels on a kerb's side up to M m past the
                       asphalt's edge (at most half the kerb's width;
                       ramped in over 10 m at each of its ends), so a
                       lap's steering torque has kerb strikes (APE-377;
                       default: the line keeps off them)
         --centreline  preview/lap: the old robot, pure pursuit on the
                       centreline (default: a racing line, minimum
                       curvature refined towards minimum time, with a
                       speed profile from the car's grip)
         --record FILE where the replay goes (default out/drive/
                       session.replay, preview.replay or lap.replay)
         --summary FILE   preview/bench/lap: also write what the run
                       measured as JSON (pass/fail and why, fps, GPU ms
                       per pass, FFB and physics timing, laps and their
                       checks, shots and logs; see app/summary.rs), for
                       `cargo xtask verify`
         --stream-port P   live telemetry to 127.0.0.1:P (default 47474)
         --no-stream   no live telemetry
         --no-sound    no sound (default: the car's sound on the
                       default output device)
         --volume V    master volume 0..1 (default 0.7)
         --no-dash     drive: no telemetry for the wheel's dash
```

## Running it

Wheel dash: `drive` publishes speed, rpm, gear, max rpm, lap times and
tire data as Assetto Corsa's shared memory and runs a stand-in
`out/dash/acs.exe`, so SimPro Manager and SimHub drive the rim's screen
and rev lights (see `dash.rs`). `[dash] enabled = false` in
config/controls.toml (or `--no-dash`) turns it off. Only `drive` does
this, never the preview, lap or replay modes.

Display settings live in `[display]` in config/controls.toml (all
optional): `quality` ("high": also "medium", "low"; see quality.rs),
and over the preset `msaa_samples` (high: 4), `shadows` (true: sun
shadows from a shadow map fitted around the car), `ambient_occlusion`
(high: true; screen-space contact darkening); `hud` (true), and
`[display.triple_screen]`
with `enabled` (false), `screen_width_mm` (lit width of one screen),
`bezel_mm` (gap between neighbouring lit areas), `distance_mm` (eye to
the centre screen), `side_angle_deg` (side screens turned in from flat)
and `span_all_monitors` (F11 covers every monitor; for three separate
displays, not one Surround/Eyefinity display). Turn the graphics
driver's own bezel correction off: the projection skips the bezels.

Threads: render (main: window, D3D12, keys), physics (1 kHz: inputs, car,
telemetry), force feedback (~1 kHz, apex_platform::ffb). Physics hands the
renderer only the latest car pose. Keys: Up/Down arrows shift, R back on the track,
S starter, C cycles the camera (cockpit, chase, TV: posts along the
track that follow and zoom on the car, `tv.rs`), P pauses (the force
at zero; `pause = N` under `[buttons]` for a wheel
button), F5 restarts the session (in a replay: plays it from the
start), F11 fullscreen, Esc or Ctrl+C quits. Wheel buttons for shifting and reset come from drive
calibrate-buttons, which also asks for optional starter and pause
buttons (`starter = N`, `pause = N` under `[buttons]` in
config/controls.toml; skipped, each keeps the one set now; APE-244).
Starter: a press (S or the button) cranks until the engine runs (past
half idle) or for at most 3 s; holding the button keeps it cranking. In
gear with the clutch engaged it turns the car on the starter. With
auto-start (default) a stalled engine also cranks by itself as soon as
the clutch is pressed or neutral is selected, so the starter is never
needed; `--no-auto-start` makes it the only way (besides a bump start).
The robot driver presses the starter whenever its engine is stalled.
Sequential shifting (arrows/paddles) runs R, N, 1, 2, ...: down from 1st
and from N only when nearly stopped. With an H-pattern shifter configured
(drive calibrate-shifter) and found, the lever selects the gear instead;
if it is missing or stops answering, sequential shifting takes over. The
clutch is a pedal, one or two analog paddles on the rim, or automatic
when none is calibrated (the Controls screen's Clutch calibration asks
which first: a foot pedal, paddles on the wheel or none, APE-473;
`drive calibrate` finds the pedal only). With two paddles the second is
the bite paddle: pulled fully it holds the clutch at `clutch_bite_point`
(Settings, CLUTCH; 0..1 of the clutch's travel, default 0.6), and the
clutch follows whichever pedal or paddle is down furthest (APE-466).
Each session is logged to out/drive/session.csv at 100 Hz (written as
it goes, ten seconds at a time; a crash keeps all but the last) and recorded
as a replay (every step's inputs; the format is documented in
`replay.rs`) to out/drive/session.replay; `drive preview` and `drive lap`
record the robot to preview.replay and lap.replay.

Live telemetry: `drive` and `drive preview` stream the same channels at
the full 1 kHz over UDP to localhost (`apex_core::telemetry::stream`);
run `telemetry-plot` to see them. Pushing a row is a few atomic stores
and never waits: a separate thread sends, and a full queue drops rows.
A second lane carries the FFB thread's own output every tick (`ffb_final`
after the soft lock and column feel, and its parts: see
`apex_platform::ffb::tap_channels`), pushed the same wait-free way.

Latency summary: `drive` writes out/drive/session_latency.csv next to
session.csv (`drive preview`: preview_latency.csv): input -> force and
set_torque -> write from the FFB thread, input -> present / vblank from
the render thread, each with its target and PASS/FAIL.

Profiling: build with `--features tracy` and connect the Tracy profiler
(see `apex_core::profile`). Zones cover the physics, FFB and render
threads; frames are marked per rendered frame, physics tick and FFB tick.
Without Tracy, preview, lap and drive print the physics step's time
per phase (car, surface, tires, drivetrain, barriers, robot, marshal,
sound, telemetry, other; `apex_core::phase`) and the heap allocations
each step makes, and `--summary` has them as `physics_phases_us` and
`physics_allocations` (APE-318; app/step_meter.rs).
`APEX_PHASE_TIMES=0` turns the phase clock off, to measure its cost.
