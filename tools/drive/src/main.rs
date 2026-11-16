//! Drivable build: the car on a track (or the flat proving ground), driven
//! with your wheel and pedals, felt through force feedback, seen through the
//! Direct3D 12 renderer.
//!
//!   drive calibrate [DEVICE]   detect pedal axes, write config/controls.toml
//!                              (DEVICE: part of the pedals' name, default
//!                              "pedal")
//!   drive calibrate-buttons    detect shift paddles, reset, starter and pause
//!                              buttons
//!   drive calibrate-shifter    detect an H-pattern shifter's gear slots
//!   drive [options]            drive
//!   drive preview [SECONDS]    renderer check: no devices, a robot drives;
//!                              prints input-to-force (simulated wheel) and
//!                              input-to-photon latency against the targets,
//!                              and the GPU's time per pass against its
//!                              budget (half a 240 Hz frame at the 99th
//!                              percentile, see quality.rs): over it, the
//!                              run fails (exit code 1)
//!   drive bench [SECONDS]      the preview (default 20 s) on triple
//!                              screens (5760x1080 unless --size) with a
//!                              24-car field (unless --field), once per
//!                              quality preset, low to high, under a June
//!                              afternoon's sun and January's low one
//!                              (`--skies all` adds a summer evening's;
//!                              --date, --time or --sun: that sky alone):
//!                              a table of fps, GPU per pass, draws and the
//!                              budget, also in out/drive/bench.csv; fails
//!                              if any preset is over budget. `--lap`: each
//!                              run a whole lap instead (the robot's slowest
//!                              in the library and the start), timed in 2 s
//!                              stretches too: where on the lap each preset
//!                              and sky is slowest, the high preset's
//!                              stretches side by side, all in
//!                              out/drive/bench_lap.csv
//!   drive lap [LAPS]           headless: the robot drives laps, as fast as
//!                              the CPU allows, and reports lap and sector
//!                              times and whether each lap is valid
//!   drive audio [SECONDS]      the robot drives SECONDS (default 70) headless
//!                              and its sound goes to out/audio/robot.wav;
//!                              with --field N the other cars' too, heard
//!                              from its seat (it starts mid-grid), or from
//!                              trackside with --listen-at S (6 m beyond
//!                              the left edge at S m along the lap): then
//!                              it lists each car's pass, its level and
//!                              Doppler
//!   drive audio FILE [SECONDS] a recorded session's sound to a WAV file
//!                              (--record sets the WAV path for both)
//!   drive tracks               lists the track library (data/tracks/
//!                              library.toml) and exits: no devices
//!   drive textures            lists the photo-scanned texture sets
//!                              (data/textures/manifest.toml) and whether
//!                              they are fetched; `textures fetch
//!                              [--dry-run] [SET...]` lists their downloads
//!                              and asks before fetching them; `textures
//!                              standin [DIR]` writes stand-ins made from
//!                              the procedural textures (textures.rs)
//!   drive menu                the front end (`frontend.rs`, `menu/`):
//!                              main menu, track, car, settings and
//!                              controls, over the chosen track; Drive
//!                              starts `drive` on the chosen track and car.
//!                              Reads every game controller (shared, no
//!                              force feedback) while the menus are up: the
//!                              wheel's buttons and hat drive them, and the
//!                              Controls screen calibrates the wheel,
//!                              pedals, buttons, shifter and menu buttons
//!                              as the calibrate commands below do
//!   drive menu-preview         the front end with no devices; settings
//!                              go to a copy, out/menu-preview/
//!                              controls.toml. `--shots DIR`: walks through
//!                              every screen by itself, photographs each,
//!                              then again on triple screens (`--triple`:
//!                              only that). `--test-library`: 20 tracks
//!                              and 8 cars (the library's, repeated), for
//!                              lists that scroll and a car change
//!   drive calibrate-menu       detect wheel buttons for the menus
//!                              (`[menu_buttons]`; a hat works without)
//!   drive replay FILE          plays a recorded session back, rendered like
//!                              the preview: no devices, no force feedback.
//!                              Checks that it ends bit-identical to the
//!                              recording (`--headless`: no window, as fast
//!                              as the CPU allows; `--speed X`: X times real
//!                              time). A session with a field (`--field`)
//!                              drives its robots again from their setup
//!                              and checks they end where they did too;
//!                              Left/Right arrows follow the previous/next
//!                              car (`--follow N`: car N from the start;
//!                              `--camera tv` starts on the TV cameras,
//!                              `chase` behind the car, any mode);
//!                              C cycles cockpit, chase and TV cameras, P
//!                              pauses, F5 plays it again from the start
//!
//! The command comes first, then the options. Anything else on the command
//! line (an unknown command or option, a stray argument, an option's
//! missing or bad value) is an error: drive prints it with a short usage
//! (also `drive --help`) and exits before opening anything (APE-158).
//!
//! Options: --car FILE    relative to data/, default cars/ff1600_placeholder.toml
//!          --track TRACK a track library id (`drive tracks` lists them,
//!                        e.g. brands_hatch_indy) or a track file relative
//!                        to data/ (tracks/brands_hatch_indy.toml); default
//!                        the library's first track, apex_park
//!          --proving-ground   the flat proving ground instead of a track
//!          --gain F      override ffb_gain from the config
//!          --triple      triple-screen projection (geometry from
//!                        [display.triple_screen] in the config, or defaults)
//!          --quality Q   low, medium or high (default; [display]
//!                        quality): the renderer's costlier settings
//!                        together (see quality.rs); replaces the config's
//!                        own msaa_samples, shadows and ambient_occlusion
//!          --msaa N      MSAA samples (1 = off), overrides [display]
//!          --no-hud      hide the HUD
//!          --no-shadows  no sun shadows, overrides [display]
//!          --no-ao       no ambient occlusion, overrides [display]
//!          --no-auto-exposure   the fixed midday exposure instead of one
//!                        that follows the light, overrides [display]
//!          --head-movement   the driver's eye moves and tilts a little with
//!                        the g-forces (a damped neck, head.rs): [display]
//!                        head_movement, off by default
//!          --date D      the day, MM-DD or YYYY-MM-DD, and
//!          --time HH:MM  the local time at the track: the sun is where it
//!                        is then, seen from the track's place in the
//!                        library (Apex Park's for the proving ground);
//!                        override [display.sky]; default 06-20 14:00
//!          --sun E,B     the sun E deg above the horizon at bearing B deg
//!                        (clockwise from true north) instead
//!          --clouds C    share of the sky in cloud, 0 (clear) .. 1,
//!                        overrides [display.sky]; default 0.25
//!          --visibility KM   how far the haze lets you see [km],
//!                        overrides [display.sky]; default 30
//!          --rain R      rain falling, 0 (none) .. 1 (heavy), overrides
//!                        [display.sky]; default 0. Drawn only (streaks,
//!                        rings in the puddles, drops on the visor in the
//!                        cockpit): grip comes from --wet. It brings cloud
//!                        (at least 85 %) and shortens the visibility
//!          --size WxH    initial window size, default 1600x900
//!          --shots DIR   preview only: save PNG screenshots of the cockpit
//!                        (from 40 % of the run) and chase view (at 90 %),
//!                        the car from the front, side, rear and its front
//!                        wheel (52-86 %), that wheel's brake disc from
//!                        inboard (80 %), and the chase view and the car
//!                        from above in a tight corner after 55 %; all but
//!                        the 90 % one wait a little for the wheels to be
//!                        steered; the cockpit with the steering wheel
//!                        turned left and right, and posed at +-90 and
//!                        180 deg (20-24 %); the hands on the rim from
//!                        above the nose, posed at 0, 90 and 180 deg
//!                        (27-31 %); the car from the sun's side
//!                        with its shadow beyond it (45 %); the left
//!                        mirror from the driver's eye (35 %); on a track,
//!                        the scenery from its own cameras: the start
//!                        lights from the grid (4.4 s in, four columns
//!                        lit), the pits, a tight bend's barriers and the
//!                        circuit from above (10-14 %). Replay: the
//!                        car from behind and above just after each of the
//!                        session's hardest slides (up to 6, with their
//!                        skid marks in front of the camera)
//!          --repeatable  preview: the same frames every run, for pixel
//!                        diffs of --shots between builds (APE-148): the
//!                        physics steps in lockstep with the frames (4 ms
//!                        of simulated time each, 250 a simulated second)
//!                        instead of keeping up with the clock, so every
//!                        shot is taken at a fixed simulated time; the
//!                        exposure adapts by that step per frame, the
//!                        spokes' blur takes it as the shutter, and the
//!                        first frame waits for the track's ground and
//!                        rubber maps. The run takes as long as its frames
//!                        do (about real time at 240 Hz); its latency
//!                        figures mean nothing
//!          --textures DIR   photo-scanned texture sets from DIR (default
//!                        data/raw/textures, where `drive textures fetch`
//!                        puts them; out/textures/standin for the
//!                        stand-ins); `none`: the procedural textures.
//!                        Layers without a set stay procedural
//!          --skies S     bench: the skies to run each preset under, a
//!                        list of june (06-20 14:00), january (01-15
//!                        14:00) and evening (06-20 20:00), or all;
//!                        default june,january
//!          --lap         bench: each run a whole lap, timed by stretch
//!          --field N     drive/preview/bench/lap: N cars on the track
//!                        (1 .. 60, default 1), from a staggered grid
//!                        (Track::grid_slot): your car (or the robot the
//!                        camera follows) and N - 1 robots, each its own
//!                        car with its own tires and lap timer (APE-24,
//!                        field/mod.rs). Yours starts last in `drive`,
//!                        mid-grid in the preview and bench, on pole in
//!                        `drive lap` (which lists every robot's laps). The
//!                        robots step on threads of their own (12 each),
//!                        so your force feedback's timing is unchanged.
//!                        The cars touch (APE-28: wheels, nose, tub and
//!                        sidepods; field/board.rs); the robots see the
//!                        others (APE-32): they follow at a safe gap and
//!                        keep clear of a car alongside, but do not yet
//!                        overtake
//!          --gpu-budget MS   preview/bench: the GPU's budget per frame at
//!                        the 99th percentile [ms] (default 2.083: half a
//!                        240 Hz frame); each pass gets its share
//!          --count-pixels   preview/bench: count the pixels each of the
//!                        scene pass's draw groups shades (they are timed
//!                        anyway: cars, crowns, scenery, track, terrain,
//!                        far land, leaves, ground, sky); the counting
//!                        stalls the GPU between groups, so their times
//!                        and the scene pass's (~0.2 ms more) are not fair
//!          --test-scene  the procedural mesh primitives on a plinth left
//!                        of the start line, with brake discs glowing at
//!                        400-1000 degC (renderer check; with --shots
//!                        the preview also shoots them from fixed cameras
//!                        at 5 %, 8 % and 9 % of the run)
//!          --ai-level P  the robots' pace, P % of the reference robot's
//!                        (50 .. 110; default 100): each robot drives at
//!                        96-100 % of it, with its own consistency, gap
//!                        and mistakes (APE-34, autopilot::Driver)
//!          --race N      a race of N laps (APE-37): the cars on the
//!                        grid, the start lights (a red a second, then
//!                        out after a random hold), the robots launch at
//!                        lights out; the chequered flag when the leader
//!                        has done N laps, everyone else finishing as they
//!                        next cross the line, then a cool-down lap.
//!                        Moving before the lights go out is a jump start
//!                        (5 s penalty). Flags (APE-40): yellow up to
//!                        250 m before a stopped car (the robots slow and
//!                        do not pass), blue for a car a lap down with
//!                        the leader closing (the robots make room); track
//!                        limits (the car's centre 0.9 m past the edge):
//!                        two warnings, the black and white flag, then 5 s
//!                        a time. `lap --race N` prints the results
//!          --fuel L      every car's fuel at the start, L litres or
//!                        `full` (APE-189), burned as the engines work
//!                        (the tank in the car file's [fuel]; dry, the
//!                        engine starves). Without it a race carries
//!                        fuel for its laps and the cool-down lap, and
//!                        qualifying for its minutes and two laps more,
//!                        each 5 % over the robot's estimate
//!                        (`Plan::fuel_per_lap`); practice (and `drive
//!                        lap`, the reference laps) carries none: the car
//!                        as its [mass] weighs it, never running dry
//!          --qualify M   qualifying for M minutes (APE-39) before the
//!                        race (`drive` and `lap`; alone in the other
//!                        modes): the cars leave the grid 2 s apart and
//!                        lap; at the time the flag is out and each car
//!                        finishes its lap. The best lap within the track
//!                        limits sets the grid. Results go to
//!                        out/drive/qualifying.csv (the race's to
//!                        out/drive/results.csv) and on the screen
//!          --damage      hits bend the cars (APE-31): a wheel hit harder
//!                        than 60 kN bends its toe (up to 4.6 deg); off
//!                        by default. R (or the wheel's reset button)
//!                        puts the car back on the track where it is,
//!                        clear of other cars, damage and tires kept
//!          --ambient C   air temperature [degC], default 20; the tires
//!                        and brakes start at it (cold), pressures as set
//!                        cold
//!          --track-temp C   road temperature [degC], default air + 5
//!          --warm-tires  start with the tires at their optimum instead (as
//!                        after an out-lap)
//!          --warm-brakes start with the brakes in their pads' window
//!                        instead (as after an out-lap; APE-222)
//!          --cold-engine your engine starts off and cold, its oil and
//!                        coolant at the air's temperature (APE-259; warm
//!                        and idling by default): the starter (or
//!                        auto-start, clutch pressed or in neutral)
//!                        cranks it slower through the thick oil, it
//!                        fast-idles and pulls less until it warms
//!          --pads P      your car's brake pads at the start (APE-238):
//!                        `new` (the default), `carried` (what the last
//!                        `drive` session with this car ended with, kept
//!                        in out/drive/brakes.toml, `pads.rs`; new if
//!                        none) or a thickness in mm, all four. `drive`
//!                        writes the pads it ends with either way; the
//!                        robots always start on new pads
//!          --fluid-age M every car's brake fluid M months old (APE-238):
//!                        it takes up water (2 % a year) and boils lower,
//!                        from the dry boiling point to the wet one in
//!                        under two years; default the car file's
//!                        `[brakes.fluid] water_percent`
//!          --no-thermal-grip  temperatures tracked but grip unaffected
//!          --tire-model M   mf (default) or brush: the brush tire model
//!                        (apex_tire::brush, APE-167) on cars whose tire
//!                        files have a [brush] section
//!          --wet W       track wetness, 0 dry .. 1 fully wet (overrides
//!                        `[surface] wetness` in the track file, default 0):
//!                        grip falls by material, see apex_track::wet_blend;
//!                        drawn darker and glossier, with puddles, spray and
//!                        mist off the wheels
//!          --no-auto-start   a stalled engine restarts only on the starter
//!                        (S key or the wheel's starter button); default:
//!                        it cranks by itself once the clutch is pressed
//!                        or the box is in neutral
//!          --pace G      preview/lap: the robot plans corners (and, on
//!                        the racing line, braking) at G (default on the
//!                        racing line: the car's [robot] pace_g, else 1.1;
//!                        0.8 on the centreline)
//!          --centreline  preview/lap: the old robot, pure pursuit on the
//!                        centreline (default: a minimum-curvature racing
//!                        line with a speed profile from the car's grip)
//!          --record FILE where the replay goes (default out/drive/
//!                        session.replay, preview.replay or lap.replay)
//!          --stream-port P   live telemetry to 127.0.0.1:P (default 47474)
//!          --no-stream   no live telemetry
//!          --no-sound    no sound (default: the car's sound on the
//!                        default output device)
//!          --volume V    master volume 0..1 (default 0.7)
//!          --no-dash     drive: no telemetry for the wheel's dash
//!
//! Wheel dash: `drive` publishes speed, rpm, gear, max rpm, lap times and
//! tire data as Assetto Corsa's shared memory and runs a stand-in
//! `out/dash/acs.exe`, so SimPro Manager and SimHub drive the rim's screen
//! and rev lights (see `dash.rs`). `[dash] enabled = false` in
//! config/controls.toml (or `--no-dash`) turns it off. Only `drive` does
//! this, never the preview, lap or replay modes.
//!
//! Display settings live in `[display]` in config/controls.toml (all
//! optional): `quality` ("high": also "medium", "low"; see quality.rs),
//! and over the preset `msaa_samples` (high: 4), `shadows` (true: sun
//! shadows from a shadow map fitted around the car), `ambient_occlusion`
//! (high: true; screen-space contact darkening); `hud` (true), and
//! `[display.triple_screen]`
//! with `enabled` (false), `screen_width_mm` (lit width of one screen),
//! `bezel_mm` (gap between neighbouring lit areas), `distance_mm` (eye to
//! the centre screen), `side_angle_deg` (side screens turned in from flat)
//! and `span_all_monitors` (F11 covers every monitor; for three separate
//! displays, not one Surround/Eyefinity display). Turn the graphics
//! driver's own bezel correction off: the projection skips the bezels.
//!
//! Threads: render (main: window, D3D12, keys), physics (1 kHz: inputs, car,
//! telemetry), force feedback (~1 kHz, apex_platform::ffb). Physics hands the
//! renderer only the latest car pose. Keys: Up/Down arrows shift, R back on the track,
//! S starter, C cycles the camera (cockpit, chase, TV: posts along the
//! track that follow and zoom on the car, `tv.rs`), P pauses (the force
//! at zero, the field held; `pause = N` under `[buttons]` for a wheel
//! button), F5 restarts the session (in a replay: plays it from the
//! start), F11 fullscreen, Esc or Ctrl+C quits. Wheel buttons for shifting and reset come from drive
//! calibrate-buttons, which also asks for optional starter and pause
//! buttons (`starter = N`, `pause = N` under `[buttons]` in
//! config/controls.toml; skipped, each keeps the one set now; APE-244).
//! Starter: a press (S or the button) cranks until the engine runs (past
//! half idle) or for at most 3 s; holding the button keeps it cranking. In
//! gear with the clutch engaged it turns the car on the starter. With
//! auto-start (default) a stalled engine also cranks by itself as soon as
//! the clutch is pressed or neutral is selected, so the starter is never
//! needed; `--no-auto-start` makes it the only way (besides a bump start).
//! The robot driver presses the starter whenever its engine is stalled.
//! Sequential shifting (arrows/paddles) runs R, N, 1, 2, ...: down from 1st
//! and from N only when nearly stopped. With an H-pattern shifter configured
//! (drive calibrate-shifter) and found, the lever selects the gear instead;
//! if it is missing or stops answering, sequential shifting takes over. The
//! clutch pedal is used when `drive calibrate` found one, otherwise an
//! automatic clutch.
//! Each session is logged to out/drive/session.csv at 100 Hz and recorded
//! as a replay (every step's inputs; the format is documented in
//! `replay.rs`) to out/drive/session.replay; `drive preview` and `drive lap`
//! record the robot to preview.replay and lap.replay.
//!
//! Live telemetry: `drive` and `drive preview` stream the same channels at
//! the full 1 kHz over UDP to localhost (`apex_core::telemetry::stream`);
//! run `telemetry-plot` to see them. Pushing a row is a few atomic stores
//! and never waits: a separate thread sends, and a full queue drops rows.
//! A second lane carries the FFB thread's own output every tick (`ffb_final`
//! after the soft lock and column feel, and its parts: see
//! `apex_platform::ffb::tap_channels`), pushed the same wait-free way.
//!
//! Latency summary: `drive` writes out/drive/session_latency.csv next to
//! session.csv (`drive preview`: preview_latency.csv): input -> force and
//! set_torque -> write from the FFB thread, input -> present / vblank from
//! the render thread, each with its target and PASS/FAIL.
//!
//! Profiling: build with `--features tracy` and connect the Tracy profiler
//! (see `apex_core::profile`). Zones cover the physics, FFB and render
//! threads; frames are marked per rendered frame, physics tick and FFB tick.

#[cfg(not(windows))]
fn main() {
    eprintln!("drive needs Windows (DirectInput).");
}

#[cfg(windows)]
fn main() -> std::process::ExitCode {
    match app::run(std::env::args().skip(1).collect()) {
        Ok(()) => std::process::ExitCode::SUCCESS,
        Err(e) => {
            eprintln!("drive: {e}");
            std::process::ExitCode::FAILURE
        }
    }
}

#[cfg_attr(not(windows), allow(dead_code))]
mod autopilot;
#[cfg_attr(not(windows), allow(dead_code))]
mod dash;
#[cfg_attr(not(windows), allow(dead_code))]
mod hud;
#[cfg_attr(not(windows), allow(dead_code))]
mod laps;
#[cfg_attr(not(windows), allow(dead_code))]
mod replay;
#[cfg(windows)]
mod arms;
#[cfg(windows)]
mod car_model;
mod livery;
mod skin;
mod walls;
#[cfg(windows)]
mod cockpit;
#[cfg(windows)]
mod effects;
#[cfg(windows)]
mod head;
#[cfg_attr(not(windows), allow(dead_code))]
mod field;
mod race;
mod tv;
mod horizon;
mod villages;
#[cfg_attr(not(windows), allow(dead_code))]
mod quality;
#[cfg(windows)]
mod scene;
#[cfg(windows)]
mod scenery;
#[cfg(windows)]
mod surface;
#[cfg(windows)]
mod sound;
#[cfg(windows)]
mod test_scene;
#[cfg_attr(not(windows), allow(dead_code))]
mod textures;
#[cfg_attr(not(windows), allow(dead_code))]
mod menu;
#[cfg_attr(not(windows), allow(dead_code))]
mod pads;
#[cfg(windows)]
mod frontend;

#[cfg(windows)]
mod app {
    use apex_core::clock::FixedStep;
    use apex_core::math::Vec3;
    use apex_core::latency::{self, Histogram, Measured, PresentLog, RefreshEstimate};
    use apex_core::telemetry::stream::{self, Lane, Streamer};
    use apex_core::telemetry::{Channel, Recorder};
    use apex_core::{profile, profile_frame, profile_plot, profile_scope};
    use apex_platform::console;
    use apex_platform::dinput::{Access, Device, DirectInput, InputState};
    use apex_platform::ffb::{self, ColumnFeel, DeviceSelector, FfbConfig, FfbLatency, FfbStats, ForceFeedback, SimulatedAxis, SoftLock};
    use crate::autopilot::{Autopilot, Plan};
    use crate::race::{self, RaceSetup};
    use crate::dash;
    use crate::pads;
    use crate::hud::{self, ClipMeter, FfbMeter, HudData};
    use crate::laps::{self, wheel_contacts};
    use crate::replay::{self, CarInputs, Command, Tape, TapeWriter, Taped};
    use crate::car_model::{CarMeshes, CarModel, Lod};
    use crate::field::board::FocusContact;
    use crate::field::{self, Field, Focus, Stepper};
    use crate::quality::{Budget, Check, Preset, Quality};
    use crate::cockpit::CockpitMeshes;
    use crate::head::{Head, HeadPose};
    use crate::effects::WheelEffects;
    use crate::scene::{self, CarShape, Snapshot};
    use crate::scenery::{SceneryMeshes, Season, StartLights};
    use crate::surface;
    use crate::sound::{self, SoundTap};
    use crate::test_scene;
    use crate::frontend::{self, FrontEnd};
    use crate::menu::input::MenuButtons;
    use apex_track::{LapTimer, Material, Track, TrackLibrary};
    use apex_platform::timing::{PreciseSleeper, set_current_thread_time_critical};
    use apex_platform::window::{Window, keys};
    use apex_render::{DrawStats, Effects, GpuTimes, Grade, Overlay, RenderOptions, Renderer, SCENE_GROUPS, Scene, SceneProfile, TripleScreen, Weather, encode_png};
    use apex_render::PresentTiming;
    use apex_render::sky::SkySettings;
    use apex_render::sun::{DateTime, TimeZone, sun_position};
    use apex_vehicle::car::{FL, FR, RL, RR};
    use apex_vehicle::steering::ColumnParams;
    use apex_tire::Ambient;
    use apex_tire::thermal::ZERO_CELSIUS;
    use apex_vehicle::{AeroOutput, Car, CarDefinition, CarOutput, Controls, DriverAids, PedalSensor, TireModel, GRAVITY};
    use serde::{Deserialize, Serialize};
    use std::error::Error;
    use std::f64::consts::{FRAC_PI_2, PI};
    use std::fs::{self, File};
    use std::io::{BufWriter, Write};
    use std::path::{Path, PathBuf};
    use std::sync::atomic::{AtomicBool, AtomicU32, Ordering};
    use std::sync::{Arc, Condvar, Mutex};
    use std::thread;
    use std::time::{Duration, Instant};

    type AnyResult<T> = Result<T, Box<dyn Error + Send + Sync>>;

    const CONFIG_PATH: &str = "config/controls.toml";
    /// Compiled shaders kept between runs (`RenderOptions::shader_cache`).
    const SHADER_CACHE: &str = "out/shader-cache";
    const DEFAULT_CAR: &str = "cars/ff1600_placeholder.toml";
    const PHYSICS_HZ: u32 = 1000;
    /// Air temperature without `--ambient` [degC].
    const DEFAULT_AIR_C: f64 = 20.0;
    /// The road is this much warmer than the air without `--track-temp` [K].
    const ROAD_ABOVE_AIR_C: f64 = 5.0;
    /// Soft lock reaches full opposing force this far past the car's lock.
    const SOFT_LOCK_RAMP: f64 = 10.0 * std::f64::consts::PI / 180.0;

    #[derive(Debug, Clone, Serialize, Deserialize)]
    #[serde(deny_unknown_fields)]
    struct PedalAxis {
        axis: usize,
        released: f64,
        pressed: f64,
    }

    impl PedalAxis {
        /// 0 released .. 1 pressed; 0 for an axis the device does not have.
        fn read(&self, s: &InputState) -> f64 {
            let span = self.pressed - self.released;
            match s.axes.get(self.axis) {
                Some(&v) if span.abs() >= 1e-6 => ((v - self.released) / span).clamp(0.0, 1.0),
                _ => 0.0,
            }
        }
    }

    /// H-pattern shifter: H shifters report each gear slot as a button.
    #[derive(Debug, Clone, Serialize, Deserialize)]
    #[serde(deny_unknown_fields)]
    struct ShifterMap {
        /// Substring of the shifter's product name.
        device: String,
        /// Button (0-based) for each forward gear, 1st first.
        gears: Vec<u32>,
        reverse: Option<u32>,
    }

    impl ShifterMap {
        /// Lever position from the device's buttons: -1 reverse, 0 neutral
        /// (no slot pressed), 1.. gears.
        fn lever(&self, mask: u128) -> i32 {
            let on = |b: u32| b < 128 && mask >> b & 1 == 1;
            if self.reverse.is_some_and(on) {
                return -1;
            }
            self.gears.iter().position(|&b| on(b)).map_or(0, |i| i as i32 + 1)
        }
    }

    /// Where the shifter's buttons come from.
    enum ShifterInput {
        Pedals,
        Wheel,
        Device(Device),
    }

    fn gear_label(gear: i32) -> String {
        match gear {
            0 => "N".into(),
            g if g < 0 => "R".into(),
            g => g.to_string(),
        }
    }

    #[derive(Debug, Clone, Serialize, Deserialize)]
    #[serde(deny_unknown_fields)]
    struct ControlsConfig {
        /// Substring of the wheelbase's product name.
        wheel_device: String,
        /// Substring of the pedal set's product name.
        pedal_device: String,
        /// Total rotation set in the wheelbase software (lock to lock) [deg].
        wheel_rotation_deg: f64,
        /// The base's peak torque [N m], used to convert to device units.
        base_max_torque_nm: f64,
        /// Car steering torque to rim torque: the rack command is torque x
        /// gain / `base_max_torque_nm` (full scale 1), and the column feel
        /// uses the same gain. 1.0 is true N m at the rim for the rack only
        /// with `ffb_max_output` 1.0, which scales the command.
        ffb_gain: f64,
        /// Output scale and hard cap, fraction of the base's peak torque:
        /// the FFB thread multiplies the rack command (clamped to -1..=1)
        /// by it, then caps the total with the soft lock and column at it.
        /// Raising it makes the wheel stronger; it does not move the clip
        /// point (a command of 1, see `ffb_gain`).
        ffb_max_output: f64,
        /// Old column-damping stand-in, now ignored: column friction and
        /// damping come from the car (`[steering.column]` in the car file).
        /// Still accepted so existing configs load.
        #[serde(default, skip_serializing_if = "Option::is_none")]
        ffb_damping: Option<f64>,
        /// Vertical field of view of the 3D view [deg].
        #[serde(default = "default_fov")]
        vertical_fov_deg: f64,
        /// The brake pedal's reading taken as its travel, not its force
        /// (APE-238, `apex_vehicle::brakes`, the pedal's sensor): on a
        /// load-cell pedal a long pedal (boiling fluid) is felt as brakes
        /// that bite later and less, instead of not at all.
        #[serde(default)]
        brake_long_pedal: bool,
        /// With `brake_long_pedal`: how far past a sound circuit's full
        /// pedal the pedal's stop goes [-] (0.25: full pressure at 80 %).
        #[serde(default = "default_pedal_reserve")]
        brake_pedal_reserve: f64,
        /// The driver aids of a car that has them (APE-264): ABS, traction
        /// control, stability control. On unless switched off.
        #[serde(default = "default_on")]
        abs: bool,
        #[serde(default = "default_on")]
        traction_control: bool,
        #[serde(default = "default_on")]
        stability_control: bool,
        throttle: PedalAxis,
        brake: PedalAxis,
        clutch: Option<PedalAxis>,
        #[serde(default)]
        buttons: ButtonMap,
        /// H-pattern shifter; absent = sequential (paddles, arrow keys).
        #[serde(default, skip_serializing_if = "Option::is_none")]
        shifter: Option<ShifterMap>,
        #[serde(default)]
        display: DisplayConfig,
        #[serde(default)]
        dash: DashConfig,
        #[serde(default)]
        audio: AudioConfig,
        /// Wheel buttons for the front end (`drive calibrate-menu`).
        #[serde(default, skip_serializing_if = "Option::is_none")]
        menu_buttons: Option<MenuButtons>,
    }

    /// Sound (`[audio]`).
    #[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
    #[serde(deny_unknown_fields, default)]
    struct AudioConfig {
        /// Master volume 0..1 (`--volume` overrides it).
        volume: f64,
    }

    impl Default for AudioConfig {
        fn default() -> Self {
            Self { volume: crate::menu::settings::DEFAULT_VOLUME }
        }
    }

    /// The wheel's dash and rev lights (`[dash]`, see `dash.rs`).
    #[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
    #[serde(deny_unknown_fields, default)]
    struct DashConfig {
        /// Publish telemetry for wheel dash software (SimPro Manager,
        /// SimHub) while driving, as Assetto Corsa's shared memory.
        enabled: bool,
    }

    impl Default for DashConfig {
        fn default() -> Self {
            Self { enabled: true }
        }
    }

    /// Renderer settings (`[display]`).
    #[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
    #[serde(deny_unknown_fields, default)]
    struct DisplayConfig {
        /// The preset the renderer's costlier settings come from.
        quality: Quality,
        /// Over the preset: MSAA samples per pixel; 1 = off. The GPU's best
        /// at or below.
        #[serde(skip_serializing_if = "Option::is_none")]
        msaa_samples: Option<u32>,
        hud: bool,
        /// Over the preset: sun shadows (the car on the track, and on
        /// itself).
        #[serde(skip_serializing_if = "Option::is_none")]
        shadows: Option<bool>,
        /// Over the preset: screen-space ambient occlusion (contact
        /// darkening).
        #[serde(skip_serializing_if = "Option::is_none")]
        ambient_occlusion: Option<bool>,
        /// Exposure follows the light (low sun, cloud shadows); off: fixed.
        auto_exposure: bool,
        /// The driver's head moves a little with the g-forces (`head.rs`):
        /// off by default.
        head_movement: bool,
        /// The picture's grade after the tone curve (APE-193,
        /// `apex_render::Grade`): contrast about the middle tones, 0 (none)
        /// .. 1; saturation, 1 as it is.
        contrast: f32,
        saturation: f32,
        triple_screen: TripleScreenConfig,
        sky: SkyConfig,
    }

    /// The grade the sim looks right with (APE-193): matched to photographs
    /// of the circuits from the same spots.
    const LOOK: Grade = Grade { contrast: 0.25, saturation: 1.0 };

    impl Default for DisplayConfig {
        fn default() -> Self {
            Self {
                quality: Quality::default(),
                msaa_samples: None,
                hud: true,
                shadows: None,
                ambient_occlusion: None,
                auto_exposure: true,
                head_movement: false,
                contrast: LOOK.contrast,
                saturation: LOOK.saturation,
                triple_screen: TripleScreenConfig::default(),
                sky: SkyConfig::default(),
            }
        }
    }

    impl DisplayConfig {
        /// The quality preset with what `[display]` sets itself over it.
        fn preset(&self) -> Preset {
            let mut p = self.quality.preset();
            if let Some(m) = self.msaa_samples {
                p.msaa_samples = m.max(1);
            }
            if let Some(on) = self.shadows {
                p.shadows = on;
            }
            if let Some(on) = self.ambient_occlusion {
                p.ambient_occlusion = on;
            }
            p
        }

        fn render_options(&self) -> RenderOptions {
            let p = self.preset();
            RenderOptions {
                msaa_samples: p.msaa_samples,
                shadows: p.shadows,
                ambient_occlusion: p.ambient_occlusion,
                reflections: p.reflections,
                auto_exposure: self.auto_exposure,
                shadow_map_size: p.shadow_map_size,
                anisotropy: p.anisotropy,
                detail_distance: p.scenery_detail,
                count_scene_pixels: false,
                shader_cache: Some(SHADER_CACHE),
                grade: Grade { contrast: self.contrast, saturation: self.saturation },
            }
        }
    }

    /// The sky (`[display.sky]`): when it is (the sun is where it is then,
    /// seen from the track), how much cloud, how hazy. Setting both
    /// `sun_elevation_deg` and `sun_bearing_deg` places the sun by hand
    /// instead of by the clock.
    #[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
    #[serde(deny_unknown_fields, default)]
    struct SkyConfig {
        /// The day: `MM-DD` (in [`DEFAULT_YEAR`]) or `YYYY-MM-DD`.
        date: String,
        /// Local time at the track, `HH:MM`.
        time: String,
        /// The sun's elevation above the horizon [deg], by hand.
        sun_elevation_deg: Option<f64>,
        /// The sun's bearing, clockwise from true north [deg], by hand.
        sun_bearing_deg: Option<f64>,
        /// Share of the sky in cloud, 0 (clear) .. 1 (overcast).
        cloud_cover: f64,
        /// Meteorological visibility at the ground [km].
        visibility_km: f64,
        /// Rain falling, 0 (none) .. 1 (heavy, ~15 mm/h): drawn only (the
        /// track's grip follows its wetness). It brings cloud and haze.
        rain: f64,
    }

    /// The year a `MM-DD` date is in (the sun's path barely changes from
    /// year to year).
    const DEFAULT_YEAR: i32 = 2026;

    impl Default for SkyConfig {
        /// A summer afternoon: 20 June, 14:00.
        fn default() -> Self {
            let s = SkySettings::default();
            Self {
                date: "06-20".into(),
                time: "14:00".into(),
                sun_elevation_deg: None,
                sun_bearing_deg: None,
                cloud_cover: s.cloud_cover,
                visibility_km: s.visibility / 1000.0,
                rain: 0.0,
            }
        }
    }

    /// Where the sun is seen from: a track's place in the library.
    #[derive(Debug, Clone, PartialEq)]
    struct Place {
        /// The track's id, for the report.
        id: String,
        /// Latitude, longitude [deg].
        location: [f64; 2],
        /// Bearing of true north in the track's frame [deg].
        true_north_deg: f64,
        time_zone: TimeZone,
    }

    impl Place {
        /// The library entry `track_id` names; the library's first track's
        /// for the proving ground or a track file the library does not list.
        fn of(data: &Path, track_id: Option<&str>) -> AnyResult<Self> {
            let lib = TrackLibrary::load(data)?;
            let entry = track_id.and_then(|id| lib.tracks.iter().find(|t| t.id == id)).unwrap_or(&lib.tracks[0]);
            let location = entry.location.ok_or_else(|| format!("track library: {} has no location (where the sun is seen from)", entry.id))?;
            let time_zone = TimeZone::from_name(entry.time_zone.as_deref().unwrap_or("UTC")).map_err(|e| format!("track library: {}: {e}", entry.id))?;
            Ok(Self { id: entry.id.clone(), location, true_north_deg: entry.true_north_deg, time_zone })
        }
    }

    impl SkyConfig {
        /// The sky's settings at `place`, with what the sun's position came
        /// from (for the report).
        fn settings(&self, place: &Place) -> AnyResult<(SkySettings, String)> {
            if !(0.0..=1.0).contains(&self.cloud_cover) {
                return Err(format!("[display.sky] cloud_cover {}: expected 0 .. 1", self.cloud_cover).into());
            }
            if !(0.5..=500.0).contains(&self.visibility_km) {
                return Err(format!("[display.sky] visibility_km {}: expected 0.5 .. 500", self.visibility_km).into());
            }
            if !(0.0..=1.0).contains(&self.rain) {
                return Err(format!("[display.sky] rain {}: expected 0 .. 1", self.rain).into());
            }
            let (elevation, bearing, from) = match (self.sun_elevation_deg, self.sun_bearing_deg) {
                (Some(e), Some(b)) => {
                    if !(-10.0..=90.0).contains(&e) {
                        return Err(format!("[display.sky] sun_elevation_deg {e}: expected -10 .. 90").into());
                    }
                    (e.to_radians(), b.to_radians(), "placed by hand".to_string())
                }
                (None, None) => {
                    let t = DateTime::parse(&self.date, &self.time, DEFAULT_YEAR).map_err(|e| format!("[display.sky] {e}"))?;
                    let [lat, lon] = place.location;
                    let (e, b) = sun_position(&t, place.time_zone, lat, lon);
                    let from = format!(
                        "{:04}-{:02}-{:02} {:02}:{:02} local at {} ({:.2} {}, {:.2} {})",
                        t.year,
                        t.month,
                        t.day,
                        t.minute / 60,
                        t.minute % 60,
                        place.id,
                        lat.abs(),
                        if lat >= 0.0 { "N" } else { "S" },
                        lon.abs(),
                        if lon >= 0.0 { "E" } else { "W" }
                    );
                    (e, b, from)
                }
                _ => return Err("[display.sky] set both sun_elevation_deg and sun_bearing_deg, or neither".into()),
            };
            // Rain falls from a sky at least 85 % clouded (overcast in
            // heavy rain), and it shortens the visibility: ~9 km in light
            // rain, 3 km in heavy.
            let (cloud_cover, visibility_km) = if self.rain > 0.0 {
                (self.cloud_cover.max(0.85 + 0.15 * self.rain), self.visibility_km.min(40.0 / (1.0 + 12.0 * self.rain)))
            } else {
                (self.cloud_cover, self.visibility_km)
            };
            let settings = SkySettings {
                sun_elevation: elevation,
                // The track's frame: true bearings turned by where true
                // north is in it.
                sun_bearing: bearing + place.true_north_deg.to_radians(),
                cloud_cover,
                visibility: visibility_km * 1000.0,
            };
            Ok((settings, from))
        }
    }

    /// Triple-screen rig geometry (`[display.triple_screen]`), measured on
    /// the rig. Defaults: three 27 in 16:9 monitors (598 mm lit width),
    /// 18 mm between lit areas, 650 mm from the eye, sides turned in 60 deg.
    #[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
    #[serde(deny_unknown_fields, default)]
    struct TripleScreenConfig {
        enabled: bool,
        screen_width_mm: f64,
        bezel_mm: f64,
        distance_mm: f64,
        side_angle_deg: f64,
        /// The eye's height above the screens' centres: monitors set lower
        /// than the eye show the dash and the steering wheel's top on the
        /// centre screen (at 0 the rev counter is half off its bottom and
        /// the rim below it). Measure on the rig.
        eye_height_mm: f64,
        span_all_monitors: bool,
    }

    impl Default for TripleScreenConfig {
        fn default() -> Self {
            Self {
                enabled: false,
                screen_width_mm: 598.0,
                bezel_mm: 18.0,
                distance_mm: 650.0,
                side_angle_deg: 60.0,
                eye_height_mm: 80.0,
                span_all_monitors: false,
            }
        }
    }

    impl TripleScreenConfig {
        fn geometry(&self) -> AnyResult<TripleScreen> {
            let ok = self.screen_width_mm > 0.0
                && self.bezel_mm >= 0.0
                && self.distance_mm > 0.0
                && (0.0..90.0).contains(&self.side_angle_deg)
                && self.eye_height_mm.abs() < self.distance_mm;
            if !ok {
                return Err(format!(
                    "[display.triple_screen]: widths and distance must be positive, side_angle_deg in 0..90, eye_height_mm within the distance: {self:?}"
                )
                .into());
            }
            Ok(TripleScreen {
                screen_width: self.screen_width_mm / 1000.0,
                bezel: self.bezel_mm / 1000.0,
                distance: self.distance_mm / 1000.0,
                side_angle: self.side_angle_deg.to_radians(),
                eye_height: self.eye_height_mm / 1000.0,
            })
        }
    }

    /// Display options from the command line, applied over `[display]`.
    #[derive(Debug, Clone, Default)]
    struct DisplayArgs {
        /// Sound is set up with the window (render loop), so it rides here.
        sound: sound::SoundArgs,
        /// `--volume` was given: it beats `[audio] volume`.
        volume_set: bool,
        triple: bool,
        quality: Option<Quality>,
        msaa: Option<u32>,
        no_hud: bool,
        no_shadows: bool,
        no_ao: bool,
        no_auto_exposure: bool,
        head_movement: bool,
        /// Date and local time, or the sun's elevation and bearing [deg]
        /// by hand; cloud cover, visibility [km].
        date: Option<String>,
        time: Option<String>,
        sun: Option<(f64, f64)>,
        clouds: Option<f64>,
        visibility: Option<f64>,
        rain: Option<f64>,
        size: Option<(u32, u32)>,
        shots: Option<PathBuf>,
        /// Mesh primitives by the start line (`test_scene.rs`).
        test_scene: bool,
        /// menu-preview: long lists made from the library (`--test-library`).
        test_library: bool,
        /// Cars on the track, the robot's included (`field.rs`).
        field: Option<usize>,
        /// `drive replay`: follow this car number from the start (APE-27).
        follow: Option<u32>,
        /// The view to start in (`--camera`): cockpit, chase or tv.
        camera: Option<String>,
        /// The GPU's budget per frame [ms] instead of the default.
        gpu_budget: Option<f64>,
        /// preview/bench: the pixels each of the scene pass's draw groups
        /// shades counted (`--count-pixels`, APE-135).
        count_pixels: bool,
        /// bench: the skies to run each preset under (`--skies`), names
        /// from [`BENCH_SKIES`] or `all`; None: the default ones.
        skies: Option<String>,
        /// bench: each run a whole lap, timed in stretches (`--lap`,
        /// APE-144).
        lap: bool,
        /// Where the photo-scanned texture sets are (`textures.rs`);
        /// "none": procedural only.
        textures: Option<String>,
        /// preview: physics in lockstep with the frames, each frame a
        /// fixed step of simulated time (`--repeatable`, APE-148).
        repeatable: bool,
    }

    /// A preview screenshot: when, where to, and from which camera.
    struct Shot {
        at: f64,
        path: PathBuf,
        view: ShotView,
        /// From `at` until `until` [s], wait for the front wheels to be
        /// steered at least this much [rad] (a corner: wheels turned, body
        /// rolled); at `until` it is taken anyway. 0: no wait. Negative:
        /// wait for the steering wheel turned right past it [rad].
        min_steer: f64,
        until: f64,
        /// Wait for the steering wheel turned left by at least `min_steer`
        /// [rad] instead (cockpit views).
        wheel_left: bool,
    }

    impl Shot {
        /// Whether the car is steered as this shot waits for.
        fn steered(&self, s: &Snapshot) -> bool {
            let road = s.wheels[0].steer.abs().max(s.wheels[1].steer.abs());
            if self.wheel_left {
                s.steering_wheel_angle >= self.min_steer
            } else if self.min_steer < 0.0 {
                s.steering_wheel_angle <= self.min_steer
            } else {
                road >= self.min_steer
            }
        }
    }

    /// Where a screenshot is taken from.
    #[derive(Debug, Clone, Copy)]
    enum ShotView {
        /// The live cockpit or chase camera.
        Live,
        /// The driver's eye, whichever camera is live.
        Cockpit,
        /// The driver's eye with the steering wheel drawn at this angle
        /// [rad] for the one frame (a rim check; the car is not steered).
        CockpitPosed(f64),
        /// The steering wheel and the driver's hands on it, from above the
        /// nose, the wheel drawn at this angle [rad] for the one frame.
        HandsPosed(f64),
        Fixed(apex_render::Camera),
        /// Around the car (see `CarShape::orbit_camera`): bearing from dead
        /// ahead [rad], distance and height from the CG [m], looking at a
        /// body-frame point.
        Orbit { bearing: f64, distance: f64, height: f64, target: Vec3 },
        /// Like `Orbit`, but the bearing is from the sun's side (0 = the
        /// sun behind the camera), so the car's shadow lies beyond it.
        SunOrbit { bearing: f64, distance: f64, height: f64, target: Vec3 },
        /// One of the scenery's cameras (`SceneryMeshes::cameras`), by
        /// file name; skipped on a track without that view.
        Scenery(&'static str),
        /// The driver's eye looking at the left mirror, zoomed in to this
        /// vertical field of view [rad].
        Mirror(f64),
        /// Like `Orbit`, waiting (until the shot's `until`) for the car's
        /// plank to throw sparks (APE-236).
        Sparks { bearing: f64, distance: f64, height: f64, target: Vec3 },
    }

    impl ShotView {
        /// `sun`: unit vector towards the sun.
        /// `head`: the head's motion, for the driver's eye.
        fn camera(&self, shape: &CarShape, s: &Snapshot, fov: f64, sun: Vec3, head: HeadPose) -> Option<apex_render::Camera> {
            match *self {
                ShotView::Live => None,
                ShotView::Cockpit | ShotView::CockpitPosed(_) => Some(shape.cockpit_camera(s, fov, head)),
                ShotView::HandsPosed(_) => Some(shape.orbit_camera(s, fov, 0.5, 0.8, 0.75, Vec3::new(0.10, 0.0, 0.58 - shape.cg_height()))),
                ShotView::Fixed(c) => Some(c),
                ShotView::Orbit { bearing, distance, height, target } | ShotView::Sparks { bearing, distance, height, target } => {
                    Some(shape.orbit_camera(s, fov, bearing, distance, height, target))
                }
                ShotView::SunOrbit { bearing, distance, height, target } => {
                    let fwd = s.orientation.rotate(Vec3::X);
                    let from_sun = sun.y.atan2(sun.x) - fwd.y.atan2(fwd.x);
                    Some(shape.orbit_camera(s, fov, from_sun + bearing, distance, height, target))
                }
                // Resolved by the render loop, which has the scenery.
                ShotView::Scenery(_) => None,
                ShotView::Mirror(zoom) => {
                    let eye = shape.cockpit_camera(s, fov, head).position;
                    let (face, ..) = crate::car_model::mirror_frame(1.0);
                    let look = s.pose().transform_point(face - Vec3::new(0.0, 0.0, shape.cg_height())) - eye;
                    let heading = look.y.atan2(look.x);
                    let pitch = -look.z.atan2(look.x.hypot(look.y));
                    let orientation = apex_core::math::Quat::from_axis_angle(Vec3::Z, heading) * apex_core::math::Quat::from_axis_angle(Vec3::Y, pitch);
                    Some(apex_render::Camera { position: eye, orientation, vertical_fov: zoom })
                }
            }
        }

        /// The steering-wheel angle a posed view draws [rad].
        fn posed(&self) -> Option<f64> {
            match *self {
                ShotView::CockpitPosed(a) | ShotView::HandsPosed(a) => Some(a),
                _ => None,
            }
        }

        /// Whether this view looks through the driver's visor.
        fn visor(&self) -> bool {
            matches!(self, ShotView::Cockpit | ShotView::CockpitPosed(_) | ShotView::Mirror(_))
        }

        /// Whether the camera rides with the car (rain streaks past it at
        /// the car's speed).
        fn moves_with_the_car(&self) -> bool {
            !matches!(self, ShotView::Fixed(_) | ShotView::Scenery(_))
        }

        /// Whether the shot brings its own camera and field of view (not
        /// the live view or the driver's eye as the rig shows it).
        fn own_projection(&self) -> bool {
            !matches!(self, ShotView::Live | ShotView::Cockpit | ShotView::CockpitPosed(_))
        }
    }

    /// Sparks in the air (the last frame's) a sparks shot waits for, out
    /// from under the car: this far behind its CG [m].
    const SPARKS_SHOT: usize = 15;
    const SPARKS_BEHIND: f64 = 1.5;

    /// The screens a frame is split into (`aspect`: one screen's width over
    /// its height). A shot with its own camera is drawn with that camera's
    /// one symmetric projection over the whole window, as on a single
    /// screen: the triple projection would replace its field of view (a
    /// mirror shot came out as the arm and dash, APE-116). The live view
    /// and the driver's-eye shots keep the triple screens.
    fn frame_screens(triple: Option<TripleScreen>, view: Option<ShotView>, aspect: f64) -> Option<[apex_render::ScreenRect; 3]> {
        triple.filter(|_| !view.is_some_and(|v| v.own_projection())).map(|t| t.screens(aspect))
    }

    /// Live telemetry stream: rows queued for the sender thread. Enough for
    /// half a second of 1 kHz rows before a stalled sender drops any.
    const STREAM_QUEUE_ROWS: usize = 512;
    /// The stream lane carrying the FFB thread's output (lane 0: physics).
    const FFB_LANE: usize = 1;

    impl DisplayArgs {
        fn apply(&self, mut d: DisplayConfig) -> DisplayConfig {
            d.triple_screen.enabled |= self.triple;
            d.hud &= !self.no_hud;
            // A preset on the command line replaces the config's, and the
            // config's own settings over it; flags then go over that.
            if let Some(q) = self.quality {
                d.quality = q;
                d.msaa_samples = None;
                d.shadows = None;
                d.ambient_occlusion = None;
            }
            if self.no_shadows {
                d.shadows = Some(false);
            }
            if self.no_ao {
                d.ambient_occlusion = Some(false);
            }
            d.auto_exposure &= !self.no_auto_exposure;
            d.head_movement |= self.head_movement;
            if let Some(date) = &self.date {
                d.sky.date = date.clone();
            }
            if let Some(time) = &self.time {
                d.sky.time = time.clone();
            }
            // A date or time on the command line puts the sun by the clock
            // even if the config places it by hand; --sun places it by hand.
            if self.date.is_some() || self.time.is_some() {
                d.sky.sun_elevation_deg = None;
                d.sky.sun_bearing_deg = None;
            }
            if let Some((elevation, bearing)) = self.sun {
                d.sky.sun_elevation_deg = Some(elevation);
                d.sky.sun_bearing_deg = Some(bearing);
            }
            if let Some(c) = self.clouds {
                d.sky.cloud_cover = c;
            }
            if let Some(v) = self.visibility {
                d.sky.visibility_km = v;
            }
            if let Some(r) = self.rain {
                d.sky.rain = r;
            }
            if let Some(m) = self.msaa {
                d.msaa_samples = Some(m);
            }
            d
        }
    }

    /// Wheel button indices (0-based) for in-car functions.
    #[derive(Debug, Clone, Default, Serialize, Deserialize)]
    #[serde(deny_unknown_fields)]
    struct ButtonMap {
        upshift: Option<u32>,
        downshift: Option<u32>,
        reset: Option<u32>,
        /// Starter (optional; the S key always works).
        #[serde(default, skip_serializing_if = "Option::is_none")]
        starter: Option<u32>,
        /// Pause (optional; the P key always works; APE-42).
        #[serde(default, skip_serializing_if = "Option::is_none")]
        pause: Option<u32>,
    }

    impl ButtonMap {
        /// True if the button went from released to pressed.
        fn pressed(button: Option<u32>, now: u128, before: u128) -> bool {
            button.is_some_and(|b| b < 128 && (now & !before) >> b & 1 == 1)
        }

        /// True while the button is held.
        fn held(button: Option<u32>, now: u128) -> bool {
            button.is_some_and(|b| b < 128 && now >> b & 1 == 1)
        }
    }

    fn default_fov() -> f64 {
        50.0
    }

    fn default_pedal_reserve() -> f64 {
        apex_vehicle::brakes::DEFAULT_PEDAL_RESERVE
    }

    fn default_on() -> bool {
        true
    }

    impl ControlsConfig {
        /// What the driver's brake pedal measures (APE-238).
        fn brake_pedal(&self) -> PedalSensor {
            if self.brake_long_pedal { PedalSensor::Travel { reserve: self.brake_pedal_reserve.clamp(0.0, 2.0) } } else { PedalSensor::Force }
        }

        /// The driver aids switched on (APE-264).
        fn driver_aids(&self) -> DriverAids {
            DriverAids { abs: self.abs, tc: self.traction_control, esc: self.stability_control }
        }
    }

    /// State shared between the physics and render threads.
    #[derive(Debug, Default)]
    struct Shared {
        snapshot: Mutex<Snapshot>,
        /// The other cars (`field::Field`), published with the snapshot.
        field: Mutex<Vec<Snapshot>>,
        /// The view may follow another car (`drive replay` of a field), and
        /// the car number it follows (0: the recorded car's own view).
        can_follow: AtomicBool,
        follow: AtomicU32,
        stop: AtomicBool,
        reset: AtomicBool,
        /// Keyboard shift requests, counted on the render thread.
        shift_up: AtomicU32,
        shift_down: AtomicU32,
        /// Starter key pressed (S), taken by the physics thread.
        start: AtomicBool,
        /// Set by the render loop as it starts drawing. The preview's physics
        /// waits for it, so the robot's run and the screenshots share one
        /// clock (APE-139).
        rendering: AtomicBool,
        /// `preview --repeatable`: the physics steps the render loop has
        /// asked for and those done; `lockstep_moved` wakes either side.
        lockstep: Mutex<Lockstep>,
        lockstep_moved: Condvar,
        /// Latest sound frame, physics to the audio thread.
        sound: Arc<sound::SoundLink>,
        /// The other cars' sound, field threads to the audio thread.
        field_sound: Arc<sound::FieldSoundLink>,
        /// How the session (race or qualifying) ended, from physics.
        session: Mutex<Option<race::Director>>,
        /// Paused (P, APE-42): no physics steps; and a restart asked for
        /// (F5).
        paused: AtomicBool,
        restart: AtomicBool,
    }

    /// `drive preview --repeatable` (APE-148): instead of keeping up with
    /// the clock, the preview's physics steps to where the render loop asks
    /// for each frame, [`REPEATABLE_FRAME_STEPS`] at a time, so frame k
    /// always shows the car at k of them, and every shot is taken at the
    /// same simulated time whatever the frame rate.
    #[derive(Debug, Default)]
    struct Lockstep {
        /// Physics steps the next frame is to show.
        wanted: u64,
        /// Physics steps done, their state in the snapshot.
        done: u64,
    }

    /// `--repeatable`: physics steps per frame (1 ms each): 250 frames a
    /// simulated second, near the rig's 240 Hz, so the spray, the spokes'
    /// blur and the exposure's adapting look as in a normal run.
    const REPEATABLE_FRAME_STEPS: u64 = 4;

    /// `--repeatable`: the physics steps in a run of `seconds`.
    fn repeatable_steps(seconds: f64) -> u64 {
        (seconds * f64::from(PHYSICS_HZ)).round().max(0.0) as u64
    }

    impl Shared {
        /// The preview's physics under `--repeatable`: wait until the render
        /// loop wants more than `steps` steps done and say how many; None
        /// once the run is stopped.
        fn wanted_steps(&self, steps: u64) -> Option<u64> {
            let mut l = self.lockstep.lock().ok()?;
            loop {
                if self.stop.load(Ordering::SeqCst) {
                    return None;
                }
                if l.wanted > steps {
                    return Some(l.wanted);
                }
                l = self.lockstep_moved.wait_timeout(l, Duration::from_millis(20)).ok()?.0;
            }
        }

        /// Physics under `--repeatable`: `steps` are done and published.
        fn steps_done(&self, steps: u64) {
            if let Ok(mut l) = self.lockstep.lock() {
                l.done = steps;
            }
            self.lockstep_moved.notify_all();
        }

        /// The render loop under `--repeatable`: ask for `wanted` steps
        /// done.
        fn want_steps(&self, wanted: u64) {
            if let Ok(mut l) = self.lockstep.lock() {
                l.wanted = wanted;
            }
            self.lockstep_moved.notify_all();
        }

        /// The render loop under `--repeatable`: wait until the steps asked
        /// for are done (or `gone` says physics has stopped).
        fn wait_for_steps(&self, gone: impl Fn() -> bool) -> AnyResult<()> {
            let mut l = self.lockstep.lock().map_err(|_| "lockstep lock poisoned")?;
            while l.done < l.wanted && !gone() {
                l = self.lockstep_moved.wait_timeout(l, Duration::from_millis(20)).map_err(|_| "lockstep lock poisoned")?.0;
            }
            Ok(())
        }
    }

    /// Longest a starter press cranks [s].
    const STARTER_MAX_CRANK: f64 = 3.0;

    /// Push-button starter: a press cranks until the engine runs (past half
    /// idle) or for `STARTER_MAX_CRANK`; holding the button keeps cranking.
    #[derive(Debug, Clone, Copy)]
    struct StarterButton {
        crank_until: f64,
    }

    impl Default for StarterButton {
        fn default() -> Self {
            Self { crank_until: f64::NEG_INFINITY }
        }
    }

    impl StarterButton {
        /// Whether the starter is engaged at `time` [s].
        fn update(&mut self, car: &Car, pressed: bool, held: bool, time: f64) -> bool {
            if pressed {
                self.crank_until = time + STARTER_MAX_CRANK;
            }
            let d = car.drivetrain();
            let running = !d.stalled() && d.rpm() >= 0.5 * d.params().engine.idle_rpm;
            if running {
                self.crank_until = f64::NEG_INFINITY;
            }
            !running && (held || time < self.crank_until)
        }
    }

    /// The short usage `drive` prints with a command-line error or for
    /// `--help`; the full one is this file's header.
    const USAGE: &str = "usage: drive [COMMAND] [OPTIONS]

  (no command)               drive: wheel, pedals and force feedback
  calibrate [DEVICE]         detect pedal axes (DEVICE: part of its name)
  calibrate-buttons          detect shift paddles, reset, starter and pause buttons
  calibrate-shifter          detect an H-pattern shifter's gear slots
  calibrate-menu             detect wheel buttons for the menus
  menu                       the front end; Drive starts driving
  menu-preview               the front end with no devices
  preview [SECONDS]          renderer check, a robot drives (default 10)
  bench [SECONDS]            the preview per quality preset (default 20)
  lap [LAPS]                 headless robot laps (default 2)
  audio [SECONDS]            the robot's sound to a WAV (default 70)
  audio FILE [SECONDS]       a recorded session's sound to a WAV
  replay FILE                plays a recorded session back
  tracks                     lists the track library
  textures [standin [DIR] | fetch [--dry-run] [--force] [--optional] [SET...]]

The command comes first, then the options (--track ID, --car FILE,
--triple, --quality low|medium|high, ...): see the header of
tools/drive/src/main.rs for all of them.";

    /// The commands that take the common options.
    const COMMANDS: [&str; 11] = [
        "calibrate",
        "calibrate-buttons",
        "calibrate-shifter",
        "calibrate-menu",
        "preview",
        "bench",
        "lap",
        "replay",
        "audio",
        "menu",
        "menu-preview",
    ];

    /// What the command line asks for, parsed and checked in full before
    /// anything opens a device, a window or a thread (APE-158: a stray
    /// argument used to be dropped, so `drive drive menu` drove, force
    /// feedback live).
    #[derive(Debug, Clone)]
    enum Cli {
        /// `--help`: the usage, nothing else.
        Help,
        Tracks,
        Textures(crate::textures::Action),
        /// The dash's stand-in acs.exe (dash.rs).
        DashBeacon,
        Run(Mode, Box<Options>),
    }

    /// The modes that take the common options, with their own arguments.
    #[derive(Debug, Clone, PartialEq)]
    enum Mode {
        Drive,
        Calibrate { device: Option<String> },
        CalibrateButtons,
        CalibrateShifter,
        CalibrateMenu,
        Preview { seconds: f64 },
        Bench { seconds: f64 },
        Lap { laps: usize },
        Replay { file: PathBuf },
        /// A recorded session's sound (`file`), or the robot's.
        Audio { file: Option<PathBuf>, seconds: Option<f64> },
        Menu,
        MenuPreview,
    }

    /// The options every mode takes (each uses those it needs).
    #[derive(Debug, Clone)]
    struct Options {
        car_file: String,
        /// None: the library's default track.
        track: Option<String>,
        proving_ground: bool,
        gain: Option<f64>,
        display: DisplayArgs,
        stream_port: Option<u16>,
        tires: TireStart,
        auto_start: bool,
        robot: Robot,
        wet: Option<f64>,
        record: Option<PathBuf>,
        headless: bool,
        speed: f64,
        no_dash: bool,
        /// `drive audio`: listen from trackside here [m along the lap].
        listen_at: Option<f64>,
        /// Hits bend the cars.
        damage: bool,
        /// `--race N`: a race of N laps.
        race: Option<u32>,
        /// `--qualify M`: qualifying for M minutes first.
        qualify: Option<f64>,
        /// The robots' pace, percent of the reference robot's.
        ai_level: Option<f64>,
        /// `--fuel`: every car's fuel at the start.
        fuel: Option<FuelArg>,
        /// `--pads`: your car's brake pads at the start (APE-238).
        pads: Option<PadsArg>,
        /// `--fluid-age`: every car's brake fluid's age [months].
        fluid_age: Option<f64>,
    }

    /// `--pads new|carried|MM` (APE-238), or the front end's Pads.
    #[derive(Debug, Clone, Copy, PartialEq)]
    enum PadsArg {
        New,
        /// What the last `drive` session with the car ended with
        /// (`pads::PADS_PATH`).
        Carried,
        /// All four at this thickness [mm].
        Millimetres(f64),
    }

    /// `--fuel L` or `--fuel full` (APE-189), or the front end's share of
    /// the tank (APE-220).
    #[derive(Debug, Clone, Copy, PartialEq)]
    enum FuelArg {
        Full,
        Litres(f64),
        Share(f64),
    }

    /// The value after option `flag`. Missing, or another option, is an
    /// error: `--track --triple` must not look for a track "--triple".
    fn value<'a>(it: &mut std::slice::Iter<'a, String>, flag: &str, what: &str) -> Result<&'a str, String> {
        match it.next() {
            Some(v) if !v.starts_with("--") => Ok(v),
            Some(v) => Err(format!("{flag} needs {what}, got the option {v:?}")),
            None => Err(format!("{flag} needs {what}")),
        }
    }

    /// `v`, the value of `flag`, as a `T`.
    fn parsed<T: std::str::FromStr>(flag: &str, v: &str, what: &str) -> Result<T, String> {
        v.trim().parse().map_err(|_| format!("{flag} {v:?}: expected {what}"))
    }

    /// `v`, the value of `flag`, as a finite number that `ok` accepts.
    fn real(flag: &str, v: &str, what: &str, ok: impl Fn(f64) -> bool) -> Result<f64, String> {
        match v.trim().parse::<f64>() {
            Ok(x) if x.is_finite() && ok(x) => Ok(x),
            _ => Err(format!("{flag} {v:?}: expected {what}")),
        }
    }

    /// A command's SECONDS: a positive number.
    fn seconds(command: &str, v: &str) -> Result<f64, String> {
        real(&format!("drive {command}"), v, "a positive number of SECONDS", |s| s > 0.0)
    }

    /// The command line (without the program's name), checked: an unknown
    /// command or option, a stray argument, or an option's missing or bad
    /// value is an error.
    fn parse(args: &[String]) -> Result<Cli, String> {
        if args.iter().any(|a| a == "--help" || a == "-h") || args.first().is_some_and(|a| a == "help") {
            return Ok(Cli::Help);
        }
        let nothing_after = |command: &str| match args.get(1) {
            Some(extra) => Err(format!("drive {command} takes no arguments, got {extra:?}")),
            None => Ok(()),
        };
        let (command, rest) = match args.first().map(String::as_str) {
            Some("tracks") => return nothing_after("tracks").map(|()| Cli::Tracks),
            Some("textures") => return crate::textures::parse(&args[1..]).map(Cli::Textures),
            Some("dash-beacon") => return nothing_after("dash-beacon").map(|()| Cli::DashBeacon),
            // The program is `drive` already: `cargo run -p apex-drive --
            // drive menu` is a slip for `-- menu`, never a drive.
            Some("drive") => {
                return Err("unknown command \"drive\": the program is drive already, so the menu is `drive menu` \
                            (`cargo run -p apex-drive -- menu`); with no command at all it drives"
                    .into());
            }
            Some(c) if COMMANDS.contains(&c) => (Some(c), &args[1..]),
            Some(c) if !c.starts_with('-') => return Err(format!("unknown command {c:?}")),
            _ => (None, args),
        };
        let mut positional: Vec<&str> = Vec::new();
        let mut car_file = DEFAULT_CAR.to_string();
        let mut track = None;
        let mut proving_ground = false;
        let mut gain = None;
        let mut display = DisplayArgs::default();
        let mut stream_port = Some(stream::DEFAULT_PORT);
        let mut air_c = DEFAULT_AIR_C;
        let mut road_c = None;
        let mut tires = TireStart::default();
        let mut auto_start = true;
        let mut pace = None;
        let mut centreline = false;
        let mut wet = None;
        let mut record = None;
        let mut headless = false;
        let mut speed = 1.0;
        let mut no_dash = false;
        let mut listen_at = None;
        let mut damage = false;
        let mut race = None;
        let mut qualify = None;
        let mut ai_level = None;
        let mut fuel = None;
        let mut pads = None;
        let mut fluid_age = None;
        let mut it = rest.iter();
        while let Some(a) = it.next() {
            let flag = a.as_str();
            match flag {
                "--triple" => display.triple = true,
                "--no-hud" => display.no_hud = true,
                "--no-shadows" => display.no_shadows = true,
                "--no-ao" => display.no_ao = true,
                "--no-auto-exposure" => display.no_auto_exposure = true,
                "--head-movement" => display.head_movement = true,
                "--sun" => {
                    let v = value(&mut it, flag, "ELEVATION,BEARING in degrees")?;
                    let (e, b) = v.split_once(',').ok_or(format!("--sun {v:?}: expected ELEVATION,BEARING, e.g. 20,270"))?;
                    let e = real(flag, e, "an elevation -10 .. 90 deg", |e| (-10.0..=90.0).contains(&e))?;
                    display.sun = Some((e, real(flag, b, "a bearing in degrees", |_| true)?));
                }
                "--date" => {
                    let v = value(&mut it, flag, "MM-DD or YYYY-MM-DD")?;
                    DateTime::parse(v, "12:00", DEFAULT_YEAR).map_err(|e| format!("--date: {e}"))?;
                    display.date = Some(v.to_string());
                }
                "--time" => {
                    let v = value(&mut it, flag, "HH:MM")?;
                    DateTime::parse("06-20", v, DEFAULT_YEAR).map_err(|e| format!("--time: {e}"))?;
                    display.time = Some(v.to_string());
                }
                "--skies" => {
                    let v = value(&mut it, flag, "a list, e.g. june,january, or all")?;
                    if let Some(n) = v.split(',').find(|n| v != "all" && !BENCH_SKIES.iter().any(|s| s.name == n.trim())) {
                        let names: Vec<&str> = BENCH_SKIES.iter().map(|s| s.name).collect();
                        return Err(format!("--skies: no sky {n:?} (it takes {} or all)", names.join(", ")));
                    }
                    display.skies = Some(v.to_string());
                }
                "--clouds" => display.clouds = Some(real(flag, value(&mut it, flag, "a cover 0..1")?, "a cover 0 .. 1", |c| (0.0..=1.0).contains(&c))?),
                "--visibility" => display.visibility = Some(real(flag, value(&mut it, flag, "km")?, "0.5 .. 500 km", |v| (0.5..=500.0).contains(&v))?),
                "--rain" => display.rain = Some(real(flag, value(&mut it, flag, "an intensity 0..1")?, "an intensity 0 .. 1", |r| (0.0..=1.0).contains(&r))?),
                "--no-sound" => display.sound.enabled = false,
                "--no-dash" => no_dash = true,
                "--volume" => {
                    display.sound.volume = real(flag, value(&mut it, flag, "a level 0..1")?, "a level 0 .. 1", |v| (0.0..=1.0).contains(&v))? as f32;
                    display.volume_set = true;
                }
                "--msaa" => display.msaa = Some(parsed(flag, value(&mut it, flag, "a sample count")?, "a sample count, e.g. 4")?),
                "--quality" => display.quality = Some(Quality::parse(value(&mut it, flag, "low, medium or high")?)?),
                "--field" => {
                    let n = parsed(flag, value(&mut it, flag, "a number of cars")?, "1 .. 60 cars")?;
                    if !(1..=60).contains(&n) {
                        return Err(format!("--field {n}: expected 1 .. 60 cars"));
                    }
                    display.field = Some(n);
                }
                "--follow" => display.follow = Some(parsed(flag, value(&mut it, flag, "a car number")?, "a car number 1 .. 60")?),
                "--camera" => {
                    let v = value(&mut it, flag, "cockpit, chase or tv")?;
                    if !["cockpit", "chase", "tv"].contains(&v) {
                        return Err(format!("--camera {v:?}: expected cockpit, chase or tv"));
                    }
                    display.camera = Some(v.to_string());
                }
                "--gpu-budget" => display.gpu_budget = Some(real(flag, value(&mut it, flag, "milliseconds")?, "a positive time in ms", |ms| ms > 0.0)?),
                "--shots" => display.shots = Some(PathBuf::from(value(&mut it, flag, "a directory")?)),
                "--test-scene" => display.test_scene = true,
                "--repeatable" => display.repeatable = true,
                "--count-pixels" => display.count_pixels = true,
                "--lap" => display.lap = true,
                "--test-library" => display.test_library = true,
                "--textures" => display.textures = Some(value(&mut it, flag, "a directory or none")?.to_string()),
                "--size" => {
                    let v = value(&mut it, flag, "WxH")?;
                    match v.split_once('x').and_then(|(w, h)| Some((w.parse::<u32>().ok()?, h.parse::<u32>().ok()?))) {
                        Some((w, h)) if w > 0 && h > 0 => display.size = Some((w, h)),
                        _ => return Err(format!("--size {v:?}: expected WxH, e.g. 1920x1080")),
                    }
                }
                "--car" => car_file = value(&mut it, flag, "a file")?.to_string(),
                "--track" => {
                    track = Some(value(&mut it, flag, "a track id or file")?.to_string());
                    proving_ground = false;
                }
                "--proving-ground" => proving_ground = true,
                "--stream-port" => stream_port = Some(parsed(flag, value(&mut it, flag, "a port")?, "a port 0 .. 65535")?),
                "--no-stream" => stream_port = None,
                "--ambient" => air_c = real(flag, value(&mut it, flag, "degC")?, "a temperature in degC", |_| true)?,
                "--track-temp" => road_c = Some(real(flag, value(&mut it, flag, "degC")?, "a temperature in degC", |_| true)?),
                "--warm-tires" => tires.warm = true,
                "--warm-brakes" => tires.warm_brakes = true,
                "--cold-engine" => tires.cold_engine = true,
                "--no-thermal-grip" => tires.thermal_grip = false,
                "--tire-model" => tires.model = value(&mut it, flag, "mf or brush")?.parse()?,
                "--wet" => wet = Some(real(flag, value(&mut it, flag, "a wetness 0..1")?, "0 (dry) .. 1 (fully wet)", |w| (0.0..=1.0).contains(&w))?),
                "--no-auto-start" => auto_start = false,
                "--pace" => pace = Some(real(flag, value(&mut it, flag, "a lateral g")?, "a positive lateral g", |g| g > 0.0)?),
                "--centreline" => centreline = true,
                "--gain" => gain = Some(real(flag, value(&mut it, flag, "a value")?, "a number", |_| true)?),
                "--record" => record = Some(PathBuf::from(value(&mut it, flag, "a file")?)),
                "--headless" => headless = true,
                "--speed" => speed = real(flag, value(&mut it, flag, "a factor")?, "a positive factor", |s| s > 0.0)?,
                "--damage" => damage = true,
                "--race" => {
                    let n = parsed(flag, value(&mut it, flag, "a number of laps")?, "1 .. 200 laps")?;
                    if !(1..=200).contains(&n) {
                        return Err(format!("--race {n}: expected 1 .. 200 laps"));
                    }
                    race = Some(n);
                }
                "--qualify" => qualify = Some(real(flag, value(&mut it, flag, "minutes")?, "minutes, 0.5 .. 60", |m| (0.5..=60.0).contains(&m))?),
                "--fuel" => {
                    fuel = Some(match value(&mut it, flag, "litres or full")? {
                        "full" => FuelArg::Full,
                        v => FuelArg::Litres(real(flag, v, "litres (0 or more) or full", |l| l >= 0.0)?),
                    });
                }
                "--pads" => {
                    pads = Some(match value(&mut it, flag, "new, carried or a thickness in mm")? {
                        "new" => PadsArg::New,
                        "carried" => PadsArg::Carried,
                        v => PadsArg::Millimetres(real(flag, v, "new, carried or a thickness in mm (0 or more)", |mm| mm >= 0.0)?),
                    });
                }
                "--fluid-age" => fluid_age = Some(real(flag, value(&mut it, flag, "months")?, "months, 0 .. 120", |m| (0.0..=120.0).contains(&m))?),
                "--ai-level" => ai_level = Some(real(flag, value(&mut it, flag, "a percentage")?, "a percentage 50 .. 110", |p| (50.0..=110.0).contains(&p))?),
                "--listen-at" => listen_at = Some(real(flag, value(&mut it, flag, "metres along the lap")?, "metres along the lap", |m| m >= 0.0)?),
                // A negative number is an argument (and then a bad one).
                other if !other.starts_with('-') || other.parse::<f64>().is_ok() => positional.push(other),
                other => return Err(format!("unknown option {other:?}")),
            }
        }
        tires.ambient = Ambient::from_celsius(air_c, road_c.unwrap_or(air_c + ROAD_ABOVE_AIR_C));

        let mut positional = positional.into_iter();
        let mut next = || positional.next();
        let mode = match command {
            None => Mode::Drive,
            Some("calibrate") => Mode::Calibrate { device: next().map(str::to_string) },
            Some("calibrate-buttons") => Mode::CalibrateButtons,
            Some("calibrate-shifter") => Mode::CalibrateShifter,
            Some("calibrate-menu") => Mode::CalibrateMenu,
            Some("preview") => Mode::Preview { seconds: next().map(|s| seconds("preview", s)).transpose()?.unwrap_or(10.0) },
            Some("bench") => Mode::Bench { seconds: next().map(|s| seconds("bench", s)).transpose()?.unwrap_or(20.0) },
            Some("lap") => match next().map(|s| parsed::<usize>("drive lap", s, "a whole number of LAPS, 1 or more")).transpose()? {
                Some(0) => return Err("drive lap 0: expected 1 or more LAPS".into()),
                laps => Mode::Lap { laps: laps.unwrap_or(2) },
            },
            Some("replay") => Mode::Replay { file: PathBuf::from(next().ok_or("drive replay needs a file, e.g. out/drive/session.replay")?) },
            Some("audio") => match next() {
                // A number is the robot's SECONDS; anything else a FILE.
                Some(s) if s.parse::<f64>().is_ok() => Mode::Audio { file: None, seconds: Some(seconds("audio", s)?) },
                Some(file) => Mode::Audio { file: Some(PathBuf::from(file)), seconds: next().map(|s| seconds("audio", s)).transpose()? },
                None => Mode::Audio { file: None, seconds: None },
            },
            Some("menu") => Mode::Menu,
            Some("menu-preview") => Mode::MenuPreview,
            Some(other) => return Err(format!("unknown command {other:?}")),
        };
        if let Some(extra) = next() {
            let after = command.map_or("the options".to_string(), |c| format!("`drive {c}`"));
            let hint = if COMMANDS.contains(&extra) || ["drive", "tracks", "textures"].contains(&extra) {
                " (one command at a time, and it comes first)"
            } else {
                ""
            };
            return Err(format!("unexpected argument {extra:?} after {after}{hint}"));
        }
        Ok(Cli::Run(
            mode,
            Box::new(Options {
                car_file,
                track,
                proving_ground,
                gain,
                display,
                stream_port,
                tires,
                auto_start,
                robot: Robot { centreline, pace, level: None },
                wet,
                record,
                headless,
                speed,
                no_dash,
                listen_at,
                damage,
                race,
                qualify,
                ai_level,
                fuel,
                pads,
                fluid_age,
            }),
        ))
    }

    pub fn run(args: Vec<String>) -> AnyResult<()> {
        // Everything is checked before anything runs: a slip on the
        // command line never falls through to driving.
        let (mode, o) = match parse(&args).map_err(|e| format!("{e}\n\n{USAGE}"))? {
            Cli::Help => {
                println!("{USAGE}");
                return Ok(());
            }
            // Lists the track library and returns: no devices, no FFB.
            Cli::Tracks => return list_tracks(Path::new("data")),
            // Texture sets: list, stand-ins, fetch (asks first). No devices.
            Cli::Textures(action) => return Ok(crate::textures::command(&action)?),
            // The dash's stand-in acs.exe (dash.rs): waits for drive to exit.
            Cli::DashBeacon => {
                dash::beacon();
                return Ok(());
            }
            Cli::Run(mode, options) => (mode, options),
        };
        let display = &o.display;
        // A race's start differs every time you drive; the headless and
        // preview runs keep one, so their measurements repeat.
        let seed = match mode {
            Mode::Drive | Mode::Menu => std::time::SystemTime::now().duration_since(std::time::UNIX_EPOCH).map_or(1, |d| d.as_nanos() as u64),
            _ => 1,
        };
        let race = o.race.map(|laps| RaceSetup::race(laps, seed));
        let qualifying = o.qualify.map(|m| RaceSetup::qualifying((m * 60.0).round() as u32));
        // One session (the race, else qualifying); `drive` and `lap` run
        // qualifying, then the race on the grid it set (`sessions`).
        let venue = || Venue::open(Path::new("data"), &o.car_file, (!o.proving_ground).then_some(o.track.as_deref()), o.tires, o.auto_start, o.wet).and_then(|v| Venue { damage: o.damage, race: race.or(qualifying), fuel_arg: o.fuel, ..v }.refuel()).and_then(|v| v.with_brakes(o.pads, o.fluid_age));
        let record_to = |default: &str| o.record.clone().unwrap_or_else(|| PathBuf::from(format!("out/drive/{default}")));
        // Who drives the field: `--ai-level` sets their pace (APE-34).
        let field_robots = |base: Robot| match o.ai_level {
            Some(level) => Robot { pace: None, level: Some(level / 100.0), ..base },
            None => base,
        };
        match mode {
            Mode::Calibrate { device } => calibrate(device.as_deref()),
            Mode::CalibrateButtons => calibrate_buttons(),
            Mode::CalibrateShifter => calibrate_shifter(&venue()?),
            Mode::Preview { seconds } => {
                let (_, checks) = preview(&Venue { robots: field_robots(o.robot), ..venue()? }, seconds, display, o.stream_port, &record_to("preview.replay"), o.robot)?;
                budget_verdict(&checks)
            }
            Mode::Bench { seconds } => bench(&Venue { robots: field_robots(o.robot), ..venue()? }, seconds, display, &record_to("bench.replay"), o.robot),
            Mode::Lap { laps } => {
                let venue = venue()?.with_field(display.field.unwrap_or(1), Focus::Pole, field_robots(o.robot));
                sessions(&venue, qualifying, race, |v, q| headless_laps(v, laps, o.robot, &record_to(if q { "qualifying.replay" } else { "lap.replay" })).map(|race| Ended { race, restart: false }))
            }
            Mode::Replay { file } => play(&file, o.headless, o.speed, display, o.stream_port),
            Mode::Audio { file, seconds } => {
                let out = o.record.clone().unwrap_or_else(|| PathBuf::from("out/audio/robot.wav"));
                match file {
                    Some(file) => render_replay_audio(&file, seconds, &out, display.sound.volume),
                    None => render_robot_audio(&venue()?.with_field(display.field.unwrap_or(1), Focus::Middle, field_robots(o.robot)), seconds.unwrap_or(70.0), o.robot, &out, display.sound.volume, o.listen_at),
                }
            }
            Mode::CalibrateMenu => calibrate_menu(),
            Mode::MenuPreview => menu_preview(display, o.track.as_deref()),
            Mode::Menu => match front_end(display, o.track.as_deref())? {
                // The front end's window is closed (and the wheel it read
                // buttons from let go) before driving opens its own.
                // The menu sets up the session (APE-41): its laps,
                // qualifying, robots and their level; the command line's
                // flags stand where the menu was left alone.
                Some(sel) => {
                    let race = sel.laps.map(|laps| RaceSetup::race(laps, seed)).or(race);
                    let qualifying = sel.qualifying.map(|m| RaceSetup::qualifying(m * 60)).or(qualifying);
                    let robots = Robot { level: Some(f64::from(sel.ai_level) / 100.0), ..Robot::default() };
                    // The menu's fuel (APE-220) over --fuel, as the rest.
                    let fuel_arg = sel.fuel.map(|pct| FuelArg::Share(f64::from(pct) / 100.0)).or(o.fuel);
                    let venue = Venue { damage: o.damage, race: race.or(qualifying), fuel_arg, ..Venue::open(Path::new("data"), &sel.car_file, Some(Some(&sel.track_id)), o.tires, o.auto_start, o.wet)? }.with_field(sel.opponents as usize + 1, Focus::Back, robots).refuel()?;
                    // The menu's pads and fluid (APE-238), as the fuel.
                    let pads = if sel.pads_carried { Some(PadsArg::Carried) } else { o.pads };
                    let fluid_age = if sel.fluid_months > 0 { Some(f64::from(sel.fluid_months)) } else { o.fluid_age };
                    let venue = venue.with_brakes(pads, fluid_age)?;
                    sessions(&venue, qualifying, race, |v, q| drive(v, &sel.car_file, o.gain, o.no_dash, display, o.stream_port, &record_to(if q { "qualifying.replay" } else { "session.replay" })))
                }
                None => Ok(()),
            },
            Mode::Drive => {
                let venue = venue()?.with_field(display.field.unwrap_or(1), Focus::Back, field_robots(Robot::default()));
                sessions(&venue, qualifying, race, |v, q| drive(v, &o.car_file, o.gain, o.no_dash, display, o.stream_port, &record_to(if q { "qualifying.replay" } else { "session.replay" })))
            }
        }
    }

    /// The sessions of a weekend in `venue`: qualifying (if any), then the
    /// race (if any; else, without qualifying, practice) on the grid
    /// qualifying set. `run(venue, qualifying?)` runs one and hands back
    /// how it ended.
    /// A session restarted (F5) runs again from the start: the race from
    /// the same grid (its lights held a different while).
    fn sessions(venue: &Venue, qualifying: Option<RaceSetup>, race: Option<RaceSetup>, mut run: impl FnMut(&Venue, bool) -> AnyResult<Ended>) -> AnyResult<()> {
        let mut venue = venue.clone();
        // Carried pads as the session before left them (APE-238): read
        // again once a session has run.
        let mut ran = false;
        let mut again = |venue: Venue| -> AnyResult<Venue> { if std::mem::replace(&mut ran, true) { venue.resolve_pads() } else { Ok(venue) } };
        if let Some(q) = qualifying {
            venue.race = Some(q);
            venue = venue.refuel()?;
            let ended = loop {
                venue = again(venue)?;
                let ended = run(&venue, true)?;
                if !ended.restart {
                    break ended;
                }
            };
            if race.is_none() {
                return Ok(());
            }
            if let Some(grid) = ended.race.map(|d| d.grid()) {
                println!("grid: {}", grid.iter().map(|n| format!("#{n}")).collect::<Vec<_>>().join(" "));
                venue = venue.with_grid(grid);
            }
        }
        venue.race = race;
        venue = venue.refuel()?;
        loop {
            venue = again(venue)?;
            if !run(&venue, false)?.restart {
                return Ok(());
            }
            if let Some(r) = &mut venue.race {
                r.seed = r.seed.wrapping_add(1);
            }
        }
    }

    /// The front end's settings for a run: the config's display (with the
    /// command line's over it) and where the wheel's buttons are read.
    fn front_end_settings(display: &DisplayArgs, track: Option<&str>, config: PathBuf) -> AnyResult<FrontEnd> {
        let cfg: Option<ControlsConfig> = fs::read_to_string(CONFIG_PATH).ok().and_then(|s| toml::from_str(&s).ok());
        let d = display.apply(cfg.as_ref().map(|c| c.display.clone()).unwrap_or_default());
        let triple = if d.triple_screen.enabled { Some(d.triple_screen.geometry()?) } else { None };
        Ok(FrontEnd {
            data: PathBuf::from("data"),
            size: display.size.unwrap_or(if triple.is_some() { BENCH_SIZE } else { (1600, 900) }),
            triple,
            span_all_monitors: d.triple_screen.span_all_monitors,
            options: d.render_options(),
            vertical_fov_deg: 38.0,
            track_id: track.map(str::to_string),
            config,
            shots: None,
            shot_prefix: String::new(),
            devices: None,
            check_config,
            test_library: false,
            textures: display.textures.clone(),
        })
    }

    /// A config's text loads as driving reads it (the front end checks a
    /// calibration against it before writing).
    fn check_config(text: &str) -> Result<(), String> {
        toml::from_str::<ControlsConfig>(text).map(|_| ()).map_err(|e| e.to_string())
    }

    /// Every game controller (wheel, pedals, shifter, button box), read
    /// shared: never force feedback. The front end's menus and
    /// calibrations read them (APE-200).
    struct InputDevices {
        /// Before `di`: the devices go first.
        open: Vec<(apex_platform::dinput::DeviceInfo, Device)>,
        di: DirectInput,
    }

    impl InputDevices {
        fn new() -> AnyResult<Self> {
            let mut d = Self { open: Vec::new(), di: DirectInput::new()? };
            frontend::Devices::rescan(&mut d);
            Ok(d)
        }
    }

    impl frontend::Devices for InputDevices {
        fn poll(&mut self) -> Vec<crate::menu::calibrate::DeviceSample> {
            // One that does not answer (unplugged) is left out until it does.
            self.open
                .iter_mut()
                .filter_map(|(info, dev)| {
                    dev.poll().ok().map(|s| crate::menu::calibrate::DeviceSample { name: info.product_name.clone(), axes: s.axes, buttons: s.button_mask(), pov: s.pov })
                })
                .collect()
        }

        fn rescan(&mut self) {
            let Ok(list) = self.di.devices() else { return };
            for info in list {
                if !self.open.iter().any(|(o, _)| o.instance == info.instance) {
                    match self.di.open(&info, Access::Shared) {
                        Ok(dev) => self.open.push((info, dev)),
                        Err(e) => println!("menu: {} not opened: {e}", info.product_name),
                    }
                }
            }
        }
    }

    /// `drive menu`: the front end, reading every game controller (shared,
    /// never force feedback): the wheel's buttons and hat drive the menus,
    /// and the controls screen calibrates them all.
    fn front_end(display: &DisplayArgs, track: Option<&str>) -> AnyResult<Option<crate::menu::Selection>> {
        let mut fe = front_end_settings(display, track, PathBuf::from(CONFIG_PATH))?;
        match InputDevices::new() {
            Ok(d) => {
                println!("menu: input devices: {:?}", d.open.iter().map(|(i, _)| &i.product_name).collect::<Vec<_>>());
                fe.devices = Some(Box::new(d));
            }
            Err(e) => println!("menu: no input devices ({e}); keyboard only"),
        }
        frontend::run(fe)
    }

    /// `drive menu-preview`: the front end with no devices at all. With
    /// `--shots DIR` it walks through every screen by itself and
    /// photographs each, then does it again on triple screens (5760 x 1080,
    /// the menus on the centre one; `--triple` for only that). The
    /// settings screen writes to a copy of the config,
    /// out/menu-preview/controls.toml, never the config itself.
    fn menu_preview(display: &DisplayArgs, track: Option<&str>) -> AnyResult<()> {
        let copy = PathBuf::from("out/menu-preview/controls.toml");
        let fresh_copy = || -> AnyResult<()> {
            fs::create_dir_all("out/menu-preview")?;
            match fs::read_to_string(CONFIG_PATH) {
                Ok(text) => fs::write(&copy, text)?,
                Err(_) => {
                    let _ = fs::remove_file(&copy);
                }
            }
            Ok(())
        };
        let runs: Vec<(bool, &str)> = match (&display.shots, display.triple) {
            (Some(_), false) => vec![(false, ""), (true, "triple_")],
            (_, triple) => vec![(triple, "")],
        };
        for (triple, prefix) in runs {
            fresh_copy()?;
            let mut args = display.clone();
            args.triple = triple;
            // The extra triple-screen walk is always three 1920 x 1080
            // screens (`--size` is for the single one).
            if triple && (display.size.is_none() || !display.triple) {
                args.size = Some(BENCH_SIZE);
            }
            let mut fe = front_end_settings(&args, track, copy.clone())?;
            // A rig without a triple-screen config still gets the default
            // geometry.
            if triple && fe.triple.is_none() {
                fe.triple = Some(TripleScreenConfig::default().geometry()?);
            }
            // The single-screen walk is single even if the rig's config
            // turns triple screens on.
            if !triple && display.shots.is_some() && !display.triple {
                fe.triple = None;
                fe.size = display.size.unwrap_or((1600, 900));
            }
            fe.shots = display.shots.clone();
            fe.shot_prefix = prefix.to_string();
            fe.test_library = display.test_library;
            match frontend::run(fe)? {
                Some(sel) => println!("menu-preview: Drive would start {} with {}, {}", sel.track_id, sel.car_file, sel.session()),
                None => println!("menu-preview: closed"),
            }
        }
        println!("menu-preview: settings went to {} (config/controls.toml untouched)", copy.display());
        Ok(())
    }

    /// Detect the wheel buttons that drive the front end's menus.
    fn calibrate_menu() -> AnyResult<()> {
        let text = fs::read_to_string(CONFIG_PATH).map_err(|_| format!("no {CONFIG_PATH} yet: run `drive calibrate` first"))?;
        let mut cfg: ControlsConfig = toml::from_str(&text).map_err(|e| format!("{CONFIG_PATH}: {e}"))?;
        let di = DirectInput::new()?;
        let info = di
            .devices()?
            .into_iter()
            .find(|d| d.product_name.contains(&cfg.wheel_device))
            .ok_or_else(|| format!("wheel {:?} not found", cfg.wheel_device))?;
        // Shared: buttons only, no force feedback.
        let mut dev = di.open(&info, Access::Shared)?;
        println!("Wheel buttons for the menus on {}. A hat (D-pad) is used by itself; skip what it covers.\n", info.product_name);
        wait_enter("Let go of all wheel buttons and paddles, then press Enter.")?;
        let rest = dev.poll()?.button_mask();
        let mut detect = |what: &str| -> AnyResult<Option<u32>> {
            println!("Press the button for {what} now (10 s; wait to skip).");
            let deadline = Instant::now() + Duration::from_secs(10);
            while Instant::now() < deadline {
                let new = dev.poll()?.button_mask() & !rest;
                if new != 0 {
                    let b = new.trailing_zeros();
                    println!("  -> {what}: button {b}");
                    while dev.poll()?.button_mask() & !rest != 0 {
                        thread::sleep(Duration::from_millis(10));
                    }
                    return Ok(Some(b));
                }
                thread::sleep(Duration::from_millis(10));
            }
            println!("  -> {what}: skipped");
            Ok(None)
        };
        let buttons = MenuButtons {
            up: detect("UP")?,
            down: detect("DOWN")?,
            left: detect("LEFT (the downshift paddle if skipped)")?,
            right: detect("RIGHT (the upshift paddle if skipped)")?,
            select: detect("SELECT")?,
            back: detect("BACK")?,
            page_up: detect("PAGE UP in long lists (optional)")?,
            page_down: detect("PAGE DOWN in long lists (optional)")?,
        };
        cfg.menu_buttons = Some(buttons);
        save_config(&cfg)?;
        println!("\nSaved {CONFIG_PATH}.");
        Ok(())
    }

    /// Which robot drives `drive preview` / `drive lap`.
    #[derive(Debug, Clone, Copy, Default, PartialEq)]
    struct Robot {
        /// The old centreline robot instead of the racing line.
        centreline: bool,
        /// Planned lateral (and racing-line braking) acceleration [g].
        pace: Option<f64>,
        /// Without a `pace`: a share of the car's reference pace
        /// (`--ai-level`, the menu's AI level; 1 when absent).
        level: Option<f64>,
    }

    impl Robot {
        /// The racing-line pace in the car of `def` [g].
        fn pace_for(self, def: &CarDefinition) -> f64 {
            self.pace.unwrap_or_else(|| Autopilot::reference_pace(def) * self.level.unwrap_or(1.0))
        }

        fn pilot(self, venue: &Venue) -> Autopilot {
            match (&venue.track, self.centreline) {
                (Some(track), false) => Autopilot::racing(track, &venue.def, self.pace_for(&venue.def)),
                _ => {
                    let mut pilot = Autopilot::new();
                    if let Some(g) = self.pace {
                        pilot.corner_accel = g * GRAVITY;
                        pilot.max_speed = 60.0;
                    }
                    pilot
                }
            }
        }
    }

    /// The car and where it drives.
    #[derive(Debug, Clone)]
    struct Venue {
        def: CarDefinition,
        track: Option<Arc<Track>>,
        tires: TireStart,
        /// A stalled engine cranks by itself once the clutch is free.
        auto_start: bool,
        /// Where the car and track came from (relative to data/) and the
        /// `--wet` override: what a replay needs to rebuild the venue.
        car_file: String,
        track_file: Option<String>,
        /// The track's library id (None: the proving ground, or a file the
        /// library does not list).
        track_id: Option<String>,
        wet: Option<f64>,
        /// Cars on the track, this one included (`--field`; 1 alone).
        field: usize,
        /// This car's grid slot when it shares the grid (`Track::grid_slot`);
        /// None: the track's start position.
        grid_slot: Option<usize>,
        /// Who drives the other cars.
        robots: Robot,
        /// Hits bend the cars (`--damage`, APE-31).
        damage: bool,
        /// A race (`--race`, APE-37), or qualifying (`--qualify`, APE-39).
        race: Option<RaceSetup>,
        /// The grid qualifying set: the car number in each slot (None: car
        /// k + 1 in slot k).
        grid: Option<Vec<u32>>,
        /// The track's barriers as walls (APE-29), built on first use.
        walls: Arc<std::sync::OnceLock<Option<Arc<apex_vehicle::contact::WallMap>>>>,
        /// `--fuel` (APE-189); None: what the session needs.
        fuel_arg: Option<FuelArg>,
        /// Every car's fuel at the start [kg] ([`Self::refuel`]); None:
        /// none carried, the car as its `[mass]` weighs it.
        fuel: Option<f64>,
        /// The reference robot's fuel per lap [kg] and predicted lap [s]
        /// here, planned on first use (None off a track or without a tank).
        fuel_plan: Arc<std::sync::OnceLock<Option<(f64, f64)>>>,
        /// `--pads` (APE-238); resolved into [`Self::pads`] before each
        /// session ([`Self::resolve_pads`]).
        pads_arg: Option<PadsArg>,
        /// The driver's pads at the start [m]; None: new. The robots
        /// always start on new pads.
        pads: Option<[f64; 4]>,
        /// What the driver's brake pedal measures (the config's
        /// `brake_long_pedal`); the robots' is force.
        brake_pedal: PedalSensor,
        /// The driver's aids switched on (the config's `abs`,
        /// `traction_control` and `stability_control`, APE-264); the robots
        /// drive with every aid their car has.
        aids: DriverAids,
        /// Water in every car's brake fluid [%] (`--fluid-age`), set into
        /// `def`; None: the car file's.
        fluid_water: Option<f64>,
    }

    /// Weather and the tires' (and brakes') state at the start of a
    /// session.
    #[derive(Debug, Clone, Copy)]
    struct TireStart {
        ambient: Ambient,
        /// Start the tires at the optimum (as after an out-lap) instead of
        /// at ambient.
        warm: bool,
        /// Start the brakes in their pads' window (as after an out-lap)
        /// instead of at ambient (APE-222; `--warm-tires` warmed both before).
        warm_brakes: bool,
        /// The driver's engine starts off, its oil and coolant at the
        /// air's temperature (APE-259; `--cold-engine`), instead of warm
        /// and idling. The robots' engines start warm.
        cold_engine: bool,
        /// Temperature and pressure change the grip.
        thermal_grip: bool,
        /// Force model (`--tire-model`).
        model: TireModel,
    }

    impl Default for TireStart {
        fn default() -> Self {
            Self { ambient: Ambient::default(), warm: false, warm_brakes: false, cold_engine: false, thermal_grip: true, model: TireModel::MagicFormula }
        }
    }

    impl Venue {
        /// The car `car_file` on the track `track` names (Some(None): the
        /// library's default track; None: the proving ground), both
        /// relative to `data`, as the command line asks for them.
        fn open(data: &Path, car_file: &str, track: Option<Option<&str>>, tires: TireStart, auto_start: bool, wet: Option<f64>) -> AnyResult<Self> {
            let def = CarDefinition::load(data, car_file)?;
            Car::new(def.clone()).set_tire_model(tires.model).map_err(|e| format!("--tire-model {}: {e} ({car_file})", tires.model))?;
            let (selection, mut track) = match track {
                None => (None, None),
                Some(arg) => {
                    let (sel, track) = Track::open(data, arg)?;
                    (Some(sel), Some(track))
                }
            };
            if let (Some(t), Some(w)) = (track.as_mut(), wet) {
                t.set_wetness(w);
            }
            let track = track.map(Arc::new);
            let (track_file, track_id) = selection.map_or((None, None), |s| (Some(s.file), s.id));
            Ok(Self { def, track, tires, auto_start, car_file: car_file.to_string(), track_file, track_id, wet, field: 1, grid_slot: None, robots: Robot::default(), damage: false, race: None, grid: None, walls: Arc::default(), fuel_arg: None, fuel: None, fuel_plan: Arc::default(), pads_arg: None, pads: None, brake_pedal: PedalSensor::Force, aids: DriverAids::default(), fluid_water: None })
        }

        /// The reference robot's fuel per lap [kg] and its predicted lap
        /// [s] on this track (`Plan::fuel_per_lap`), planned once; None
        /// off a track or for a car without a tank.
        fn fuel_estimate(&self) -> Option<(f64, f64)> {
            *self.fuel_plan.get_or_init(|| {
                let plan = Plan::reference(self.track.as_ref()?, &self.def);
                Some((plan.fuel_per_lap(&self.def)?, plan.predicted_lap()))
            })
        }

        /// Every car's fuel for this session (APE-189): `--fuel` (litres,
        /// or a full tank); else a race's laps and the cool-down lap, or
        /// qualifying's minutes (laps at the robot's predicted pace) and
        /// two laps more (out of the grid, and the lap the flag catches),
        /// each 5 % over the reference robot's estimate, up to a full
        /// tank; practice: none (the car as `[mass]` weighs it).
        fn refuel(mut self) -> AnyResult<Self> {
            let tank = self.def.params.fuel;
            self.fuel = match (self.fuel_arg, tank) {
                (None, None) => None,
                (Some(_), None) => return Err(format!("--fuel: {} has no [fuel] tank", self.car_file).into()),
                (Some(FuelArg::Full), Some(t)) => Some(t.capacity()),
                (Some(FuelArg::Share(x)), Some(t)) => Some(x.clamp(0.0, 1.0) * t.capacity()),
                (Some(FuelArg::Litres(l)), Some(t)) if l <= t.capacity_l => Some(l * t.density_kg_per_l),
                (Some(FuelArg::Litres(l)), Some(t)) => return Err(format!("--fuel {l}: the tank of {} holds {} l", self.car_file, t.capacity_l).into()),
                (None, Some(t)) => match (self.race, self.fuel_estimate()) {
                    (Some(r), Some((per_lap, lap))) => {
                        let laps = if r.is_qualifying() { f64::from(r.qualifying) / lap + 2.0 } else { f64::from(r.laps) + 1.0 };
                        let need = 1.05 * laps * per_lap;
                        if need > t.capacity() {
                            eprintln!(
                                "warning: the session needs {:.1} l of fuel, the tank holds {} l: it starts full and may run dry (no pit stops yet, APE-248)",
                                need / t.density_kg_per_l,
                                t.capacity_l
                            );
                        }
                        Some(need.min(t.capacity()))
                    }
                    _ => None,
                },
            };
            Ok(self)
        }

        /// The brakes as set up (APE-238): every car's fluid `fluid_age`
        /// months old, and the driver's pads.
        fn with_brakes(self, pads: Option<PadsArg>, fluid_age: Option<f64>) -> AnyResult<Self> {
            let water = fluid_age.map(apex_vehicle::brakes::FluidParams::water_after_months);
            Self { pads_arg: pads, ..self.with_fluid_water(water) }.resolve_pads()
        }

        /// Every car's brake fluid with `water` [%] in it (None: the car
        /// file's).
        fn with_fluid_water(mut self, water: Option<f64>) -> Self {
            let Some(w) = water else { return self };
            match &mut self.def.params.brakes.fluid {
                Some(f) => {
                    f.water_percent = w;
                    self.fluid_water = Some(w);
                }
                None => eprintln!("warning: {} models no brake fluid ([brakes.fluid]): its age changes nothing", self.car_file),
            }
            self
        }

        /// The driver's pads for the next session from `--pads`: the
        /// carried ones read again (a session before may have worn them).
        fn resolve_pads(mut self) -> AnyResult<Self> {
            let b = &self.def.params.brakes;
            let new = b.front.as_ref().and_then(|f| f.pad.thickness()).zip(b.rear.as_ref().and_then(|r| r.pad.thickness()));
            self.pads = match (self.pads_arg, new) {
                (None | Some(PadsArg::New), _) => None,
                (Some(_), None) => {
                    eprintln!("warning: {} models no pad wear: --pads changes nothing", self.car_file);
                    None
                }
                (Some(PadsArg::Millimetres(mm)), Some((f, r))) => {
                    if mm * 1e-3 > f.max(r) + 1e-9 {
                        return Err(format!("--pads {mm}: new pads on {} are {:.1} mm front, {:.1} mm rear", self.car_file, f * 1e3, r * 1e3).into());
                    }
                    Some([f, f, r, r].map(|new| (mm * 1e-3).min(new)))
                }
                (Some(PadsArg::Carried), Some((f, r))) => match pads::load(Path::new(pads::PADS_PATH), &self.car_file)? {
                    Some(p) => Some(std::array::from_fn(|i| p[i].min(if i < RL { f } else { r }))),
                    None => {
                        println!("pads:   none kept for {} in {}: new pads", self.car_file, pads::PADS_PATH);
                        None
                    }
                },
            };
            Ok(self)
        }

        /// The brakes at the start, for the console.
        fn brakes_text(&self) -> String {
            let pads = match self.pads {
                Some(p) => format!("pads {:.2} / {:.2} / {:.2} / {:.2} mm", p[FL] * 1e3, p[FR] * 1e3, p[RL] * 1e3, p[RR] * 1e3),
                None => "new pads".into(),
            };
            let fluid = match (self.def.params.brakes.fluid, self.fluid_water) {
                (Some(f), Some(w)) => format!("; fluid {w:.1} % water, boils at {:.0} degC", f.boiling_point() - ZERO_CELSIUS),
                (Some(f), None) => format!("; fluid boils at {:.0} degC", f.boiling_point() - ZERO_CELSIUS),
                (None, _) => String::new(),
            };
            let pedal = match self.brake_pedal {
                PedalSensor::Force => String::new(),
                PedalSensor::Travel { reserve } => format!("; brake pedal read as travel, its stop {:.0} % past full", reserve * 100.0),
            };
            // The driver aids the car has (APE-264), and whether each is on.
            let p = &self.def.params;
            let fitted = [("ABS", p.brakes.abs.is_some(), self.aids.abs), ("TC", p.traction_control.is_some(), self.aids.tc), ("ESC", p.stability_control.is_some(), self.aids.esc)];
            let aids: Vec<String> = fitted.iter().filter(|a| a.1).map(|(name, _, on)| format!("{name} {}", if *on { "on" } else { "off" })).collect();
            let aids = if aids.is_empty() { String::new() } else { format!("; aids {}", aids.join(", ")) };
            format!("{pads}{fluid}{pedal}{aids}")
        }

        /// The fuel at the start, for the console.
        fn fuel_text(&self) -> String {
            match (self.fuel, self.def.params.fuel) {
                (Some(kg), Some(t)) => {
                    let per_lap = self.fuel_estimate().map_or(String::new(), |(f, _)| format!("; the robot's estimate {:.2} l a lap", f / t.density_kg_per_l));
                    format!("{:.1} l ({kg:.1} kg) of {} l, burned{per_lap}", kg / t.density_kg_per_l, t.capacity_l)
                }
                (_, Some(t)) => format!("none carried: the car as weighed (tank of {} l empty, --fuel L to carry some)", t.capacity_l),
                (_, None) => "none: the car file has no tank".into(),
            }
        }

        /// `n` cars on the grid, this one in `focus`'s slot, the others
        /// driven by `robots` (APE-24). One car, or the proving ground:
        /// this car alone, at the start.
        fn with_field(mut self, n: usize, focus: Focus, robots: Robot) -> Self {
            if self.track.is_some() && n > 1 {
                self.field = n;
                self.grid_slot = Some(focus.slot(n));
                self.robots = robots;
            }
            self
        }

        /// The track's barriers as walls (None on the proving ground, or if
        /// its scenery would not build), built once.
        fn walls(&self) -> Option<Arc<apex_vehicle::contact::WallMap>> {
            self.walls
                .get_or_init(|| {
                    let (track, file) = (self.track.as_ref()?, self.track_file.as_deref()?);
                    match crate::walls::of_track(Path::new("data"), file, track) {
                        Ok(w) => Some(Arc::new(w)),
                        Err(e) => {
                            eprintln!("warning: no barriers to hit ({e})");
                            None
                        }
                    }
                })
                .clone()
        }

        /// This car's race number: its grid slot's (1 alone), or the one
        /// qualifying put in its slot.
        fn number(&self) -> u32 {
            match (&self.grid, self.grid_slot) {
                (Some(g), Some(k)) => g.get(k).copied().unwrap_or(k as u32 + 1),
                (_, k) => k.map_or(1, |k| k as u32 + 1),
            }
        }

        /// The cars in the order of `grid` (car numbers, pole first): this
        /// car to the slot of its number.
        fn with_grid(mut self, grid: Vec<u32>) -> Self {
            let me = self.number();
            if let Some(slot) = grid.iter().position(|&n| n == me) {
                self.grid_slot = Some(slot);
                self.grid = Some(grid);
            }
            self
        }

        /// The robots round this car (empty with one car).
        fn new_field(&self, pilot: &Autopilot) -> Field {
            match (&self.track, self.grid_slot) {
                // Each robot its own driver, round the field's pace.
                (Some(track), Some(slot)) => Field::new(track, self.field, slot, || self.robot_car(), pilot).numbered(self.grid.as_deref()).with_drivers(pilot, &self.def, self.robots.pace_for(&self.def)),
                _ => Field::default(),
            }
            .racing(self.race, self.number())
        }

        /// The driver's fresh car: [`Self::driver_car`], its engine off and
        /// at the air's temperature with `--cold-engine` (APE-259).
        fn new_car(&self) -> Car {
            let mut car = self.driver_car();
            if self.tires.cold_engine {
                car.set_engine_temperature(self.tires.ambient.air);
                car.stop_engine();
            }
            car
        }

        /// [`Self::robot_car`] with the pads the driver starts on and
        /// their brake pedal (APE-238).
        fn driver_car(&self) -> Car {
            let mut car = self.robot_car();
            car.set_pad_thickness(self.pads);
            car.set_brake_pedal(self.brake_pedal);
            car.set_aids(self.aids);
            car
        }

        /// A fresh car on the grid (or at the proving ground's origin),
        /// tires and brakes at ambient (or warm, `--warm-tires`, `--warm-brakes`),
        /// new pads.
        fn robot_car(&self) -> Car {
            let mut car = Car::new(self.def.clone());
            if let Some(track) = &self.track {
                car.set_surface(track.clone());
                let (x, y, yaw) = self.grid_slot.map_or_else(|| track.start_position(), |k| track.grid_slot(k));
                car.place(x, y, yaw);
            }
            car.set_ambient(self.tires.ambient);
            car.set_thermal_grip(self.tires.thermal_grip);
            car.set_tire_model(self.tires.model).expect("checked when the venue opened");
            car.set_auto_start(self.auto_start);
            car.set_damage(self.damage);
            car.set_fuel(self.fuel).expect("refuel checked the tank");
            if !self.tires.warm {
                car.set_tire_temperatures(self.tires.ambient.air);
            }
            if !self.tires.warm_brakes {
                car.set_brake_temperatures(self.tires.ambient.air);
            }
            car
        }

        /// Back to the grid, the engine idling; the tires, brakes and engine
        /// keep their temperatures, the pads and the plank their wear.
        fn reset_car(&self, old: &Car) -> Car {
            let mut car = self.driver_car();
            car.set_engine_temperature(old.engine_temperature());
            car.set_tire_states(old.tire_temperatures());
            car.set_brake_states(old.brake_temperatures());
            car.set_pad_thickness(old.pad_thickness());
            car.set_plank_wear(old.plank_wear());
            car
        }

        /// Where a car that left the track goes back on it (APE-31): the
        /// centreline where it is, facing along the lap, moved back 10 m
        /// at a time (up to 150 m) while another car of `traffic` is
        /// within 12 m of the spot. None off a track.
        fn recovery_pose(&self, car: &Car, traffic: &[crate::autopilot::Traffic]) -> Option<(f64, f64, f64)> {
            let track = self.track.as_ref()?;
            let len = track.length();
            let here = track.locate(car.position, None).s;
            let clear = |s: f64| traffic.iter().skip(1).all(|t| ((t.s - s + 0.5 * len).rem_euclid(len) - 0.5 * len).abs() > 12.0 || t.offset.abs() > 6.0);
            let s = (0..=15).map(|k| (here - 10.0 * f64::from(k)).rem_euclid(len)).find(|&s| clear(s)).unwrap_or(here);
            let st = track.stations()[track.station_index(s)];
            Some((st.centre.x, st.centre.y, st.tangent.y.atan2(st.tangent.x)))
        }

        /// A replay header for a session in this venue, driven by `source`.
        fn replay_header(&self, source: &str) -> replay::Header {
            replay::Header {
                dt: 1.0 / f64::from(PHYSICS_HZ),
                car: self.car_file.clone(),
                track: self.track_file.clone(),
                track_id: self.track_id.clone(),
                track_digest: self.track.as_ref().map(|t| t.data_digest()),
                wetness: self.wet,
                air: self.tires.ambient.air,
                road: self.tires.ambient.road,
                warm_tires: self.tires.warm,
                warm_brakes: self.tires.warm_brakes,
                cold_engine: self.tires.cold_engine,
                thermal_grip: self.tires.thermal_grip,
                auto_start: self.auto_start,
                damage: self.damage,
                brush_tires: self.tires.model == TireModel::Brush,
                source: source.into(),
                start_digest: self.new_car().state_digest(),
                grid_slot: self.grid_slot.map(|k| k as u32),
                field: self.field as u32,
                robots_centreline: self.robots.centreline,
                // A level is stored as the pace it gave in this car.
                robots_pace: self.robots.pace.or(self.robots.level.map(|_| self.robots.pace_for(&self.def))),
                race: self.race,
                grid: self.grid.clone(),
                fuel: self.fuel,
                pads: self.pads,
                fluid_water: self.fluid_water,
                brake_pedal: self.brake_pedal,
                aids: self.aids,
            }
        }

        /// The venue a replay was recorded in, its files read from `data`.
        fn from_replay(h: &replay::Header, data: &Path) -> AnyResult<Self> {
            let def = CarDefinition::load(data, &h.car)?;
            if h.fuel.is_some() && def.params.fuel.is_none() {
                return Err(format!("the recording carried fuel, but {} has no [fuel] tank now", h.car).into());
            }
            if h.fluid_water.is_some() && def.params.brakes.fluid.is_none() {
                return Err(format!("the recording set the brake fluid's water, but {} has no [brakes.fluid] now", h.car).into());
            }
            let mut track = h.track.as_deref().map(|f| Track::load(data, f)).transpose()?;
            if let (Some(t), Some(w)) = (track.as_mut(), h.wetness) {
                t.set_wetness(w);
            }
            Ok(Self {
                def,
                track: track.map(Arc::new),
                tires: TireStart { ambient: Ambient { air: h.air, road: h.road }, warm: h.warm_tires, warm_brakes: h.warm_brakes, cold_engine: h.cold_engine, thermal_grip: h.thermal_grip, model: if h.brush_tires { TireModel::Brush } else { TireModel::MagicFormula } },
                auto_start: h.auto_start,
                car_file: h.car.clone(),
                track_file: h.track.clone(),
                track_id: h.track_id.clone(),
                wet: h.wetness,
                // The other cars drive again, from their setup.
                field: h.field as usize,
                grid_slot: h.grid_slot.map(|k| k as usize),
                robots: Robot { centreline: h.robots_centreline, pace: h.robots_pace, level: None },
                damage: h.damage,
                race: h.race,
                grid: h.grid.clone(),
                walls: Arc::default(),
                fuel_arg: None,
                fuel: h.fuel,
                fuel_plan: Arc::default(),
                pads_arg: None,
                pads: h.pads,
                brake_pedal: h.brake_pedal,
                aids: h.aids,
                fluid_water: None,
            }
            .with_fluid_water(h.fluid_water))
        }
    }

    /// Finish a recording (with the other cars' digest, if any) and say
    /// where it went.
    fn save_replay(mut tape: TapeWriter, car: &Car, field: Option<u64>, path: &Path) {
        if let Some(d) = field {
            tape.field_end(d);
        }
        let steps = tape.steps();
        match tape.save(car, path) {
            Ok(bytes) => println!(
                "replay: {} ({steps} steps, {:.2} MB, {:.1} bytes per step; `drive replay {}`)",
                path.display(),
                bytes as f64 / 1e6,
                bytes as f64 / steps.max(1) as f64,
                path.display()
            ),
            Err(e) => eprintln!("warning: replay not saved to {}: {e}", path.display()),
        }
    }

    /// `drive tracks`: the track library, one track per line. Reads
    /// data/tracks/library.toml only: no devices, no force feedback.
    fn list_tracks(data: &Path) -> AnyResult<()> {
        let lib = TrackLibrary::load(data)?;
        println!("{} tracks in data/{} (--track ID; the first is the default):\n", lib.tracks.len(), TrackLibrary::FILE);
        for t in &lib.tracks {
            println!("  {:<20} {} ({}), {:.2} km, {}", t.id, t.name, t.layout, t.length_m / 1e3, t.country);
            println!("  {:<20} credits: {}", "", t.credits);
            println!("  {:<20} licence: {}", "", t.licence);
        }
        Ok(())
    }

    /// Why the track loaded for a replay is not the recorded one (a changed
    /// track file or heightmap: the data digests differ), or None. Replays
    /// from before the digest was recorded are not checked.
    fn track_mismatch(h: &replay::Header, venue: &Venue) -> Option<String> {
        let track = venue.track.as_ref()?;
        match h.track_digest {
            Some(d) if d != track.data_digest() => Some(format!(
                "track data changed since the recording (digest {d:016x}, now {:016x}): it will not replay exactly",
                track.data_digest()
            )),
            _ => None,
        }
    }

    // ---------------------------------------------------------------- calibrate

    fn wait_enter(prompt: &str) -> AnyResult<()> {
        print!("{prompt} ");
        std::io::stdout().flush()?;
        let mut s = String::new();
        std::io::stdin().read_line(&mut s)?;
        Ok(())
    }

    /// Average axis values over half a second.
    fn sample(dev: &mut Device) -> AnyResult<[f64; 8]> {
        let mut sum = [0.0; 8];
        const N: usize = 50;
        for _ in 0..N {
            let s = dev.poll()?;
            for (acc, v) in sum.iter_mut().zip(s.axes) {
                *acc += v;
            }
            std::thread::sleep(Duration::from_millis(10));
        }
        Ok(sum.map(|v| v / N as f64))
    }

    /// The axis (not in `exclude`) that moved most between `rest` and `now`.
    fn moved_axis(rest: &[f64; 8], now: &[f64; 8], exclude: &[usize]) -> Option<(usize, f64)> {
        (0..8)
            .filter(|i| !exclude.contains(i))
            .map(|i| (i, now[i] - rest[i]))
            .max_by(|a, b| a.1.abs().total_cmp(&b.1.abs()))
            .filter(|(_, d)| d.abs() > 0.3)
    }

    /// `drive calibrate [DEVICE]`: DEVICE is part of the pedals' name.
    fn calibrate(device: Option<&str>) -> AnyResult<()> {
        let di = DirectInput::new()?;
        let devices = di.devices()?;
        let wanted = device.map_or_else(|| "pedal".into(), str::to_lowercase);
        let info = devices
            .iter()
            .find(|d| d.product_name.to_lowercase().contains(&wanted))
            .ok_or_else(|| {
                let names: Vec<_> = devices.iter().map(|d| d.product_name.clone()).collect();
                format!("no device matching {wanted:?}; found {names:?}. Pass part of the name: drive calibrate NAME")
            })?;
        let mut dev = di.open(info, Access::Shared)?;
        println!("Calibrating {}.\n", info.product_name);

        wait_enter("1/4  Take your feet off all pedals, then press Enter.")?;
        let rest = sample(&mut dev)?;

        let mut detect = |name: &str, exclude: &[usize], optional: bool| -> AnyResult<Option<PedalAxis>> {
            let hint = if name == "BRAKE" { " (as hard as you would at the limit)" } else { "" };
            let skip = if optional { ", or just press Enter to skip" } else { "" };
            wait_enter(&format!("     Press and hold the {name} fully{hint}, then press Enter{skip}."))?;
            let now = sample(&mut dev)?;
            match moved_axis(&rest, &now, exclude) {
                Some((axis, _)) => {
                    println!("     -> {name}: axis {axis}, released {:.3}, pressed {:.3}", rest[axis], now[axis]);
                    wait_enter("     Release it, then press Enter.")?;
                    Ok(Some(PedalAxis { axis, released: rest[axis], pressed: now[axis] }))
                }
                None if optional => {
                    println!("     -> no {name}");
                    Ok(None)
                }
                None => Err(format!("no axis moved for {name}; try again").into()),
            }
        };
        print!("2/4");
        let throttle = detect("THROTTLE", &[], false)?.expect("required");
        print!("3/4");
        let brake = detect("BRAKE", &[throttle.axis], false)?.expect("required");
        print!("4/4");
        let clutch = detect("CLUTCH", &[throttle.axis, brake.axis], true)?;

        // Keep wheel/FFB settings from an existing config if there is one.
        let previous: Option<ControlsConfig> =
            fs::read_to_string(CONFIG_PATH).ok().and_then(|s| toml::from_str(&s).ok());
        let cfg = ControlsConfig {
            pedal_device: info.product_name.clone(),
            throttle,
            brake,
            clutch,
            ..previous.unwrap_or(ControlsConfig {
                wheel_device: "SIMAGIC".into(),
                pedal_device: String::new(),
                wheel_rotation_deg: 900.0,
                base_max_torque_nm: 12.0,
                ffb_gain: 0.5,
                ffb_max_output: 0.8,
                ffb_damping: None,
                vertical_fov_deg: default_fov(),
                brake_long_pedal: false,
                brake_pedal_reserve: default_pedal_reserve(),
                abs: true,
                traction_control: true,
                stability_control: true,
                throttle: PedalAxis { axis: 0, released: 0.0, pressed: 0.0 },
                brake: PedalAxis { axis: 0, released: 0.0, pressed: 0.0 },
                clutch: None,
                buttons: ButtonMap::default(),
                shifter: None,
                display: DisplayConfig::default(),
                dash: DashConfig::default(),
                audio: AudioConfig::default(),
                menu_buttons: None,
            })
        };
        save_config(&cfg)?;
        println!("\nSaved {CONFIG_PATH}. Check wheel_rotation_deg ({}) and base_max_torque_nm ({}) in it.", cfg.wheel_rotation_deg, cfg.base_max_torque_nm);
        Ok(())
    }

    /// Detect shift paddles, a reset button and (optional) starter and
    /// pause buttons on the wheel: press each when asked (15 s each, or wait it out to
    /// skip), [`BUTTON_PROMPTS`].
    fn calibrate_buttons() -> AnyResult<()> {
        let text = fs::read_to_string(CONFIG_PATH)
            .map_err(|_| format!("no {CONFIG_PATH} yet: run `drive calibrate` first"))?;
        let mut cfg: ControlsConfig = toml::from_str(&text).map_err(|e| format!("{CONFIG_PATH}: {e}"))?;
        let di = DirectInput::new()?;
        let info = di
            .devices()?
            .into_iter()
            .find(|d| d.product_name.contains(&cfg.wheel_device))
            .ok_or_else(|| format!("wheel {:?} not found", cfg.wheel_device))?;
        let mut dev = di.open(&info, Access::Shared)?;
        println!("Calibrating buttons on {}.\n", info.product_name);
        wait_enter("Let go of all wheel buttons and paddles, then press Enter.")?;
        let rest = dev.poll()?.button_mask();

        let mut detect = |what: &str| -> AnyResult<Option<u32>> {
            println!("Press the {what} now (15 s; wait to skip).");
            let deadline = Instant::now() + Duration::from_secs(15);
            while Instant::now() < deadline {
                let new = dev.poll()?.button_mask() & !rest;
                if new != 0 {
                    let b = new.trailing_zeros();
                    println!("  -> {what}: button {b}");
                    // Wait for release so it isn't picked up by the next prompt.
                    while dev.poll()?.button_mask() & !rest != 0 {
                        thread::sleep(Duration::from_millis(10));
                    }
                    return Ok(Some(b));
                }
                thread::sleep(Duration::from_millis(10));
            }
            println!("  -> {what}: skipped");
            Ok(None)
        };
        for prompt in BUTTON_PROMPTS {
            let found = detect(prompt.what)?;
            prompt.take(&mut cfg.buttons, found);
        }
        save_config(&cfg)?;
        println!("\nSaved {CONFIG_PATH}.");
        Ok(())
    }

    /// One `calibrate-buttons` prompt: what to press, and where the button
    /// goes under `[buttons]`.
    #[derive(Clone, Copy)]
    struct ButtonPrompt {
        what: &'static str,
        slot: fn(&mut ButtonMap) -> &mut Option<u32>,
        /// Optional: skipping keeps the button set now (a required one is
        /// cleared, as the paddles and reset always were).
        optional: bool,
    }

    impl ButtonPrompt {
        /// Store the button found for this prompt (None: skipped).
        fn take(&self, buttons: &mut ButtonMap, found: Option<u32>) {
            if found.is_some() || !self.optional {
                *(self.slot)(buttons) = found;
            }
        }
    }

    /// `calibrate-buttons` asks for these, in order. The starter (APE-75)
    /// and pause (APE-244, as the front end's Controls screen) are
    /// optional: S and P on the keyboard always work.
    const BUTTON_PROMPTS: [ButtonPrompt; 5] = [
        ButtonPrompt { what: "UPSHIFT paddle", slot: |b| &mut b.upshift, optional: false },
        ButtonPrompt { what: "DOWNSHIFT paddle", slot: |b| &mut b.downshift, optional: false },
        ButtonPrompt { what: "button you want for RESET", slot: |b| &mut b.reset, optional: false },
        ButtonPrompt {
            what: "button you want as the STARTER (optional: S on the keyboard always works; skipping keeps the one set now)",
            slot: |b| &mut b.starter,
            optional: true,
        },
        ButtonPrompt {
            what: "button you want for PAUSE (optional: P on the keyboard always works; skipping keeps the one set now)",
            slot: |b| &mut b.pause,
            optional: true,
        },
    ];

    /// Detect an H-pattern shifter: put the lever in each slot when asked.
    /// Any connected device may be the shifter (a standalone one, or slots
    /// on the wheel or pedal base); the first slot found picks the device.
    fn calibrate_shifter(venue: &Venue) -> AnyResult<()> {
        let text = fs::read_to_string(CONFIG_PATH)
            .map_err(|_| format!("no {CONFIG_PATH} yet: run `drive calibrate` first"))?;
        let mut cfg: ControlsConfig = toml::from_str(&text).map_err(|e| format!("{CONFIG_PATH}: {e}"))?;
        let di = DirectInput::new()?;
        let mut devices: Vec<(String, Device)> = di
            .devices()?
            .iter()
            .filter_map(|info| di.open(info, Access::Shared).ok().map(|d| (info.product_name.clone(), d)))
            .collect();
        if devices.is_empty() {
            return Err("no input devices found".into());
        }
        println!("Watching {} device(s): {:?}\n", devices.len(), devices.iter().map(|d| &d.0).collect::<Vec<_>>());
        wait_enter("Put the shifter in NEUTRAL, let go of all buttons, then press Enter.")?;
        let masks = |devices: &mut Vec<(String, Device)>| -> Vec<u128> {
            devices.iter_mut().map(|(_, d)| d.poll().map(|s| s.button_mask()).unwrap_or(0)).collect()
        };
        let rest = masks(&mut devices);

        let mut detect = |what: &str, only: Option<usize>| -> AnyResult<Option<(usize, u32)>> {
            println!("Put the lever in {what} and hold it (15 s; wait to skip).");
            let deadline = Instant::now() + Duration::from_secs(15);
            while Instant::now() < deadline {
                let now = masks(&mut devices);
                let hit = (0..now.len())
                    .filter(|&i| only.is_none_or(|o| o == i))
                    .find_map(|i| Some(now[i] & !rest[i]).filter(|&m| m != 0).map(|m| (i, m.trailing_zeros())));
                if let Some((i, b)) = hit {
                    println!("  -> {what}: {} button {b}", devices[i].0);
                    println!("     Back to neutral.");
                    while masks(&mut devices)[i] & !rest[i] != 0 {
                        thread::sleep(Duration::from_millis(10));
                    }
                    return Ok(Some((i, b)));
                }
                thread::sleep(Duration::from_millis(10));
            }
            println!("  -> {what}: skipped");
            Ok(None)
        };
        let (device, first) = detect("1st gear", None)?.ok_or("no shifter slot detected for 1st gear")?;
        let mut gears = vec![first];
        for g in 2..=venue.def.params.gearbox.ratios.len() {
            let (_, b) = detect(&format!("gear {g}"), Some(device))?.ok_or(format!("no slot detected for gear {g}"))?;
            gears.push(b);
        }
        let reverse = detect("REVERSE", Some(device))?.map(|(_, b)| b);
        let name = devices[device].0.clone();
        cfg.shifter = Some(ShifterMap { device: name, gears, reverse });
        save_config(&cfg)?;
        println!("\nSaved {CONFIG_PATH}. Remove the [shifter] section to go back to sequential shifting.");
        Ok(())
    }

    fn save_config(cfg: &ControlsConfig) -> AnyResult<()> {
        fs::create_dir_all("config")?;
        let header = "# Written by `drive calibrate` / `drive calibrate-buttons` / `drive calibrate-shifter`.\n\
                      # Edit wheel_rotation_deg\n\
                      # to match the rotation set in SimPro Manager, and base_max_torque_nm to your\n\
                      # base's peak torque. ffb_max_output scales the rack force (a full\n\
                      # command reaches that share of the base's peak) and caps the total.\n\n";
        fs::write(CONFIG_PATH, format!("{header}{}", toml::to_string(cfg)?))?;
        Ok(())
    }

    // -------------------------------------------------------------------- drive

    fn telemetry_channels() -> Vec<Channel> {
        let mut ch = vec![
            Channel::new("time", "s"),
            Channel::new("speed", "km/h"),
            Channel::new("steering_wheel", "deg"),
            Channel::new("throttle", "-"),
            Channel::new("brake", "-"),
            Channel::new("lat_accel", "g"),
            Channel::new("long_accel", "g"),
            Channel::new("yaw_rate", "deg/s"),
            Channel::new("steering_torque", "N m"),
            Channel::new("ffb_output", "-"),
        ];
        for c in ["fl", "fr", "rl", "rr"] {
            ch.push(Channel::new(format!("fz_{c}"), "N"));
        }
        for c in ["fl", "fr", "rl", "rr"] {
            ch.push(Channel::new(format!("slip_angle_{c}"), "deg"));
        }
        // Every wheel's: front- and all-wheel-drive cars spin the fronts.
        for c in ["fl", "fr", "rl", "rr"] {
            ch.push(Channel::new(format!("slip_ratio_{c}"), "-"));
        }
        ch.push(Channel::new("rpm", "rpm"));
        ch.push(Channel::new("gear", "-"));
        ch.push(Channel::new("track_distance", "m"));
        ch.push(Channel::new("track_offset", "m"));
        ch.push(Channel::new("clutch", "-"));
        ch.push(Channel::new("shaft_torque", "N m"));
        for c in ["fl", "fr", "rl", "rr"] {
            ch.push(Channel::new(format!("tire_surface_{c}"), "degC"));
        }
        for c in ["fl", "fr", "rl", "rr"] {
            ch.push(Channel::new(format!("tire_pressure_{c}"), "kPa"));
        }
        // Fuel aboard and its flow (APE-189; 0 when none is carried).
        ch.push(Channel::new("fuel", "kg"));
        ch.push(Channel::new("fuel_flow", "g/s"));
        // Brakes (APE-188): disc temperature (0 for a car with
        // constant-friction brakes) and the pads' friction relative to
        // their window's (1 in it).
        for c in ["fl", "fr", "rl", "rr"] {
            ch.push(Channel::new(format!("brake_disc_{c}"), "degC"));
        }
        for c in ["fl", "fr", "rl", "rr"] {
            ch.push(Channel::new(format!("brake_friction_{c}"), "-"));
        }
        // Driveline (APE-75): gearbox input shaft; the last dog engagement's
        // impulse and impact energy, held until the next (an engagement is
        // one step, the log takes every tenth), and how many have bounced
        // out; the crank angle over the four-stroke cycle.
        ch.push(Channel::new("input_rpm", "rpm"));
        ch.push(Channel::new("dog_impulse", "N m s"));
        ch.push(Channel::new("dog_energy", "J"));
        ch.push(Channel::new("dog_bounces", "-"));
        ch.push(Channel::new("crank_angle", "deg"));
        // Aero (APE-212): ride heights, yaw and roll the map was looked up
        // with, the coefficients in use, balance, downforce per axle and
        // drag. Appended, so older logs keep their column positions.
        ch.extend(AeroOutput::telemetry_channels());
        // Brakes (APE-222): each caliper's temperature (with its fluid),
        // the friction material left on its pads (0 without pad wear) and
        // the pedal's travel in each axle's master cylinder (long as the
        // fluid boils).
        for c in ["fl", "fr", "rl", "rr"] {
            ch.push(Channel::new(format!("brake_caliper_{c}"), "degC"));
        }
        for c in ["fl", "fr", "rl", "rr"] {
            ch.push(Channel::new(format!("brake_pad_{c}"), "mm"));
        }
        ch.push(Channel::new("brake_pedal_travel_front", "-"));
        ch.push(Channel::new("brake_pedal_travel_rear", "-"));
        // Driveline (APE-230), appended: how many times a barrel shift's
        // dogs have ratcheted, the H-pattern lever knocked out of its slot
        // (1) and the running engine's firing pulses about its mean (0 with
        // them off).
        ch.push(Channel::new("dog_ratchets", "-"));
        ch.push(Channel::new("knocked_out", "-"));
        ch.push(Channel::new("firing_torque", "N m"));
        // Fuel in its tank (APE-220; 0 without a tank box or fuel): how far
        // the slosh has moved its centre of mass forward and left, the
        // fuel over the pickup, the collector, and 1 while starved.
        ch.push(Channel::new("fuel_slosh_x", "mm"));
        ch.push(Channel::new("fuel_slosh_y", "mm"));
        ch.push(Channel::new("fuel_pickup", "mm"));
        ch.push(Channel::new("fuel_collector", "l"));
        ch.push(Channel::new("fuel_starved", "-"));
        // Plank (APE-236), appended: the skids' friction power (what
        // scrapes and sparks) and the deepest any skid has worn.
        ch.push(Channel::new("plank_power", "kW"));
        ch.push(Channel::new("plank_wear", "um"));
        // The brake fluid's vapour in each caliper (APE-238; 0 without the
        // fluid modelled).
        for c in ["fl", "fr", "rl", "rr"] {
            ch.push(Channel::new(format!("brake_vapour_{c}"), "cm3"));
        }
        // The driver aids (APE-264; all 0 for a car without them): each
        // wheel's pressure through the hydraulic unit as a share of full
        // pedal, the ABS acting on any wheel, the torque traction control
        // lets the engine give, ESC braking a wheel.
        for c in ["fl", "fr", "rl", "rr"] {
            ch.push(Channel::new(format!("brake_pressure_{c}"), "-"));
        }
        ch.push(Channel::new("abs_active", "-"));
        ch.push(Channel::new("tc_torque_cap", "-"));
        ch.push(Channel::new("esc_active", "-"));
        // The steering (APE-275), appended: the rack's torque at the rim
        // (tires and contacts) and the power steering's share of it;
        // `steering_torque` is the driver's, the rest. 0 assist without
        // `[steering.assist]`.
        ch.push(Channel::new("rack_torque", "N m"));
        ch.push(Channel::new("assist_torque", "N m"));
        ch
    }

    /// One telemetry row (the channels of `telemetry_channels`) into `row`,
    /// reusing its storage: no allocation on the physics thread once warm.
    #[allow(clippy::too_many_arguments)]
    fn telemetry_row(
        row: &mut Vec<f64>,
        time: f64,
        car: &Car,
        out: &CarOutput,
        controls: &Controls,
        ffb_out: f64,
        track: Option<&Track>,
        hint: &mut Option<usize>,
    ) {
        let v = car.body_velocity();
        row.clear();
        row.extend([
            time,
            v.x * 3.6,
            controls.steering_wheel_angle.to_degrees(),
            controls.throttle,
            controls.brake,
            out.acceleration.y / GRAVITY,
            out.acceleration.x / GRAVITY,
            car.angular_velocity.z.to_degrees(),
            out.steering_torque,
            ffb_out,
        ]);
        row.extend([FL, FR, RL, RR].map(|i| out.corners[i].fz));
        row.extend([FL, FR, RL, RR].map(|i| out.corners[i].wheel.slip_angle.to_degrees()));
        row.extend([FL, FR, RL, RR].map(|i| out.corners[i].wheel.slip_ratio));
        row.extend([out.drivetrain.rpm, out.drivetrain.gear as f64]);
        let (s, offset) = match track {
            Some(track) => {
                let loc = track.locate(car.position, *hint);
                *hint = Some(loc.index);
                (loc.s, loc.offset)
            }
            None => (0.0, 0.0),
        };
        row.extend([s, offset]);
        row.extend([controls.clutch.unwrap_or(0.0), out.drivetrain.shaft_torque]);
        row.extend([FL, FR, RL, RR].map(|i| car.wheel(i).thermal().surface - ZERO_CELSIUS));
        row.extend([FL, FR, RL, RR].map(|i| car.wheel(i).pressure() / 1e3));
        row.extend([car.fuel().unwrap_or(0.0), out.fuel_flow * 1e3]);
        let brakes = car.brake_temperatures();
        row.extend([FL, FR, RL, RR].map(|i| brakes.map_or(0.0, |b| b[i].disc - ZERO_CELSIUS)));
        row.extend([FL, FR, RL, RR].map(|i| out.corners[i].brake.friction));
        let d = car.drivetrain();
        let (impulse, energy) = d.last_dog();
        row.extend([out.drivetrain.input_rpm, impulse, energy, f64::from(d.dog_bounces()), d.crank_angle().to_degrees()]);
        row.extend(out.aero.telemetry_row());
        row.extend([FL, FR, RL, RR].map(|i| brakes.map_or(0.0, |b| b[i].caliper - ZERO_CELSIUS)));
        row.extend([FL, FR, RL, RR].map(|i| out.corners[i].brake.pad_left.unwrap_or(0.0) * 1e3));
        row.extend([out.corners[FL].brake.pedal_travel, out.corners[RL].brake.pedal_travel]);
        row.extend([f64::from(d.dog_ratchets()), f64::from(u8::from(d.knocked_out())), out.drivetrain.firing_torque]);
        let t = &out.fuel_tank;
        row.extend([t.slosh[0] * 1e3, t.slosh[1] * 1e3, t.pickup_depth * 1e3, t.collector, f64::from(u8::from(t.starved))]);
        row.extend([out.aero.plank_power / 1e3, out.aero.plank_wear * 1e6]);
        row.extend([FL, FR, RL, RR].map(|i| brakes.map_or(0.0, |b| b[i].vapour * 1e6)));
        let a = &out.aids;
        row.extend(a.pressure);
        row.extend([f64::from(u8::from(a.abs_active())), a.torque_cap, f64::from(u8::from(a.esc_active))]);
        row.extend([out.rack_torque, out.assist_torque]);
    }

    /// The live telemetry stream, if wanted. Failing to start it is not
    /// fatal: driving matters more than plotting. With `ffb_lane`, lane
    /// [`FFB_LANE`] is for the FFB thread's output tap (take its producer
    /// for [`FfbConfig::output_tap`]).
    fn start_stream(port: Option<u16>, ffb_lane: bool) -> Option<Streamer> {
        let port = port?;
        let mut lanes = vec![Lane { channels: telemetry_channels(), rate_hz: f64::from(PHYSICS_HZ), capacity: STREAM_QUEUE_ROWS }];
        if ffb_lane {
            lanes.push(Lane { channels: ffb::tap_channels(), rate_hz: f64::from(FfbConfig::default().rate_hz), capacity: STREAM_QUEUE_ROWS });
        }
        match Streamer::start_lanes(lanes, ("127.0.0.1", port)) {
            Ok(s) => {
                let ffb = if ffb_lane { format!(" + FFB output ({} channels per tick)", ffb::TAP_WIDTH) } else { String::new() };
                println!("telemetry: streaming {} channels at {PHYSICS_HZ} Hz{ffb} to 127.0.0.1:{port} (telemetry-plot)", s.width());
                Some(s)
            }
            Err(e) => {
                eprintln!("warning: no live telemetry: {e}");
                None
            }
        }
    }

    fn print_stream_stats(streamer: Option<&Streamer>) {
        if let Some(s) = streamer {
            let st = s.stats();
            println!("telemetry stream: {} rows, {} dropped (queue full)", st.rows, st.dropped);
            if let Some(st) = s.lane_stats(FFB_LANE) {
                println!("telemetry stream, FFB output: {} rows, {} dropped (queue full)", st.rows, st.dropped);
            }
        }
    }

    fn print_ffb_stats(stats: &FfbStats) {
        println!(
            "ffb: {} ticks, {} writes, max write {:.2} ms, {} late, {} stale, {} errors",
            stats.ticks,
            stats.writes,
            stats.write_time_max.as_secs_f64() * 1e3,
            stats.late_ticks,
            stats.stale_ticks,
            stats.errors
        );
    }

    /// The FFB chain's latency, for the summary file.
    fn ffb_measured(l: &FfbLatency) -> Vec<Measured> {
        vec![Measured::targeted(latency::INPUT_TO_FORCE, l.input_to_write), Measured::targeted(latency::SET_TO_FORCE, l.set_to_write)]
    }

    /// Write a session's latency summary (`apex_core::latency::write_summary_csv`).
    fn write_latency_summary(path: &Path, rows: &[Measured]) -> AnyResult<()> {
        if let Some(dir) = path.parent() {
            fs::create_dir_all(dir)?;
        }
        let mut w = BufWriter::new(File::create(path)?);
        latency::write_summary_csv(&mut w, rows)?;
        w.flush()?;
        println!("latency summary: {}", path.display());
        Ok(())
    }

    /// Time the physics thread spends per loop iteration on car steps (and
    /// telemetry rows): what streaming must not visibly add to.
    #[derive(Debug, Default)]
    struct PhysicsStepTime {
        samples_us: Vec<f64>,
    }

    impl PhysicsStepTime {
        fn add(&mut self, d: Duration) {
            if self.samples_us.len() < 1_000_000 {
                self.samples_us.push(d.as_secs_f64() * 1e6);
            }
        }

        fn print(&mut self, streaming: bool) {
            let v = &mut self.samples_us;
            if v.is_empty() {
                return;
            }
            v.sort_by(f64::total_cmp);
            let q = |p: f64| v[((v.len() - 1) as f64 * p).round() as usize];
            println!(
                "physics busy per loop ({}): p50 {:.1} us, p99 {:.1} us, max {:.0} us over {} loops",
                if streaming { "streaming" } else { "not streaming" },
                q(0.5),
                q(0.99),
                q(1.0),
                v.len()
            );
        }
    }

    fn format_lap(t: f64) -> String {
        format!("{}:{:06.3}", (t / 60.0).floor(), t % 60.0)
    }

    /// Surface conditions and grip by material, e.g. "surface: dry; grip
    /// asphalt 1.00, painted lines 0.90, kerbs 0.85, grass 0.55".
    fn surface_text(track: &Track) -> String {
        let c = track.conditions();
        let grip = |m: Material| track.properties(m).grip;
        format!(
            "surface: {}; grip asphalt {:.2}, painted lines {:.2}, kerbs {:.2}, grass {:.2}",
            if c.wetness > 0.0 { format!("wetness {:.2}", c.wetness) } else { "dry".into() },
            grip(Material::Asphalt),
            grip(Material::Line),
            grip(Material::Kerb),
            grip(Material::Grass)
        )
    }

    /// The robot drives `laps` timed laps headless, as fast as the CPU
    /// allows: a check that the track and car work together.
    /// The floor over a run (cars with an aero map or a plank, APE-211):
    /// lowest ride heights, measured over the ground and against the axle
    /// line; plank contact (touchdowns, time on it, peak force).
    #[derive(Default)]
    struct FloorWatch {
        lowest: Option<[f64; 4]>,
        touchdowns: usize,
        steps_touching: usize,
        steps: usize,
        peak: f64,
        touching: bool,
    }

    impl FloorWatch {
        fn add(&mut self, out: &CarOutput) {
            let a = &out.aero;
            let [hf, hr] = a.attitude.ride_height;
            let [lf, lr] = a.axle_line_height;
            if [hf, hr] != [0.0; 2] {
                let l = self.lowest.get_or_insert([hf, hr, lf, lr]);
                *l = [l[0].min(hf), l[1].min(hr), l[2].min(lf), l[3].min(lr)];
            }
            self.steps += 1;
            let touching = a.plank_skids > 0;
            if touching {
                self.steps_touching += 1;
                self.peak = self.peak.max(a.plank_force);
                if !self.touching {
                    self.touchdowns += 1;
                }
            }
            self.touching = touching;
        }

        fn text(&self) -> Option<String> {
            let l = self.lowest?;
            Some(format!(
                "lowest ride height {:.1} mm front, {:.1} mm rear (against the axle line {:.1} / {:.1}); plank on the ground {} times, {:.2} % of the time, peak {:.0} N",
                l[0] * 1e3,
                l[1] * 1e3,
                l[2] * 1e3,
                l[3] * 1e3,
                self.touchdowns,
                100.0 * self.steps_touching as f64 / self.steps.max(1) as f64,
                self.peak
            ))
        }
    }

    /// What the plank's skids wore since `start` (each skid's wear then
    /// [m]), front to back [um], and the deepest against the car file's
    /// limit, with how many more of `per` (laps, runs) reach it at this
    /// rate (APE-236); None for a car whose plank does not wear.
    fn plank_wear_text(car: &Car, start: &[f64], per: &str) -> Option<String> {
        let plank = car.definition().params.plank.as_ref()?;
        plank.wear_depth_per_n_m()?;
        let now = car.plank_wear();
        let worn: Vec<String> = now.iter().zip(start.iter().chain(std::iter::repeat(&0.0))).map(|(n, s)| format!("{:.2}", (n - s) * 1e6)).collect();
        let deepest = now.iter().copied().fold(0.0, f64::max);
        let most = now.iter().zip(start.iter().chain(std::iter::repeat(&0.0))).map(|(n, s)| n - s).fold(0.0, f64::max);
        let limit = match plank.wear_limit_mm.map(|l| l * 1e-3) {
            Some(l) if deepest > l => format!(" of {:.1} mm allowed: OVER THE LIMIT", l * 1e3),
            // How long the plank lasts at this rate (a lap's, or the run's).
            Some(l) if most > 0.0 => format!(" of {:.1} mm allowed, reached in {:.0} more {per} at this rate", l * 1e3, (l - deepest) / most),
            Some(l) => format!(" of {:.1} mm allowed", l * 1e3),
            None => String::new(),
        };
        Some(format!("skids worn {} um (front to back), deepest {:.2} um all told{limit}", worn.join(" / "), deepest * 1e6))
    }

    fn headless_laps(venue: &Venue, laps: usize, robot: Robot, record: &Path) -> AnyResult<Option<race::Director>> {
        let track = venue.track.as_ref().ok_or("drive lap needs a track")?;
        let mut car = venue.new_car();
        let mut tape = TapeWriter::new(&venue.replay_header("robot (drive lap)"));
        let planning = Instant::now();
        let mut pilot = robot.pilot(venue);
        let planning = planning.elapsed().as_secs_f64();
        // The other robots (`--field`), from the grid behind this one,
        // touching it and each other.
        let mut field = venue.new_field(&pilot);
        let mut contact = venue.track.as_ref().map(|t| field::touching(&car, &mut field, &venue.def, t, venue.walls()));
        let mut race = field::RaceWatch::default();
        let mut marshal = field::marshal::Marshal::default();
        // Largest distance from the line the robot follows once the first
        // lap is done (lap 1 includes joining the line from the grid) [m].
        let mut worst_line: f64 = 0.0;
        let mut tires = TireLapStats::default();
        let mut timer = LapTimer::new();
        let dt = 1.0 / f64::from(PHYSICS_HZ);
        let mut out = CarOutput::default();
        let mut worst_offset: f64 = 0.0;
        // Closest the car came to all four tires off (most-inside tire's
        // distance past the edge; negative = inside), per lap and overall.
        let (mut lap_margin, mut margin) = (f64::NEG_INFINITY, f64::NEG_INFINITY);
        // Furthest any one tire went past the edge (inside of its tread;
        // negative = every tire stayed on the track) [m].
        let mut outermost = f64::NEG_INFINITY;
        let mut hint = None;
        let mut floor = FloorWatch::default();
        let wall = Instant::now();
        let mut t = 0.0;
        let a = venue.tires.ambient;
        println!(
            "robot driving {} of {} ({:.0} m), cornering at {:.2} g; air {:.0} degC, road {:.0} degC, tires {}{}{}",
            match venue.race {
                Some(r) if r.is_qualifying() => format!("{:.0} minutes of qualifying as #{}", f64::from(r.qualifying) / 60.0, venue.number()),
            Some(r) => format!("a {}-lap race from slot {} as #{}", r.laps, venue.grid_slot.map_or(1, |k| k + 1), venue.number()),
                None => format!("{laps} timed laps"),
            },
            track.name(),
            track.length(),
            pilot.corner_accel / GRAVITY,
            a.air - ZERO_CELSIUS,
            a.road - ZERO_CELSIUS,
            if venue.tires.warm { "warm" } else { "at ambient" },
            if venue.tires.thermal_grip { "" } else { " (grip not affected)" },
            if venue.tires.model == TireModel::Brush { ", brush model" } else { "" },
        );
        println!("  {}", surface_text(track));
        match pilot.plan() {
            Some(plan) => println!(
                "  racing line: minimum curvature with the line {:.2} m inside the track edge, {:.0} m long; speed profile predicts {} (the centreline: {}; planned in {:.0} ms)",
                plan.inset,
                plan.line.length,
                format_lap(plan.predicted_lap()),
                format_lap(Plan::centreline(track, &venue.def, plan.grip.lateral / GRAVITY).predicted_lap()),
                planning * 1e3
            ),
            None => println!("  centreline robot (pure pursuit, top speed {:.0} km/h)", pilot.max_speed * 3.6),
        }
        println!("  fuel: {}", venue.fuel_text());
        println!("  brakes: {}", venue.brakes_text());
        if venue.tires.cold_engine {
            println!("  engine: cold, off, at {:.0} degC; per lap the oil and coolant temperature as it ends", a.air - ZERO_CELSIUS);
        }
        // When the engine first ran, and its oil reached the thermostat [s].
        let (mut engine_ran, mut engine_warm) = (None, None);
        println!("  per lap: mean tire surface / carcass temperature [degC], mean hot pressure [kPa], mean / lowest thermal grip; front | rear");
        if car.brake_temperatures().is_some() {
            println!(
                "           mean brake disc temperature (coolest..hottest) [degC], lowest pad friction on the brakes against the window's; front | rear; brakes {}",
                if venue.tires.warm_brakes { "warm" } else { "at ambient" }
            );
        }
        // Fuel aboard as the lap began [kg] (APE-189).
        let mut lap_fuel = car.fuel();
        // A race (`--race`) runs to the flag and everyone home (or a
        // minute after the flag), whatever `laps` says.
        let racing = venue.race;
        let running = |timer: &LapTimer, contact: &Option<FocusContact>| match contact.as_ref().and_then(|c| c.race.as_ref()) {
            Some(r) => !r.done(if r.is_qualifying() { QUALIFYING_GRACE } else { 60.0 }),
            None => timer.laps.len() < laps,
        };
        let limit = match racing {
            Some(r) if r.is_qualifying() => f64::from(r.qualifying) + 600.0,
            Some(r) => 600.0 * f64::from(r.laps + 1),
            None => 600.0 * laps as f64,
        };
        while running(&timer, &contact) {
            touch_before(&mut contact, &mut car);
            race_step(&mut contact, Some(&mut pilot));
            marshal_focus(&mut marshal, venue, &mut car, &contact, &mut tape, &mut pilot, dt);
            let controls = pilot.controls_in_traffic(track, &mut Taped { car: &mut car, tape: &mut tape }, &out, traffic(&contact), 0, dt);
            tape.step(&controls);
            out = car.step(&controls, dt);
            touch_after(&mut contact, &mut car, &mut out, dt);
            t += dt;
            if engine_ran.is_none() && !out.drivetrain.stalled && venue.tires.cold_engine {
                engine_ran = Some(t);
                println!("  engine running after {t:.2} s, {:.0} degC", car.engine_temperature() - ZERO_CELSIUS);
            }
            if engine_warm.is_none() && venue.tires.cold_engine && car.engine_temperature() >= venue.def.params.engine.oil.warm {
                engine_warm = Some(t);
                println!("  engine warm (thermostat) after {t:.0} s, lap {}", timer.laps.len() + 1);
            }
            let loc = track.locate(car.position, hint);
            hint = Some(loc.index);
            worst_offset = worst_offset.max(loc.offset.abs());
            if !timer.laps.is_empty() {
                worst_line = worst_line.max(pilot.line_error(track, loc).abs());
            }
            tires.add(&car, &out);
            floor.add(&out);
            let ev = timer.update(track, car.position, Some(&wheel_contacts(&car, &out)), t);
            if timer.in_progress().is_some() {
                lap_margin = lap_margin.max(timer.limits().margin());
                outermost = timer.limits().beyond.iter().copied().fold(outermost, f64::max);
            }
            if let Some(i) = ev.invalidated {
                println!("  track limits at s = {:.0} m: lap {} invalid", i.s, timer.laps.len() + 1);
            }
            field.step(track, dt);
            if !field.is_empty() {
                race.update(track, t, &car, contact.as_ref().is_some_and(|c| !c.contacts.is_empty()), &field);
            }
            if let Some(lap) = ev.lap {
                println!("  lap {}: {}  {}", timer.laps.len(), format_lap(lap.time), tires.take(&car));
                println!(
                    "         sectors {}  {}, most-inside tire {:.2} m inside the edge",
                    laps::sectors_text(&lap.sectors),
                    laps::validity_text(&lap),
                    -lap_margin
                );
                if let (Some(before), Some(now), Some(tank)) = (lap_fuel, car.fuel(), venue.def.params.fuel) {
                    let used = before - now;
                    println!(
                        "         fuel {:.3} kg ({:.3} l, {:.1} l/100 km), {:.2} l left",
                        used,
                        used / tank.density_kg_per_l,
                        used / tank.density_kg_per_l / track.length() * 1e5,
                        now / tank.density_kg_per_l
                    );
                    lap_fuel = Some(now);
                }
                if venue.tires.cold_engine {
                    println!("         engine {:.1} degC", car.engine_temperature() - ZERO_CELSIUS);
                }
                margin = margin.max(lap_margin);
                lap_margin = f64::NEG_INFINITY;
            }
            if t > limit {
                return Err("robot stopped making progress".into());
            }
        }
        println!(
            "{:.0} s simulated in {:.2} s ({:.0}x real time); furthest from the centreline {:.1} m, from the robot's line {:.2} m (after lap 1)",
            t,
            wall.elapsed().as_secs_f64(),
            t / wall.elapsed().as_secs_f64(),
            worst_offset,
            worst_line
        );
        let valid = timer.laps.iter().filter(|l| l.valid()).count();
        let best = timer.best_sectors().map(|b| b.map_or("--.---".into(), |t| hud::sector_text(Some(t))));
        println!(
            "{valid}/{} laps valid; best sectors {} / {} / {}, ideal lap {}; closest to the track limits: {:.2} m inside; outermost tire {:.2} m {} the edge",
            timer.laps.len(),
            best[0],
            best[1],
            best[2],
            hud::lap_text(timer.ideal()),
            -margin,
            outermost.abs(),
            if outermost > 0.0 { "past" } else { "inside" }
        );
        if let Some(text) = floor.text() {
            println!("{text}");
        }
        if let Some(text) = plank_wear_text(&car, &[], "runs") {
            println!("plank over the run: {text}; {:.2} mm^3 lost", car.plank_lost() * 1e9);
        }
        if !field.is_empty() {
            print_field_laps(&field);
            println!("{}", race.summary(&field));
        }
        finish_session(&contact)?;
        print_contact(&contact);
        save_replay(tape, &car, (!field.is_empty()).then(|| field.digest()), record);
        Ok(contact.and_then(|c| c.race))
    }

    /// The other cars' contacts on the car in focus before its step.
    fn touch_before(contact: &mut Option<FocusContact>, car: &mut Car) {
        if let Some(c) = contact {
            c.before_step(car);
        }
    }

    /// R or the wheel's reset button (APE-31): back on the track where the
    /// car is (clear of the other cars), at rest, tires and damage kept;
    /// on the proving ground, back to the start. Recorded for the replay.
    fn recover(venue: &Venue, car: &mut Car, tape: &mut TapeWriter, contact: &Option<FocusContact>) {
        match venue.recovery_pose(car, traffic(contact)) {
            Some((x, y, yaw)) => {
                tape.command(Command::Recover(x, y, yaw));
                car.place(x, y, yaw);
                let s = venue.track.as_ref().map_or(0.0, |t| t.locate(car.position, None).s);
                println!("-- back on the track at s = {s:.0} m --");
            }
            None => {
                tape.command(Command::Reset);
                *car = venue.reset_car(car);
                println!("-- reset --");
            }
        }
    }

    /// The `--ai-level` whose robots lap like `yours` [s], theirs being
    /// `theirs` at `level` [%]: lap time goes about as pace^-0.3 (measured
    /// at Brands Hatch Indy, levels 90 to 105), clamped to 50 .. 110.
    fn suggested_level(level: f64, theirs: f64, yours: f64) -> f64 {
        (level * (theirs / yours).powf(1.0 / 0.3)).clamp(50.0, 110.0)
    }

    /// The robot in focus stuck, beached or spun round (APE-36): back on
    /// the track in a gap, as the field's robots are; recorded for the
    /// replay. Only on a track.
    fn marshal_focus(m: &mut field::marshal::Marshal, venue: &Venue, car: &mut Car, contact: &Option<FocusContact>, tape: &mut TapeWriter, pilot: &mut Autopilot, dt: f64) {
        let Some(track) = &venue.track else { return };
        let others = traffic(contact);
        let here = match others.first() {
            Some(t) => *t,
            None => {
                let loc = track.locate(car.position, None);
                let t = track.stations()[loc.index].tangent;
                crate::autopilot::Traffic { s: loc.s, offset: loc.offset, speed: car.velocity.x * t.x + car.velocity.y * t.y }
            }
        };
        let alone = [here];
        let traffic = if others.is_empty() { &alone[..] } else { others };
        if let Some((x, y, yaw)) = m.step(track, car, &here, traffic, 0, dt) {
            tape.command(Command::Recover(x, y, yaw));
            car.place(x, y, yaw);
            pilot.reset();
        }
    }

    /// Every car where it was after the last step, for a robot in focus.
    fn traffic(contact: &Option<FocusContact>) -> &[crate::autopilot::Traffic] {
        contact.as_ref().map_or(&[], |c| c.traffic.as_slice())
    }

    /// Its state for the others after its step; the contacts' kick on the
    /// steering (APE-30) put on the rack, so the power steering assists it
    /// like the tires' torque (APE-275), and what is left reaches the rim
    /// (what the force feedback and the telemetry get).
    /// Returns the contacts' impulse [N s] and friction power [W] for the
    /// sound (`SoundTap::touch`).
    fn touch_after(contact: &mut Option<FocusContact>, car: &mut Car, out: &mut CarOutput, dt: f64) -> (f64, f64) {
        match contact {
            Some(c) => {
                c.after_step(car);
                let kick = c.steering_kick(car);
                car.add_rack_torque(out, kick);
                c.impulse_and_scrape(car, dt)
            }
            None => (0.0, 0.0),
        }
    }

    /// The contact board's waits (the physics thread's, and the field's).
    fn print_contact(contact: &Option<FocusContact>) {
        if let Some((n, mean, gave_up)) = contact.as_ref().and_then(FocusContact::waits) {
            println!("contact: {n} reads waited for another thread (mean {mean:.0} us), {gave_up} gave up");
        }
    }

    /// `drive lap --field N`: each robot's laps, best and valid count, and
    /// what the field cost the physics thread.
    fn print_field_laps(field: &Field) {
        println!("field (car number = grid slot):");
        for r in &field.rivals {
            let valid = r.timer.laps.iter().filter(|l| l.valid()).count();
            let laps: Vec<String> = r.timer.laps.iter().map(|l| format_lap(l.time)).collect();
            let contact = if r.touched > 0 { format!("; {:.2} s in contact, deepest {:.0} mm, hardest {:.1} kN", r.touched as f64 * 1e-3, r.deepest * 1e3, r.hardest / 1e3) } else { String::new() };
            let upright = if r.car.orientation.rotate(Vec3::Z).z > 0.5 { "" } else { ", UPSIDE DOWN" };
            let rescued = if r.marshal.rescues > 0 { format!(", put back on the track {} times", r.marshal.rescues) } else { String::new() };
            println!("  #{:<2} slot {:>2}: {}/{} laps valid, best {}  [{}]{contact}{rescued}{upright}", r.number, r.slot + 1, valid, r.timer.laps.len(), hud::lap_text(r.timer.best()), laps.join(", "));
        }
        if let Some(t) = field.timing() {
            println!("  physics: {t}");
        }
    }

    /// Tire temperatures, pressures and thermal grip averaged over a lap
    /// (per axle) for `drive lap`.
    #[derive(Debug, Default)]
    struct TireLapStats {
        steps: f64,
        /// Per axle: surface, carcass, gas pressure, grip sums; lowest grip.
        sums: [[f64; 4]; 2],
        lowest: [f64; 2],
        /// Per axle (APE-188): disc temperature sum, hottest and coolest
        /// disc [K], lowest pad friction relative to the window's; None for
        /// constant-friction brakes.
        brakes: Option<BrakeLapStats>,
        /// Each plank skid's wear at the lap's start [m] (APE-236; empty
        /// without a plank).
        plank_at_start: Vec<f64>,
    }

    #[derive(Debug, Clone, Copy)]
    struct BrakeLapStats {
        disc_sum: [f64; 2],
        hottest: [f64; 2],
        coolest: [f64; 2],
        friction: [f64; 2],
        /// Per axle (APE-222): hottest pad and caliper [K], longest pedal
        /// travel [share of the stroke], the most worn pad's friction
        /// material at the lap's start [m] and the energy through each
        /// of the axle's brakes [J].
        pad_hottest: [f64; 2],
        caliper_hottest: [f64; 2],
        travel: [f64; 2],
        pads_at_start: Option<[f64; 4]>,
        energy: [f64; 2],
    }

    impl TireLapStats {
        fn add(&mut self, car: &Car, out: &CarOutput) {
            if self.steps == 0.0 {
                self.lowest = [f64::INFINITY; 2];
                // Before this step's wear: near enough.
                self.plank_at_start = car.plank_wear().to_vec();
            }
            self.steps += 1.0;
            for i in [FL, FR, RL, RR] {
                let axle = usize::from(i >= RL);
                let w = car.wheel(i);
                let s = &mut self.sums[axle];
                s[0] += 0.5 * w.thermal().surface;
                s[1] += 0.5 * w.thermal().carcass;
                s[2] += 0.5 * w.pressure();
                s[3] += 0.5 * out.corners[i].wheel.thermal_grip;
                self.lowest[axle] = self.lowest[axle].min(out.corners[i].wheel.thermal_grip);
            }
            if let Some(temps) = car.brake_temperatures() {
                let b = self.brakes.get_or_insert(BrakeLapStats {
                    disc_sum: [0.0; 2],
                    hottest: [f64::NEG_INFINITY; 2],
                    coolest: [f64::INFINITY; 2],
                    friction: [f64::INFINITY; 2],
                    pad_hottest: [f64::NEG_INFINITY; 2],
                    caliper_hottest: [f64::NEG_INFINITY; 2],
                    travel: [0.0; 2],
                    // Before this step's wear: near enough.
                    pads_at_start: car.pad_thickness(),
                    energy: [0.0; 2],
                });
                for i in [FL, FR, RL, RR] {
                    let axle = usize::from(i >= RL);
                    let (t, c) = (temps[i], &out.corners[i].brake);
                    b.disc_sum[axle] += 0.5 * t.disc;
                    b.hottest[axle] = b.hottest[axle].max(t.disc);
                    b.coolest[axle] = b.coolest[axle].min(t.disc);
                    b.pad_hottest[axle] = b.pad_hottest[axle].max(t.pad);
                    b.caliper_hottest[axle] = b.caliper_hottest[axle].max(t.caliper);
                    b.travel[axle] = b.travel[axle].max(c.pedal_travel);
                    b.energy[axle] += 0.5 * c.power / f64::from(PHYSICS_HZ);
                    // Only where the brake is in use.
                    if c.capacity > 0.0 {
                        b.friction[axle] = b.friction[axle].min(c.friction);
                    }
                }
            }
        }

        /// The lap's summary; starts the next lap. `car` as the lap ends.
        fn take(&mut self, car: &Car) -> String {
            let n = self.steps.max(1.0);
            let axle = |a: usize| {
                let s = self.sums[a];
                format!(
                    "{:.0}/{:.0} degC {:.0} kPa grip {:.3}/{:.3}",
                    s[0] / n - ZERO_CELSIUS,
                    s[1] / n - ZERO_CELSIUS,
                    s[2] / n / 1e3,
                    s[3] / n,
                    self.lowest[a]
                )
            };
            let mut line = format!("{} | {}", axle(0), axle(1));
            if let Some(b) = &self.brakes {
                let axle = |a: usize| {
                    let friction = if b.friction[a].is_finite() { format!("{:.3}", b.friction[a]) } else { "-".into() };
                    format!(
                        "{:.0} degC ({:.0}..{:.0}) friction {friction}",
                        b.disc_sum[a] / n - ZERO_CELSIUS,
                        b.coolest[a] - ZERO_CELSIUS,
                        b.hottest[a] - ZERO_CELSIUS
                    )
                };
                line += &format!("\n         brake discs {} | {}", axle(0), axle(1));
                let wear = |a: usize| match (b.pads_at_start, car.pad_thickness()) {
                    (Some(s), Some(e)) => {
                        let k = 2 * a;
                        let worn = (s[k] - e[k]).max(s[k + 1] - e[k + 1]);
                        format!(", pads -{:.1} um ({:.2} mm left)", worn * 1e6, e[k].min(e[k + 1]) * 1e3)
                    }
                    _ => String::new(),
                };
                let axle = |a: usize| {
                    format!(
                        "{:.0} kJ, pads to {:.0} degC, calipers to {:.0} degC, pedal travel to {:.0} %{}",
                        b.energy[a] / 1e3,
                        b.pad_hottest[a] - ZERO_CELSIUS,
                        b.caliper_hottest[a] - ZERO_CELSIUS,
                        b.travel[a] * 100.0,
                        wear(a)
                    )
                };
                line += &format!("\n         brakes {} | {}", axle(0), axle(1));
            }
            if let Some(text) = plank_wear_text(car, &self.plank_at_start, "laps") {
                line += &format!("\n         plank {text}");
            }
            *self = Self::default();
            line
        }
    }

    fn drive(
        venue: &Venue,
        car_file: &str,
        gain_override: Option<f64>,
        no_dash: bool,
        display: &DisplayArgs,
        stream_port: Option<u16>,
        record: &Path,
    ) -> AnyResult<Ended> {
        let cfg_text = fs::read_to_string(CONFIG_PATH)
            .map_err(|_| format!("no {CONFIG_PATH} yet: run `drive calibrate` first"))?;
        let mut cfg: ControlsConfig = toml::from_str(&cfg_text).map_err(|e| format!("{CONFIG_PATH}: {e}"))?;
        if let Some(g) = gain_override {
            cfg.ffb_gain = g;
        }
        if no_dash {
            cfg.dash.enabled = false;
        }
        console::install_ctrl_c_handler()?;
        // The driver's brake pedal as the config reads it (APE-238).
        // And the aids it switches on (APE-264).
        let venue = &Venue { brake_pedal: cfg.brake_pedal(), aids: cfg.driver_aids(), ..venue.clone() };

        let shared = Arc::new(Shared::default());
        let physics_thread = {
            let (cfg, venue, car_file, shared, record) = (cfg.clone(), venue.clone(), car_file.to_string(), Arc::clone(&shared), record.to_path_buf());
            thread::Builder::new()
                .name("physics".into())
                .spawn(move || physics(cfg, &venue, &car_file, &shared, stream_port, &record))?
        };

        // Whatever happens on the render side, physics must be stopped and
        // joined: that is what zeroes the wheel's force on the way out.
        let render_result = render_loop(&cfg, venue, &shared, &physics_thread, display, &[], None);
        shared.stop.store(true, Ordering::SeqCst);
        let physics_result = physics_thread.join().map_err(|_| "physics thread panicked")?;
        let photon = match render_result {
            Ok(report) => {
                println!("render: {:.0} fps average", report.fps);
                report.photon.print();
                report.photon.measured()
            }
            Err(e) => {
                eprintln!("renderer: {e}");
                Vec::new()
            }
        };
        let mut rows = physics_result?;
        rows.extend(photon);
        write_latency_summary(Path::new(SESSION_LATENCY_PATH), &rows)?;
        Ok(Ended { race: shared.session.lock().ok().and_then(|mut s| s.take()), restart: shared.restart.load(Ordering::SeqCst) })
    }

    /// How a session ended: its race (or qualifying), and whether a
    /// restart was asked for (F5).
    struct Ended {
        race: Option<race::Director>,
        restart: bool,
    }

    /// The session's latency summary, next to session.csv.
    const SESSION_LATENCY_PATH: &str = "out/drive/session_latency.csv";
    /// `drive preview`'s latency summary.
    const PREVIEW_LATENCY_PATH: &str = "out/drive/preview_latency.csv";

    /// Renderer check with no devices and no force feedback: a robot drives
    /// (round the track, or in circles on the proving ground) and the window
    /// closes after `seconds`. The second half is seen from the chase camera.
    /// The preview: what it measured and the GPU against its budget (empty
    /// without GPU timestamps).
    /// Hand the other cars to the render and audio threads: `shots` and
    /// `sounds` are the field's cars from index `first` on (a field
    /// thread's share).
    fn publish_field(shared: &Shared, first: usize, shots: &[Snapshot], sounds: &[apex_audio::OtherCar]) {
        if let Ok(mut f) = shared.field.lock() {
            if f.len() < first + shots.len() {
                f.resize(first + shots.len(), Snapshot::default());
            }
            f[first..first + shots.len()].copy_from_slice(shots);
        }
        shared.field_sound.publish(first, sounds);
    }

    fn preview(venue: &Venue, seconds: f64, display: &DisplayArgs, stream_port: Option<u16>, record: &Path, robot: Robot) -> AnyResult<(RenderReport, Vec<Check>)> {
        // The robot mid-grid, cars ahead of it and behind (APE-24).
        let venue = &venue.clone().with_field(display.field.unwrap_or(1), Focus::Middle, venue.robots);
        let cfg: Option<ControlsConfig> = fs::read_to_string(CONFIG_PATH).ok().and_then(|s| toml::from_str(&s).ok());
        // The FFB meter shows what the configured wheel would get (nothing
        // is sent to any device).
        let ffb_scale = cfg.as_ref().map(|c| c.ffb_gain / c.base_max_torque_nm);
        let shared = Arc::new(Shared::default());
        let lock_deg = steering_lock_deg(&venue.def);
        // The FFB thread runs against a simulated wheel (no device): the
        // robot turns it, physics stamps each torque with the wheel poll it
        // read, and the writes block ~1 ms like the real base's. This times
        // the software part of input to force exactly as `drive` runs it.
        let half_rotation = (cfg.as_ref().map_or(900.0, |c| c.wheel_rotation_deg) / 2.0).to_radians();
        let wheel_axis = SimulatedAxis::default();
        // The stream starts first: its FFB lane's producer goes to the FFB
        // thread, which pushes its output there every tick.
        let mut streamer = start_stream(stream_port, true);
        let output_tap = streamer.as_mut().and_then(|s| s.take_producer(FFB_LANE));
        let ffb = Arc::new(ForceFeedback::start_simulated(FfbConfig { output_tap, ..Default::default() }, wheel_axis.clone(), SIMULATED_WRITE_TIME)?);
        let repeatable = display.repeatable;
        let physics_thread = {
            let (venue, shared, ffb, record) = (venue.clone(), Arc::clone(&shared), Arc::clone(&ffb), record.to_path_buf());
            thread::Builder::new().name("physics".into()).spawn(move || -> AnyResult<()> {
                profile::thread_name("physics");
                if let Err(e) = set_current_thread_time_critical() {
                    eprintln!("warning: could not raise thread priority: {e}");
                }
                let sleeper = PreciseSleeper::new()?;
                let device_scale = ffb_scale.unwrap_or(PREVIEW_FFB_SCALE);
                let mut car = venue.new_car();
                let mut sound_tap = SoundTap::new(&car);
                let mut tape = TapeWriter::new(&venue.replay_header("robot (drive preview)"));
                let mut pilot = robot.pilot(&venue);
                let mut field = venue.new_field(&pilot);
                let mut contact = venue.track.as_ref().map(|t| field::touching(&car, &mut field, &venue.def, t, venue.walls()));
                let mut marshal = field::marshal::Marshal::default();
                let mut field_shots = Vec::with_capacity(field.len());
                let mut field_sounds = Vec::with_capacity(field.len());
                field.snapshots(&mut field_shots);
                field.sounds(&mut field_sounds);
                publish_field(&shared, 0, &field_shots, &field_sounds);
                // On its own thread (see field.rs), but in step with the
                // frames under --repeatable.
                let mut field = {
                    let shared = Arc::clone(&shared);
                    Stepper::new(field, venue.track.as_ref(), 1.0 / f64::from(PHYSICS_HZ), repeatable, move |first, s, a| publish_field(&shared, first, s, a))?
                };
                let mut timer = LapTimer::new();
                let mut clip = ClipMeter::new();
                let mut meter = None;
                let mut race_view = None;
                let mut c = Controls::default();
                let dt = 1.0 / f64::from(PHYSICS_HZ);
                // The car where it stands, then wait for the render loop's
                // first frame: the renderer takes seconds to start (shaders,
                // sky, scenery), and a run timed from here ended that much
                // before the shots due late in it, which were dropped
                // (APE-139).
                if let Ok(mut s) = shared.snapshot.lock() {
                    *s = Snapshot::of(&car, &CarOutput::default(), &c, 0.0, &s);
                }
                while !shared.rendering.load(Ordering::SeqCst) && !shared.stop.load(Ordering::SeqCst) {
                    thread::sleep(Duration::from_millis(1));
                }
                let start = Instant::now();
                let mut steps = 0u64;
                let mut out = CarOutput::default();
                let mut row = Vec::with_capacity(telemetry_channels().len());
                let mut track_hint = None;
                let mut step_time = PhysicsStepTime::default();
                let mut stream_time = Duration::ZERO;
                // `--repeatable`: the run is this many steps, each frame's
                // asked for by the render loop (APE-148).
                let total = repeatable_steps(seconds);
                let running = |steps: u64| if repeatable { steps < total } else { start.elapsed().as_secs_f64() < seconds };
                while !shared.stop.load(Ordering::SeqCst) && running(steps) {
                    profile_frame!("physics");
                    profile_scope!("physics tick");
                    let now = Instant::now();
                    // The robot's "pedals" are read now; the wheel was polled
                    // by the FFB thread up to a tick ago.
                    let (_, wheel_stamp) = ffb.wheel_position_stamped();
                    let input_stamp = latency::oldest(wheel_stamp, latency::stamp(now));
                    if shared.reset.swap(false, Ordering::SeqCst) {
                        recover(&venue, &mut car, &mut tape, &contact);
                        pilot.reset();
                        timer.abort();
                    }
                    let target = if repeatable {
                        match shared.wanted_steps(steps) {
                            Some(wanted) => wanted.min(total),
                            None => break,
                        }
                    } else {
                        (start.elapsed().as_secs_f64() / dt) as u64
                    };
                    let busy = Instant::now();
                    while steps < target {
                        touch_before(&mut contact, &mut car);
                        race_view = race_step(&mut contact, Some(&mut pilot));
                        marshal_focus(&mut marshal, &venue, &mut car, &contact, &mut tape, &mut pilot, dt);
                        c = match &venue.track {
                            Some(track) => pilot.controls_in_traffic(track, &mut Taped { car: &mut car, tape: &mut tape }, &out, traffic(&contact), 0, dt),
                            None => {
                                let err = 15.0 - car.body_velocity().x;
                                Controls { steering_wheel_angle: 0.6, throttle: (0.5 * err).clamp(0.0, 1.0), brake: 0.0, clutch: None }
                            }
                        };
                        tape.step(&c);
                        out = car.step(&c, dt);
                        let (impulse, scrape) = touch_after(&mut contact, &mut car, &mut out, dt);
                        sound_tap.touch(impulse, scrape);
                        shared.sound.publish(sound_tap.update(&car, &out, &c, venue.track.as_deref(), dt));
                        steps += 1;
                        wheel_axis.set(-c.steering_wheel_angle / half_rotation);
                        let device = -out.steering_torque * device_scale;
                        ffb.set_torque_stamped(device, input_stamp);
                        profile_plot!("ffb command", device);
                        meter = ffb_scale.map(|scale| clip.update(-out.steering_torque * scale, dt));
                        if let Some(s) = &streamer {
                            let t0 = Instant::now();
                            let t = (now - start).as_secs_f64();
                            telemetry_row(&mut row, t, &car, &out, &c, device, venue.track.as_deref(), &mut track_hint);
                            s.push(&row);
                            stream_time += t0.elapsed();
                        }
                        if let Some(track) = &venue.track {
                            let ev = timer.update(track, car.position, Some(&wheel_contacts(&car, &out)), steps as f64 * dt);
                            for line in laps::event_lines(&ev, &timer) {
                                println!("robot {line}");
                            }
                            // The others after the robot's force went out.
                            field.stepped(track, steps, dt);
                        }
                    }
                    step_time.add(busy.elapsed());
                    if let Ok(mut s) = shared.snapshot.lock() {
                        *s = Snapshot::of(&car, &out, &c, steps as f64 * dt, &s);
                        s.hud = hud_data(&car, &out, &c, lock_deg, meter, &timer, steps as f64 * dt);
                        s.hud.race = race_view;
                        s.input_stamp = input_stamp;
                    }
                    if field.snapshots(&mut field_shots, &mut field_sounds) {
                        publish_field(&shared, 0, &field_shots, &field_sounds);
                    }
                    if repeatable {
                        // The frame waiting for these steps may go on.
                        shared.steps_done(steps);
                    } else {
                        // Paced like `drive`'s physics loop.
                        profile_scope!("physics sleep");
                        sleeper.sleep_until(now + PHYSICS_LOOP_SLEEP);
                    }
                }
                step_time.print(streamer.is_some());
                let finished = field.finish();
                let field_digest = finished.digest;
                if let Some(t) = finished.timing {
                    println!("field: {t}");
                }
                print_contact(&contact);
                print_stream_stats(streamer.as_ref());
                if streamer.is_some() && steps > 0 {
                    println!("telemetry on the physics thread: {:.0} ns per step (row + push)", stream_time.as_secs_f64() * 1e9 / steps as f64);
                }
                save_replay(tape, &car, field_digest, &record);
                Ok(())
            })?
        };
        let cfg_for_render = render_only_config(cfg.as_ref());
        // Screenshots: cockpit at 40 % of the run, chase (from 50 %) at 90 %,
        // and the car from around it in between (each waits a little for a
        // corner); with the test scene, first that from its own cameras.
        let shots: Vec<Shot> = match &display.shots {
            Some(dir) => {
                fs::create_dir_all(dir)?;
                let mut shots = Vec::new();
                if display.test_scene {
                    let anchor = test_scene::anchor(venue.track.as_deref());
                    let [wide, close, discs] = test_scene::cameras(&anchor, cfg_for_render.vertical_fov_deg.to_radians());
                    shots.push(Shot { at: 0.05 * seconds, path: dir.join("preview_test_scene.png"), view: ShotView::Fixed(wide), min_steer: 0.0, until: 0.0, wheel_left: false });
                    shots.push(Shot { at: 0.08 * seconds, path: dir.join("preview_test_scene_close.png"), view: ShotView::Fixed(close), min_steer: 0.0, until: 0.0, wheel_left: false });
                    shots.push(Shot { at: 0.09 * seconds, path: dir.join("preview_test_scene_discs.png"), view: ShotView::Fixed(discs), min_steer: 0.0, until: 0.0, wheel_left: false });
                }
                let cg = venue.def.params.mass.cg_height;
                let front_axle = venue.def.params.geometry.wheelbase * (1.0 - venue.def.params.mass.weight_front);
                let orbit = |bearing: f64, distance: f64, height: f64, target: Vec3| ShotView::Orbit { bearing, distance, height, target };
                // (from, until, min steer, name, view): fractions of the run.
                // The live camera turns to the chase view at 50 %.
                let views = [
                    (0.40, 0.49, 0.06, "preview_cockpit.png", ShotView::Live),
                    (0.52, 0.62, 0.06, "preview_front34.png", orbit(0.65, 4.6, 0.55, Vec3::new(0.2, 0.0, -0.1))),
                    (0.60, 0.70, 0.04, "preview_side.png", orbit(FRAC_PI_2, 5.2, 0.15, Vec3::new(0.0, 0.0, -0.05))),
                    (0.66, 0.78, 0.06, "preview_wheel.png", orbit(0.42, 2.5, 0.05, Vec3::new(front_axle, 0.6, 0.27 - cg))),
                    // The left front from inboard, across the nose: the
                    // brake disc inside the rim, hidden from outside.
                    (0.80, 0.80, 0.0, "preview_disc.png", orbit(-0.1, 2.2, 0.6, Vec3::new(front_axle, 0.54, 0.27 - cg))),                    (0.74, 0.86, 0.04, "preview_rear34.png", orbit(PI - 0.6, 4.4, 0.6, Vec3::new(-0.3, 0.0, -0.1))),
                    (0.90, 0.90, 0.0, "preview_chase.png", ShotView::Live),
                    // The chase view and the car from above in a tight corner.
                    (0.55, 0.97, 0.10, "preview_chase_corner.png", ShotView::Live),
                    (0.55, 0.97, 0.10, "preview_top.png", orbit(PI, 0.6, 5.5, Vec3::new(0.25, 0.0, -0.3))),
                    // From the sun's side, a little round: the car's shadow
                    // on the track beyond it, and on itself.
                    (0.45, 0.50, 0.0, "preview_shadow.png", ShotView::SunOrbit { bearing: 0.5, distance: 5.0, height: 2.2, target: Vec3::new(-0.3, 0.0, -0.3) }),
                    // The left mirror from the driver's eye, zoomed in: what
                    // is behind the car, mirrored.
                    (0.35, 0.35, 0.0, "preview_mirror.png", ShotView::Mirror(0.25)),
                    // The plank's sparks (APE-236), low from behind and from
                    // the side, the first times they fly (a car that
                    // bottoms out: the AV-21 over Cadwell's Mountain); at
                    // the end of the run if they never do.
                    (0.0, 0.99, 0.0, "preview_sparks.png", ShotView::Sparks { bearing: PI - 0.35, distance: 3.4, height: 0.25, target: Vec3::new(-0.6, 0.0, -0.25) }),
                    (0.0, 0.99, 0.0, "preview_sparks_side.png", ShotView::Sparks { bearing: FRAC_PI_2 + 0.5, distance: 3.0, height: 0.1, target: Vec3::new(-0.8, 0.0, -0.25) }),
                ];
                for (at, until, min_steer, name, view) in views {
                    shots.push(Shot { at: at * seconds, until: until * seconds, min_steer, path: dir.join(name), view, wheel_left: false });
                }
                // The cockpit with the steering wheel turned as the robot
                // drives: left past 40 deg, right past 20 deg (Apex Park's
                // right-handers are open); each taken at its end if never.
                let cockpit = [(0.15, 0.97, 0.7, true, "preview_cockpit_left.png"), (0.15, 0.97, -0.35, false, "preview_cockpit_right.png")];
                for (at, until, min_steer, wheel_left, name) in cockpit {
                    shots.push(Shot { at: at * seconds, until: until * seconds, min_steer, path: dir.join(name), view: ShotView::Cockpit, wheel_left });
                }
                // The scenery from its own cameras: the start lights from
                // the grid as the fourth column lights (the sequence starts
                // a second into the render), the pits, a tight bend's
                // barriers, the circuit from above.
                if venue.track.is_some() {
                    let view = ShotView::Scenery("preview_scenery_gantry.png");
                    shots.push(Shot { at: 4.4, until: 4.4, min_steer: 0.0, path: dir.join("preview_scenery_gantry.png"), view, wheel_left: false });
                    let names = ["preview_scenery_pits.png", "preview_scenery_bend.png", "preview_scenery_overview.png", "preview_scenery_trees.png", "preview_scenery_horizon.png", "preview_scenery_conifer.png"];
                    for (k, name) in names.into_iter().enumerate() {
                        let at = (0.10 + 0.02 * k as f64) * seconds;
                        shots.push(Shot { at, until: at, min_steer: 0.0, path: dir.join(name), view: ShotView::Scenery(name), wheel_left: false });
                    }
                }
                // And posed: the rim drawn a quarter and a half turn either
                // way, to check its sign and the spokes from the seat.
                for (k, deg) in [90, -90, 180].into_iter().enumerate() {
                    let name = format!("preview_cockpit_posed{deg:+}.png");
                    let view = ShotView::CockpitPosed(f64::from(deg).to_radians());
                    let at = (0.20 + 0.02 * k as f64) * seconds;
                    shots.push(Shot { at, until: at, min_steer: 0.0, path: dir.join(name), view, wheel_left: false });
                }
                // The hands on the rim from above the nose: at a quarter to
                // three, half way through the left hand's first regrip (40
                // deg, sliding along the rim), and shuffled round at a
                // quarter and a half turn.
                for (k, deg) in [0, 40, 90, 180].into_iter().enumerate() {
                    let name = format!("preview_hands{deg:+}.png");
                    let view = ShotView::HandsPosed(f64::from(deg).to_radians());
                    let at = (0.27 + 0.02 * k as f64) * seconds;
                    shots.push(Shot { at, until: at, min_steer: 0.0, path: dir.join(name), view, wheel_left: false });
                }
                shots
            }
            None => Vec::new(),
        };
        let render_result = render_loop(&cfg_for_render, venue, &shared, &physics_thread, display, &shots, Some(seconds));
        shared.stop.store(true, Ordering::SeqCst);
        physics_thread.join().map_err(|_| "physics thread panicked")??;
        let ffb_latency = ffb.latency();
        let ffb_stats = ffb.stats();
        drop(ffb);
        let report = render_result?;
        println!("preview ok: {:.0} fps average", report.fps);
        print_ffb_stats(&ffb_stats);
        println!("latency, input to force (simulated wheel, {} ms writes):", SIMULATED_WRITE_TIME.as_millis());
        print_ffb_latency(&ffb_latency);
        report.photon.print();
        let mut rows = ffb_measured(&ffb_latency);
        rows.extend(report.photon.measured());
        write_latency_summary(Path::new(PREVIEW_LATENCY_PATH), &rows)?;
        let budget = display.gpu_budget.map_or_else(Budget::default, |frame_ms| Budget { frame_ms });
        let checks = match &report.gpu {
            Some(g) => budget.check(g.frame_p99_ms, [g.shadow_ms, g.mirror_ms, g.scene_ms, g.effects_ms, g.depth_ms, g.ao_ms, g.ssr_ms, g.post_ms]),
            None => Vec::new(),
        };
        if checks.is_empty() {
            println!("gpu budget: not checked (no GPU timestamps)");
        } else {
            println!("gpu budget ({:.3} ms per frame at p99, half a {:.0} Hz frame; passes their share on the mean):", budget.frame_ms, crate::quality::TARGET_HZ);
            for c in &checks {
                println!("{}", c.line());
            }
            write_budget_csv(Path::new(PREVIEW_GPU_PATH), &checks)?;
        }
        Ok((report, checks))
    }

    /// Where the preview writes its GPU budget lines, and the bench its
    /// table.
    const PREVIEW_GPU_PATH: &str = "out/drive/preview_gpu.csv";
    const BENCH_PATH: &str = "out/drive/bench.csv";
    /// The bench's window (three 1920x1080 screens side by side) and field.
    const BENCH_SIZE: (u32, u32) = (5760, 1080);
    const BENCH_FIELD: usize = 24;

    fn write_budget_csv(path: &Path, checks: &[Check]) -> AnyResult<()> {
        if let Some(dir) = path.parent() {
            fs::create_dir_all(dir)?;
        }
        let mut w = BufWriter::new(File::create(path)?);
        writeln!(w, "check,statistic,measured_ms,budget_ms,verdict")?;
        for c in checks {
            writeln!(w, "{},{},{:.4},{:.4},{}", c.name, c.statistic, c.measured, c.limit, if c.pass() { "PASS" } else { "FAIL" })?;
        }
        w.flush()?;
        Ok(())
    }

    /// An error naming every check over budget: a run that does not hold
    /// the rig's frame rate fails, loudly.
    fn budget_verdict(checks: &[Check]) -> AnyResult<()> {
        let over: Vec<String> = checks.iter().filter(|c| !c.pass()).map(|c| format!("{} {:.3} > {:.3} ms", c.name, c.measured, c.limit)).collect();
        if over.is_empty() { Ok(()) } else { Err(format!("GPU over budget: {}", over.join(", ")).into()) }
    }

    /// The scene pass per draw group: each group's GPU time per frame over
    /// all views, and with `--count-pixels` the pixels it shades.
    fn print_scene_profile(p: &SceneProfile, size: (u32, u32)) {
        let screen = f64::from(size.0) * f64::from(size.1) * 1e-6;
        let total: f64 = p.group_ms.iter().sum();
        let counted = p.group_pixels_m.iter().any(|&m| m > 0.0);
        println!("gpu scene by group ({} frames, {:.3} ms in all{}):", p.frames, total, if counted { "; pixels shaded per frame, per screen pixel" } else { "" });
        for (k, name) in SCENE_GROUPS.iter().enumerate() {
            let (ms, mpx) = (p.group_ms[k], p.group_pixels_m[k]);
            print!("  {name:<9} {ms:.3} ms {:>4.1} %", 100.0 * ms / total.max(1e-9));
            if counted {
                print!("  {mpx:6.2} M px  {:.2} x screen", mpx / screen);
            }
            println!();
        }
    }

    /// Where the bench writes the scene pass by group.
    const BENCH_SCENE_PATH: &str = "out/drive/bench_scene.csv";

    /// A sky the bench runs every preset under: its name, date and local
    /// time.
    struct BenchSky {
        name: &'static str,
        date: &'static str,
        time: &'static str,
    }

    /// The bench's skies (APE-141): the default June afternoon; January's
    /// low sun (13.6 deg up at Brands Hatch: long shadows through every
    /// cascade, bare trees), which the June bench never saw; a summer
    /// evening's (about 9 deg up, from the west-north-west). The first
    /// [`BENCH_DEFAULT_SKIES`] run unless `--skies` names others; `--date`,
    /// `--time` or `--sun` run that sky alone.
    const BENCH_SKIES: [BenchSky; 3] = [
        BenchSky { name: "june", date: "06-20", time: "14:00" },
        BenchSky { name: "january", date: "01-15", time: "14:00" },
        BenchSky { name: "evening", date: "06-20", time: "20:00" },
    ];
    const BENCH_DEFAULT_SKIES: usize = 2;

    /// The skies `--skies` names (a comma list or `all`), the default ones
    /// without it, or none (the command line's own sky) when it set the
    /// date, time or sun.
    fn bench_skies(display: &DisplayArgs) -> AnyResult<Vec<&'static BenchSky>> {
        let by_hand = display.date.is_some() || display.time.is_some() || display.sun.is_some();
        match display.skies.as_deref() {
            None if by_hand => Ok(Vec::new()),
            Some(_) if by_hand => Err("bench: --skies or --date/--time/--sun, not both".into()),
            None => Ok(BENCH_SKIES[..BENCH_DEFAULT_SKIES].iter().collect()),
            Some("all") => Ok(BENCH_SKIES.iter().collect()),
            Some(list) => list
                .split(',')
                .map(|n| {
                    BENCH_SKIES.iter().find(|s| s.name == n.trim()).ok_or_else(|| {
                        let names: Vec<&str> = BENCH_SKIES.iter().map(|s| s.name).collect();
                        format!("bench: no sky {n:?} (--skies takes {} or all)", names.join(", ")).into()
                    })
                })
                .collect(),
        }
    }

    /// `bench --lap`: a run is the robot's slowest lap in the library and
    /// this long for the standing start and the first stretch [s].
    const LAP_START: f64 = 10.0;
    /// Where `bench --lap` writes its stretches.
    const BENCH_LAP_PATH: &str = "out/drive/bench_lap.csv";

    /// How long `bench --lap` runs on `venue`'s track [s]: a whole lap.
    fn lap_seconds(venue: &Venue) -> AnyResult<f64> {
        let id = venue.track_id.as_deref().ok_or("bench --lap needs a track from the library (its robot_lap)")?;
        let lib = apex_track::TrackLibrary::load(Path::new("data"))?;
        let [_, slowest] = lib.get(id).and_then(|e| e.robot_lap).ok_or_else(|| format!("bench --lap: {id} has no robot_lap in the library"))?;
        Ok(slowest + LAP_START)
    }

    /// `bench --lap`'s stretches: each run's slowest, the high preset's
    /// side by side per sky, and all of them in [`BENCH_LAP_PATH`].
    fn print_lap_stretches(runs: &[(&str, Quality, RenderReport, Vec<Check>)]) -> AnyResult<()> {
        println!("\nwhole lap in {STRETCH:.0} s stretches (GPU ms per frame, mean over the stretch):");
        println!("  slowest stretch per run:");
        let mut csv = String::from("sky,quality,t_start_s,t_end_s,s_start_m,s_end_m,frames,gpu_frame_ms,shadows_ms,shadow_car_ms,shadow_track_ms,shadow_circuit_ms,scene_ms\n");
        for (sky, quality, r, _) in runs {
            for x in &r.stretches {
                csv += &format!(
                    "{sky},{},{:.2},{:.2},{:.0},{:.0},{},{:.4},{:.4},{:.4},{:.4},{:.4},{:.4}\n",
                    quality.name(),
                    x.t[0],
                    x.t[1],
                    x.s[0],
                    x.s[1],
                    x.frames,
                    x.frame_ms,
                    x.shadow_ms,
                    x.cascade_ms[0],
                    x.cascade_ms[1],
                    x.cascade_ms[2],
                    x.scene_ms
                );
            }
            let mean = r.gpu.map_or(0.0, |g| g.frame_ms);
            if let Some(w) = r.stretches.iter().max_by(|a, b| a.frame_ms.total_cmp(&b.frame_ms)) {
                println!(
                    "    {sky:<8} {:<7} {:>4.0}-{:<4.0} s  {:>5.0}-{:<5.0} m  frame {:.3} (run {mean:.3})  shadows {:.3} (car {:.3} track {:.3} circuit {:.3})  scene {:.3}",
                    quality.name(),
                    w.t[0],
                    w.t[1],
                    w.s[0],
                    w.s[1],
                    w.frame_ms,
                    w.shadow_ms,
                    w.cascade_ms[0],
                    w.cascade_ms[1],
                    w.cascade_ms[2],
                    w.scene_ms
                );
            }
        }
        let high: Vec<&(&str, Quality, RenderReport, Vec<Check>)> = runs.iter().filter(|r| r.1 == Quality::High).collect();
        if let Some(first) = high.first() {
            print!("  high, by stretch (frame / shadows / scene):\n    t [s]     s [m]     ");
            for (sky, ..) in &high {
                print!("  {sky:<20}");
            }
            println!();
            for (k, x) in first.2.stretches.iter().enumerate() {
                print!("    {:>3.0}-{:<4.0}  {:>5.0}-{:<5.0}", x.t[0], x.t[1], x.s[0], x.s[1]);
                for (_, _, r, _) in &high {
                    match r.stretches.get(k) {
                        Some(y) => print!("  {:.3} {:.3} {:.3}  ", y.frame_ms, y.shadow_ms, y.scene_ms),
                        None => print!("  {:<20}", "-"),
                    }
                }
                println!();
            }
        }
        fs::write(BENCH_LAP_PATH, csv)?;
        println!("bench stretches: {BENCH_LAP_PATH}");
        Ok(())
    }

    /// The preview on triple screens with a full field, once per quality
    /// preset, low to high, under each of the bench's skies, and a table of
    /// what each measured.
    fn bench(venue: &Venue, seconds: f64, display: &DisplayArgs, record: &Path, robot: Robot) -> AnyResult<()> {
        if venue.track.is_none() {
            return Err("drive bench needs a track (the field drives on it)".into());
        }
        let seconds = if display.lap { lap_seconds(venue)? } else { seconds };
        // (the sky's name, its display args): the command line's own sky
        // alone when it set one.
        let skies: Vec<(&str, DisplayArgs)> = match bench_skies(display)? {
            v if v.is_empty() => vec![("custom", display.clone())],
            v => v.iter().map(|s| (s.name, DisplayArgs { date: Some(s.date.into()), time: Some(s.time.into()), ..display.clone() })).collect(),
        };
        let mut runs = Vec::new();
        for (sky, sky_args) in &skies {
            for quality in Quality::ALL {
                let args = DisplayArgs {
                    quality: Some(quality),
                    triple: true,
                    size: Some(display.size.unwrap_or(BENCH_SIZE)),
                    field: Some(display.field.unwrap_or(BENCH_FIELD)),
                    shots: None,
                    sound: sound::SoundArgs { enabled: false, ..display.sound },
                    ..sky_args.clone()
                };
                println!("\n=== bench: {} quality, {sky} sky ===", quality.name());
                let (report, checks) = preview(venue, seconds, &args, None, record, robot)?;
                runs.push((*sky, quality, report, checks));
            }
        }
        let (w, h) = runs[0].2.size;
        println!(
            "\nbench: {}, triple screens {w}x{h}, {} cars, {seconds:.0} s per preset and sky (GPU ms per frame, mean unless marked; shadows split by cascade):",
            venue.track_id.as_deref().unwrap_or("track"),
            runs[0].2.field
        );
        println!("  sky      sun   quality  fps   frame  p99    max    shadows car   track circuit mirrors scene  effects depth  AO     SSR    post   draws  M tris  cpu p99  budget");
        let mut csv = String::from(
            "sky,sun_elevation_deg,quality,width,height,cars,fps,gpu_frame_ms,gpu_p50_ms,gpu_p99_ms,gpu_max_ms,shadows_ms,shadow_car_ms,shadow_track_ms,shadow_circuit_ms,mirrors_ms,scene_ms,effects_ms,depth_ms,ao_ms,ssr_ms,post_ms,draws,shadow_draws,triangles,cpu_p50_ms,cpu_p99_ms,cars_full,cars_mid,cars_far,budget\n",
        );
        let mut failed = Vec::new();
        for (sky, quality, r, checks) in &runs {
            let verdict = if checks.is_empty() {
                "n/a"
            } else if checks.iter().all(Check::pass) {
                "PASS"
            } else {
                failed.push(format!("{} ({sky})", quality.name()));
                "FAIL"
            };
            let g = r.gpu.unwrap_or_default();
            let c = g.cascade_ms;
            let d = r.draws;
            println!(
                "  {:<8} {:>4.1}  {:<7} {:>4.0}  {:.3}  {:.3}  {:.3}  {:.3}   {:.3} {:.3} {:.3}   {:.3}   {:.3}  {:.3}   {:.3}  {:.3}  {:.3}  {:.3}  {:>5.0}  {:>6.2}  {:.2}     {verdict}",
                sky,
                r.sun_elevation_deg,
                quality.name(),
                r.fps,
                g.frame_ms,
                g.frame_p99_ms,
                g.frame_max_ms,
                g.shadow_ms,
                c[0],
                c[1],
                c[2],
                g.mirror_ms,
                g.scene_ms,
                g.effects_ms,
                g.depth_ms,
                g.ao_ms,
                g.ssr_ms,
                g.post_ms,
                d.draws,
                d.triangles / 1e6,
                r.cpu_ms.1
            );
            csv += &format!(
                "{sky},{:.1},{},{},{},{},{:.1},{:.4},{:.4},{:.4},{:.4},{:.4},{:.4},{:.4},{:.4},{:.4},{:.4},{:.4},{:.4},{:.4},{:.4},{:.4},{:.0},{:.0},{:.0},{:.3},{:.3},{:.2},{:.2},{:.2},{verdict}\n",
                r.sun_elevation_deg,
                quality.name(),
                r.size.0,
                r.size.1,
                r.field,
                r.fps,
                g.frame_ms,
                g.frame_p50_ms,
                g.frame_p99_ms,
                g.frame_max_ms,
                g.shadow_ms,
                c[0],
                c[1],
                c[2],
                g.mirror_ms,
                g.scene_ms,
                g.effects_ms,
                g.depth_ms,
                g.ao_ms,
                g.ssr_ms,
                g.post_ms,
                d.draws,
                d.shadow_draws,
                d.triangles,
                r.cpu_ms.0,
                r.cpu_ms.1,
                r.field_lods[0],
                r.field_lods[1],
                r.field_lods[2]
            );
        }
        fs::create_dir_all("out/drive")?;
        fs::write(BENCH_PATH, csv)?;
        println!("bench table: {BENCH_PATH}");
        if display.lap {
            print_lap_stretches(&runs)?;
        }
        if runs.iter().any(|r| r.2.scene_profile.is_some()) {
            let counted = runs.iter().any(|r| r.2.scene_profile.is_some_and(|p| p.group_pixels_m.iter().any(|&m| m > 0.0)));
            println!("\nscene pass by group (GPU ms per frame, all views{}):", if counted { "; M pixels shaded" } else { "" });
            print!("  sky      quality ");
            for name in SCENE_GROUPS {
                print!(" {name:>9}");
            }
            println!();
            let mut csv = String::from("sky,quality,group,ms,pixels_m\n");
            for (sky, quality, r, _) in &runs {
                let Some(p) = r.scene_profile else { continue };
                print!("  {sky:<8} {:<7} ", quality.name());
                for (k, name) in SCENE_GROUPS.iter().enumerate() {
                    print!(" {:>9.3}", p.group_ms[k]);
                    csv += &format!("{sky},{},{name},{:.4},{:.3}\n", quality.name(), p.group_ms[k], p.group_pixels_m[k]);
                }
                if counted {
                    print!("\n  {:<16} ", "");
                    for m in p.group_pixels_m {
                        print!(" {:>8.2}M", m);
                    }
                }
                println!();
            }
            fs::write(BENCH_SCENE_PATH, csv)?;
            println!("scene by group: {BENCH_SCENE_PATH}");
        }
        if failed.is_empty() { Ok(()) } else { Err(format!("GPU over budget at {} quality", failed.join(", ")).into()) }
    }

    /// A config for the render loop when no wheel is driven (preview,
    /// replay): the field of view and `[display]` from config/controls.toml
    /// if there is one, nothing else.
    fn render_only_config(cfg: Option<&ControlsConfig>) -> ControlsConfig {
        ControlsConfig {
            wheel_device: String::new(),
            pedal_device: String::new(),
            wheel_rotation_deg: 900.0,
            base_max_torque_nm: 1.0,
            ffb_gain: 0.0,
            ffb_max_output: 0.0,
            ffb_damping: None,
            vertical_fov_deg: cfg.map_or(default_fov(), |c| c.vertical_fov_deg),
            brake_long_pedal: false,
            brake_pedal_reserve: default_pedal_reserve(),
            abs: true,
            traction_control: true,
            stability_control: true,
            throttle: PedalAxis { axis: 0, released: 0.0, pressed: 1.0 },
            brake: PedalAxis { axis: 0, released: 0.0, pressed: 1.0 },
            clutch: None,
            buttons: ButtonMap::default(),
            shifter: None,
            display: cfg.map(|c| c.display.clone()).unwrap_or_default(),
            dash: DashConfig { enabled: false },
            audio: cfg.map(|c| c.audio.clone()).unwrap_or_default(),
            menu_buttons: None,
        }
    }

    /// A replay being played into a car: the tape's commands and controls,
    /// the car, and lap timing as the session had it.
    struct Playback<'a> {
        player: replay::Player<'a>,
        venue: &'a Venue,
        dt: f64,
        car: Car,
        out: CarOutput,
        controls: Controls,
        timer: LapTimer,
        /// The other cars, driven again from their setup (APE-27), and
        /// their contacts with the recorded car (APE-28).
        field: Field,
        contact: Option<FocusContact>,
        /// The last step's contact impulse and friction power, for the
        /// sound.
        touch: (f64, f64),
        /// The race, as the recorded car saw it.
        race: Option<race::RaceView>,
    }

    impl<'a> Playback<'a> {
        fn new(tape: &'a Tape, venue: &'a Venue) -> Self {
            let mut field = if venue.field > 1 { venue.new_field(&venue.robots.pilot(venue)) } else { Field::default().racing(venue.race, venue.number()) };
            let car = venue.new_car();
            let contact = venue.track.as_ref().map(|t| field::touching(&car, &mut field, &venue.def, t, venue.walls()));
            Self {
                player: tape.player(),
                venue,
                dt: tape.header.dt,
                car,
                out: CarOutput::default(),
                controls: Controls::default(),
                timer: LapTimer::new(),
                field,
                contact,
                touch: (0.0, 0.0),
                race: None,
            }
        }

        /// Steps played so far.
        fn steps(&self) -> u64 {
            self.player.steps()
        }

        fn time(&self) -> f64 {
            self.steps() as f64 * self.dt
        }

        /// One recorded step; false at the end of the tape. Timing events
        /// come back as console lines.
        fn step(&mut self, lines: &mut Vec<String>) -> bool {
            let resets = self.player.resets();
            let venue = self.venue;
            let Some(c) = self.player.next_step(&mut self.car, |old| venue.reset_car(old)) else {
                return false;
            };
            if self.player.resets() != resets {
                self.timer.abort();
                lines.push("-- reset --".into());
            }
            self.controls = c;
            touch_before(&mut self.contact, &mut self.car);
            self.race = race_step(&mut self.contact, None);
            self.out = self.car.step(&c, self.dt);
            self.touch = touch_after(&mut self.contact, &mut self.car, &mut self.out, self.dt);
            if let Some(track) = &self.venue.track {
                let t = self.time();
                let ev = self.timer.update(track, self.car.position, Some(&wheel_contacts(&self.car, &self.out)), t);
                lines.extend(laps::event_lines(&ev, &self.timer));
                self.field.step(track, self.dt);
            }
            true
        }

        /// Whether the car, and the other cars, ended where the recording
        /// did. Err if not.
        fn verdict(&self, tape: &Tape) -> AnyResult<String> {
            let car = self.car_verdict(tape)?;
            let ended = tape.end.is_some_and(|e| self.steps() >= e.steps);
            match (tape.field_digest, self.field.is_empty()) {
                (Some(want), false) if ended => {
                    let got = self.field.digest();
                    if got == want {
                        Ok(format!("{car}; the {} other cars too (field digest {got:016x})", self.field.len()))
                    } else {
                        Err(format!("replay DIVERGED: the other cars' digest {got:016x}, recording ended at {want:016x} (the car itself: {car})").into())
                    }
                }
                (None, false) if ended => Ok(format!("{car}; the {} other cars were not recorded at the end (nothing to compare)", self.field.len())),
                _ => Ok(car),
            }
        }

        /// The recorded car's part of [`Self::verdict`].
        fn car_verdict(&self, tape: &Tape) -> AnyResult<String> {
            let digest = self.car.state_digest();
            match tape.end {
                Some(e) if self.steps() < e.steps => {
                    Ok(format!("stopped after {} of {} steps: nothing to compare", self.steps(), e.steps))
                }
                Some(e) if digest == e.digest => Ok(format!(
                    "ends bit-identical to the recording: state digest {digest:016x} after {} steps ({:.3} s)",
                    e.steps,
                    self.time()
                )),
                Some(e) => Err(format!(
                    "replay DIVERGED: state digest {digest:016x} after {} steps, recording ended at {:016x} \
                     (different build, or changed car, tire or track data?)",
                    self.steps(),
                    e.digest
                )
                .into()),
                None => Ok(format!(
                    "the file has no end marker (session cut short): {} steps played, state digest {digest:016x}",
                    self.steps()
                )),
            }
        }
    }

    /// `drive audio [SECONDS]`: the robot drives headless for SECONDS and its
    /// sound goes to a WAV file, with the other cars' (`--field`, APE-26)
    /// as heard from its seat, or from trackside at `listen_at` [m along
    /// the lap], 6 m beyond the left edge, facing the track (the robot's
    /// own car then one of the field heard from there).
    fn render_robot_audio(venue: &Venue, seconds: f64, robot: Robot, out_path: &Path, volume: f32, listen_at: Option<f64>) -> AnyResult<()> {
        let track = venue.track.as_ref().ok_or("drive audio needs a track")?;
        let mut car = venue.new_car();
        let mut tape = TapeWriter::new(&venue.replay_header("robot (drive audio)"));
        let mut pilot = robot.pilot(venue);
        let mut field = venue.new_field(&pilot);
        let mut contact = venue.track.as_ref().map(|t| field::touching(&car, &mut field, &venue.def, t, venue.walls()));
        let mut tap = SoundTap::new(&car);
        let dt = 1.0 / f64::from(PHYSICS_HZ);
        let block = sound::block_steps(dt);
        let mut out = CarOutput::default();
        let mut frames = Vec::with_capacity((seconds / dt) as usize);
        let mut others: Vec<Vec<apex_audio::OtherCar>> = Vec::new();
        // The cars' numbers in `others` order: the field's, then this car's
        // when it is heard from trackside.
        let mut numbers: Vec<u32> = field.rivals.iter().map(|r| r.number).collect();
        let trackside = listen_at.map(|at| {
            let st = track.stations()[track.station_index(at)];
            let p = st.centre + st.left * (st.half_width + 6.0) + Vec3::new(0.0, 0.0, 1.2);
            let face = -st.left;
            let v = |x: Vec3| [x.x, x.y, x.z];
            numbers.push(venue.number());
            apex_audio::Listener { position: v(p), forward: v(face), left: v(st.tangent), velocity: [0.0; 3] }
        });
        if let Some(at) = listen_at {
            println!("listening from trackside at s = {:.0} m, 6 m beyond the left edge", at.rem_euclid(track.length()));
        }
        let peak = sound::peak_torque(&car);
        let mut focus_impacts = 0.0;
        let mut marshal = field::marshal::Marshal::default();
        let mut timer = LapTimer::new();
        for step in 0..(seconds / dt) as u64 {
            touch_before(&mut contact, &mut car);
            race_step(&mut contact, Some(&mut pilot));
            marshal_focus(&mut marshal, venue, &mut car, &contact, &mut tape, &mut pilot, dt);
            let c = pilot.controls_in_traffic(track, &mut Taped { car: &mut car, tape: &mut tape }, &out, traffic(&contact), 0, dt);
            tape.step(&c);
            out = car.step(&c, dt);
            let (impulse, scrape) = touch_after(&mut contact, &mut car, &mut out, dt);
            tap.touch(impulse, scrape);
            focus_impacts += impulse;
            let mut frame = *tap.update(&car, &out, &c, Some(track), dt);
            field.step(track, dt);
            if let Some(l) = trackside {
                // Trackside: this car is one of the field, nothing on board.
                frame = apex_audio::AudioFrame { stalled: true, listener: l, ..Default::default() };
            }
            frames.push(frame);
            if (step as usize + 1).is_multiple_of(block) {
                let mut cars = Vec::with_capacity(field.len() + 1);
                field.sounds(&mut cars);
                if trackside.is_some() {
                    cars.push(sound::other_car(&car, &out, &c, peak, focus_impacts));
                }
                others.push(cars);
            }
            let ev = timer.update(track, car.position, Some(&wheel_contacts(&car, &out)), (step + 1) as f64 * dt);
            for line in laps::event_lines(&ev, &timer) {
                println!("robot {line}");
            }
        }
        let samples = write_audio(&frames, &others, dt, volume, out_path)?;
        if trackside.is_none() {
            print_plank_scrapes(&frames, &others, &samples, dt, volume);
        }
        if trackside.is_some() {
            print_passes(&frames, &others, &numbers, &samples, block as f64 * dt);
        } else if !field.is_empty() {
            // On board: what the field adds to the car's own sound.
            let alone = sound::render(&frames, &[], dt, volume);
            let rms = |x: &[f32]| (x.iter().map(|v| f64::from(*v).powi(2)).sum::<f64>() / x.len().max(1) as f64).sqrt();
            println!("field: {} other cars heard from the seat add {:+.1} dB to the car's own sound (RMS over the run)", field.len(), 20.0 * (rms(&samples) / rms(&alone).max(1e-9)).log10());
        }
        if let Some(t) = field.timing() {
            println!("field physics: {t}");
        }
        Ok(())
    }

    /// The plank scraping in `drive audio` (APE-236): each scrape (blocks
    /// of the sound in which the skids' friction energy grew; a gap under
    /// 0.1 s joins two) with its time, length and friction energy, and how
    /// much louder the sound is over it than the same run rendered without
    /// the plank. Nothing for a car that never touched.
    fn print_plank_scrapes(frames: &[apex_audio::AudioFrame], others: &[Vec<apex_audio::OtherCar>], samples: &[f32], dt: f64, volume: f32) {
        let block = sound::block_steps(dt);
        let energy: Vec<f64> = frames.chunks(block).map(|c| c.last().map_or(0.0, |f| f.plank_energy)).collect();
        if energy.last().is_none_or(|&e| e <= 0.0) {
            return;
        }
        let quiet: Vec<apex_audio::AudioFrame> = frames.iter().map(|f| apex_audio::AudioFrame { plank_energy: 0.0, ..*f }).collect();
        let without = sound::render(&quiet, others, dt, volume);
        let per_block = samples.len() / energy.len().max(1);
        let rms = |x: &[f32], from: usize, to: usize| {
            let x = &x[from * per_block..(to * per_block).min(x.len())];
            (x.iter().map(|v| f64::from(*v).powi(2)).sum::<f64>() / x.len().max(1) as f64).sqrt()
        };
        let block_time = block as f64 * dt;
        let gap = (0.1 / block_time).ceil() as usize;
        let mut scrapes: Vec<(usize, usize)> = Vec::new();
        for k in 0..energy.len() {
            if energy[k] > if k == 0 { 0.0 } else { energy[k - 1] } {
                match scrapes.last_mut() {
                    Some(s) if k <= s.1 + gap => s.1 = k + 1,
                    _ => scrapes.push((k, k + 1)),
                }
            }
        }
        println!("plank: scraped {} times, {:.1} kJ of friction all told", scrapes.len(), energy.last().unwrap_or(&0.0) / 1e3);
        for &(a, b) in &scrapes {
            let e = energy[b - 1] - if a == 0 { 0.0 } else { energy[a - 1] };
            // Over the scrape and the touchdown's thud after it.
            let to = (b + 2).min(energy.len());
            let louder = 20.0 * (rms(samples, a, to) / rms(&without, a, to).max(1e-9)).log10();
            println!("  at {:.2} s for {:.0} ms: {:.0} J, the sound {louder:+.1} dB over the run without the plank", a as f64 * block_time, (b - a) as f64 * block_time * 1e3, e);
        }
    }

    /// The other cars as heard in `drive audio --field`: for each time a car
    /// comes within 25 m of the listener, when, how close, its level then
    /// over the run's quietest second, and its Doppler ratio a second
    /// before and after; and how much the field adds to the whole.
    fn print_passes(frames: &[apex_audio::AudioFrame], others: &[Vec<apex_audio::OtherCar>], numbers: &[u32], samples: &[f32], block_time: f64) {
        use apex_audio::field::Placement;
        let listener = |k: usize| frames[((k + 1) * frames.len() / others.len()).min(frames.len()) - 1].listener;
        let place = |k: usize, car: usize| others[k].get(car).map(|c| Placement::of(&listener(k), c));
        // RMS of the blocks in [from, to).
        let per_block = samples.len() / others.len().max(1);
        let rms = |from: usize, to: usize| {
            let x = &samples[from.min(others.len()) * per_block..to.min(others.len()) * per_block];
            (x.iter().map(|v| f64::from(*v).powi(2)).sum::<f64>() / x.len().max(1) as f64).sqrt()
        };
        let second = (1.0 / block_time).round() as usize;
        let quietest = (0..others.len().saturating_sub(second)).step_by(second / 4).map(|k| rms(k, k + second)).fold(f64::INFINITY, f64::min);
        let db = |x: f64| 20.0 * (x / quietest.max(1e-9)).log10();
        println!("passes (within 25 m of the listener; level over the quietest second, {:.1} dBFS):", 20.0 * quietest.max(1e-9).log10());
        let cars = others.iter().map(Vec::len).max().unwrap_or(0);
        let mut passes = 0;
        for car in 0..cars {
            let mut k = 1;
            while k + 1 < others.len() {
                let d = |k: usize| place(k, car).map_or(f64::INFINITY, |p| p.distance);
                if d(k) < 25.0 && d(k) <= d(k - 1) && d(k) < d(k + 1) {
                    let at = k as f64 * block_time;
                    let before = place(k.saturating_sub(second), car).map_or(1.0, |p| p.doppler);
                    let after = place((k + second).min(others.len() - 1), car).map_or(1.0, |p| p.doppler);
                    let level = rms(k.saturating_sub(second / 10), k + second / 10);
                    if passes < 40 {
                        println!(
                            "  #{:<2} at {:6.2} s, {:4.1} m: {:+5.1} dB, Doppler {:.3} before, {:.3} after",
                            numbers.get(car).copied().unwrap_or(0),
                            at,
                            d(k),
                            db(level),
                            before,
                            after
                        );
                    }
                    passes += 1;
                    k += second;
                }
                k += 1;
            }
        }
        println!("  {passes} passes in all");
    }

    /// `drive audio FILE [SECONDS]`: a recorded session's sound to a WAV file.
    fn render_replay_audio(path: &Path, seconds: Option<f64>, out_path: &Path, volume: f32) -> AnyResult<()> {
        let tape = Tape::read(path)?;
        let venue = Venue::from_replay(&tape.header, Path::new("data"))?;
        if let Some(w) = track_mismatch(&tape.header, &venue) {
            eprintln!("warning: {w}");
        }
        let mut pb = Playback::new(&tape, &venue);
        let mut tap = SoundTap::new(&pb.car);
        let limit = seconds.map_or(u64::MAX, |s| (s / pb.dt) as u64);
        let mut frames = Vec::new();
        let mut lines = Vec::new();
        while pb.steps() < limit && pb.step(&mut lines) {
            lines.clear();
            tap.touch(pb.touch.0, pb.touch.1);
            frames.push(*tap.update(&pb.car, &pb.out, &pb.controls, venue.track.as_deref(), pb.dt));
        }
        write_audio(&frames, &[], pb.dt, volume, out_path).map(|_| ())
    }

    fn write_audio(frames: &[apex_audio::AudioFrame], others: &[Vec<apex_audio::OtherCar>], dt: f64, volume: f32, path: &Path) -> AnyResult<Vec<f32>> {
        let wall = Instant::now();
        let (samples, peak) = sound::render_wav(frames, others, dt, volume, path)?;
        let squeal = frames.iter().filter(|f| f.tires.iter().any(|t| t.slip_power > 3_000.0)).count();
        let kerb = frames.iter().filter(|f| f.tires.iter().any(|t| t.ground == apex_audio::Ground::Kerb)).count();
        let slip = {
            let mut p: Vec<f64> = frames.iter().flat_map(|f| f.tires.iter().map(|t| t.slip_power)).collect();
            p.sort_by(f64::total_cmp);
            let q = |x: f64| p.get(((p.len() as f64 - 1.0) * x) as usize).copied().unwrap_or(0.0);
            format!("p50 {:.0} / p90 {:.0} / p99 {:.0} / max {:.0} W", q(0.5), q(0.9), q(0.99), q(1.0))
        };
        println!(
            "audio: {} ({:.1} s, peak {:.2}, rendered in {:.2} s); squeal on {:.0} % of steps, kerbs {:.0} %; tire friction power {slip}",
            path.display(),
            frames.len() as f64 * dt,
            peak,
            wall.elapsed().as_secs_f64(),
            100.0 * squeal as f64 / frames.len().max(1) as f64,
            100.0 * kerb as f64 / frames.len().max(1) as f64,
        );
        Ok(samples)
    }

    /// The `count` hardest slides of a session, at least `gap` s apart: (time
    /// [s], peak tire friction power [W]), in time order. Plays the tape
    /// through once, headless.
    fn hardest_slides(tape: &Tape, venue: &Venue, count: usize, gap: f64) -> Vec<(f64, f64)> {
        let mut pb = Playback::new(tape, venue);
        let mut lines = Vec::new();
        let mut power = Vec::new();
        while pb.step(&mut lines) {
            lines.clear();
            power.push((pb.time(), pb.out.corners.iter().map(|c| c.wheel.slip_power).fold(0.0, f64::max)));
        }
        let mut order: Vec<usize> = (0..power.len()).collect();
        order.sort_by(|&a, &b| power[b].1.total_cmp(&power[a].1));
        let mut picked: Vec<(f64, f64)> = Vec::new();
        for i in order {
            if picked.len() == count || power[i].1 <= 0.0 {
                break;
            }
            if picked.iter().all(|p| (p.0 - power[i].0).abs() >= gap) {
                picked.push(power[i]);
            }
        }
        picked.sort_by(|a, b| a.0.total_cmp(&b.0));
        picked
    }

    /// `drive replay FILE`: a recorded session played into a fresh car,
    /// shown like the preview (or `headless`). No devices, no force
    /// feedback.
    fn play(path: &Path, headless: bool, speed: f64, display: &DisplayArgs, stream_port: Option<u16>) -> AnyResult<()> {
        let tape = Tape::read(path)?;
        let h = &tape.header;
        let venue = Venue::from_replay(h, Path::new("data"))?;
        let duration = tape.steps() as f64 * h.dt / speed.max(1e-3);
        println!(
            "replay {}: {} steps ({:.1} s) by {}, {} bytes",
            path.display(),
            tape.steps(),
            tape.steps() as f64 * h.dt,
            h.source,
            tape.size_bytes()
        );
        println!(
            "  car {}, {}; air {:.0} degC, road {:.0} degC, tires {}, brakes {}{}{}",
            h.car,
            match &venue.track {
                Some(t) => format!("{} [{}] ({})", t.name(), h.track_id.as_deref().or(h.track.as_deref()).unwrap_or("?"), surface_text(t)),
                None => "proving ground".into(),
            },
            h.air - ZERO_CELSIUS,
            h.road - ZERO_CELSIUS,
            if h.warm_tires { "warm" } else { "at ambient" },
            if h.warm_brakes { "warm" } else { "at ambient" },
            if h.thermal_grip { "" } else { " (grip not affected)" },
            if h.auto_start { "" } else { ", no auto-start" },
        );
        if h.cold_engine {
            println!("  engine started cold, at the air's temperature");
        }
        if venue.new_car().state_digest() != h.start_digest {
            println!("  WARNING: the car as set up now differs from the recording's (changed car or tire data?): it will not replay exactly");
        }
        if let Some(w) = track_mismatch(h, &venue) {
            println!("  WARNING: {w}");
        }
        if headless {
            let wall = Instant::now();
            let mut pb = Playback::new(&tape, &venue);
            let mut lines = Vec::new();
            while pb.step(&mut lines) {
                for line in lines.drain(..) {
                    println!("  {line}");
                }
            }
            println!("{:.0} s played in {:.2} s", pb.time(), wall.elapsed().as_secs_f64());
            println!("{}", pb.verdict(&tape)?);
            return Ok(());
        }

        // Screenshots: the car from behind and above just after each of
        // the hardest slides (at least 3 s apart), looking over its marks.
        let shots: Vec<Shot> = match &display.shots {
            Some(dir) => {
                fs::create_dir_all(dir)?;
                hardest_slides(&tape, &venue, 6, 3.0)
                    .into_iter()
                    .filter(|&(t, _)| t + 0.6 < duration * speed)
                    .enumerate()
                    .map(|(k, (t, power))| {
                        let at = (t + 0.6) / speed.max(1e-3);
                        println!("  shot {}: slide of {:.0} kW at {t:.1} s", k + 1, power / 1e3);
                        let view = ShotView::Orbit { bearing: PI, distance: 9.0, height: 7.0, target: Vec3::ZERO };
                        Shot { at, until: at, min_steer: 0.0, path: dir.join(format!("replay_slide_{}.png", k + 1)), view, wheel_left: false }
                    })
                    .collect()
            }
            None => Vec::new(),
        };
        let cfg: Option<ControlsConfig> = fs::read_to_string(CONFIG_PATH).ok().and_then(|s| toml::from_str(&s).ok());
        let device_scale = cfg.as_ref().map_or(PREVIEW_FFB_SCALE, |c| c.ffb_gain / c.base_max_torque_nm);
        let shared = Arc::new(Shared::default());
        if venue.field > 1 {
            // Any car in the field can be followed (APE-27).
            shared.can_follow.store(true, Ordering::SeqCst);
            println!("  {} cars: Left/Right arrows follow the previous/next car", venue.field);
            if let Some(n) = display.follow {
                shared.follow.store(n, Ordering::SeqCst);
            }
        }
        let lock_deg = steering_lock_deg(&venue.def);
        let physics_thread = {
            let (venue, shared) = (venue.clone(), Arc::clone(&shared));
            thread::Builder::new().name("physics".into()).spawn(move || -> AnyResult<()> {
                profile::thread_name("physics");
                let sleeper = PreciseSleeper::new()?;
                let mut pb = Playback::new(&tape, &venue);
                let (mut field_shots, mut field_sounds) = (Vec::new(), Vec::new());
                let mut sound_tap = SoundTap::new(&pb.car);
                let streamer = start_stream(stream_port, false);
                let mut row = Vec::with_capacity(telemetry_channels().len());
                let mut track_hint = None;
                let mut lines = Vec::new();
                let mut ended: Option<Instant> = None;
                // The replay's clock [s]: it stands while paused (P), and
                // F5 plays the session again from the start (APE-42).
                let (mut played, mut last) = (0.0, Instant::now());
                while !shared.stop.load(Ordering::SeqCst) {
                    let now = Instant::now();
                    if !shared.paused.load(Ordering::SeqCst) {
                        played += (now - last).as_secs_f64() * speed;
                    }
                    last = now;
                    if shared.restart.swap(false, Ordering::SeqCst) {
                        println!("replay: from the start");
                        pb = Playback::new(&tape, &venue);
                        sound_tap = SoundTap::new(&pb.car);
                        (played, ended) = (0.0, None);
                    }
                    if let Some(at) = ended {
                        // Hold the last frame a moment, then close.
                        if at.elapsed() > Duration::from_secs(1) {
                            break;
                        }
                    } else {
                        let target = (played / pb.dt) as u64;
                        while pb.steps() < target {
                            if !pb.step(&mut lines) {
                                ended = Some(now);
                                break;
                            }
                            sound_tap.touch(pb.touch.0, pb.touch.1);
                            shared.sound.publish(sound_tap.update(&pb.car, &pb.out, &pb.controls, venue.track.as_deref(), pb.dt));
                            for line in lines.drain(..) {
                                println!("replay {line}");
                            }
                            if let Some(s) = &streamer {
                                let device = -pb.out.steering_torque * device_scale;
                                let t = pb.time();
                                telemetry_row(&mut row, t, &pb.car, &pb.out, &pb.controls, device, venue.track.as_deref(), &mut track_hint);
                                s.push(&row);
                            }
                        }
                    }
                    if let Ok(mut s) = shared.snapshot.lock() {
                        *s = Snapshot::of(&pb.car, &pb.out, &pb.controls, pb.time(), &s);
                        s.hud = hud_data(&pb.car, &pb.out, &pb.controls, lock_deg, None, &pb.timer, pb.time());
                        s.hud.race = pb.race;
                        s.hud.paused = shared.paused.load(Ordering::SeqCst);
                        s.input_stamp = latency::stamp(now);
                    }
                    if !pb.field.is_empty() {
                        pb.field.snapshots(&mut field_shots);
                        pb.field.sounds(&mut field_sounds);
                        publish_field(&shared, 0, &field_shots, &field_sounds);
                    }
                    sleeper.sleep_until(now + PHYSICS_LOOP_SLEEP);
                }
                print_stream_stats(streamer.as_ref());
                println!("{}", pb.verdict(&tape)?);
                Ok(())
            })?
        };
        let render_result = render_loop(&render_only_config(cfg.as_ref()), &venue, &shared, &physics_thread, display, &shots, None);
        shared.stop.store(true, Ordering::SeqCst);
        physics_thread.join().map_err(|_| "physics thread panicked")??;
        let report = render_result?;
        println!("render: {:.0} fps average", report.fps);
        Ok(())
    }

    /// The FFB chain's latency against its targets.
    fn print_ffb_latency(l: &FfbLatency) {
        println!("  {}", latency::INPUT_TO_FORCE.report(&l.input_to_write));
        println!("  {}", latency::SET_TO_FORCE.report(&l.set_to_write));
    }

    /// What the render loop measured.
    #[derive(Debug)]
    struct RenderReport {
        fps: f64,
        photon: PhotonMeter,
        /// GPU time per frame and per pass (None without timestamps).
        gpu: Option<GpuTimes>,
        /// The scene pass per draw group (None without timestamps).
        scene_profile: Option<SceneProfile>,
        draws: DrawStats,
        /// The render thread's time per frame, from the swapchain's go to
        /// the frame submitted [ms]: median, 99th percentile.
        cpu_ms: (f64, f64),
        /// Cars on the track, the driven one's included, and the others
        /// drawn per frame at each level of detail (mean): full, mid, far.
        field: usize,
        field_lods: [f64; 3],
        /// The window's size [px].
        size: (u32, u32),
        /// The sun's elevation [deg].
        sun_elevation_deg: f64,
        /// The run in stretches of [`STRETCH`] (`bench --lap`; else none).
        stretches: Vec<Stretch>,
    }

    /// `bench --lap` times its runs in stretches this long [s].
    const STRETCH: f64 = 2.0;

    /// A stretch of a run (`bench --lap`, APE-144): when, where on the
    /// lap, and the GPU's mean time per frame over its frames shown.
    #[derive(Debug, Clone, Copy)]
    struct Stretch {
        /// Seconds into the run at its start and end.
        t: [f64; 2],
        /// Distance along the lap at its start and end [m].
        s: [f64; 2],
        frames: u64,
        frame_ms: f64,
        shadow_ms: f64,
        cascade_ms: [f64; 3],
        scene_ms: f64,
    }

    impl Stretch {
        /// From the renderer's running means at its start (`a`) and end
        /// (`b`); None if no frame came back in between.
        fn between(t: [f64; 2], s: [f64; 2], a: &GpuTimes, b: &GpuTimes) -> Option<Self> {
            let frames = b.frames.checked_sub(a.frames).filter(|&n| n > 0)?;
            let n = frames as f64;
            // Means times frames are sums (the shadow pass's and its
            // cascades' are over the frames that drew them: all of them,
            // with shadows on).
            let mean = |f: fn(&GpuTimes) -> f64| (f(b) * b.frames as f64 - f(a) * a.frames as f64) / n;
            let cascade = |k: usize| (b.cascade_ms[k] * b.frames as f64 - a.cascade_ms[k] * a.frames as f64) / n;
            Some(Self {
                t,
                s,
                frames,
                frame_ms: mean(|g| g.frame_ms),
                shadow_ms: mean(|g| g.shadow_ms),
                cascade_ms: [cascade(0), cascade(1), cascade(2)],
                scene_ms: mean(|g| g.scene_ms),
            })
        }
    }

    /// Input to photon, measured on the render thread: each frame carries
    /// the input stamp of the physics snapshot it drew; DXGI's frame
    /// statistics say at which vblank each presented frame was shown.
    /// What happens after the vblank (scanout down to a given row, the
    /// monitor's own processing, pixel response) needs a camera or photodiode.
    #[derive(Debug, Default)]
    struct PhotonMeter {
        log: PresentLog,
        refresh: RefreshEstimate,
        input_to_present: Histogram,
        present_to_vblank: Histogram,
        input_to_vblank: Histogram,
        /// Frames presented.
        frames: u64,
    }

    impl PhotonMeter {
        /// Frame presented (`render` returned) drawing state with `input_stamp`.
        fn presented(&mut self, present_id: Option<u32>, input_stamp: u64, timing: Option<PresentTiming>) {
            let presented = latency::now();
            self.frames += 1;
            self.input_to_present.record_between(input_stamp, presented);
            if let Some(id) = present_id {
                self.log.presented(id, input_stamp, presented);
            }
            if let Some(t) = timing {
                let ago = u64::try_from(t.displayed_ago.as_nanos()).unwrap_or(u64::MAX);
                let vblank = latency::now().saturating_sub(ago).max(1);
                self.refresh.update(t.sync_refresh_count, vblank);
                if let Some(d) = self.log.displayed(t.present_count, vblank) {
                    if let Some(x) = d.present_to_vblank {
                        self.present_to_vblank.record(x);
                    }
                    if let Some(x) = d.input_to_vblank {
                        self.input_to_vblank.record(x);
                    }
                }
            }
        }

        /// The summary file's rows (input -> vblank only once the refresh
        /// period is known: its target depends on it).
        fn measured(&self) -> Vec<Measured> {
            let mut rows = vec![Measured::targeted(latency::INPUT_TO_PRESENT, self.input_to_present.summary())];
            if let Some(refresh) = self.refresh.period() {
                rows.push(Measured::targeted(latency::input_to_vblank(refresh), self.input_to_vblank.summary()));
                rows.push(Measured::untargeted("present -> vblank", self.present_to_vblank.summary()));
            }
            rows
        }

        fn print(&self) {
            println!("latency, input to photon ({} frames):", self.frames);
            println!("  {}", latency::INPUT_TO_PRESENT.report(&self.input_to_present.summary()));
            match self.refresh.period() {
                Some(refresh) => {
                    let vblank = self.input_to_vblank.summary();
                    println!("  {}", latency::input_to_vblank(refresh).report(&vblank));
                    println!(
                        "       {:<22} {}   [refresh {:.2} ms, {:.0} Hz; {} of {} frames matched]",
                        "present -> vblank",
                        self.present_to_vblank.summary(),
                        refresh.as_secs_f64() * 1e3,
                        1.0 / refresh.as_secs_f64(),
                        vblank.count,
                        self.frames
                    );
                }
                None => println!("  n/a  input -> vblank: no DXGI frame statistics (try fullscreen, F11)"),
            }
            println!("       (photon = vblank + scanout to the row + the monitor's processing: measure on the rig)");
        }
    }

    /// Simulated force writes block this long (Alpha EVO, measured).
    const SIMULATED_WRITE_TIME: Duration = Duration::from_millis(1);
    /// Physics loop pacing: sleep this long after each pass.
    const PHYSICS_LOOP_SLEEP: Duration = Duration::from_micros(500);
    /// Device units per N m in the preview without a config (gain 1 on a
    /// 10 N m base).
    const PREVIEW_FFB_SCALE: f64 = 0.1;

    #[cfg(test)]
    mod photon_tests {
        use super::*;

        #[test]
        fn photon_meter_matches_frames_without_statistics() {
            let mut m = PhotonMeter::default();
            let input = latency::now();
            m.presented(Some(1), input, None);
            assert_eq!(m.frames, 1);
            assert_eq!(m.input_to_present.count(), 1);
            assert_eq!(m.input_to_vblank.count(), 0);
            // DXGI reports frame 1 shown just now.
            let t = PresentTiming { present_count: 1, sync_refresh_count: 10, displayed_ago: Duration::ZERO };
            m.presented(Some(2), latency::now(), Some(t));
            assert_eq!(m.input_to_vblank.count(), 1);
            assert!(m.input_to_vblank.summary().p50 >= m.present_to_vblank.summary().p50);
        }
    }

    /// Main thread: window, renderer, keys. Returns the average frame rate.
    /// `shots`: PNG screenshots to take. `preview_seconds`: the preview's
    /// run, which shows the start sequence a second in and turns to the
    /// chase camera halfway, both on this loop's clock: the one the shots
    /// are timed on. The physics clock starts about a second earlier (the
    /// scenery and track maps build in between), so a switch timed there
    /// beat the cockpit shot due just before it (APE-112).
    /// The numbers of the cars in the field as last published.
    fn field_numbers(shared: &Shared) -> Vec<u32> {
        shared.field.lock().map(|f| f.iter().map(|s| s.number).collect()).unwrap_or_default()
    }

    /// The car to follow after `now` (by number), next up or down the
    /// numbers of `own` and `others`, round the ends.
    fn next_followed(own: u32, others: Vec<u32>, now: u32, up: bool) -> u32 {
        let mut all = others;
        all.push(own);
        all.sort_unstable();
        all.dedup();
        let now = if now == 0 { own } else { now };
        let i = all.iter().position(|&n| n == now).unwrap_or(0);
        let n = all.len();
        all[if up { (i + 1) % n } else { (i + n - 1) % n }]
    }

    /// The HUD for a followed car: what its snapshot tells (no lap
    /// times or pedals: those are the recorded car's).
    fn followed_hud(s: &Snapshot) -> HudData {
        HudData {
            speed_kmh: s.orientation.inverse_rotate(s.velocity).x * 3.6,
            gear: s.gear,
            rpm: s.rpm,
            rev_limit: s.rev_limit,
            steering_deg: s.steering_wheel_angle.to_degrees(),
            ..HudData::default()
        }
    }

    fn render_loop(
        cfg: &ControlsConfig,
        venue: &Venue,
        shared: &Shared,
        physics_thread: &thread::JoinHandle<impl Send>,
        args: &DisplayArgs,
        shots: &[Shot],
        preview_seconds: Option<f64>,
    ) -> AnyResult<RenderReport> {
        let display = args.apply(cfg.display.clone());
        let triple = if display.triple_screen.enabled { Some(display.triple_screen.geometry()?) } else { None };
        let (ww, wh) = args.size.unwrap_or((1600, 900));
        let mut window = Window::new("apex-sim", ww, wh)?;
        window.set_fullscreen_spans_all_monitors(triple.is_some() && display.triple_screen.span_all_monitors);
        let (w, h) = window.client_size();
        let options = RenderOptions { count_scene_pixels: args.count_pixels, ..display.render_options() };
        let preset = display.preset();
        // Startup times [s]: the renderer, the track's surfaces uploaded,
        // the scenery built and uploaded, the car and cockpit, the wait for
        // the texture sets.
        let startup = Instant::now();
        // The photo-scanned texture sets (when there are any) are decoded
        // and mipped on a thread while the renderer starts and the scenery
        // is built: about 1.5 s for the four sets, which held up startup
        // (APE-93).
        let textures = (args.textures.as_deref() != Some("none")).then(|| {
            let root = args.textures.clone();
            thread::spawn(move || crate::textures::surface_textures(root.as_deref().map(Path::new)))
        });
        // The track's sky is worked out and uploaded while the renderer
        // starts.
        let place = Place::of(Path::new("data"), venue.track_id.as_deref())?;
        let (sky, from) = display.sky.settings(&place)?;
        let mut renderer = Renderer::with_sky(window.hwnd(), w, h, &options, &sky)?;
        let renderer_new = startup.elapsed().as_secs_f64();
        println!("startup: Renderer::new: {}", renderer.startup_steps());
        let (mut track_upload, mut scenery_build, mut scenery_upload) = (0.0, 0.0, 0.0);
        // The weather: the track's water (the physics' wetness; the proving
        // ground's from --wet) and the rain.
        let wetness = venue.track.as_ref().map_or(venue.wet.unwrap_or(0.0), |t| t.conditions().wetness);
        let weather = Weather { wetness: wetness as f32, rain: display.sky.rain as f32 };
        println!(
            "sky: sun {:.1} deg up at bearing {:.0} deg ({from}), {:.0} % cloud, {:.0} km visibility{}; track {}, rain {:.2}",
            sky.sun_elevation.to_degrees(),
            (sky.sun_bearing.to_degrees() - place.true_north_deg).rem_euclid(360.0),
            100.0 * sky.cloud_cover,
            sky.visibility / 1000.0,
            if sky.sun_elevation < 0.0 { "; the sun is down (night is not modelled: the sky goes dark)" } else { "" },
            if wetness > 0.0 { format!("wetness {wetness:.2}") } else { "dry".into() },
            display.sky.rain
        );
        // Sound lives as long as the window; dropping it stops the stream.
        // The config's volume unless --volume set one.
        let sound_args = if args.volume_set { args.sound } else { sound::SoundArgs { volume: cfg.audio.volume as f32, ..args.sound } };
        let audio = sound::start_output(Arc::clone(&shared.sound), Arc::clone(&shared.field_sound), sound_args);
        println!(
            "display: {} quality: MSAA {}x, shadows {}, AO {}, wet reflections {}, {}x anisotropic, scenery detail {:.2}, car detail {:.2}; HUD {}, auto exposure {}, {}",
            display.quality.name(),
            renderer.msaa_samples(),
            if renderer.shadows() { format!("on ({} texels)", renderer.shadow_map_size()) } else { "off".into() },
            if renderer.ambient_occlusion() { "on" } else { "off" },
            if renderer.reflections() { "on" } else { "off" },
            options.anisotropy,
            options.detail_distance,
            preset.car_detail,
            if display.hud { "on" } else { "off" },
            if renderer.auto_exposure().is_some() { "on" } else { "off" },
            match &triple {
                Some(t) => format!(
                    "triple screen ({:.0} deg wide; centre screen {:.0} deg tall at 16:9, {:.0} deg up to {:.0} deg down)",
                    t.horizontal_fov(16.0 / 9.0).to_degrees(),
                    2.0 * (0.5 * t.screen_width / (16.0 / 9.0) / t.distance).atan().to_degrees(),
                    ((0.5 * t.screen_width / (16.0 / 9.0) - t.eye_height) / t.distance).atan().to_degrees(),
                    ((0.5 * t.screen_width / (16.0 / 9.0) + t.eye_height) / t.distance).atan().to_degrees()
                ),
                None => format!("single screen, {:.0} deg vertical FOV", cfg.vertical_fov_deg),
            }
        );
        let mut skid_marks = None;
        let mut track_maps = None;
        let boxes = match &venue.track {
            Some(track) => {
                let meshes = scene::track_meshes(track);
                let uploading = Instant::now();
                renderer.add_static_meshes(&meshes)?;
                track_upload = uploading.elapsed().as_secs_f64();
                // The ground and rubber maps take a while on a long track
                // (the racing line): built alongside and uploaded there,
                // laid when ready.
                let (shared_track, def, packer) = (Arc::clone(track), venue.def.clone(), renderer.packer());
                let (tx, rx) = std::sync::mpsc::channel();
                thread::Builder::new().name("track maps".into()).spawn(move || {
                    let built = Instant::now();
                    let (ground, rubber) = surface::track_maps(&shared_track, &def);
                    let packed = ground.as_ref().map(|m| packer.pack_ground_map(m)).transpose().and_then(|g| Ok((g, packer.pack_track_map(&rubber)?)));
                    let _ = tx.send((packed, built.elapsed()));
                })?;
                track_maps = Some(rx);
                let (front, rear) = (venue.def.front_tire.structure.tread_width, venue.def.rear_tire.structure.tread_width);
                skid_marks = Some(surface::SkidMarks::new([front, front, rear, rear]));
                Vec::new()
            }
            None => scene::proving_ground(),
        };
        // The scenery round the track: placed and measured (see
        // `apex_track::scenery`), baked into static meshes.
        let scenery = match &venue.track {
            Some(track) => {
                let built = Instant::now();
                let file = match &venue.track_file {
                    Some(f) => apex_track::Scenery::load_file(Path::new("data"), f)?,
                    None => apex_track::scenery::SceneryFile::default(),
                };
                // The trees as they are on the sky's date (midsummer if
                // it does not parse; the sky has said why already).
                let season = DateTime::parse(&display.sky.date, &display.sky.time, DEFAULT_YEAR)
                    .map_or_else(|_| Season::default(), |t| Season::new(t.month, t.day, place.location[0]));
                let mut placed = apex_track::Scenery::build(track, &file);
                if let Some(f) = &venue.track_file {
                    placed = placed.with_far(Path::new("data"), f, &file)?;
                }
                let meshes = SceneryMeshes::build(track, placed, season);
                scenery_build = built.elapsed().as_secs_f64();
                let uploading = Instant::now();
                renderer.add_static_meshes(&meshes.statics)?;
                renderer.set_ground_level(meshes.horizon.plane_level());
                scenery_upload = uploading.elapsed().as_secs_f64();
                let sc = &meshes.scenery;
                println!(
                    "scenery: {} trees ({}), {} buildings, {} grandstands, {} barriers ({:.1} km), {} marshal posts, {} braking boards{}{}: {} static meshes, {:.2} M triangles over all levels of detail, built in {:.0} ms",
                    sc.trees.len(),
                    if sc.measured_trees { "LiDAR" } else { "placed" },
                    sc.buildings.len(),
                    sc.grandstands.len(),
                    sc.barriers.len(),
                    sc.barriers.iter().map(|b| b.points.windows(2).map(|w| (w[1] - w[0]).length()).sum::<f64>()).sum::<f64>() / 1e3,
                    sc.marshal_posts.len(),
                    sc.brake_boards.len(),
                    if sc.pits.is_some() { ", pits" } else { "" },
                    if sc.gantry.is_some() { ", start gantry" } else { "" },
                    meshes.statics.len(),
                    meshes.triangles as f64 / 1e6,
                    built.elapsed().as_secs_f64() * 1e3
                );
                let far = &meshes.horizon;
                let hedges = format!("{} hedgerows, {} trees", far.hedgerows.len(), far.hedgerows.iter().map(|g| g.trees.len()).sum::<usize>() + far.trees.len());
                let land = match &far.measured {
                    Some(m) => {
                        let e = m.extent();
                        let treed = m.land.canopy.iter().filter(|&&c| c > 0.0).count() as f64 / m.land.canopy.len() as f64;
                        let roads: f64 = m.land.roads.iter().map(|r| r.line.windows(2).map(|s| (s[1][0] - s[0][0]).hypot(s[1][1] - s[0][1])).sum::<f64>()).sum();
                        format!(
                            "measured, {:.1} x {:.1} km at {} m ({:.0} % under trees), {hedges}, {} buildings, {:.0} km of major roads, the plane beyond at {:.0} m",
                            (e[2] - e[0]) / 1e3,
                            (e[3] - e[1]) / 1e3,
                            m.land.cell,
                            100.0 * treed,
                            m.land.buildings.len(),
                            roads / 1e3,
                            m.level
                        )
                    }
                    None => {
                        let woods = far.fields.iter().filter(|f| f.land == apex_track::horizon::Land::Wood).count();
                        format!("{} fields ({woods} woods), {hedges} out to {:.0} km", far.fields.len(), apex_track::horizon::RADIUS / 1e3)
                    }
                };
                println!("far land: {land}; the season: day {:.0}, leaves {:.0} %", season.day, 100.0 * season.leaf());
                let lamp = renderer.add_mesh(&SceneryMeshes::lamp_mesh())?;
                Some((meshes, lamp))
            }
            None => None,
        };
        let scenery_cameras = match (&scenery, &venue.track) {
            (Some((m, _)), Some(track)) => m.cameras(track, cfg.vertical_fov_deg.to_radians()),
            _ => Vec::new(),
        };
        let mut new_marks = Vec::new();
        let test_scene = if args.test_scene {
            Some(test_scene::TestScene::new(&mut renderer, test_scene::anchor(venue.track.as_deref()))?)
        } else {
            None
        };
        let shape = CarShape::new(&venue.def);
        let car_started = Instant::now();
        let model = CarModel::new(&venue.def);
        let mut wheel_effects = WheelEffects::new([model.radius[0], model.radius[0], model.radius[1], model.radius[1]], display.quality);
        // Every car's race number in the field (APE-25).
        let mut car = CarMeshes::new(&mut renderer, model, venue.field as u32)?;
        // Rain lights on in the wet.
        car.set_rain_light(wetness > 0.0 || display.sky.rain > 0.0);
        let cockpit = CockpitMeshes::new(&mut renderer, venue.def.params.engine.rev_limit_rpm, venue.def.params.mass.cg_height, venue.def.params.gearbox.ratios.len(), Some(car.cockpit_layers()))?;
        let car_done = car_started.elapsed().as_secs_f64();
        // The texture sets, decoded meanwhile: the time still waited for them.
        let textures_started = Instant::now();
        if let Some(job) = textures
            && let Some(t) = job.join().map_err(|_| "loading the texture sets panicked")?
        {
            renderer.set_surface_textures(t)?;
        }
        println!(
            "startup: Renderer::new {:.0} ms, track surfaces uploaded in {:.0} ms, scenery built in {:.0} ms and uploaded in {:.0} ms, car and cockpit {:.0} ms, texture sets waited for {:.0} ms; {:.0} ms in all",
            renderer_new * 1e3,
            track_upload * 1e3,
            scenery_build * 1e3,
            scenery_upload * 1e3,
            car_done * 1e3,
            textures_started.elapsed().as_secs_f64() * 1e3,
            startup.elapsed().as_secs_f64() * 1e3
        );
        let mut meshes = Vec::new();
        // The other cars on the track (`--field`, APE-24), as physics
        // publishes them.
        let field_cars = venue.field;
        if let (None, Some(n)) = (&venue.track, args.field)
            && n > 1
        {
            println!("field: only on a track; the proving ground has the one car");
        }
        if field_cars > 1 {
            println!("field: {field_cars} cars from a staggered grid, this car in slot {} (simulated, robots driving)", venue.grid_slot.map_or(1, |k| k + 1));
        }
        let mut ghosts: Vec<Snapshot> = Vec::with_capacity(field_cars);
        let mut lod_counts = [0u64; 3];
        let mut cpu_ms: Vec<f32> = Vec::new();
        let mut shot_cpu_ms: Vec<f32> = Vec::new();
        let fov = cfg.vertical_fov_deg.to_radians();
        // The TV cameras (APE-42): an outside view, so `chase` stays set.
        let (mut chase, mut tv) = match args.camera.as_deref() {
            Some("chase") => (true, false),
            Some("tv") => (true, true),
            _ => (false, false),
        };
        let mut tv_cameras = venue.track.as_ref().map(|t| crate::tv::TvCameras::new(t));
        let mut chase_from = preview_seconds.map(|s| 0.5 * s);
        let mut head = Head::new(display.head_movement);
        let start = Instant::now();
        shared.rendering.store(true, Ordering::SeqCst);
        let mut overlay = Overlay::new();
        let mut taken = vec![false; shots.len()];
        let mut pending_shot: Option<&Shot> = None;
        let mut photon = PhotonMeter::default();
        // `bench --lap`: the run in stretches, and where the current one
        // began (seconds in, lap distance, the GPU's running means).
        let mut stretches = Vec::new();
        let mut stretch_from: Option<(f64, f64, GpuTimes)> = None;
        let mut lap_hint = None;
        // How long a frame is seen [s], for the spokes' blur: the time
        // between frames, smoothed.
        let mut shutter = 1.0 / 240.0;
        let mut last_frame: Option<Instant> = None;
        // `preview --repeatable` (APE-148): the run's physics steps, frame
        // k showing the car after k * REPEATABLE_FRAME_STEPS of them and
        // this loop's clock simulated time, so the shots (timed on it) and
        // everything that moves with time (the spokes' blur, the spray,
        // rain, the exposure adapting) come out the same every run.
        let lockstep = preview_seconds.filter(|_| args.repeatable).map(repeatable_steps);
        let frame_time = REPEATABLE_FRAME_STEPS as f64 / f64::from(PHYSICS_HZ);
        let mut frame = 0u64;
        if lockstep.is_some() {
            shutter = frame_time;
            renderer.set_fixed_frame_time(Some(frame_time));
            println!(
                "repeatable: physics in lockstep with the frames, {:.0} frames per simulated second; shots on simulated time",
                1.0 / frame_time
            );
        }

        profile::thread_name("render");
        'frames: loop {
            profile_frame!();
            profile_scope!("render frame");
            if !window.pump() || console::stop_requested() {
                break;
            }
            // When the run is over, any shot still waiting (its corner never
            // came, or its time had not come when physics stopped) is taken
            // before leaving. In lockstep, the run is over once a frame has
            // asked for its last step.
            let wanted = lockstep.map(|total| (frame * REPEATABLE_FRAME_STEPS).min(total));
            let finished = physics_thread.is_finished() || lockstep.is_some_and(|total| frame * REPEATABLE_FRAME_STEPS >= total);
            let elapsed = if lockstep.is_some() { frame as f64 * frame_time } else { start.elapsed().as_secs_f64() };
            frame += 1;
            if let Some(w) = wanted {
                shared.want_steps(w);
            }
            if finished && pending_shot.is_none() && taken.iter().all(|&t| t) {
                break;
            }
            for key in window.take_keys() {
                match key {
                    keys::ESCAPE => break 'frames,
                    keys::F11 => window.toggle_fullscreen()?,
                    // Cockpit, chase, TV (on a track), cockpit.
                    keys::C => {
                        (chase, tv) = match (chase, tv) {
                            (false, _) => (true, false),
                            (true, false) if tv_cameras.is_some() => (true, true),
                            _ => (false, false),
                        };
                    }
                    keys::P => {
                        let paused = !shared.paused.fetch_xor(true, Ordering::SeqCst);
                        println!("{}", if paused { "-- paused --" } else { "-- going on --" });
                    }
                    keys::F5 => shared.restart.store(true, Ordering::SeqCst),
                    keys::R => shared.reset.store(true, Ordering::SeqCst),
                    keys::S => shared.start.store(true, Ordering::SeqCst),
                    keys::UP => {
                        shared.shift_up.fetch_add(1, Ordering::SeqCst);
                    }
                    keys::DOWN => {
                        shared.shift_down.fetch_add(1, Ordering::SeqCst);
                    }
                    keys::LEFT | keys::RIGHT if shared.can_follow.load(Ordering::SeqCst) => {
                        let follow = next_followed(venue.number(), field_numbers(shared), shared.follow.load(Ordering::SeqCst), key == keys::RIGHT);
                        shared.follow.store(follow, Ordering::SeqCst);
                        println!("following #{follow}");
                    }
                    _ => {}
                }
            }
            // The preview's second half from the chase camera.
            if chase_from.is_some_and(|t| elapsed >= t) {
                chase_from = None;
                chase = !chase;
            }
            if let Some((w, h)) = window.take_resize() {
                renderer.resize(w, h)?;
            }
            // Wait for the swapchain first, then take the newest physics
            // state: taken before the wait, it was up to a refresh old by
            // the time the frame was drawn (input -> present 5.0 ms at
            // 240 Hz in `drive preview`, now 1.3 ms).
            {
                profile_scope!("wait for swapchain");
                renderer.wait_for_frame();
            }
            if lockstep.is_some() {
                shared.wait_for_steps(|| physics_thread.is_finished())?;
            }
            let cpu_start = Instant::now();
            // In lockstep the first frame waits for the maps: laid a few
            // frames in, by when they were ready, they lit those frames
            // differently from run to run (the exposure carried it on).
            let maps = match &track_maps {
                Some(rx) if lockstep.is_some() => rx.recv().ok(),
                Some(rx) => rx.try_recv().ok(),
                None => None,
            };
            if let Some((packed, took)) = maps {
                let (ground, rubber) = packed?;
                if let Some(map) = ground {
                    renderer.set_packed_ground_map(map);
                }
                renderer.set_packed_track_map(rubber);
                track_maps = None;
                println!("track surface: ground and rubber maps built in {:.0} ms", took.as_secs_f64() * 1e3);
            }
            let mut snap = Snapshot { number: venue.number(), ..*shared.snapshot.lock().map_err(|_| "snapshot lock poisoned")? };
            // The other cars; following one of them (a replay), it is the
            // car in view and the recorded car one of the others.
            if field_cars > 1 {
                if let Ok(f) = shared.field.lock() {
                    ghosts.clear();
                    ghosts.extend_from_slice(&f);
                }
                let follow = shared.follow.load(Ordering::SeqCst);
                if let Some(k) = ghosts.iter().position(|g| g.number == follow && follow != snap.number) {
                    let own = snap;
                    snap = ghosts[k];
                    snap.hud = followed_hud(&snap);
                    ghosts[k] = own;
                }
            }
            if let (Some(marks), Some(track)) = (&mut skid_marks, &venue.track) {
                new_marks.clear();
                marks.update(track, &snap.wheels, &mut new_marks);
                renderer.add_decals(&new_marks);
            }
            // In lockstep a frame is seen for its fixed step.
            let now = Instant::now();
            if let Some(t) = last_frame.replace(now)
                && lockstep.is_none()
            {
                shutter += 0.1 * ((now - t).as_secs_f64().clamp(1.0 / 480.0, 1.0 / 30.0) - shutter);
            }
            let head_pose = head.update(&snap);
            let mut camera = match (&mut tv_cameras, tv) {
                (Some(cams), true) => cams.camera(venue.track.as_deref().expect("TV cameras on a track"), snap.position),
                _ if chase => shape.chase_camera(&snap, fov),
                _ => shape.cockpit_camera(&snap, fov, head_pose),
            };
            meshes.clear();
            if let Some(t) = &test_scene {
                meshes.extend(t.instances(if lockstep.is_some() { elapsed } else { start.elapsed().as_secs_f64() }));
            }
            if let Some((sc, lamp)) = &scenery {
                // A race's own lights; else the preview runs the start
                // sequence once, a second in.
                let lights = match snap.hud.race {
                    Some(r) => r.lights,
                    None if preview_seconds.is_some() => StartLights::sequence(elapsed - 1.0),
                    None => StartLights::default(),
                };
                sc.light_instances(*lamp, lights, &mut meshes);
            }
            let car_from = meshes.len();
            car.instances(&snap, shutter, &mut meshes);
            let mirrors = car.mirrors(&snap);
            cockpit.instances(&snap, &mut meshes);
            let (w, h) = renderer.size();
            overlay.clear();
            if display.hud {
                let (x0, hw) = if triple.is_some() { (w as f32 / 3.0, w as f32 / 3.0) } else { (0.0, w as f32) };
                hud::build(&mut overlay, &snap.hud, x0, hw, h as f32);
            }
            // A scenery view this track does not have is skipped.
            for (i, s) in shots.iter().enumerate() {
                if let ShotView::Scenery(name) = s.view
                    && !scenery_cameras.iter().any(|c| c.0 == name)
                {
                    taken[i] = true;
                }
            }
            if pending_shot.is_none()
                && let Some(i) = (0..shots.len()).find(|&i| {
                    let s = &shots[i];
                    let ready = match s.view {
                        ShotView::Sparks { .. } => wheel_effects.sparks_behind(&snap, SPARKS_BEHIND) >= SPARKS_SHOT,
                        _ => s.steered(&snap),
                    };
                    !taken[i] && (finished || (elapsed >= s.at && (ready || elapsed >= s.until)))
                })
            {
                renderer.request_screenshot();
                pending_shot = Some(&shots[i]);
                taken[i] = true;
            }
            // Triple screens: each third of the window is one monitor (not
            // for a shot from its own camera, see `frame_screens`).
            let screens = frame_screens(triple, pending_shot.map(|s| s.view), f64::from(w) / 3.0 / f64::from(h));
            // A shot from a fixed camera: this one frame is drawn from it.
            if let Some(c) = pending_shot.and_then(|s| s.view.camera(&shape, &snap, fov, renderer.sun(), head_pose)) {
                camera = c;
            }
            if let Some(&Shot { view: ShotView::Scenery(name), .. }) = pending_shot
                && let Some((_, c)) = scenery_cameras.iter().find(|c| c.0 == name)
            {
                camera = *c;
            }
            // A posed cockpit shot: this one frame's steering wheel (and the
            // driver's hands on it) is set to the shot's angle (the rest of
            // the car as it is).
            if let Some(angle) = pending_shot.and_then(|s| s.view.posed()) {
                meshes.truncate(car_from);
                let posed = Snapshot { steering_wheel_angle: angle, ..snap };
                car.instances(&posed, shutter, &mut meshes);
                cockpit.instances(&posed, &mut meshes);
            }
            // The other cars, each at the level of detail its distance from
            // this frame's camera calls for (the view's pixels per radian:
            // the centre screen's on triple screens).
            if field_cars > 1 {
                let pixels_per_radian = match &screens {
                    Some(s) => 0.5 * f64::from(h) * s[1].eye_distance() / s[1].half_height,
                    None => 0.5 * f64::from(h) / (0.5 * camera.vertical_fov).tan(),
                };
                for g in &ghosts {
                    let lod = Lod::pick((g.position - camera.position).length(), pixels_per_radian, preset.car_detail);
                    lod_counts[lod as usize] += 1;
                    car.instances_at(g, shutter, lod, false, &mut meshes);
                }
            }
            // What every car's wheels throw, the budget split by distance
            // from this frame's camera.
            wheel_effects.update(venue.track.as_deref(), wetness, std::iter::once(&snap).chain(&ghosts), camera.position, camera.orientation.rotate(Vec3::X));

            // The view: through the visor in the cockpit, riding with the car
            // unless a fixed camera took over.
            let view = pending_shot.map(|s| s.view);
            let visor = view.map_or(!chase, |v| v.visor() || (matches!(v, ShotView::Live) && !chase));
            let moving = view.is_none_or(|v| v.moves_with_the_car());
            profile_scope!("render submit");
            renderer.render(&Scene {
                camera,
                boxes: &boxes,
                meshes: &meshes,
                paved_ground: venue.track.is_none(),
                screens: screens.as_ref().map_or(&[], |s| s.as_slice()),
                overlay: &overlay,
                // The finest shadow cascade follows the car.
                shadow_focus: Some(snap.position),
                effects: Effects {
                    weather,
                    time: snap.time,
                    camera_velocity: if moving { snap.velocity } else { Vec3::ZERO },
                    visor,
                    particles: wheel_effects.particles(),
                    mirrors: &mirrors,
                },
            })?;
            // A screenshot frame (its own camera, the copy to the CPU) is
            // counted apart, as the GPU's times are (APE-137).
            let cpu = (cpu_start.elapsed().as_secs_f64() * 1e3) as f32;
            match pending_shot {
                None if cpu_ms.len() < 1 << 20 => cpu_ms.push(cpu),
                Some(_) => shot_cpu_ms.push(cpu),
                None => {}
            }
            // A screenshot frame is copied, not shown (APE-95): no photon.
            if pending_shot.is_none() {
                photon.presented(renderer.last_present_id(), snap.input_stamp, renderer.present_timing());
            }
            if args.lap
                && let Some(g) = renderer.gpu_means()
            {
                let s = venue.track.as_ref().map_or(0.0, |t| {
                    let at = t.locate(snap.position, lap_hint);
                    lap_hint = Some(at.index);
                    at.s
                });
                match &stretch_from {
                    Some((t0, ..)) if elapsed - t0 < STRETCH => {}
                    Some((t0, s0, g0)) => {
                        stretches.extend(Stretch::between([*t0, elapsed], [*s0, s], g0, &g));
                        stretch_from = Some((elapsed, s, g));
                    }
                    None => stretch_from = Some((elapsed, s, g)),
                }
            }
            if let Some(shot) = pending_shot.take() {
                match renderer.take_screenshot()? {
                    Some(img) => {
                        fs::write(&shot.path, encode_png(img.width, img.height, &img.rgba))?;
                        // What the car was doing, to judge the picture by.
                        let (x, y) = (snap.orientation.rotate(Vec3::X), snap.orientation.rotate(Vec3::Y));
                        let w = &snap.wheels;
                        println!(
                            "screenshot: {} ({}x{}): steering wheel {:+.0} deg, {:.0} rpm, steer {:+.1}/{:+.1} deg, nose down {:+.2} deg, rolled right {:+.2} deg, travel FL {:+.0} FR {:+.0} RL {:+.0} RR {:+.0} mm",
                            shot.path.display(),
                            img.width,
                            img.height,
                            snap.steering_wheel_angle.to_degrees(),
                            snap.rpm,
                            w[0].steer.to_degrees(),
                            w[1].steer.to_degrees(),
                            -x.z.asin().to_degrees(),
                            y.z.asin().to_degrees(),
                            w[0].travel * 1e3,
                            w[1].travel * 1e3,
                            w[2].travel * 1e3,
                            w[3].travel * 1e3,
                        );
                    }
                    // Nothing was captured (take_screenshot waits for a
                    // capture in flight): ask again rather than wait for a
                    // frame that will never come and skip the later shots.
                    None => {
                        renderer.request_screenshot();
                        pending_shot = Some(shot);
                    }
                }
            }
        }
        sound::print_stats(audio.as_ref());
        let gpu = renderer.gpu_times();
        if let Some(g) = gpu {
            println!(
                "gpu: {:.3} ms per frame: shadows {:.3}, mirrors {:.3}, scene {:.3}, effects {:.3}, depth {:.3}, AO {:.3}, SSR {:.3}, post {:.3} ms (mean of {} frames shown, timestamps); frame p50 {:.3}, p99 {:.3}, max {:.3} ms",
                g.frame_ms, g.shadow_ms, g.mirror_ms, g.scene_ms, g.effects_ms, g.depth_ms, g.ao_ms, g.ssr_ms, g.post_ms, g.frames, g.frame_p50_ms, g.frame_p99_ms, g.frame_max_ms
            );
            // Drawn from their own camera, copied out and never shown: not
            // in the above (APE-132).
            if g.screenshot_frames > 0 {
                println!(
                    "gpu: {} screenshot frames left out: {:.3} ms mean, {:.3} max (with the copy to the CPU)",
                    g.screenshot_frames, g.screenshot_frame_ms, g.screenshot_frame_max_ms
                );
            }
        }
        if let Some(p) = renderer.scene_profile() {
            print_scene_profile(&p, renderer.size());
        }
        let draws = renderer.draw_stats();
        println!(
            "draws: {:.0} per frame ({:.0} into the shadow map), {:.2} M triangles ({:.2} M shadow)",
            draws.draws,
            draws.shadow_draws,
            draws.triangles / 1e6,
            draws.shadow_triangles / 1e6
        );
        if draws.shadow_draws > 0.0 {
            let ms = gpu.map_or([0.0; 3], |g| g.cascade_ms);
            let line: Vec<String> = (0..3)
                .map(|k| format!("{:.3} ms, {:.0} draws, {:.2} M tris", ms[k], draws.cascade_draws[k], draws.cascade_triangles[k] / 1e6))
                .collect();
            println!("shadow cascades (car, track, circuit): {}", line.join("; "));
        }
        cpu_ms.sort_by(f32::total_cmp);
        let pct = |q: f64| cpu_ms.get(((cpu_ms.len().max(1) - 1) as f64 * q).round() as usize).map_or(0.0, |&v| f64::from(v));
        let cpu = (pct(0.5), pct(0.99));
        println!("cpu: render thread p50 {:.3} ms, p99 {:.3} ms per frame (scene, instances, recording, submit)", cpu.0, cpu.1);
        if !shot_cpu_ms.is_empty() {
            println!(
                "cpu: {} screenshot frames left out: {:.3} ms mean, {:.3} max",
                shot_cpu_ms.len(),
                shot_cpu_ms.iter().map(|&v| f64::from(v)).sum::<f64>() / shot_cpu_ms.len() as f64,
                shot_cpu_ms.iter().fold(0.0f32, |a, &b| a.max(b))
            );
        }

        let frames_drawn = (cpu_ms.len() + shot_cpu_ms.len()).max(1) as f64;
        let field_lods = lod_counts.map(|c| c as f64 / frames_drawn);
        if field_cars > 1 {
            println!(
                "field: {} other cars per frame: {:.1} in full, {:.1} mid, {:.1} far (mean)",
                field_cars - 1,
                field_lods[0],
                field_lods[1],
                field_lods[2]
            );
        }
        if wheel_effects.peak() > 0 {
            println!("particles: at most {} alive at once ({} cars; budget {:.0}: the player's {:.0}, the others' {:.0})", wheel_effects.peak(), field_cars, wheel_effects.budget().total(), wheel_effects.budget().own, wheel_effects.budget().others);
            if wheel_effects.peak_sparks() > 0 {
                println!("sparks (APE-236): at most {} in the air at once", wheel_effects.peak_sparks());
            }
        }
        match renderer.auto_exposure() {
            Some(a) => match (a.mean_key(), a.range()) {
                (Some(key), Some((lo, hi))) => println!(
                    "exposure: {:.2} at the end ({:+.1} stops from midday), {:.2} .. {:.2} over the run; scene key {:.2} mean (log2 luminance; midday {:.2})",
                    a.exposure(),
                    (a.exposure() / apex_render::exposure::BASE_EXPOSURE).log2(),
                    lo,
                    hi,
                    key,
                    apex_render::exposure::REFERENCE_KEY
                ),
                _ => println!("exposure: auto, not measured yet ({:.2})", a.exposure()),
            },
            None => println!("exposure: fixed {:.2}", renderer.exposure()),
        }
        if renderer.decal_count() > 0 {
            println!("skid marks: {} pieces", renderer.decal_count());
        }
        Ok(RenderReport {
            fps: renderer.frames() as f64 / start.elapsed().as_secs_f64(),
            photon,
            gpu,
            scene_profile: renderer.scene_profile(),
            draws,
            cpu_ms: cpu,
            field: field_cars,
            field_lods,
            size: renderer.size(),
            sun_elevation_deg: sky.sun_elevation.to_degrees(),
            stretches,
        })
    }

    /// The car's column friction and damping (N m and rad/s at the car's
    /// steering wheel, ISO) in the FFB thread's device units (output
    /// fraction, axis units, + = right), through the same gain as the rack.
    fn column_feel(column: &ColumnParams, gain: f64, base_max_torque: f64, half_rotation: f64) -> ColumnFeel {
        ColumnFeel {
            friction: column.friction * gain / base_max_torque,
            damping: column.damping * half_rotation * gain / base_max_torque,
            friction_speed: column.friction_speed / half_rotation,
        }
    }

    /// The car's steering lock at the steering wheel [deg].
    fn steering_lock_deg(def: &CarDefinition) -> f64 {
        def.params.steering.lock().to_degrees()
    }

    /// HUD contents from the physics thread's state.
    fn hud_data(
        car: &Car,
        out: &CarOutput,
        controls: &Controls,
        steering_lock_deg: f64,
        ffb: Option<FfbMeter>,
        timer: &LapTimer,
        sim_time: f64,
    ) -> HudData {
        HudData {
            speed_kmh: car.body_velocity().x * 3.6,
            gear: out.drivetrain.gear,
            rpm: out.drivetrain.mean_rpm, // as the ECU counts it (APE-245)
            rev_limit: car.drivetrain().params().engine.rev_limit_rpm,
            stalled: out.drivetrain.stalled,
            cranking: out.drivetrain.cranking,
            grinding: out.drivetrain.grinding,
            knocked_out: out.drivetrain.knocked_out,
            throttle: controls.throttle,
            brake: controls.brake,
            clutch: controls.clutch,
            steering_deg: controls.steering_wheel_angle.to_degrees(),
            steering_lock_deg,
            ffb,
            lap: laps::lap_info(timer, sim_time),
            race: None,
            paused: false,
            fuel_l: car.fuel().zip(car.definition().params.fuel).map(|(kg, t)| kg / t.density_kg_per_l),
            brakes: brake_hud(car, out),
            aids: car.aids().map(|(fitted, on)| hud::AidsHud { fitted, on, acting: DriverAids { abs: out.aids.abs_active(), tc: out.aids.tc_active, esc: out.aids.esc_active } }),
        }
    }

    /// The brakes for the HUD (APE-238): each axle's hotter caliper,
    /// vapour and thinner pad, the longer pedal travel. None for
    /// constant-friction brakes.
    fn brake_hud(car: &Car, out: &CarOutput) -> Option<hud::BrakeHud> {
        let t = car.brake_temperatures()?;
        let b = &car.definition().params.brakes;
        let axle = |i: usize| [i, i + 1];
        let new = |a: &Option<apex_vehicle::brakes::AxleBrakeParams>| a.as_ref().and_then(|a| a.pad.thickness()).map_or(0.0, |m| m * 1e3);
        Some(hud::BrakeHud {
            caliper_c: [FL, RL].map(|i| axle(i).map(|j| t[j].caliper).into_iter().fold(f64::MIN, f64::max) - ZERO_CELSIUS),
            boiling_c: b.boiling_point().map(|k| k - ZERO_CELSIUS),
            vapour_cm3: [FL, RL].map(|i| axle(i).map(|j| t[j].vapour).iter().sum::<f64>() * 1e6),
            pedal_travel: out.corners[FL].brake.pedal_travel.max(out.corners[RL].brake.pedal_travel),
            pad_mm: car.pad_thickness().map(|p| [FL, RL].map(|i| p[i].min(p[i + 1]) * 1e3)),
            pad_new_mm: [new(&b.front), new(&b.rear)],
        })
    }

    /// The race (APE-37) after the car in focus's contacts this step: a
    /// robot in focus (`pilot`) drives to it, its news goes to the
    /// console; where the car stands, for the HUD.
    fn race_step(contact: &mut Option<FocusContact>, pilot: Option<&mut Autopilot>) -> Option<race::RaceView> {
        let race = contact.as_mut()?.race.as_mut()?;
        if let Some(p) = pilot {
            race.drive(0, p);
        }
        for e in race.events.drain(..) {
            println!("race {:.1} s: {e}", race.time);
        }
        Some(race.view(0))
    }

    /// The session's classification to the console and to
    /// out/drive/qualifying.csv or results.csv.
    fn finish_session(contact: &Option<FocusContact>) -> AnyResult<()> {
        let Some(race) = contact.as_ref().and_then(|c| c.race.as_ref()) else { return Ok(()) };
        if race.is_qualifying() {
            println!("qualifying, {:.0} minutes:", f64::from(race.setup.qualifying) / 60.0);
        } else {
            println!("a {}-lap race, lights out at {:.2} s:", race.setup.laps, race.setup.go());
        }
        for line in race.results() {
            println!("  {line}");
        }
        fs::create_dir_all("out/drive")?;
        let path = if race.is_qualifying() { "out/drive/qualifying.csv" } else { "out/drive/results.csv" };
        fs::write(path, race.csv())?;
        println!("results: {path}");
        Ok(())
    }

    /// Qualifying is over once every car is in, or this long after the
    /// flag [s].
    const QUALIFYING_GRACE: f64 = 150.0;

    /// Physics steps between dash updates (100 Hz).
    const DASH_EVERY: u64 = 10;

    /// The dash's session page: car, track, rev limit.
    fn dash_session(venue: &Venue, car_file: &str) -> dash::Session {
        let stem = |f: &str| Path::new(f).file_stem().map_or_else(|| f.to_string(), |s| s.to_string_lossy().into_owned());
        let track = match (&venue.track_id, &venue.track) {
            (Some(id), _) => id.clone(),
            (None, Some(t)) => venue.track_file.as_deref().map_or_else(|| t.name().to_string(), stem),
            (None, None) => "proving_ground".into(),
        };
        dash::Session {
            car: stem(car_file),
            track,
            rev_limit_rpm: venue.def.params.engine.rev_limit_rpm,
            track_length: venue.track.as_ref().map_or(0.0, |t| t.length()),
            max_fuel_l: venue.def.params.fuel.map_or(0.0, |t| t.capacity_l),
        }
    }

    /// The dash's view of the car and the lap.
    fn dash_frame(car: &Car, out: &CarOutput, controls: &Controls, timer: &LapTimer, time: f64, distance: f64) -> dash::Frame {
        let corners = [FL, FR, RL, RR];
        let sectors = timer.in_progress().map(|l| l.sector_times()).unwrap_or_default();
        let done = sectors.iter().take_while(|s| s.is_some()).count();
        let last_sector = match done {
            0 => timer.laps.last().map(|l| l.sectors[apex_track::SECTORS - 1]),
            k => sectors[k - 1],
        };
        dash::Frame {
            speed_kmh: car.body_velocity().x.abs() * 3.6,
            rpm: out.drivetrain.mean_rpm, // as the ECU counts it (APE-245)
            gear: out.drivetrain.gear,
            throttle: controls.throttle,
            brake: controls.brake,
            wheel_load: out.corners.map(|c| c.fz),
            suspension_travel: out.corners.map(|c| c.travel),
            tyre_core_c: corners.map(|i| car.wheel(i).thermal().carcass - ZERO_CELSIUS),
            tyre_surface_c: corners.map(|i| car.wheel(i).thermal().surface - ZERO_CELSIUS),
            tyre_pressure_pa: corners.map(|i| car.wheel(i).pressure()),
            brake_disc_c: corners.map(|i| car.brake_temperatures().map_or(0.0, |b| b[i].disc - ZERO_CELSIUS)),
            fuel_l: car.fuel().zip(car.definition().params.fuel).map_or(0.0, |(kg, t)| kg / t.density_kg_per_l),
            brake_pressure: {
                // What reaches the pads against what the pedal asks for.
                let b = &car.definition().params.brakes;
                let temps = car.brake_temperatures();
                let vapour = |i: usize| temps.map_or(0.0, |t| t[i].vapour + t[i + 1].vapour);
                let axle = |front: bool| b.hydraulics(front, controls.brake.clamp(0.0, 1.0), vapour(if front { FL } else { RL }), car.brake_pedal()).0;
                let (f, r) = (axle(true), axle(false));
                [f, f, r, r]
            },
            pad_life_mm: car.pad_thickness().map_or([0.0; 4], |p| p.map(|m| m * 1e3)),
            laps: dash::LapFrame {
                completed: timer.laps.len(),
                current: timer.current(time),
                last: timer.laps.last().map(|l| l.time),
                best: timer.best(),
                sector: done,
                last_sector,
                distance,
            },
        }
    }

    /// Physics thread: inputs, car, force feedback, telemetry, at 1 kHz.
    fn physics(cfg: ControlsConfig, venue: &Venue, car_file: &str, shared: &Arc<Shared>, stream_port: Option<u16>, record: &Path) -> AnyResult<Vec<Measured>> {
        profile::thread_name("physics");
        let def = &venue.def;
        let di = DirectInput::new()?;
        let pedal_info = di
            .devices()?
            .into_iter()
            .find(|d| d.product_name.contains(&cfg.pedal_device))
            .ok_or_else(|| format!("pedals {:?} not found", cfg.pedal_device))?;
        let mut pedals = di.open(&pedal_info, Access::Shared)?;
        let steering = &def.params.steering;
        let half_rotation = (cfg.wheel_rotation_deg / 2.0).to_radians();
        let car_lock = steering.lock();
        // The stream starts first: the FFB thread pushes its final output
        // (after the soft lock and column feel) into the stream's FFB lane.
        let mut streamer = start_stream(stream_port, true);
        let ffb = ForceFeedback::start(FfbConfig {
            device: DeviceSelector::ProductNameContains(cfg.wheel_device.clone()),
            max_output: cfg.ffb_max_output,
            // The end stop and the column's losses are rendered on the FFB
            // thread: they need the freshest wheel speed. The rack force
            // (tires through the kingpins) comes from physics.
            soft_lock: Some(SoftLock::new(car_lock, half_rotation, SOFT_LOCK_RAMP)),
            column: Some(column_feel(&steering.felt_column(), cfg.ffb_gain, cfg.base_max_torque_nm, half_rotation)),
            output_tap: streamer.as_mut().and_then(|s| s.take_producer(FFB_LANE)),
            ..Default::default()
        })?;
        println!("car:    {car_file}");
        match &venue.track {
            Some(t) => println!("track:  {} ({:.0} m), {}", t.name(), t.length(), surface_text(t)),
            None => println!("track:  proving ground"),
        }
        println!("fuel:   {}", venue.fuel_text());
        println!("brakes: {}", venue.brakes_text());
        println!("wheel:  {} ({} deg rotation, car lock +-{:.0} deg)", ffb.device_name(), cfg.wheel_rotation_deg, car_lock.to_degrees());
        println!("pedals: {}", pedal_info.product_name);
        match &cfg.clutch {
            Some(c) => println!("clutch: pedal (axis {})", c.axis),
            None => println!("clutch: automatic (no clutch axis in {CONFIG_PATH}; `drive calibrate` detects one)"),
        }
        // The H-pattern shifter is optional: if it is configured but not
        // connected, sequential shifting (paddles, arrows) stays available.
        let mut shifter: Option<(&ShifterMap, ShifterInput)> = match &cfg.shifter {
            None => None,
            Some(map) if pedal_info.product_name.contains(&map.device) => Some((map, ShifterInput::Pedals)),
            Some(map) if ffb.device_name().contains(&map.device) => Some((map, ShifterInput::Wheel)),
            Some(map) => match di.devices()?.into_iter().find(|d| d.product_name.contains(&map.device)) {
                Some(info) => match di.open(&info, Access::Shared) {
                    Ok(dev) => Some((map, ShifterInput::Device(dev))),
                    Err(e) => {
                        println!("shifter: {:?} would not open ({e}); sequential shifting", map.device);
                        None
                    }
                },
                None => {
                    println!("shifter: {:?} not connected; sequential shifting", map.device);
                    None
                }
            },
        };
        if let Some((map, _)) = &shifter {
            let r = if map.reverse.is_some() { " + R" } else { "" };
            println!("shifter: H-pattern on {:?} ({} gears{r}); paddles and arrows ignored", map.device, map.gears.len());
        }
        println!(
            "ffb:    gain {} on a {} N m base, scaled to {:.0}% (and capped there); column friction {} N m, damping {} N m s/rad (car)",
            cfg.ffb_gain,
            cfg.base_max_torque_nm,
            cfg.ffb_max_output * 100.0,
            steering.felt_column().friction,
            steering.felt_column().damping,
        );
        if cfg.ffb_damping.is_some() {
            println!("        (ffb_damping in {CONFIG_PATH} is ignored now: the car's [steering.column] replaces it)");
        }
        let mut dash_out = if cfg.dash.enabled {
            match dash::Publisher::start(&dash_session(venue, car_file)) {
                Ok((p, note)) => {
                    println!("dash:   telemetry for SimPro Manager / SimHub (as Assetto Corsa){note}");
                    Some(p)
                }
                Err(e) => {
                    println!("dash:   off ({e})");
                    None
                }
            }
        } else {
            println!("dash:   off");
            None
        };
        let mut distance = 0.0;
        println!("\nHOLD THE WHEEL. Throttle to go.");
        let b = &cfg.buttons;
        let name = |x: Option<u32>| x.map_or("not set".to_string(), |i| format!("button {i}"));
        println!("Shift: Up/Down arrows, upshift {}, downshift {}. Reset: R, {}.", name(b.upshift), name(b.downshift), name(b.reset));
        println!(
            "Starter: S, {}. Auto-start {}.",
            name(b.starter),
            if venue.auto_start { "on (a stall restarts once the clutch is pressed or in neutral)" } else { "off (--no-auto-start)" }
        );
        if b.upshift.is_none() {
            println!("(Run `drive calibrate-buttons` to use your paddles.)");
        }
        println!("C: cockpit/chase/TV camera. P: pause. F5: restart. F11: fullscreen. Esc quits.\n");

        if let Err(e) = set_current_thread_time_critical() {
            eprintln!("warning: could not raise thread priority: {e}");
        }
        let sleeper = PreciseSleeper::new()?;
        let mut clock = FixedStep::from_rate_hz(PHYSICS_HZ, 20);
        let dt = clock.dt();
        let mut car = venue.new_car();
        let mut sound_tap = SoundTap::new(&car);
        // Robots on the grid ahead (`--field`, APE-24): stepped after the
        // player's car each step, once its force has gone to the wheel.
        let mut field = if venue.field > 1 { venue.new_field(&venue.robots.pilot(venue)) } else { Field::default().racing(venue.race, venue.number()) };
        let mut contact = venue.track.as_ref().map(|t| field::touching(&car, &mut field, &venue.def, t, venue.walls()));
        let mut field_shots = Vec::with_capacity(field.len());
        let mut field_sounds = Vec::with_capacity(field.len());
        if !field.is_empty() {
            println!("field:  {} robots on the grid ahead of you (they follow and keep clear, but do not overtake yet)", field.len());
        }
        let mut field = {
            let shared = Arc::clone(shared);
            Stepper::new(field, venue.track.as_ref(), clock.dt(), false, move |first, s, a| publish_field(&shared, first, s, a))?
        };
        // Every input that reaches the car, for `drive replay`.
        let mut tape = TapeWriter::new(&venue.replay_header("driver"));
        let mut timer = LapTimer::new();
        let mut race_view = None;
        let mut track_hint = None;
        let mut rec = Recorder::with_capacity(telemetry_channels(), 100 * 60 * 10);
        let mut row = Vec::with_capacity(telemetry_channels().len());

        let start = Instant::now();
        let mut last = start;
        let mut next_print = 0.5;
        let mut prev_buttons = 0u128;
        let mut starter = StarterButton::default();
        let mut out = CarOutput::default();
        let mut controls = Controls::default();
        let mut ffb_out = 0.0;
        let mut clip = ClipMeter::new();
        let mut ffb_meter = None;
        let lock_deg = steering_lock_deg(def);
        let mut dropped = Duration::ZERO;
        let mut resets = 0;
        let mut steps: u64 = 0;

        let result: AnyResult<()> = loop {
            profile_frame!("physics");
            profile_scope!("physics tick");
            if console::stop_requested() || shared.stop.load(Ordering::SeqCst) {
                break Ok(());
            }
            // F5: this session again (`sessions` runs it anew).
            if shared.restart.load(Ordering::SeqCst) {
                println!("-- restart --");
                break Ok(());
            }
            // Qualifying ends by itself once every car is in (the race
            // stays: its results are on the screen until you leave).
            if let Some(r) = contact.as_ref().and_then(|c| c.race.as_ref())
                && r.is_qualifying()
                && r.done(QUALIFYING_GRACE)
            {
                println!("qualifying is over");
                break Ok(());
            }
            if !ffb.is_running() {
                break Err("force-feedback thread stopped".into());
            }
            let now = Instant::now();
            let plan = clock.advance(now - last);
            last = now;
            dropped += plan.dropped;

            // Inputs, once per frame (both are at most ~1 ms old).
            let polled = {
                profile_scope!("pedal poll");
                pedals.poll()
            };
            let p = match polled {
                Ok(p) => p,
                Err(e) => break Err(format!("pedals: {e}").into()),
            };
            let pedal_stamp = latency::now();
            controls.throttle = cfg.throttle.read(&p);
            controls.brake = cfg.brake.read(&p);
            controls.clutch = cfg.clutch.as_ref().map(|c| c.read(&p));
            // Device +X is clockwise (right); ISO steering angle is positive left.
            let (wheel, wheel_stamp) = ffb.wheel_position_stamped();
            controls.steering_wheel_angle = -wheel * half_rotation;
            // Latency is measured from the older of the two inputs.
            let input_stamp = latency::oldest(wheel_stamp, pedal_stamp);

            let buttons = ffb.wheel_buttons();
            let b = &cfg.buttons;
            if ButtonMap::pressed(b.pause, buttons, prev_buttons) {
                let paused = !shared.paused.fetch_xor(true, Ordering::SeqCst);
                println!("{}", if paused { "-- paused --" } else { "-- going on --" });
            }
            if ButtonMap::pressed(b.reset, buttons, prev_buttons) || shared.reset.swap(false, Ordering::SeqCst) {
                recover(venue, &mut car, &mut tape, &contact);
                timer.abort();
                resets += 1;
            }
            // Commands go to the car through the tape, so the replay has them.
            let mut inputs = Taped { car: &mut car, tape: &mut tape };
            if ButtonMap::pressed(b.upshift, buttons, prev_buttons) || shared.shift_up.swap(0, Ordering::SeqCst) > 0 {
                inputs.shift_up();
            }
            if ButtonMap::pressed(b.downshift, buttons, prev_buttons) || shared.shift_down.swap(0, Ordering::SeqCst) > 0 {
                inputs.shift_down();
            }
            let start_pressed = ButtonMap::pressed(b.starter, buttons, prev_buttons) || shared.start.swap(false, Ordering::SeqCst);
            let cranking = starter.update(inputs.car(), start_pressed, ButtonMap::held(b.starter, buttons), steps as f64 * dt);
            inputs.set_starter(cranking);
            prev_buttons = buttons;
            let mut shifter_lost = false;
            if let Some((map, input)) = &mut shifter {
                let mask = match input {
                    ShifterInput::Pedals => Ok(p.button_mask()),
                    ShifterInput::Wheel => Ok(buttons),
                    ShifterInput::Device(dev) => dev.poll().map(|s| s.button_mask()).map_err(|e| e.to_string()),
                };
                match mask {
                    Ok(m) => inputs.set_lever(Some(map.lever(m))),
                    Err(e) => {
                        println!("shifter stopped answering ({e}): sequential shifting from here");
                        inputs.set_lever(None);
                        shifter_lost = true;
                    }
                }
            }
            if shifter_lost {
                shifter = None;
            }

            // Paused (APE-42): no steps (the time is let go, not caught up
            // after), no force on the wheel, the engine quiet; the field
            // waits on the step count.
            let paused = shared.paused.load(Ordering::SeqCst);
            if paused {
                ffb_out = 0.0;
                ffb.set_torque_stamped(0.0, input_stamp);
                shared.sound.publish(&apex_audio::AudioFrame { stalled: true, listener: sound::listener(&car), ..Default::default() });
            }
            for _ in 0..if paused { 0 } else { plan.steps } {
                tape.step(&controls);
                touch_before(&mut contact, &mut car);
                race_view = race_step(&mut contact, None);
                out = car.step(&controls, dt);
                let (impulse, scrape) = touch_after(&mut contact, &mut car, &mut out, dt);
                sound_tap.touch(impulse, scrape);
                shared.sound.publish(sound_tap.update(&car, &out, &controls, venue.track.as_deref(), dt));
                // Rack torque (ISO, + = turns wheel left) to device (+ = right).
                // Column friction and damping are added on the FFB thread.
                let device = -out.steering_torque * cfg.ffb_gain / cfg.base_max_torque_nm;
                ffb_out = device;
                ffb.set_torque_stamped(device, input_stamp);
                profile_plot!("ffb command", device);
                ffb_meter = Some(clip.update(device, dt));

                steps += 1;
                let sim_time = steps as f64 * dt;
                if let Some(track) = &venue.track {
                    let ev = timer.update(track, car.position, Some(&wheel_contacts(&car, &out)), sim_time);
                    for line in laps::event_lines(&ev, &timer) {
                        println!("{line}");
                    }
                }
                distance += car.body_velocity().x.abs() * dt;
                if let Some(d) = &mut dash_out
                    && steps.is_multiple_of(DASH_EVERY)
                {
                    d.publish(&dash_frame(&car, &out, &controls, &timer, sim_time, distance));
                }
                // Every step to the live stream (1 kHz), every 10th to the log.
                let log = steps.is_multiple_of(10);
                if log || streamer.is_some() {
                    let t = (now - start).as_secs_f64();
                    telemetry_row(&mut row, t, &car, &out, &controls, ffb_out, venue.track.as_deref(), &mut track_hint);
                    if let Some(s) = &streamer {
                        s.push(&row);
                    }
                    if log {
                        rec.record(&row);
                    }
                }
                if let Some(track) = &venue.track {
                    field.stepped(track, steps, dt);
                }
            }

            if let Ok(mut s) = shared.snapshot.lock() {
                *s = Snapshot::of(&car, &out, &controls, steps as f64 * dt, &s);
                s.hud = hud_data(&car, &out, &controls, lock_deg, ffb_meter, &timer, steps as f64 * dt);
                s.hud.race = race_view;
                s.hud.paused = paused;
                s.input_stamp = input_stamp;
            }
            if field.snapshots(&mut field_shots, &mut field_sounds) {
                publish_field(shared, 0, &field_shots, &field_sounds);
            }

            let t = (now - start).as_secs_f64();
            if t >= next_print {
                next_print += 0.5;
                // The FFB thread clamps the command to -1..=1 and then scales
                // it by ffb_max_output: it clips above 1, not above the cap.
                let clip = if ffb_out.abs() > 1.0 { "CLIP" } else { "" };
                let lap = timer.current(steps as f64 * dt).map_or("  -:--.---".to_string(), format_lap);
                println!(
                    "{lap} {:4.0}km/h G{}{} {:4.0}rpm T{:3.0} B{:3.0} C{:3.0} | steer{:5.0} | lat{:5.2}g lon{:5.2}g | rack{:5.1}Nm {:3.0}%{clip}",
                    car.body_velocity().x * 3.6,
                    gear_label(out.drivetrain.gear),
                    if out.drivetrain.grinding {
                        " GRIND"
                    } else if out.drivetrain.knocked_out {
                        " OUT"
                    } else if out.drivetrain.cranking {
                        " CRANK"
                    } else if out.drivetrain.stalled {
                        " STALL"
                    } else {
                        ""
                    },
                    out.drivetrain.rpm,
                    controls.throttle * 100.0,
                    controls.brake * 100.0,
                    controls.clutch.unwrap_or(0.0) * 100.0,
                    controls.steering_wheel_angle.to_degrees(),
                    out.acceleration.y / GRAVITY,
                    out.acceleration.x / GRAVITY,
                    out.steering_torque,
                    ffb_out.abs() * 100.0
                );
            }
            profile_scope!("physics sleep");
            sleeper.sleep_until(now + PHYSICS_LOOP_SLEEP);
        };

        // The dash goes back to idle and the beacon exits.
        drop(dash_out);
        let stats = ffb.stats();
        let ffb_latency = ffb.latency();
        let ffb_device_name = ffb.device_name().to_string();
        let ffb_result = ffb.stop();
        fs::create_dir_all("out/drive")?;
        let path = "out/drive/session.csv";
        rec.write_csv(BufWriter::new(File::create(path)?))?;
        let finished = field.finish();
        save_replay(tape, &car, finished.digest, record);
        // The pads this session ends with, for the next (APE-238).
        if let Some(p) = car.pad_thickness() {
            match pads::save(Path::new(pads::PADS_PATH), car_file, p) {
                Ok(()) => println!("pads:   {:.2} / {:.2} / {:.2} / {:.2} mm left, kept in {} (--pads carried)", p[FL] * 1e3, p[FR] * 1e3, p[RL] * 1e3, p[RR] * 1e3, pads::PADS_PATH),
                Err(e) => eprintln!("warning: the pads were not kept: {e}"),
            }
        }
        finish_session(&contact)?;
        if let Ok(mut s) = shared.session.lock() {
            *s = contact.as_ref().and_then(|c| c.race.clone());
        }
        println!(
            "\nsession: {:.0} s, {resets} resets, {:.0} ms of physics dropped (hitches)",
            (Instant::now() - start).as_secs_f64(),
            dropped.as_secs_f64() * 1e3
        );
        if !timer.laps.is_empty() {
            let valid = timer.laps.iter().filter(|l| l.valid()).count();
            println!("laps: {} ({valid} valid), best {}, ideal {}", timer.laps.len(), hud::lap_text(timer.best()), hud::lap_text(timer.ideal()));
        }
        if let Some(t) = &finished.timing {
            println!("field: {t}");
        }
        // The robots' level against yours (APE-34).
        if let (Some(yours), Some(theirs)) = (timer.best(), finished.best) {
            let level = venue.robots.pace_for(&venue.def) / Autopilot::reference_pace(&venue.def) * 100.0;
            println!(
                "robots: best lap {} at level {level:.0}; yours {} ({:+.3} s): to race them evenly, try --ai-level {:.0}",
                format_lap(theirs),
                format_lap(yours),
                yours - theirs,
                suggested_level(level, theirs, yours)
            );
        }
        print_contact(&contact);
        print_ffb_stats(&stats);
        println!("latency, input to force ({}):", ffb_device_name);
        print_ffb_latency(&ffb_latency);
        println!("telemetry: {path}");
        print_stream_stats(streamer.as_ref());
        ffb_result?;
        result.map(|()| ffb_measured(&ffb_latency))
    }

    #[cfg(test)]
    mod tests {
        use super::*;

        /// Every library track says where it is, so the sun can be put
        /// where it is there; the default is a summer afternoon.
        #[test]
        fn every_track_has_a_place_and_the_default_sky_is_a_summer_afternoon() {
            let data = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../data");
            let library = TrackLibrary::load(&data).unwrap();
            for t in &library.tracks {
                let place = Place::of(&data, Some(&t.id)).unwrap_or_else(|e| panic!("{}: {e}", t.id));
                let [lat, lon] = place.location;
                // Great Britain and Italy so far: Europe.
                assert!((35.0..61.0).contains(&lat) && (-10.0..20.0).contains(&lon), "{}: {lat} {lon}", t.id);
                assert!(place.true_north_deg.abs() < 5.0, "{}", t.id);
            }
            // The proving ground and unlisted files: the default track's.
            assert_eq!(Place::of(&data, None).unwrap().id, library.tracks[0].id);
            assert_eq!(Place::of(&data, Some("no_such_track")).unwrap().id, library.tracks[0].id);

            // 20 June, 14:00 BST at Brands Hatch: an hour past the sun's
            // highest (about 62 deg, due south at 13:00 BST), so a little
            // lower and west of south.
            let brands = Place::of(&data, Some("brands_hatch_gp")).unwrap();
            let (sky, from) = SkyConfig::default().settings(&brands).unwrap();
            let (e, b) = (sky.sun_elevation.to_degrees(), (sky.sun_bearing.to_degrees() - brands.true_north_deg).rem_euclid(360.0));
            assert!((56.0..61.0).contains(&e) && (200.0..225.0).contains(&b), "{e} up at {b}");
            assert!(from.starts_with("2026-06-20 14:00 local at brands_hatch_gp (51.36 N, 0.26 E)"), "{from}");
            // Monza (APE-174) keeps Italy's clocks: 14:00 CEST is ~36 min
            // past the sun's highest there (90 - 45.6 + 23.4 = 67.8 deg, at
            // about 13:24 CEST at 9.28 E), so just below it, west of south.
            let monza = Place::of(&data, Some("monza")).unwrap();
            let (it_sky, it_from) = SkyConfig::default().settings(&monza).unwrap();
            let (it_e, it_b) = (it_sky.sun_elevation.to_degrees(), (it_sky.sun_bearing.to_degrees() - monza.true_north_deg).rem_euclid(360.0));
            assert!((64.0..68.0).contains(&it_e) && (190.0..225.0).contains(&it_b), "{it_e} up at {it_b}");
            assert!(it_from.starts_with("2026-06-20 14:00 local at monza (45.62 N, 9.28 E)"), "{it_from}");
            // In the track's frame the bearing is turned by true north's.
            assert!((sky.sun_bearing.to_degrees() - (b + brands.true_north_deg)).abs() < 1e-9);
            // The evening is lower and to the west; by hand overrides it.
            let evening = SkyConfig { time: "20:00".into(), ..SkyConfig::default() }.settings(&brands).unwrap().0;
            assert!(evening.sun_elevation.to_degrees() < 15.0 && evening.sun_bearing.to_degrees().rem_euclid(360.0) > 280.0);
            let by_hand = SkyConfig { sun_elevation_deg: Some(30.0), sun_bearing_deg: Some(90.0), ..SkyConfig::default() };
            let (sky, from) = by_hand.settings(&brands).unwrap();
            assert!((sky.sun_elevation.to_degrees() - 30.0).abs() < 1e-9 && from == "placed by hand");
            assert!(SkyConfig { sun_elevation_deg: Some(30.0), ..SkyConfig::default() }.settings(&brands).is_err());
            assert!(SkyConfig { time: "25:00".into(), ..SkyConfig::default() }.settings(&brands).is_err());
            // The command line: --time puts the sun by the clock over a
            // config that placed it by hand; --sun places it by hand.
            let config = DisplayConfig { sky: by_hand.clone(), ..DisplayConfig::default() };
            let timed = DisplayArgs { time: Some("09:30".into()), ..DisplayArgs::default() }.apply(config.clone());
            assert_eq!((timed.sky.time.as_str(), timed.sky.sun_elevation_deg), ("09:30", None));
            let placed = DisplayArgs { sun: Some((10.0, 250.0)), ..DisplayArgs::default() }.apply(DisplayConfig::default());
            assert_eq!((placed.sky.sun_elevation_deg, placed.sky.sun_bearing_deg), (Some(10.0), Some(250.0)));
            // Rain clouds the sky over and shortens the view; dry, the
            // config's sky stands.
            let rainy = DisplayArgs { rain: Some(1.0), ..DisplayArgs::default() }.apply(DisplayConfig::default());
            let (wet, _) = rainy.sky.settings(&brands).unwrap();
            assert!(wet.cloud_cover >= 0.999 && wet.visibility <= 3500.0, "{wet:?}");
            let light = SkyConfig { rain: 0.2, ..SkyConfig::default() }.settings(&brands).unwrap().0;
            assert!(light.cloud_cover >= 0.88 && light.visibility < 12_000.0 && light.visibility > 8_000.0, "{light:?}");
            let dry = SkyConfig::default().settings(&brands).unwrap().0;
            assert_eq!((dry.cloud_cover, dry.visibility), (0.25, 30_000.0));
            assert!(SkyConfig { rain: 1.5, ..SkyConfig::default() }.settings(&brands).is_err());
        }

        fn venue(tires: TireStart) -> Venue {
            let data = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../data");
            Venue {
                def: CarDefinition::load(&data, DEFAULT_CAR).unwrap(),
                track: None,
                tires,
                auto_start: true,
                car_file: DEFAULT_CAR.into(),
                track_file: None,
                track_id: None,
                wet: None,
                field: 1,
                grid_slot: None,
                robots: Robot::default(),
                damage: false,
                race: None,
                grid: None,
                walls: Arc::default(),
                fuel_arg: None,
                fuel: None,
                fuel_plan: Arc::default(),
                pads_arg: None,
                pads: None,
                brake_pedal: PedalSensor::Force,
                aids: DriverAids::default(),
                fluid_water: None,
            }
        }

        /// The per-track robot check (APE-62): on every track in the library,
        /// as `drive lap 3 --track ID` runs it (racing robot at the car's
        /// default pace, 20 degC air, tires at ambient), all three laps are
        /// valid. In the default car the flying laps (2 and 3) land in the
        /// track's `robot_lap` window in data/tracks/library.toml; in the
        /// AV-21 (APE-171) they agree within 0.1 s and beat the FF1600's
        /// fastest. The AV-21 laps cleanly at 1.6 g too (APE-215: it used
        /// to understeer off Apex Park and Snetterton there, the robot
        /// planning one grip for both axles). The runs go in parallel; the
        /// track crate checks the rest (loads, no self-overlap, centreline
        /// on asphalt).
        #[test]
        fn every_library_track_has_a_valid_robot_lap() {
            const LAPS: usize = 3;
            const AV21: &str = "cars/av21.toml";
            let data = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../data");
            let library = TrackLibrary::load(&data).expect("library");
            let tires = TireStart { ambient: Ambient::from_celsius(DEFAULT_AIR_C, DEFAULT_AIR_C + ROAD_ABOVE_AIR_C), ..TireStart::default() };
            const AV21_FAST: f64 = 1.6;
            let wall = Instant::now();
            let results: Vec<_> = thread::scope(|s| {
                let runs: Vec<_> = [(DEFAULT_CAR, None), (AV21, None), (AV21, Some(AV21_FAST))]
                    .into_iter()
                    .flat_map(|(car_file, pace)| library.tracks.iter().map(move |entry| (car_file, pace, entry)))
                    .map(|(car_file, pace, entry)| {
                        let data = &data;
                        let robot = Robot { centreline: false, pace, level: None };
                        s.spawn(move || {
                            let venue = Venue::open(data, car_file, Some(Some(&entry.id)), tires, true, None).expect("venue");
                            let track = venue.track.clone().expect("track");
                            let mut car = venue.new_car();
                            let mut pilot = robot.pilot(&venue);
                            let mut timer = LapTimer::new();
                            let mut out = CarOutput::default();
                            let dt = 1.0 / f64::from(PHYSICS_HZ);
                            let mut t = 0.0;
                            while timer.laps.len() < LAPS && t < 300.0 * LAPS as f64 {
                                let controls = pilot.controls(&track, &mut car, &out, dt);
                                out = car.step(&controls, dt);
                                t += dt;
                                timer.update(&track, car.position, Some(&wheel_contacts(&car, &out)), t);
                            }
                            (car_file, pace, entry, timer.laps)
                        })
                    })
                    .collect();
                runs.into_iter().map(|r| r.join().expect("robot thread")).collect()
            });
            let mut failures = Vec::new();
            for (car_file, pace, entry, laps) in &results {
                let id = format!("{} in {car_file}{}", entry.id, pace.map_or(String::new(), |g| format!(" at {g} g")));
                let times: Vec<String> = laps.iter().map(|l| format!("{} {}", format_lap(l.time), laps::validity_text(l))).collect();
                println!("{id}: {}", times.join(", "));
                let Some([fastest, slowest]) = entry.robot_lap else {
                    failures.push(format!("{}: no robot_lap window in library.toml", entry.id));
                    continue;
                };
                if laps.len() < LAPS {
                    failures.push(format!("{id}: only {} of {LAPS} laps finished", laps.len()));
                    continue;
                }
                for (k, lap) in laps.iter().enumerate() {
                    if !lap.valid() {
                        failures.push(format!("{id}: lap {} {}", k + 1, laps::validity_text(lap)));
                    }
                    if k == 0 || pace.is_some() {
                        continue;
                    }
                    if *car_file == DEFAULT_CAR && !(fastest..=slowest).contains(&lap.time) {
                        failures.push(format!("{id}: lap {} {} outside the window {fastest:.3} .. {slowest:.3} s", k + 1, format_lap(lap.time)));
                    }
                    if *car_file == AV21 && (lap.time >= fastest || (lap.time - laps[1].time).abs() > 0.1) {
                        failures.push(format!("{id}: lap {} {} (lap 2 {}; the FF1600's fastest {fastest:.3} s)", k + 1, format_lap(lap.time), format_lap(laps[1].time)));
                    }
                }
            }
            println!("{} runs, {LAPS} laps each, in {:.1} s", results.len(), wall.elapsed().as_secs_f64());
            assert!(failures.is_empty(), "{}", failures.join("\n"));
        }

        /// `calibrate-buttons` asks for the starter and then pause last and
        /// writes them under `[buttons]`; skipping either keeps the one set
        /// now, while a skipped paddle or reset is cleared as before
        /// (APE-75, APE-244).
        #[test]
        fn calibrate_buttons_asks_for_the_starter_and_pause() {
            let found = [Some(12), Some(13), Some(19), Some(7), Some(8)];
            let mut buttons = ButtonMap { reset: Some(2), ..ButtonMap::default() };
            for (prompt, b) in BUTTON_PROMPTS.iter().zip(found) {
                prompt.take(&mut buttons, b);
            }
            assert!(BUTTON_PROMPTS[3].what.contains("STARTER") && BUTTON_PROMPTS[3].optional);
            assert!(BUTTON_PROMPTS[4].what.contains("PAUSE") && BUTTON_PROMPTS[4].optional);
            assert_eq!(
                (buttons.upshift, buttons.downshift, buttons.reset, buttons.starter, buttons.pause),
                (Some(12), Some(13), Some(19), Some(7), Some(8))
            );
            let text = toml::to_string(&buttons).unwrap();
            assert_eq!(text, "upshift = 12\ndownshift = 13\nreset = 19\nstarter = 7\npause = 8\n");
            // Run again, reset, the starter and pause skipped.
            for (prompt, b) in BUTTON_PROMPTS.iter().zip([Some(12), Some(13), None, None, None]) {
                prompt.take(&mut buttons, b);
            }
            assert_eq!((buttons.reset, buttons.starter, buttons.pause), (None, Some(7), Some(8)));
        }

        /// One press of the starter (no auto-start) cranks a stalled engine
        /// until it runs, then lets go; the setting survives a reset.
        #[test]
        fn starter_press_cranks_until_the_engine_runs() {
            let v = Venue { auto_start: false, ..venue(TireStart::default()) };
            let mut car = v.new_car();
            car.set_lever(Some(1));
            for _ in 0..2000 {
                car.step(&Controls { clutch: Some(0.0), ..Default::default() }, 1e-3);
            }
            assert!(car.drivetrain().stalled());
            car = v.reset_car(&car);
            assert!(!car.drivetrain().auto_start());
            car.set_lever(Some(1));
            for _ in 0..2000 {
                car.step(&Controls { clutch: Some(0.0), ..Default::default() }, 1e-3);
            }
            // Clutch pressed: stays dead without the starter.
            let mut starter = StarterButton::default();
            let mut t = 0.0;
            for _ in 0..500 {
                car.set_starter(starter.update(&car, false, false, t));
                car.step(&Controls { clutch: Some(1.0), ..Default::default() }, 1e-3);
                t += 1e-3;
            }
            assert!(car.drivetrain().stalled());
            let mut pressed = true;
            let mut cranked = 0;
            while starter.update(&car, pressed, false, t) {
                pressed = false;
                car.set_starter(true);
                car.step(&Controls { clutch: Some(1.0), ..Default::default() }, 1e-3);
                t += 1e-3;
                cranked += 1;
                assert!(cranked < 3000, "never ran");
            }
            car.set_starter(false);
            assert!(!car.drivetrain().stalled() && car.drivetrain().rpm() > 500.0);
            assert!((50..1000).contains(&cranked), "cranked {cranked} ms");
            // A press while running does nothing.
            assert!(!starter.update(&car, true, true, t));
        }

        /// The session starts the tires and brakes at ambient (cold), a
        /// reset keeps what they have since gained, and the log carries
        /// them.
        #[test]
        fn tires_start_at_ambient_and_survive_a_reset() {
            let ambient = Ambient::from_celsius(12.0, 18.0);
            let v = venue(TireStart { ambient, ..TireStart::default() });
            let mut car = v.new_car();
            for t in car.tire_temperatures() {
                assert_eq!((t.surface, t.carcass, t.gas), (ambient.air, ambient.air, ambient.air));
            }
            assert_eq!(car.wheel(FL).ambient(), &ambient);
            assert_eq!(car.brake_temperatures(), Some([apex_vehicle::BrakeTemperatures::uniform(ambient.air); 4]));
            let c = Controls { steering_wheel_angle: 0.6, throttle: 0.4, ..Default::default() };
            for _ in 0..3000 {
                car.step(&c, 1e-3);
            }
            for _ in 0..500 {
                car.step(&Controls { brake: 0.5, ..c }, 1e-3);
            }
            let warmed = car.tire_temperatures();
            assert!(warmed[FL].surface > ambient.air, "no heating");
            let braked = car.brake_temperatures().unwrap();
            assert!(braked[FL].disc > ambient.air + 1.0, "no brake heating: {braked:?}");
            let reset = v.reset_car(&car);
            assert_eq!(reset.tire_temperatures(), warmed);
            assert_eq!(reset.brake_temperatures(), Some(braked));
            assert!(car.pad_thickness().unwrap()[FL] < car.definition().params.brakes.front.as_ref().unwrap().pad.thickness().unwrap(), "no pad wear");
            assert_eq!(reset.pad_thickness(), car.pad_thickness(), "the pads keep their wear");
            // --warm-tires warms the tires only, --warm-brakes the brakes
            // only (APE-222).
            let warm = venue(TireStart { warm: true, ..TireStart::default() }).new_car();
            assert_eq!(warm.wheel(RL).thermal(), &warm.wheel(RL).tire().thermal.warm());
            let air = TireStart::default().ambient.air;
            assert_eq!(warm.brake_temperatures(), Some([apex_vehicle::BrakeTemperatures::uniform(air); 4]));
            let warm = venue(TireStart { warm_brakes: true, ..TireStart::default() }).new_car();
            assert_eq!(warm.wheel(RL).thermal().surface, air);
            let front = warm.definition().params.brakes.front.clone().unwrap();
            assert_eq!(warm.brake_temperatures().unwrap()[FL], front.warm());
            // --cold-engine (APE-259): the driver's engine off at the air's
            // temperature, the robots' warm; a reset keeps its temperature
            // and idles it.
            let ambient = Ambient::from_celsius(5.0, 8.0);
            let v = venue(TireStart { ambient, cold_engine: true, ..TireStart::default() });
            let cold = v.new_car();
            let warm_oil = cold.definition().params.engine.oil.warm;
            assert!(cold.engine_temperature() == ambient.air && cold.drivetrain().stalled());
            assert_eq!(v.robot_car().engine_temperature(), warm_oil);
            let reset = v.reset_car(&cold);
            assert!(reset.engine_temperature() == ambient.air && !reset.drivetrain().stalled());
            assert_eq!(venue(TireStart::default()).new_car().engine_temperature(), warm_oil);

            let mut row = Vec::new();
            telemetry_row(&mut row, 0.0, &car, &CarOutput::default(), &c, 0.0, None, &mut None);
            let channels = telemetry_channels();
            // The channel count of the log and stream (26 before tire
            // temperatures, 34 before every wheel's slip ratio, APE-209, 36
            // before the fuel, APE-189, 38 before the brakes, APE-188, 46
            // before the driveline's, APE-75, 51 before the aero's, APE-212,
            // with the plank's, APE-211; 64 before the calipers, pads and
            // pedal travel, APE-222; 74 before the barrel's and firing
            // pulses, APE-230, 77 before the fuel's slosh and feed, APE-220,
            // 82 before the plank's power and wear, APE-236, 84 before the
            // calipers' vapour, APE-238, 88 before the aids', APE-264, 95
            // before the rack's and the assist's torque, APE-275).
            assert_eq!(channels.len(), 97);
            assert_eq!(row.len(), channels.len());
            let at = |name: &str| row[channels.iter().position(|ch| ch.name == name).unwrap()];
            assert!((at("tire_surface_fl") - (warmed[FL].surface - ZERO_CELSIUS)).abs() < 1e-9);
            assert!((at("brake_disc_fl") - (braked[FL].disc - ZERO_CELSIUS)).abs() < 1e-9);
            assert!((at("tire_pressure_rr") - car.wheel(RR).pressure() / 1e3).abs() < 1e-9);
            assert_eq!(at("crank_angle"), car.drivetrain().crank_angle().to_degrees());
            assert_eq!((at("dog_impulse"), at("dog_bounces")), (car.drivetrain().last_dog().0, 0.0));
            assert_eq!((at("dog_ratchets"), at("knocked_out"), at("firing_torque")), (0.0, 0.0, 0.0));
            assert_eq!(at("brake_vapour_rr"), braked[RR].vapour * 1e6);
            assert_eq!((at("brake_pressure_fl"), at("abs_active"), at("tc_torque_cap"), at("esc_active")), (0.0, 0.0, 0.0, 0.0));
            // The steering's split (APE-275), the last two.
            let o = CarOutput { rack_torque: 3.0, assist_torque: 2.0, steering_torque: 1.0, ..CarOutput::default() };
            telemetry_row(&mut row, 0.0, &car, &o, &c, 0.0, None, &mut None);
            assert_eq!(&channels[channels.len() - 2..].iter().map(|c| c.name.as_str()).collect::<Vec<_>>(), &["rack_torque", "assist_torque"]);
            assert_eq!(row[row.len() - 2..], [3.0, 2.0]);
        }

        /// Over Cadwell Park's sharpest crest (s ~ 2668 m, after Mansfield:
        /// the Mountain, R ~ 104 m) the AV-21's
        /// floor sees the ground under it (APE-211): with reference points
        /// a third of the way in from each axle, the ride height over the
        /// ground is below the one against the axle line by the crest's
        /// sagitta there, x (wb - x) k / 2 with the profile's vertical
        /// curvature k (the track's own, smoothed over ~10 stations).
        #[test]
        fn the_floor_sees_cadwells_mountain_crest() {
            let data = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../data");
            let track = Arc::new(Track::load(&data, "tracks/cadwell_park.toml").unwrap());
            let line = apex_track::RacingLine::centreline(&track);
            let (i, k) = line.vertical_curvature.iter().copied().enumerate().min_by(|a, b| a.1.total_cmp(&b.1)).unwrap();
            let mut def = CarDefinition::load(&data, "cars/av21.toml").unwrap();
            let p = &mut def.params;
            let wb = p.geometry.wheelbase;
            let front_axle = wb * (1.0 - p.mass.weight_front);
            let xs = [wb / 3.0, 2.0 * wb / 3.0];
            p.aero.map.as_mut().unwrap().reference_x = Some(xs);
            let mut car = Car::new(def);
            car.set_surface(track.clone());
            // Midway between the axles over the crest.
            let (at, ahead) = (line.points[i], line.tangents[i]);
            let cg = at + ahead * (front_axle - 0.5 * wb);
            car.place(cg.x, cg.y, ahead.y.atan2(ahead.x));
            let mut out = CarOutput::default();
            for _ in 0..2000 {
                out = car.step(&Controls { brake: 1.0, clutch: Some(1.0), ..Default::default() }, 1e-3);
            }
            let s = track.locate(car.position, None).s;
            println!("sharpest crest at s = {s:.0} m: radius {:.0} m", -1.0 / k);
            assert!((2500.0..2800.0).contains(&s), "the Mountain, after Mansfield: s = {s}");
            for r in 0..2 {
                let sagitta = -k * xs[r] * (wb - xs[r]) / 2.0;
                let a = &out.aero;
                let seen = a.axle_line_height[r] - a.attitude.ride_height[r];
                println!(
                    "  {} reference: {:.1} mm over the ground, {:.1} mm against the axle line, sagitta {:.1} mm",
                    ["front", "rear"][r],
                    a.attitude.ride_height[r] * 1e3,
                    a.axle_line_height[r] * 1e3,
                    sagitta * 1e3
                );
                // The road's roughness (~1.5 mm) is under the floor too.
                assert!((seen - sagitta).abs() < 0.35 * sagitta + 1.5e-3, "{seen} against {sagitta}");
            }
        }

        /// The aero channels (APE-212) reach session.csv: the AV-21 at
        /// speed logged as `drive` logs it, written and read back by name.
        /// They are appended, so the older columns keep their positions,
        /// and no new name starts like a column the readers find by prefix
        /// (ffb-replay's `time`, `steering_wheel`, `throttle`, `brake`;
        /// its track mode's `speed`, `gear`, `track_*`).
        #[test]
        fn aero_channels_reach_the_session_log() {
            let channels = telemetry_channels();
            let names: Vec<&str> = channels.iter().map(|c| c.name.as_str()).collect();
            assert_eq!(names.iter().position(|n| *n == "crank_angle"), Some(50), "older columns moved");
            let aero = AeroOutput::telemetry_channels();
            assert_eq!(aero.len(), AeroOutput::TELEMETRY_WIDTH);
            assert_eq!(&channels[51..51 + aero.len()], &aero[..]);
            for ch in &aero {
                for read in ["time", "speed", "steering_wheel", "throttle", "brake", "gear", "track_"] {
                    assert!(!ch.name.starts_with(read), "{} would shadow {read}", ch.name);
                }
                assert_eq!(names.iter().filter(|n| **n == ch.name).count(), 1, "{} twice", ch.name);
            }

            let data = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../data");
            let mut car = Car::new(CarDefinition::load(&data, "cars/av21.toml").unwrap());
            car.set_speed(60.0);
            let c = Controls { throttle: 1.0, ..Default::default() };
            let mut rec = Recorder::new(channels.clone());
            let (mut row, mut last) = (Vec::new(), CarOutput::default());
            for step in 0..1000 {
                last = car.step(&c, 1e-3);
                if step % 10 == 9 {
                    telemetry_row(&mut row, step as f64 * 1e-3, &car, &last, &c, 0.0, None, &mut None);
                    rec.record(&row);
                }
            }
            let mut csv = Vec::new();
            rec.write_csv(&mut csv).unwrap();
            let text = String::from_utf8(csv).unwrap();
            let mut lines = text.lines();
            let header: Vec<&str> = lines.next().unwrap().split(',').collect();
            let values: Vec<f64> = lines.last().unwrap().split(',').map(|v| v.parse().unwrap()).collect();
            let col = |name: &str| values[header.iter().position(|h| h.starts_with(&format!("{name} ["))).unwrap()];
            let a = &last.aero;
            // At 60 m/s the AV-21 sits below its 30 / 50 mm design height
            // and carries kilonewtons of downforce, the balance the axles'.
            let (front, rear) = (col("ride_height_front"), col("ride_height_rear"));
            assert!(front > 5.0 && front < 30.0 && rear > 5.0 && rear < 50.0, "ride heights {front} / {rear} mm");
            assert_eq!(front, a.attitude.ride_height[0] * 1e3);
            assert_eq!(col("downforce_front"), a.downforce[0]);
            assert_eq!(col("downforce_rear"), a.downforce[1]);
            assert!(a.downforce[0] + a.downforce[1] > 3000.0, "downforce {:?}", a.downforce);
            assert_eq!(col("drag"), a.drag);
            assert_eq!(col("cla_front"), a.coefficients.front);
            assert_eq!(col("cda"), a.coefficients.drag);
            let balance = 100.0 * a.downforce[0] / (a.downforce[0] + a.downforce[1]);
            assert!((col("aero_balance") - balance).abs() < 1e-9, "{} vs {balance}", col("aero_balance"));
            assert!(col("aero_yaw") >= 0.0 && col("aero_roll") >= 0.0);
        }

        /// A replay header rebuilds the venue it came from: same files,
        /// weather and options, and a car that starts bit-identical. Then
        /// the playback (resets included) ends where the recording did.
        #[test]
        fn replay_header_rebuilds_the_venue_and_plays_back() {
            let data = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../data");
            // By id, as `--track apex_park`.
            let (sel, mut track) = Track::open(&data, Some("apex_park")).unwrap();
            track.set_wetness(0.35);
            let digest = track.data_digest();
            let v = Venue {
                track: Some(Arc::new(track)),
                track_file: Some(sel.file),
                track_id: sel.id,
                wet: Some(0.35),
                auto_start: false,
                // Fuel aboard, burned (APE-189): the replay carries it.
                fuel: Some(3.0),
                ..venue(TireStart { ambient: Ambient::from_celsius(9.0, 14.0), warm: false, warm_brakes: false, cold_engine: true, thermal_grip: false, model: TireModel::MagicFormula })
            };
            let h = v.replay_header("test");
            assert_eq!((h.track.as_deref(), h.track_id.as_deref(), h.track_digest), (Some("tracks/apex_park.toml"), Some("apex_park"), Some(digest)));
            let bytes = TapeWriter::new(&h).finish(&v.new_car());
            let tape = Tape::parse(bytes).unwrap();
            assert_eq!(tape.header, h);
            let back = Venue::from_replay(&tape.header, &data).unwrap();
            assert_eq!((&back.car_file, &back.track_file, back.wet, back.auto_start), (&v.car_file, &v.track_file, v.wet, false));
            assert_eq!(back.track_id.as_deref(), Some("apex_park"));
            assert_eq!(track_mismatch(&tape.header, &back), None);
            let changed = replay::Header { track_digest: Some(digest ^ 1), ..tape.header.clone() };
            assert!(track_mismatch(&changed, &back).is_some_and(|w| w.contains("track data changed")));
            assert_eq!(back.track.as_ref().unwrap().conditions().wetness, 0.35);
            assert_eq!((back.tires.ambient, back.tires.warm, back.tires.thermal_grip), (v.tires.ambient, false, false));
            assert_eq!(back.new_car().state_digest(), h.start_digest);
            assert_eq!((back.fuel, back.new_car().fuel()), (Some(3.0), Some(3.0)));
            // The brakes (APE-238): worn pads, old fluid and a travel pedal
            // come back from the header.
            let braked = Venue { brake_pedal: PedalSensor::Travel { reserve: 0.25 }, ..v.clone() }.with_brakes(Some(PadsArg::Millimetres(6.0)), Some(9.0)).unwrap();
            let hb = braked.replay_header("test");
            let tb = Tape::parse(TapeWriter::new(&hb).finish(&braked.new_car())).unwrap();
            let bb = Venue::from_replay(&tb.header, &data).unwrap();
            assert_eq!((bb.pads, bb.fluid_water, bb.brake_pedal), (Some([6e-3; 4]), Some(1.5), PedalSensor::Travel { reserve: 0.25 }));
            assert_eq!(bb.def.params.brakes.fluid.unwrap().water_percent, 1.5);
            assert_eq!(bb.new_car().state_digest(), hb.start_digest);
            assert_ne!(hb.start_digest, h.start_digest);

            // Record a robot with a reset partway, play it back.
            let mut car = v.new_car();
            let mut tape = TapeWriter::new(&h);
            let mut pilot = Autopilot::new();
            let mut out = CarOutput::default();
            let track = v.track.clone().unwrap();
            for k in 0..8000 {
                if k == 5000 {
                    tape.command(Command::Reset);
                    car = v.reset_car(&car);
                    pilot.reset();
                }
                if k == 6500 {
                    recover(&v, &mut car, &mut tape, &None);
                    pilot.reset();
                }
                let c = pilot.controls(&track, &mut Taped { car: &mut car, tape: &mut tape }, &out, 1e-3);
                tape.step(&c);
                out = car.step(&c, 1e-3);
            }
            let tape = Tape::parse(tape.finish(&car)).unwrap();
            let mut pb = Playback::new(&tape, &back);
            let mut lines = Vec::new();
            while pb.step(&mut lines) {}
            assert_eq!(pb.steps(), 8000);
            assert_eq!(lines.iter().filter(|l| *l == "-- reset --").count(), 2, "the reset and the recovery");
            assert!(pb.verdict(&tape).unwrap().starts_with("ends bit-identical"));
            assert_eq!(pb.car.state_digest(), car.state_digest());
        }

        /// The session fuels the cars (APE-189): none in practice; a race
        /// its laps and a cool-down lap, qualifying its minutes and two
        /// laps, 5 % over the robot's estimate, up to a full tank;
        /// `--fuel` over all of it, within the tank. The cars carry it.
        #[test]
        fn the_session_sets_the_fuel() {
            let data = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../data");
            let (sel, track) = Track::open(&data, Some("apex_park")).unwrap();
            let v = Venue { track: Some(Arc::new(track)), track_file: Some(sel.file), track_id: sel.id, ..venue(TireStart::default()) };
            let tank = v.def.params.fuel.unwrap();
            let fuel = |race: Option<RaceSetup>, arg: Option<FuelArg>| Venue { race, fuel_arg: arg, ..v.clone() }.refuel().map(|v| v.fuel);
            assert_eq!(fuel(None, None).unwrap(), None, "practice: the car as weighed");
            let (per_lap, lap) = v.fuel_estimate().unwrap();
            assert!((0.15..0.3).contains(&per_lap) && (50.0..65.0).contains(&lap), "{per_lap} kg a lap, {lap} s");
            let race = fuel(Some(RaceSetup::race(10, 1)), None).unwrap().unwrap();
            assert!((race - 1.05 * 11.0 * per_lap).abs() < 1e-9, "{race} kg");
            let qualifying = fuel(Some(RaceSetup::qualifying(600)), None).unwrap().unwrap();
            assert!((qualifying - 1.05 * (600.0 / lap + 2.0) * per_lap).abs() < 1e-9, "{qualifying} kg");
            assert_eq!(fuel(Some(RaceSetup::race(200, 1)), None).unwrap(), Some(tank.capacity()), "no more than a full tank");
            assert_eq!(fuel(Some(RaceSetup::race(10, 1)), Some(FuelArg::Full)).unwrap(), Some(tank.capacity()));
            assert_eq!(fuel(None, Some(FuelArg::Litres(10.0))).unwrap(), Some(10.0 * tank.density_kg_per_l));
            assert_eq!(fuel(None, Some(FuelArg::Share(0.4))).unwrap(), Some(0.4 * tank.capacity()), "the menu's share");
            assert!(fuel(None, Some(FuelArg::Litres(tank.capacity_l + 1.0))).is_err(), "more than the tank holds");
            let fuelled = Venue { race: Some(RaceSetup::race(10, 1)), ..v.clone() }.refuel().unwrap();
            assert_eq!(fuelled.new_car().fuel(), Some(race));
            // A car without a tank carries none, and refuses --fuel.
            let mut bare = v.clone();
            bare.def.params.fuel = None;
            bare.fuel_plan = Arc::default();
            assert_eq!(Venue { race: Some(RaceSetup::race(10, 1)), ..bare.clone() }.refuel().unwrap().fuel, None);
            assert!(Venue { fuel_arg: Some(FuelArg::Full), ..bare }.refuel().is_err());
        }

        /// A grid from qualifying (APE-39): this car to the slot of its
        /// number, every robot to its number's slot with its own driver;
        /// the replay header keeps the grid.
        #[test]
        fn qualifying_sets_the_grid() {
            let data = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../data");
            let (sel, track) = Track::open(&data, Some("apex_park")).unwrap();
            let robots = Robot { centreline: false, pace: Some(1.0), level: None };
            let v = Venue { track: Some(Arc::new(track)), track_file: Some(sel.file), track_id: sel.id, ..venue(TireStart::default()) }.with_field(4, Focus::Back, robots);
            assert_eq!((v.grid_slot, v.number()), (Some(3), 4));
            let v = v.with_grid(vec![4, 2, 1, 3]);
            assert_eq!((v.grid_slot, v.number()), (Some(0), 4));
            let field = v.new_field(&robots.pilot(&v));
            let slots: Vec<(usize, u32)> = field.rivals.iter().map(|r| (r.slot, r.number)).collect();
            assert_eq!(slots, vec![(1, 2), (2, 1), (3, 3)]);
            assert!(field.rivals.iter().all(|r| r.pilot.driver.number == r.number));
            let track = v.track.clone().unwrap();
            let (x, y, _) = track.grid_slot(2);
            assert!((field.rivals[1].car.position - Vec3::new(x, y, field.rivals[1].car.position.z)).length() < 1e-9);
            let h = v.replay_header("test");
            assert_eq!(h.grid.as_deref(), Some(&[4, 2, 1, 3][..]));
            assert_eq!(Venue::from_replay(&h, &data).unwrap().number(), 4);
        }

        /// A session with a field (APE-27): the header brings back the
        /// field, the car's grid slot and the robots; playback drives the
        /// robots again and ends with the field's digest. A field that ends
        /// elsewhere is caught.
        #[test]
        fn a_field_replays_bit_identical_and_a_changed_one_is_caught() {
            let data = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../data");
            let (sel, track) = Track::open(&data, Some("apex_park")).unwrap();
            let robots = Robot { centreline: false, pace: Some(1.0), level: None };
            let v = Venue { track: Some(Arc::new(track)), track_file: Some(sel.file), track_id: sel.id, ..venue(TireStart::default()) }.with_field(4, Focus::Middle, robots);
            assert_eq!((v.field, v.grid_slot, v.number()), (4, Some(2), 3));
            let h = v.replay_header("test");
            assert_eq!((h.field, h.grid_slot, h.robots_centreline, h.robots_pace), (4, Some(2), false, Some(1.0)));
            let track = v.track.clone().unwrap();
            let mut car = v.new_car();
            let mut pilot = robots.pilot(&v);
            let mut field = v.new_field(&pilot);
            let mut contact = Some(field::touching(&car, &mut field, &v.def, &track, v.walls()));
            let mut tape = TapeWriter::new(&h);
            let mut out = CarOutput::default();
            for _ in 0..4000 {
                touch_before(&mut contact, &mut car);
                let c = pilot.controls_in_traffic(&track, &mut Taped { car: &mut car, tape: &mut tape }, &out, traffic(&contact), 0, 1e-3);
                tape.step(&c);
                out = car.step(&c, 1e-3);
                touch_after(&mut contact, &mut car, &mut out, 1e-3);
                field.step(&track, 1e-3);
            }
            tape.field_end(field.digest());
            let bytes = tape.finish(&car);
            let parsed = Tape::parse(bytes.clone()).unwrap();
            assert_eq!(parsed.field_digest, Some(field.digest()));
            let back = Venue::from_replay(&parsed.header, &data).unwrap();
            assert_eq!((back.field, back.grid_slot, back.robots), (4, Some(2), robots));
            let mut pb = Playback::new(&parsed, &back);
            while pb.step(&mut Vec::new()) {}
            let verdict = pb.verdict(&parsed).unwrap();
            assert!(verdict.contains("the 3 other cars too"), "{verdict}");
            // The same file with another field digest: diverged.
            let mut bad = bytes;
            let at = bad.len() - 17 - 8;
            bad[at] ^= 1;
            let parsed = Tape::parse(bad).unwrap();
            let mut pb = Playback::new(&parsed, &back);
            while pb.step(&mut Vec::new()) {}
            assert!(pb.verdict(&parsed).is_err());
        }

        #[test]
        fn the_suggested_level_matches_your_pace() {
            assert!((suggested_level(100.0, 58.0, 58.0) - 100.0).abs() < 1e-9);
            let slower = suggested_level(100.0, 58.0, 59.5);
            assert!((90.0..94.0).contains(&slower), "{slower}");
            assert!(suggested_level(100.0, 58.0, 57.5) > 100.0);
            assert_eq!(suggested_level(100.0, 58.0, 90.0), 50.0);
        }

        #[test]
        fn the_followed_car_steps_round_the_numbers() {
            assert_eq!(next_followed(3, vec![1, 2, 4], 0, true), 4);
            assert_eq!(next_followed(3, vec![1, 2, 4], 4, true), 1);
            assert_eq!(next_followed(3, vec![1, 2, 4], 1, false), 4);
            assert_eq!(next_followed(3, vec![1, 2, 4], 0, false), 2);
        }

        #[test]
        fn shifter_slots_decode_to_gears() {
            let map = ShifterMap { device: "shifter".into(), gears: vec![0, 1, 2, 3], reverse: Some(6) };
            assert_eq!(map.lever(0), 0);
            assert_eq!(map.lever(1 << 0), 1);
            assert_eq!(map.lever(1 << 3), 4);
            assert_eq!(map.lever(1 << 6), -1);
            assert_eq!(map.lever(1 << 5), 0, "unmapped button is neutral");
            let no_reverse = ShifterMap { reverse: None, ..map };
            assert_eq!(no_reverse.lever(1 << 6), 0);
        }

        #[test]
        fn configs_without_clutch_or_shifter_still_load() {
            let minimal = r#"
                wheel_device = "W"
                pedal_device = "P"
                wheel_rotation_deg = 900.0
                base_max_torque_nm = 12.0
                ffb_gain = 0.5
                ffb_max_output = 0.8
                [throttle]
                axis = 2
                released = -1.0
                pressed = 1.0
                [brake]
                axis = 99
                released = -1.0
                pressed = 1.0
            "#;
            let cfg: ControlsConfig = toml::from_str(minimal).unwrap();
            assert!(cfg.clutch.is_none() && cfg.shifter.is_none());
            // An axis the device does not have reads released, not a panic.
            let state = InputState::default();
            assert_eq!(cfg.brake.read(&state), 0.0);
            // Round trip without a shifter writes no [shifter] section.
            assert!(!toml::to_string(&cfg).unwrap().contains("shifter"));

            let with_shifter = format!("{minimal}\n[shifter]\ndevice = \"H\"\ngears = [0, 1, 2, 3]\n");
            let cfg: ControlsConfig = toml::from_str(&with_shifter).unwrap();
            assert_eq!(cfg.shifter.as_ref().unwrap().reverse, None);

            // No [display]: 4x MSAA, HUD on, triple screens off.
            let cfg: ControlsConfig = toml::from_str(minimal).unwrap();
            assert_eq!(cfg.display, DisplayConfig::default());
            assert!(!cfg.display.triple_screen.enabled && cfg.display.hud && cfg.display.preset().msaa_samples == 4);
            assert!(cfg.display.preset().shadows, "shadows on by default");
            assert_eq!(cfg.display.quality, Quality::High);
            // A [display] without `shadows` (as written before it existed)
            // keeps them on; `shadows = false` turns them off.
            let older = format!("{minimal}
[display]
msaa_samples = 4
hud = true
");
            assert!(toml::from_str::<ControlsConfig>(&older).unwrap().display.preset().shadows);
            let off = format!("{minimal}
[display]
shadows = false
");
            assert!(!toml::from_str::<ControlsConfig>(&off).unwrap().display.preset().shadows);
            // A preset, with the config's own MSAA over it.
            let low = format!("{minimal}
[display]
quality = \"low\"
msaa_samples = 4
");
            let d = toml::from_str::<ControlsConfig>(&low).unwrap().display;
            assert_eq!(d.quality, Quality::Low);
            let p = d.preset();
            assert!(p.msaa_samples == 4 && !p.ambient_occlusion && p.shadow_map_size == 1024);
            let o = d.render_options();
            assert!(o.msaa_samples == 4 && o.anisotropy == 4 && o.detail_distance == 0.5 && o.shadow_map_size == 1024);
            assert!(toml::from_str::<ControlsConfig>(&format!("{minimal}\n[display]\nquality = \"ultra\"\n")).is_err());
            // Written back, the unset overrides stay unset.
            let written = toml::to_string(&cfg).unwrap();
            assert!(written.contains("quality = \"high\"") && !written.contains("msaa_samples"), "{written}");
            // Partial triple-screen section: the rest keeps its defaults.
            let triple = format!("{minimal}\n[display.triple_screen]\nenabled = true\nbezel_mm = 30.0\n");
            let cfg: ControlsConfig = toml::from_str(&triple).unwrap();
            let t = &cfg.display.triple_screen;
            assert!(t.enabled && t.bezel_mm == 30.0 && t.distance_mm == 650.0);
            let g = t.geometry().unwrap();
            assert!((g.bezel - 0.030).abs() < 1e-12 && (g.side_angle - 60f64.to_radians()).abs() < 1e-12);
            // Typos and impossible rigs are errors, not silent defaults.
            assert!(toml::from_str::<ControlsConfig>(&format!("{minimal}\n[display]\nmsaa = 4\n")).is_err());
            let flat_out = TripleScreenConfig { side_angle_deg: 95.0, ..TripleScreenConfig::default() };
            assert!(flat_out.geometry().is_err());
        }

        /// `preview --repeatable` (APE-148): frame k sees the car after k *
        /// REPEATABLE_FRAME_STEPS physics steps, however the physics and
        /// render threads happen to be timed, so two runs see the same
        /// states, bit for bit (wheel spin and the smoothed acceleration
        /// integrate from snapshot to snapshot, so the cadence counts too).
        #[test]
        fn repeatable_frames_see_the_same_states_however_the_threads_are_timed() {
            let data = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../data");
            let tires = TireStart { ambient: Ambient::from_celsius(DEFAULT_AIR_C, DEFAULT_AIR_C + ROAD_ABOVE_AIR_C), ..TireStart::default() };
            let venue = Venue::open(&data, DEFAULT_CAR, Some(None), tires, true, None).expect("venue");
            let track = venue.track.clone().expect("track");
            let robot = Robot { centreline: false, pace: None, level: None };
            let dt = 1.0 / f64::from(PHYSICS_HZ);
            let total = repeatable_steps(0.8);
            assert_eq!(total, 800);
            // Every `physics_pause`th publish and `render_pause`th frame
            // sleeps a millisecond (0: never), to shuffle the timing.
            let run = |physics_pause: u64, render_pause: u64| -> Vec<[u64; 7]> {
                let shared = Shared::default();
                thread::scope(|s| {
                    let physics = s.spawn(|| {
                        let (mut car, mut pilot) = (venue.new_car(), robot.pilot(&venue));
                        let (mut out, mut c, mut steps, mut publishes) = (CarOutput::default(), Controls::default(), 0u64, 0u64);
                        while steps < total {
                            let Some(wanted) = shared.wanted_steps(steps) else { break };
                            while steps < wanted.min(total) {
                                c = pilot.controls(&track, &mut car, &out, dt);
                                out = car.step(&c, dt);
                                steps += 1;
                            }
                            if let Ok(mut snap) = shared.snapshot.lock() {
                                *snap = Snapshot::of(&car, &out, &c, steps as f64 * dt, &snap);
                            }
                            publishes += 1;
                            if physics_pause > 0 && publishes.is_multiple_of(physics_pause) {
                                thread::sleep(Duration::from_millis(1));
                            }
                            shared.steps_done(steps);
                        }
                    });
                    let mut seen = Vec::new();
                    // A few frames past the end, as the preview takes its
                    // last shots.
                    for frame in 0..total / REPEATABLE_FRAME_STEPS + 3 {
                        shared.want_steps((frame * REPEATABLE_FRAME_STEPS).min(total));
                        if render_pause > 0 && frame.is_multiple_of(render_pause) {
                            thread::sleep(Duration::from_millis(1));
                        }
                        shared.wait_for_steps(|| physics.is_finished()).expect("lockstep");
                        let s = *shared.snapshot.lock().expect("snapshot");
                        let shown = (frame * REPEATABLE_FRAME_STEPS).min(total) as f64 * dt;
                        assert!((s.time - shown).abs() < 1e-12, "frame {frame}: {} s, not {shown} s", s.time);
                        let w = &s.wheels[0];
                        seen.push([s.time, s.position.x, s.position.y, s.orientation.w, w.spin, s.acceleration.z, s.steering_wheel_angle].map(f64::to_bits));
                    }
                    shared.stop.store(true, Ordering::SeqCst);
                    seen
                })
            };
            let steady = run(0, 0);
            // The robot is on its way and the wheels turning by the end.
            let last = steady.last().map(|v| v.map(f64::from_bits)).expect("frames");
            assert!(last[4] != 0.0 && steady.first() != steady.last());
            assert!(steady == run(3, 0), "physics paused now and then");
            assert!(steady == run(0, 5), "frames paused now and then");
        }

        /// On triple screens a shot with its own camera (a mirror zoom, an
        /// orbit) is one symmetric view; the live view and the driver's eye
        /// keep the three screens (APE-116).
        #[test]
        fn shots_with_their_own_camera_skip_the_triple_projection() {
            let triple = Some(TripleScreenConfig::default().geometry().unwrap());
            let aspect = 16.0 / 9.0;
            let orbit = ShotView::Orbit { bearing: 0.0, distance: 5.0, height: 1.0, target: Vec3::ZERO };
            let fixed = ShotView::Fixed(apex_render::Camera { position: Vec3::ZERO, orientation: apex_core::math::Quat::IDENTITY, vertical_fov: 1.0 });
            let sun = ShotView::SunOrbit { bearing: 0.0, distance: 5.0, height: 1.0, target: Vec3::ZERO };
            for own in [ShotView::Mirror(0.25), orbit, sun, fixed, ShotView::Scenery("preview_scenery_gantry.png")] {
                assert!(frame_screens(triple, Some(own), aspect).is_none(), "{own:?}");
            }
            for rig in [ShotView::Live, ShotView::Cockpit, ShotView::CockpitPosed(1.0)] {
                assert!(frame_screens(triple, Some(rig), aspect).is_some(), "{rig:?}");
            }
            assert!(frame_screens(triple, None, aspect).is_some());
            // A single screen stays one view whatever the shot.
            assert!(frame_screens(None, None, aspect).is_none() && frame_screens(None, Some(ShotView::Cockpit), aspect).is_none());
        }

        #[test]
        fn display_args_override_the_config() {
            let args = DisplayArgs { triple: true, msaa: Some(1), no_hud: true, no_shadows: true, ..Default::default() };
            let d = args.apply(DisplayConfig::default());
            assert!(d.triple_screen.enabled && !d.hud && d.preset().msaa_samples == 1 && !d.preset().shadows);
            // No flags: the config stands.
            let cfg = DisplayConfig { msaa_samples: Some(8), ..DisplayConfig::default() };
            assert_eq!(DisplayArgs::default().apply(cfg.clone()), cfg);
            // --quality replaces the config's preset and its own settings;
            // flags go over it.
            let medium = DisplayArgs { quality: Some(Quality::Medium), ..Default::default() }.apply(cfg.clone());
            assert_eq!(medium.preset(), Quality::Medium.preset());
            let p = DisplayArgs { quality: Some(Quality::Medium), no_ao: true, msaa: Some(4), ..Default::default() }.apply(cfg).preset();
            assert!(p.msaa_samples == 4 && !p.ambient_occlusion && p.anisotropy == 8);
        }

        #[test]
        fn gear_labels() {
            assert_eq!(gear_label(-1), "R");
            assert_eq!(gear_label(0), "N");
            assert_eq!(gear_label(3), "3");
        }

        fn cli(args: &[&str]) -> Result<Cli, String> {
            parse(&args.iter().map(|a| a.to_string()).collect::<Vec<_>>())
        }

        /// `args` parsed into a mode and its options; panics if they don't.
        fn runs(args: &[&str]) -> (Mode, Options) {
            match cli(args) {
                Ok(Cli::Run(mode, options)) => (mode, *options),
                other => panic!("{args:?}: {other:?}"),
            }
        }

        /// The error `args` give; panics if they parse.
        fn refused(args: &[&str]) -> String {
            match cli(args) {
                Err(e) => e,
                Ok(c) => panic!("{args:?} parsed as {c:?}"),
            }
        }

        /// APE-158: a stray argument, an unknown command or option, or an
        /// option's missing or bad value is an error, never a drive.
        #[test]
        fn a_slip_on_the_command_line_is_an_error_not_a_drive() {
            // `cargo run -p apex-drive -- drive menu` drove, FFB live.
            assert!(refused(&["drive", "menu"]).contains("\"drive\""));
            assert!(refused(&["drive"]).contains("\"drive\""));
            assert!(refused(&["menu", "extra"]).contains("\"extra\""));
            assert!(refused(&["--trak", "x"]).contains("\"--trak\""));
            assert!(refused(&["preview", "abc"]).contains("\"abc\""));
            assert!(refused(&["bench", "--quality"]).contains("--quality"));
            assert!(refused(&["bench", "--quality", "ultra"]).contains("\"ultra\""));
            // A command after the options, or a second one.
            assert!(refused(&["--triple", "menu"]).contains("comes first"));
            assert!(refused(&["--track", "brands_hatch_gp", "preview"]).contains("comes first"));
            assert!(refused(&["menu", "drive"]).contains("comes first"));
            assert!(refused(&["preview", "10", "lap"]).contains("comes first"));
            for args in [
                &["menuu"][..],
                &["-x"],
                &["--track"],
                &["--track", "--triple"],
                &["preview", "10", "20"],
                &["preview", "-5"],
                &["preview", "0"],
                &["bench", "inf"],
                &["lap", "0"],
                &["lap", "2.5"],
                &["lap", "1", "2"],
                &["replay"],
                &["replay", "a.replay", "b.replay"],
                &["audio", "a.replay", "x"],
                &["audio", "30", "40"],
                &["calibrate", "fanatec", "pedals"],
                &["calibrate-buttons", "x"],
                &["calibrate-shifter", "x"],
                &["calibrate-menu", "x"],
                &["menu-preview", "x"],
                &["menu-preview", "--shots"],
                &["tracks", "extra"],
                &["tracks", "--track", "x"],
                &["dash-beacon", "x"],
                &["textures", "bogus"],
                &["textures", "standin", "a", "b"],
                &["textures", "standin", "--dry-run"],
                &["textures", "fetch", "--dryrun"],
                &["--size", "1920"],
                &["--size", "0x1080"],
                &["--date", "13-40"],
                &["--time", "25:00"],
                &["--sun", "20"],
                &["--sun", "95,270"],
                &["--skies", "june,march"],
                &["--clouds", "2"],
                &["--visibility", "0"],
                &["--rain", "-0.5"],
                &["--volume", "1.5"],
                &["--msaa", "four"],
                &["--field", "0"],
                &["--camera", "drone"],
                &["--race", "0"],
                &["--qualify", "0.1"],
                &["--fuel", "-1"],
                &["--fuel", "half"],
                &["--fuel"],
                &["--field", "61"],
                &["--gpu-budget", "0"],
                &["--wet", "2"],
                &["--pace", "0"],
                &["--gain", "nan"],
                &["--ambient", "warm"],
                &["--stream-port", "70000"],
                &["replay", "a.replay", "--speed", "0"],
            ] {
                refused(args);
            }
        }

        /// Every form in the usage header, README and CLAUDE.md parses
        /// as before.
        #[test]
        fn the_documented_command_lines_parse() {
            let (mode, o) = runs(&[]);
            assert_eq!(mode, Mode::Drive);
            assert!(o.track.is_none() && !o.proving_ground && o.car_file == DEFAULT_CAR && o.stream_port == Some(stream::DEFAULT_PORT));
            assert!(o.robot.pace.is_none() && !o.robot.centreline && o.auto_start && o.speed == 1.0);
            let (mode, o) = runs(&["--track", "brands_hatch_gp", "--triple"]);
            assert!(mode == Mode::Drive && o.track.as_deref() == Some("brands_hatch_gp") && o.display.triple);

            let (mode, o) = runs(&["preview", "20", "--track", "brands_hatch_gp", "--shots", "DIR", "--repeatable"]);
            assert_eq!(mode, Mode::Preview { seconds: 20.0 });
            assert!(o.display.shots == Some(PathBuf::from("DIR")) && o.display.repeatable);
            assert_eq!(runs(&["preview"]).0, Mode::Preview { seconds: 10.0 });
            assert_eq!(runs(&["preview", "3"]).0, Mode::Preview { seconds: 3.0 });
            let (_, o) = runs(&["preview", "--textures", "out/textures/standin"]);
            assert_eq!(o.display.textures.as_deref(), Some("out/textures/standin"));

            let (mode, o) = runs(&["bench", "--lap", "--date", "01-15"]);
            assert!(mode == Mode::Bench { seconds: 20.0 } && o.display.lap && o.display.date.as_deref() == Some("01-15"));
            let (mode, o) = runs(&["bench", "10", "--quality", "low", "--field", "24", "--size", "5760x1080", "--gpu-budget", "2.083", "--count-pixels", "--skies", "june,evening"]);
            assert_eq!(mode, Mode::Bench { seconds: 10.0 });
            let d = &o.display;
            assert!(d.quality == Some(Quality::Low) && d.field == Some(24) && d.size == Some((5760, 1080)) && d.gpu_budget == Some(2.083) && d.count_pixels);
            assert_eq!(runs(&["bench", "--skies", "all"]).1.display.skies.as_deref(), Some("all"));

            assert_eq!(runs(&["lap"]).0, Mode::Lap { laps: 2 });
            let (_, o) = runs(&["lap", "--race", "5", "--qualify", "10", "--camera", "tv"]);
            assert!(o.race == Some(5) && o.qualify == Some(10.0) && o.display.camera.as_deref() == Some("tv"));
            let (mode, o) = runs(&["lap", "3", "--track", "cadwell_park"]);
            assert!(mode == Mode::Lap { laps: 3 } && o.track.as_deref() == Some("cadwell_park"));
            let (_, o) = runs(&["lap", "1", "--pace", "0.9", "--centreline"]);
            assert!(o.robot.pace == Some(0.9) && o.robot.centreline);
            assert_eq!(runs(&["lap", "--fuel", "full"]).1.fuel, Some(FuelArg::Full));
            assert_eq!(runs(&["lap", "--fuel", "12.5"]).1.fuel, Some(FuelArg::Litres(12.5)));
            assert_eq!(runs(&["lap"]).1.fuel, None);

            assert_eq!(runs(&["audio"]).0, Mode::Audio { file: None, seconds: None });
            assert_eq!(runs(&["audio", "30"]).0, Mode::Audio { file: None, seconds: Some(30.0) });
            let (mode, o) = runs(&["audio", "out/drive/session.replay", "12", "--record", "out/a.wav", "--volume", "0.5"]);
            assert_eq!(mode, Mode::Audio { file: Some(PathBuf::from("out/drive/session.replay")), seconds: Some(12.0) });
            assert!(o.record == Some(PathBuf::from("out/a.wav")) && o.display.sound.volume == 0.5 && o.display.volume_set);
            assert_eq!(runs(&["audio", "x.replay"]).0, Mode::Audio { file: Some(PathBuf::from("x.replay")), seconds: None });

            let (mode, o) = runs(&["replay", "out/drive/session.replay", "--headless", "--speed", "4"]);
            assert!(mode == Mode::Replay { file: PathBuf::from("out/drive/session.replay") } && o.headless && o.speed == 4.0);

            assert_eq!(runs(&["menu"]).0, Mode::Menu);
            assert_eq!(runs(&["menu", "--track", "brands_hatch_indy", "--triple"]).0, Mode::Menu);
            let (mode, o) = runs(&["menu-preview", "--shots", "DIR", "--triple", "--test-library"]);
            assert!(mode == Mode::MenuPreview && o.display.shots.is_some() && o.display.triple && o.display.test_library);
            assert_eq!(runs(&["calibrate"]).0, Mode::Calibrate { device: None });
            assert_eq!(runs(&["calibrate", "Fanatec"]).0, Mode::Calibrate { device: Some("Fanatec".into()) });
            assert_eq!(runs(&["calibrate-buttons"]).0, Mode::CalibrateButtons);
            assert_eq!(runs(&["calibrate-shifter"]).0, Mode::CalibrateShifter);
            assert_eq!(runs(&["calibrate-menu"]).0, Mode::CalibrateMenu);

            assert!(matches!(cli(&["tracks"]), Ok(Cli::Tracks)));
            assert!(matches!(cli(&["dash-beacon"]), Ok(Cli::DashBeacon)));
            assert!(matches!(cli(&["--help"]), Ok(Cli::Help)));
            assert!(matches!(cli(&["preview", "-h"]), Ok(Cli::Help)));
            use crate::textures::Action;
            assert!(matches!(cli(&["textures"]), Ok(Cli::Textures(Action::List))));
            assert!(matches!(cli(&["textures", "standin"]), Ok(Cli::Textures(Action::Standin(d))) if d == Path::new(crate::textures::STANDIN_ROOT)));
            assert!(matches!(cli(&["textures", "standin", "out/x"]), Ok(Cli::Textures(Action::Standin(d))) if d == Path::new("out/x")));
            assert!(matches!(cli(&["textures", "fetch", "--dry-run"]), Ok(Cli::Textures(Action::Fetch(f))) if f.dry_run && !f.force && f.only.is_empty()));
            assert!(matches!(
                cli(&["textures", "fetch", "--force", "--optional", "asphalt", "grass"]),
                Ok(Cli::Textures(Action::Fetch(f))) if f.force && f.optional && f.only == ["asphalt", "grass"]
            ));
        }

        /// Every option in the usage header, with its value.
        #[test]
        fn every_option_parses() {
            let (mode, o) = runs(&[
                "--car", "cars/x.toml", "--track", "t", "--proving-ground", "--gain", "0.8", "--quality", "medium", "--msaa", "1", "--no-hud",
                "--no-shadows", "--no-ao", "--no-auto-exposure", "--head-movement", "--date", "2026-01-15", "--time", "18:30", "--sun", "-5,270",
                "--clouds", "0.5", "--visibility", "12", "--rain", "0.3", "--test-scene", "--ambient", "-5", "--track-temp", "10",
                "--warm-tires", "--no-thermal-grip", "--wet", "0.5", "--no-auto-start", "--record", "out/x.replay", "--stream-port", "5000",
                "--no-sound", "--volume", "0", "--no-dash", "--listen-at", "300", "--damage", "--ai-level", "92",
            ]);
            assert_eq!(mode, Mode::Drive);
            assert!(o.car_file == "cars/x.toml" && o.track.as_deref() == Some("t") && o.proving_ground && o.gain == Some(0.8));
            let d = &o.display;
            assert!(d.quality == Some(Quality::Medium) && d.msaa == Some(1) && d.no_hud && d.no_shadows && d.no_ao && d.no_auto_exposure);
            assert!(d.head_movement && d.date.as_deref() == Some("2026-01-15") && d.time.as_deref() == Some("18:30") && d.sun == Some((-5.0, 270.0)));
            assert!(d.clouds == Some(0.5) && d.visibility == Some(12.0) && d.rain == Some(0.3) && d.test_scene && !d.sound.enabled && d.volume_set);
            assert!(o.tires.warm && !o.tires.warm_brakes && !o.tires.thermal_grip && o.tires.ambient == Ambient::from_celsius(-5.0, 10.0));
            assert!(o.wet == Some(0.5) && !o.auto_start && o.record == Some(PathBuf::from("out/x.replay")) && o.stream_port == Some(5000) && o.no_dash);
            assert_eq!(o.listen_at, Some(300.0));
            assert!(o.damage && o.ai_level == Some(92.0));
            // The road defaults to the air plus 5; --no-stream; --track
            // after --proving-ground wins, as before.
            let (_, o) = runs(&["--ambient", "10", "--no-stream", "--proving-ground", "--track", "t"]);
            assert!(o.tires.ambient == Ambient::from_celsius(10.0, 15.0) && o.stream_port.is_none() && !o.proving_ground);
            let (_, o) = runs(&["--warm-brakes"]);
            assert!(o.tires.warm_brakes && !o.tires.warm, "--warm-brakes warms the brakes only (APE-222)");
            let (_, o) = runs(&["--cold-engine"]);
            assert!(o.tires.cold_engine && !TireStart::default().cold_engine);
            // The brakes across sessions (APE-238).
            let (_, o) = runs(&["--pads", "carried", "--fluid-age", "6"]);
            assert_eq!((o.pads, o.fluid_age), (Some(PadsArg::Carried), Some(6.0)));
            assert_eq!(runs(&["--pads", "4.5"]).1.pads, Some(PadsArg::Millimetres(4.5)));
            assert_eq!(runs(&["--pads", "new"]).1.pads, Some(PadsArg::New));
            assert!(refused(&["--pads", "worn"]).contains("--pads"));
            assert!(refused(&["--fluid-age", "-1"]).contains("--fluid-age"));
        }

        /// The brakes as set up (APE-238): the fluid's age into every car,
        /// pads of a thickness into the driver's car only, the robots on
        /// new pads; too thick refused.
        #[test]
        fn fluid_age_and_pads_set_the_driver_s_brakes() {
            let v = venue(TireStart::default()).with_brakes(Some(PadsArg::Millimetres(4.0)), Some(12.0)).unwrap();
            let f = v.def.params.brakes.fluid.unwrap();
            assert!((f.water_percent - 2.0).abs() < 1e-12 && v.fluid_water == Some(f.water_percent));
            assert!(f.boiling_point() < f.dry_boiling_point_c + ZERO_CELSIUS - 40.0, "{}", f.boiling_point());
            assert_eq!(v.new_car().pad_thickness(), Some([4e-3; 4]));
            assert_eq!(v.robot_car().pad_thickness(), Some([12e-3; 4]), "the robots start on new pads");
            assert!(v.brakes_text().starts_with("pads 4.00 / 4.00"), "{}", v.brakes_text());
            assert!(venue(TireStart::default()).with_brakes(Some(PadsArg::Millimetres(30.0)), None).is_err());
            let new = venue(TireStart::default()).with_brakes(Some(PadsArg::New), None).unwrap();
            assert_eq!((new.pads, new.fluid_water), (None, None));
            assert_eq!(new.new_car().state_digest(), venue(TireStart::default()).new_car().state_digest());
        }

        #[test]
        fn column_feel_is_the_car_column_through_the_gain() {
            let column = ColumnParams { inertia: 0.025, friction: 0.3, damping: 0.2, friction_speed: 0.3 };
            let (gain, base, half) = (0.5, 12.0, 450f64.to_radians());
            let feel = column_feel(&column, gain, base, half);
            for omega in [-6.0, -1.0, -0.2, 0.0, 0.05, 0.4, 3.0] {
                // ISO + = left; device + = right.
                let device = feel.force(-omega / half);
                let expected = -column.torque(omega) * gain / base;
                assert!((device - expected).abs() < 1e-12, "omega {omega}: {device} vs {expected}");
            }
        }
    }
}
