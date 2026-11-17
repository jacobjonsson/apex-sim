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
//!                              times and whether each lap is valid, and
//!                              per lap the rim torque the FFB would get
//!                              (peak, p99, slew, 10 ms steps, spikes; on
//!                              kerbs apart; app/steer_stats.rs, APE-371)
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
//!   drive scenario NAME|all|list   named headless scenarios (a pass, a
//!                              standing start, a barrier hit, side contact,
//!                              a spin), each checked, scenarios x seeds
//!                              (`--seeds N`) on `--jobs N` threads, with an
//!                              event trace per run (robots' decisions,
//!                              contacts, barriers, marshals) under
//!                              out/scenario/<name>/<seed>.trace (`--trace
//!                              PATH`); `--set K=V` a parameter. No window,
//!                              no GPU, no devices (app/scenario.rs,
//!                              scenario/, trace.rs)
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
//!                        e.g. zandvoort) or a track file relative
//!                        to data/ (tracks/zandvoort.toml); default
//!                        the library's first track, zandvoort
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
//!                        library (the default track's for the proving
//!                        ground); override [display.sky]; default 06-20
//!                        14:00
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
//!          --video FILE  preview: record the view as an H.264 MP4 (APE-352):
//!                        each frame is piped raw into ffmpeg (on the PATH,
//!                        or --ffmpeg PATH, or APEX_FFMPEG), in lockstep
//!                        with physics at --fps (default 60) frames per
//!                        simulated second, so it plays at real speed
//!                        however slowly it was drawn. Implies
//!                        --repeatable; the camera stays as --camera puts
//!                        it (no switch to chase halfway). --size sets the
//!                        frame, --no-hud hides the HUD
//!          --frames DIR  preview: the same frames as PNGs, DIR/frame_000000.png
//!                        ... (8 MB each at 1920x1080: give --clip)
//!          --clip FROM,TO   with --video or --frames: only the frames from
//!                        FROM to TO s of simulated time; the run ends at TO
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
//!                        centreline (default: a racing line, minimum
//!                        curvature refined towards minimum time, with a
//!                        speed profile from the car's grip)
//!          --record FILE where the replay goes (default out/drive/
//!                        session.replay, preview.replay or lap.replay)
//!          --summary FILE   preview/bench/lap: also write what the run
//!                        measured as JSON (pass/fail and why, fps, GPU ms
//!                        per pass, FFB and physics timing, laps and their
//!                        checks, shots and logs; see app/summary.rs), for
//!                        `cargo xtask verify`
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
mod learn;
#[cfg_attr(not(windows), allow(dead_code))]
mod replay;
#[cfg(windows)]
mod arms;
#[cfg(windows)]
mod car_model;
#[cfg(windows)]
mod visual;
mod livery;
mod skin;
#[cfg_attr(not(windows), allow(dead_code))]
mod scenario;
mod trace;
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
    // The modes, one module each; `run` below parses the command line and
    // calls the mode's entry point.
    mod audio;
    mod bench;
    mod calibrate;
    mod front_end;
    mod lap;
    mod playback;
    mod preview;
    mod scenario;
    mod session;
    // Shared by the modes.
    mod cli;
    mod config;
    mod display;
    mod racing;
    mod render_loop;
    mod shared;
    mod steer_stats;
    mod summary;
    mod telemetry;
    mod venue;
    mod video;
    #[cfg(test)]
    mod tests;

    use apex_core::telemetry::stream;
    use crate::race::RaceSetup;
    use crate::dash;
    use crate::field::Focus;
    use crate::quality::Quality;
    use apex_render::sun::DateTime;
    use apex_tire::Ambient;
    use std::error::Error;
    use std::path::{Path, PathBuf};
    use self::audio::{render_replay_audio, render_robot_audio};
    use self::bench::{BENCH_SKIES, bench};
    use self::calibrate::{calibrate, calibrate_buttons, calibrate_menu, calibrate_shifter};
    use self::cli::{COMMANDS, USAGE, parsed, real, seconds, value};
    use self::config::DEFAULT_YEAR;
    use self::display::DisplayArgs;
    use self::front_end::{front_end, menu_preview};
    use self::lap::headless_laps;
    use self::playback::play;
    use self::preview::{budget_verdict, preview};
    use self::session::drive;
    use self::venue::{Ended, PadsArg, Robot, TireStart, Venue, list_tracks, sessions};

    pub(crate) type AnyResult<T> = Result<T, Box<dyn Error + Send + Sync>>;

    const DEFAULT_CAR: &str = "cars/ff1600_placeholder.toml";
    /// Air temperature without `--ambient` [degC].
    const DEFAULT_AIR_C: f64 = 20.0;
    /// The road is this much warmer than the air without `--track-temp` [K].
    const ROAD_ABOVE_AIR_C: f64 = 5.0;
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
        Scenario(self::scenario::Action),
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
        /// `--summary FILE`: preview, bench and lap write their JSON there.
        summary: Option<PathBuf>,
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

    /// `--fuel L` or `--fuel full` (APE-189), or the front end's share of
    /// the tank (APE-220).
    #[derive(Debug, Clone, Copy, PartialEq)]
    pub(crate) enum FuelArg {
        Full,
        Litres(f64),
        Share(f64),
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
            Some("scenario") => return self::scenario::parse(&args[1..]).map(Cli::Scenario),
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
        let mut summary = None;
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
                "--video" => display.record.video = Some(PathBuf::from(value(&mut it, flag, "a file, e.g. out/video/lap.mp4")?)),
                "--frames" => display.record.frames = Some(PathBuf::from(value(&mut it, flag, "a directory")?)),
                "--ffmpeg" => display.record.ffmpeg = Some(PathBuf::from(value(&mut it, flag, "ffmpeg's executable")?)),
                "--fps" => {
                    let n = parsed(flag, value(&mut it, flag, "frames per second")?, "10 .. 250 frames per second")?;
                    if !(10..=250).contains(&n) {
                        return Err(format!("--fps {n}: expected 10 .. 250 frames per second"));
                    }
                    display.record.fps = Some(n);
                }
                "--clip" => {
                    let v = value(&mut it, flag, "FROM,TO in seconds")?;
                    let (a, b) = v.split_once(',').ok_or(format!("--clip {v:?}: expected FROM,TO in seconds, e.g. 122,247"))?;
                    let a = real(flag, a, "FROM, 0 or more seconds", |a| a >= 0.0)?;
                    display.record.clip = Some((a, real(flag, b, "TO, seconds after FROM", |b| b > a)?));
                }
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
                "--summary" => summary = Some(PathBuf::from(value(&mut it, flag, "a file")?)),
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
        // Recording (APE-352): the preview's, in lockstep with physics.
        let rec = &display.record;
        if rec.on() {
            let Mode::Preview { seconds } = mode else {
                return Err("--video and --frames are for drive preview".into());
            };
            if display.shots.is_some() {
                return Err("--shots and --video or --frames: one at a time".into());
            }
            if let Some((_, to)) = rec.clip.filter(|&(_, to)| to > seconds) {
                return Err(format!("--clip ends at {to} s, after the run's {seconds} s (drive preview SECONDS)"));
            }
            display.repeatable = true;
        } else if rec.fps.is_some() || rec.clip.is_some() || rec.ffmpeg.is_some() {
            return Err("--fps, --clip and --ffmpeg go with --video or --frames".into());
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
                summary,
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
            // Headless scenarios: no window, no GPU, no devices.
            Cli::Scenario(action) => return self::scenario::command(&action),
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
        // A person driving never waits for the GPU lock; their mark tells
        // a preview or bench beside them its timings are off (`gpu_lock`).
        let _live = matches!(mode, Mode::Drive | Mode::Menu).then(apex_platform::gpu_lock::DriveLive::hold);
        // `--summary`: the JSON beside the console, written on failure
        // too (a run that failed before measuring anything says why).
        let summary_mode = match mode {
            Mode::Preview { .. } => Some("preview"),
            Mode::Bench { .. } => Some("bench"),
            Mode::Lap { .. } => Some("lap"),
            _ => None,
        };
        let summary = match (&o.summary, summary_mode) {
            (Some(path), Some(_)) => Some(summary::Context::new(path, &args)),
            (Some(_), None) => return Err("--summary is for preview, bench and lap".into()),
            (None, _) => None,
        };
        let result = (|| -> AnyResult<()> {
        match mode {
            Mode::Calibrate { device } => calibrate(device.as_deref()),
            Mode::CalibrateButtons => calibrate_buttons(),
            Mode::CalibrateShifter => calibrate_shifter(&venue()?),
            Mode::Preview { seconds } => {
                let venue = Venue { robots: field_robots(o.robot), ..venue()? };
                let record = record_to("preview.replay");
                let result = preview(&venue, seconds, display, o.stream_port, &record, o.robot);
                let verdict = match &result {
                    Ok((_, checks)) => budget_verdict(checks),
                    Err(e) => Err(e.to_string().into()),
                };
                if let Some(s) = &summary {
                    s.preview(&venue, display.shots.as_deref(), &record, &result, &verdict)?;
                }
                verdict
            }
            Mode::Bench { seconds } => bench(&Venue { robots: field_robots(o.robot), ..venue()? }, seconds, display, &record_to("bench.replay"), o.robot, summary.as_ref()),
            Mode::Lap { laps } => {
                let venue = venue()?.with_field(display.field.unwrap_or(1), Focus::Pole, field_robots(o.robot));
                let mut log = Vec::new();
                let result = sessions(&venue, qualifying, race, |v, q| headless_laps(v, laps, o.robot, &record_to(if q { "qualifying.replay" } else { "lap.replay" }), &mut log).map(|race| Ended { race, restart: false }));
                if let Some(s) = &summary {
                    // The robot as `cargo test` checks its lap window.
                    let as_tested = o.car_file == DEFAULT_CAR && o.robot == Robot::default() && venue.field <= 1 && venue.race.is_none() && !o.tires.warm && !o.tires.warm_brakes && !o.tires.cold_engine && o.pads.is_none() && o.fluid_age.is_none() && o.tires.thermal_grip && o.tires.model == TireStart::default().model && o.tires.ambient == Ambient::from_celsius(DEFAULT_AIR_C, DEFAULT_AIR_C + ROAD_ABOVE_AIR_C) && o.wet.is_none();
                    s.lap(&venue, laps, as_tested, &log, &record_to("lap.replay"), &result)?;
                }
                result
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
                    let venue = Venue { damage: o.damage, race: race.or(qualifying), fuel_arg, pit_start: true, ..Venue::open(Path::new("data"), &sel.car_file, Some(Some(&sel.track_id)), o.tires, o.auto_start, o.wet)? }.with_field(sel.opponents as usize + 1, Focus::Back, robots).refuel()?;
                    // The menu's pads and fluid (APE-238), as the fuel.
                    let pads = if sel.pads_carried { Some(PadsArg::Carried) } else { o.pads };
                    let fluid_age = if sel.fluid_months > 0 { Some(f64::from(sel.fluid_months)) } else { o.fluid_age };
                    let venue = venue.with_brakes(pads, fluid_age)?;
                    sessions(&venue, qualifying, race, |v, q| drive(v, &sel.car_file, o.gain, o.no_dash, display, o.stream_port, &record_to(if q { "qualifying.replay" } else { "session.replay" })))
                }
                None => Ok(()),
            },
            Mode::Drive => {
                // Practice from the pit box; the robot modes keep the grid.
                let venue = Venue { pit_start: true, ..venue()? }.with_field(display.field.unwrap_or(1), Focus::Back, field_robots(Robot::default()));
                sessions(&venue, qualifying, race, |v, q| drive(v, &o.car_file, o.gain, o.no_dash, display, o.stream_port, &record_to(if q { "qualifying.replay" } else { "session.replay" })))
            }
        }
        })();
        if let (Some(s), Some(mode), Err(e)) = (&summary, summary_mode, &result) {
            s.failed_unless_written(mode, &e.to_string())?;
        }
        result
    }
}
