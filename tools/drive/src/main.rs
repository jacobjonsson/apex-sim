#![deny(clippy::disallowed_methods)]
#[global_allocator]
static ALLOC: apex_platform::alloc_count::CountingAlloc = apex_platform::alloc_count::CountingAlloc;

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
#[cfg_attr(not(windows), allow(dead_code))]
mod arms;
#[cfg_attr(not(windows), allow(dead_code))]
mod rig;
#[cfg_attr(not(windows), allow(dead_code))]
mod body;
#[cfg_attr(not(windows), allow(dead_code))]
mod car_model;
#[cfg_attr(not(windows), allow(dead_code))]
mod visual;
mod livery;
mod skin;
#[cfg_attr(not(windows), allow(dead_code))]
mod scenario;
#[cfg_attr(not(windows), allow(dead_code))]
mod fixtures;
mod trace;
mod walls;
mod wear;
#[cfg_attr(not(windows), allow(dead_code))]
mod cockpit;
#[cfg_attr(not(windows), allow(dead_code))]
mod effects;
#[cfg_attr(not(windows), allow(dead_code))]
mod head;
#[cfg_attr(not(windows), allow(dead_code))]
mod marshal;
#[cfg_attr(not(windows), allow(dead_code))]
mod tv;
mod horizon;
mod villages;
#[cfg_attr(not(windows), allow(dead_code))]
mod quality;
#[cfg_attr(not(windows), allow(dead_code))]
mod scene;
#[cfg_attr(not(windows), allow(dead_code))]
mod scenery;
#[cfg_attr(not(windows), allow(dead_code))]
mod surface;
#[cfg_attr(not(windows), allow(dead_code))]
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

#[cfg_attr(not(windows), allow(dead_code))]
mod app {
    mod audio;
    #[cfg(windows)]
    mod bench;
    mod bench_skies;
    #[cfg(windows)]
    mod calibrate;
    #[cfg(windows)]
    mod fixtures;
    #[cfg(windows)]
    mod front_end;
    mod lap;
    mod playback;
    mod record;
    #[cfg(windows)]
    mod replay_window;
    #[cfg(windows)]
    mod preview;
    mod scenario;
    #[cfg(windows)]
    mod session;
    mod cli;
    mod config;
    mod display;
    #[cfg(windows)]
    mod render_loop;
    mod shared;
    mod steer_stats;
    mod step_meter;
    mod summary;
    mod targets;
    #[cfg(windows)]
    mod telemetry;
    mod trajectory;
    mod venue;
    #[cfg(windows)]
    mod video;
    #[cfg(test)]
    mod tests;

    use apex_core::telemetry::stream;
    #[cfg(windows)]
    use crate::dash;
    use crate::quality::Quality;
    use apex_render::sun::DateTime;
    use apex_tire::Ambient;
    use std::error::Error;
    use std::path::{Path, PathBuf};
    use self::audio::{render_replay_audio, render_robot_audio};
    #[cfg(windows)]
    use self::bench::bench;
    use self::bench_skies::BENCH_SKIES;
    #[cfg(windows)]
    use self::calibrate::{calibrate, calibrate_buttons, calibrate_menu, calibrate_shifter};
    use self::cli::{COMMANDS, USAGE, parsed, real, seconds, value};
    use self::config::DEFAULT_YEAR;
    use self::display::DisplayArgs;
    #[cfg(windows)]
    use self::front_end::{front_end, menu_preview};
    use self::lap::headless_laps;
    use self::playback::play_headless;
    #[cfg(windows)]
    use self::preview::{budget_verdict, preview};
    #[cfg(windows)]
    use self::replay_window::play;
    #[cfg(windows)]
    use self::session::drive;
    #[cfg(windows)]
    use self::venue::{PadsArg, practice};
    #[cfg(not(windows))]
    use self::venue::PadsArg;
    use self::venue::{Pace, Robot, TireStart, Venue, list_tracks};

    pub(crate) type AnyResult<T> = Result<T, Box<dyn Error + Send + Sync>>;

    const DEFAULT_CAR: &str = crate::menu::DEFAULT_CAR;
    const DEFAULT_AIR_C: f64 = 20.0;
    const ROAD_ABOVE_AIR_C: f64 = 5.0;
    #[derive(Debug, Clone)]
    enum Cli {
        Help,
        Tracks,
        Textures(crate::textures::Action),
        Scenario(self::scenario::Action),
        Campaign(self::scenario::CampaignAction),
        Fixtures(crate::fixtures::Action),
        DashBeacon,
        Run(Mode, Box<Options>),
    }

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
        Audio { file: Option<PathBuf>, seconds: Option<f64> },
        Menu,
        MenuPreview,
    }

    #[cfg(not(windows))]
    impl Mode {
        fn command(&self) -> &'static str {
            match self {
                Mode::Drive => "driving (drive with no command)",
                Mode::Calibrate { .. } => "drive calibrate",
                Mode::CalibrateButtons => "drive calibrate-buttons",
                Mode::CalibrateShifter => "drive calibrate-shifter",
                Mode::CalibrateMenu => "drive calibrate-menu",
                Mode::Preview { .. } => "drive preview",
                Mode::Bench { .. } => "drive bench",
                Mode::Lap { .. } => "drive lap",
                Mode::Replay { .. } => "drive replay without --headless",
                Mode::Audio { .. } => "drive audio",
                Mode::Menu => "drive menu",
                Mode::MenuPreview => "drive menu-preview",
            }
        }
    }

    #[derive(Debug, Clone)]
    struct Options {
        car_file: String,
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
        trajectory: Option<PathBuf>,
        summary: Option<PathBuf>,
        headless: bool,
        speed: f64,
        no_dash: bool,
        damage: bool,
        fuel: Option<FuelArg>,
        pads: Option<PadsArg>,
        fluid_age: Option<f64>,
    }

    #[derive(Debug, Clone, Copy, PartialEq)]
    pub(crate) enum FuelArg {
        Full,
        Litres(f64),
        Share(f64),
    }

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
            Some("campaign") => return self::scenario::parse_campaign(&args[1..]).map(Cli::Campaign),
            Some("fixtures") => return crate::fixtures::parse_args(&args[1..]).map(Cli::Fixtures),
            Some("dash-beacon") => return nothing_after("dash-beacon").map(|()| Cli::DashBeacon),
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
        let mut kerbs = None;
        let mut wet = None;
        let mut record = None;
        let mut trajectory = None;
        let mut summary = None;
        let mut headless = false;
        let mut speed = 1.0;
        let mut no_dash = false;
        let mut damage = false;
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
                "--model" => display.model = Some(value(&mut it, flag, "a .glb file or none")?.to_string()),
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
                "--pace" => pace = Some(value(&mut it, flag, "a lateral g or grip[:SHARE]")?.parse::<Pace>()?),
                "--centreline" => centreline = true,
                "--kerbs" => kerbs = Some(real(flag, value(&mut it, flag, "metres onto the kerb")?, "0 .. 2 m past the asphalt's edge", |m| (0.0..=2.0).contains(&m))?),
                "--gain" => gain = Some(real(flag, value(&mut it, flag, "a value")?, "a number", |_| true)?),
                "--record" => record = Some(PathBuf::from(value(&mut it, flag, "a file")?)),
                "--trajectory" => trajectory = Some(PathBuf::from(value(&mut it, flag, "a file")?)),
                "--summary" => summary = Some(PathBuf::from(value(&mut it, flag, "a file")?)),
                "--headless" => headless = true,
                "--speed" => speed = real(flag, value(&mut it, flag, "a factor")?, "a positive factor", |s| s > 0.0)?,
                "--damage" => damage = true,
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
        if trajectory.is_some() && !(headless && matches!(mode, Mode::Replay { .. })) {
            return Err("--trajectory is for drive replay FILE --headless".into());
        }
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
                robot: Robot { centreline, pace, kerbs },
                wet,
                record,
                trajectory,
                summary,
                headless,
                speed,
                no_dash,
                damage,
                fuel,
                pads,
                fluid_age,
            }),
        ))
    }

    #[cfg(not(windows))]
    fn needs_windows(command: &str) -> String {
        format!("{command} needs Windows (Direct3D 12, DirectInput): on this system drive runs lap, scenario, campaign, tracks, textures, audio and replay --headless")
    }

        pub fn run(args: Vec<String>) -> AnyResult<()> {
        let (mode, o) = match parse(&args).map_err(|e| format!("{e}\n\n{USAGE}"))? {
            Cli::Help => {
                println!("{USAGE}");
                return Ok(());
            }
            Cli::Tracks => return list_tracks(Path::new("data")),
            Cli::Textures(action) => return Ok(crate::textures::command(&action)?),
            Cli::Scenario(action) => return self::scenario::command(&action),
            Cli::Campaign(action) => return self::scenario::campaign_command(&action),
            #[cfg(windows)]
            Cli::Fixtures(action) => return self::fixtures::command(&action),
            #[cfg(windows)]
            Cli::DashBeacon => {
                dash::beacon();
                return Ok(());
            }
            #[cfg(not(windows))]
            Cli::Fixtures(_) => return Err(needs_windows("drive fixtures").into()),
            #[cfg(not(windows))]
            Cli::DashBeacon => return Err(needs_windows("drive dash-beacon").into()),
            Cli::Run(mode, options) => (mode, options),
        };
        let display = &o.display;
        let venue = || Venue::open(Path::new("data"), &o.car_file, (!o.proving_ground).then_some(o.track.as_deref()), o.tires, o.auto_start, o.wet).and_then(|v| Venue { damage: o.damage, fuel_arg: o.fuel, ..v }.refuel()).and_then(|v| v.with_brakes(o.pads, o.fluid_age));
        let record_to = |default: &str| o.record.clone().unwrap_or_else(|| PathBuf::from(format!("out/drive/{default}")));
        #[cfg(windows)]
        let _live = matches!(mode, Mode::Drive | Mode::Menu).then(apex_platform::gpu_lock::DriveLive::hold);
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
            #[cfg(windows)]
            Mode::Calibrate { device } => calibrate(device.as_deref()),
            #[cfg(windows)]
            Mode::CalibrateButtons => calibrate_buttons(),
            #[cfg(windows)]
            Mode::CalibrateShifter => calibrate_shifter(&venue()?),
            #[cfg(windows)]
            Mode::Preview { seconds } => {
                let venue = venue()?;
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
            #[cfg(windows)]
            Mode::Bench { seconds } => bench(&venue()?, seconds, display, &record_to("bench.replay"), o.robot, summary.as_ref()),
            Mode::Lap { laps } => {
                let venue = venue()?;
                let mut log = Vec::new();
                let result = headless_laps(&venue, laps, o.robot, &record_to("lap.replay"), &mut log);
                if let Some(s) = &summary {
                    let as_tested = o.robot == Robot::default() && !o.tires.warm && !o.tires.warm_brakes && !o.tires.cold_engine && o.pads.is_none() && o.fluid_age.is_none() && o.tires.thermal_grip && o.tires.model == TireStart::default().model && o.tires.ambient == Ambient::from_celsius(DEFAULT_AIR_C, DEFAULT_AIR_C + ROAD_ABOVE_AIR_C) && o.wet.is_none();
                    s.lap(&venue, laps, as_tested, &log, &record_to("lap.replay"), &result)?;
                }
                result
            }
            Mode::Replay { file } if o.headless => play_headless(&file, o.trajectory.as_deref()),
            #[cfg(windows)]
            Mode::Replay { file } => play(&file, o.speed, display, o.stream_port),
            Mode::Audio { file, seconds } => {
                let out = o.record.clone().unwrap_or_else(|| PathBuf::from("out/audio/robot.wav"));
                match file {
                    Some(file) => render_replay_audio(&file, seconds, &out, display.sound.volume),
                    None => render_robot_audio(&venue()?, seconds.unwrap_or(70.0), o.robot, &out, display.sound.volume),
                }
            }
            #[cfg(windows)]
            Mode::CalibrateMenu => calibrate_menu(),
            #[cfg(windows)]
            Mode::MenuPreview => menu_preview(display, o.track.as_deref()),
            #[cfg(windows)]
            Mode::Menu => match front_end(display, o.track.as_deref())? {
                Some(sel) => {
                    let fuel_arg = sel.fuel.map(|pct| FuelArg::Share(f64::from(pct) / 100.0)).or(o.fuel);
                    let venue = Venue { damage: o.damage, fuel_arg, pit_start: true, ..Venue::open(Path::new("data"), &sel.car_file, Some(Some(&sel.track_id)), o.tires, o.auto_start, o.wet)? }.refuel()?;
                    let pads = if sel.pads_carried { Some(PadsArg::Carried) } else { o.pads };
                    let fluid_age = if sel.fluid_months > 0 { Some(f64::from(sel.fluid_months)) } else { o.fluid_age };
                    let venue = venue.with_brakes(pads, fluid_age)?;
                    practice(&venue, |v| drive(v, &sel.car_file, o.gain, o.no_dash, display, o.stream_port, &record_to("session.replay")))
                }
                None => Ok(()),
            },
            #[cfg(windows)]
            Mode::Drive => {
                let venue = Venue { pit_start: true, ..venue()? };
                practice(&venue, |v| drive(v, &o.car_file, o.gain, o.no_dash, display, o.stream_port, &record_to("session.replay")))
            }
            #[cfg(not(windows))]
            windowed => Err(needs_windows(windowed.command()).into()),
        }
        })();
        if let (Some(s), Some(mode), Err(e)) = (&summary, summary_mode, &result) {
            s.failed_unless_written(mode, &e.to_string())?;
        }
        result
    }
}
