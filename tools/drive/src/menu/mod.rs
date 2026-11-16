//! The front end: main menu, track select, car select and settings.
//!
//! `Menu` is the state machine (which screen, which row, what is chosen),
//! driven by `Input`s from the keyboard or the wheel (`input.rs`) and
//! drawn into the overlay by `draw.rs` in the vector font
//! (`apex_render::font`); `frontend.rs` puts it in a window over the
//! chosen track. Choosing Drive hands back a `Selection`. The settings
//! screen edits config/controls.toml (`settings.rs`), and the controls
//! screen calibrates the wheel, pedals, buttons and shifter into it
//! (`calibrate.rs`, APE-200).

pub mod calibrate;
pub mod draw;
pub mod input;
pub mod settings;

use apex_track::TrackLibrary;
use apex_vehicle::CarDefinition;
use apex_vehicle::drivetrain::DriveLayout;
use apex_vehicle::params::{AeroParams, CarParams};
use calibrate::{Calibration, DeviceSample, Kind, Reply};
use input::Input;
use settings::{ControlsInfo, Field, Settings};
use std::path::Path;

/// The screens.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Screen {
    Main,
    Track,
    Car,
    Settings,
    /// The calibrations, and the controls as they are set.
    Controls,
    /// A calibration under way (`Menu::calibration`).
    Calibrate,
}

/// The main menu's rows.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum MainItem {
    Drive,
    Track,
    Car,
    Settings,
    Controls,
    Quit,
}

impl MainItem {
    pub const ALL: [MainItem; 6] = [MainItem::Drive, MainItem::Track, MainItem::Car, MainItem::Settings, MainItem::Controls, MainItem::Quit];

    pub fn label(self) -> &'static str {
        match self {
            MainItem::Drive => "Drive",
            MainItem::Track => "Track",
            MainItem::Car => "Car",
            MainItem::Settings => "Settings",
            MainItem::Controls => "Controls",
            MainItem::Quit => "Quit",
        }
    }
}

/// The track screen's rows after the tracks: the session's options
/// (APE-41): the race's laps (0: practice), qualifying first, how many
/// robots and how fast; the fuel at the start (APE-220); your brake pads
/// and every car's brake fluid (APE-238).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TrackOption {
    Laps,
    Qualifying,
    Opponents,
    AiLevel,
    Fuel,
    Pads,
    Fluid,
}

impl TrackOption {
    pub const ALL: [TrackOption; 7] =
        [TrackOption::Laps, TrackOption::Qualifying, TrackOption::Opponents, TrackOption::AiLevel, TrackOption::Fuel, TrackOption::Pads, TrackOption::Fluid];

    pub fn label(self) -> &'static str {
        match self {
            TrackOption::Laps => "Laps",
            TrackOption::Qualifying => "Qualifying",
            TrackOption::Opponents => "Opponents",
            TrackOption::AiLevel => "AI level",
            TrackOption::Fuel => "Fuel",
            TrackOption::Pads => "Brake pads",
            TrackOption::Fluid => "Brake fluid",
        }
    }

    pub fn enabled(self) -> bool {
        true
    }
}

/// Most laps the track screen offers.
pub const MAX_LAPS: u32 = 50;
/// Qualifying: 0 (none) to this many minutes, in steps.
pub const MAX_QUALIFYING: u32 = 30;
pub const QUALIFYING_STEP: u32 = 5;
/// Robots: up to a 60-car grid.
pub const MAX_OPPONENTS: u32 = 59;
/// The robots' pace, percent of the reference robot's (`--ai-level`).
pub const AI_LEVELS: [u32; 3] = [50, 110, 5];
/// Fuel at the start: auto (0: what the session needs, none in practice)
/// or a share of every car's tank, percent in steps (APE-220).
pub const FUEL_STEP: u32 = 10;
/// The brake fluid's age: fresh (0) to this many months, in steps
/// (APE-238; water taken up, `apex_vehicle::brakes::FluidParams`).
pub const MAX_FLUID_MONTHS: u32 = 24;
pub const FLUID_STEP: u32 = 3;

/// The fluid's age as the track screen shows it.
pub fn fluid_text(months: u32) -> String {
    match months {
        0 => "Fresh".into(),
        12 => "1 year old".into(),
        m if m % 12 == 0 => format!("{} years old", m / 12),
        m => format!("{m} months old"),
    }
}

/// Rows the track screen's list shows at once (the session's options go
/// under it), and the car screen's (the engine chart under it).
pub const TRACK_ROWS_SHOWN: usize = 5;
pub const CAR_ROWS_SHOWN: usize = 4;

/// The first row to show of a list of `len` rows, `shown` at a time, when
/// it showed from `first` and `cursor` is highlighted: moved as little as
/// keeps the cursor in view with a row beyond it either side (where there
/// is one), so the list scrolls a step ahead of the highlight.
pub fn scroll_to(first: usize, cursor: usize, len: usize, shown: usize) -> usize {
    if len <= shown {
        return 0;
    }
    let margin = usize::from(shown >= 3);
    let mut first = first.min(len - shown);
    if cursor < first + margin {
        first = cursor.saturating_sub(margin);
    } else if cursor + margin >= first + shown {
        first = cursor + margin + 1 - shown;
    }
    first.min(len - shown)
}

/// Where a page key, Home or End moves the highlight from `row` in a list
/// of `len` rows shown `shown` at a time: a page is the rows shown less
/// one (the last row of the old page stays in view as the first of the
/// new). None for any other input.
pub fn page(row: usize, len: usize, shown: usize, input: Input) -> Option<usize> {
    let last = len.saturating_sub(1);
    let page = shown.saturating_sub(1).max(1);
    Some(match input {
        Input::PageUp => row.min(last).saturating_sub(page),
        Input::PageDown => (row + page).min(last),
        Input::Home => 0,
        Input::End => last,
        _ => return None,
    })
}

/// What Drive hands to the driving mode.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Selection {
    /// Track library id.
    pub track_id: String,
    /// Car file, relative to data/.
    pub car_file: String,
    /// Laps to race; None: practice, no end.
    pub laps: Option<u32>,
    /// Qualifying first [minutes]; None: straight to the race.
    pub qualifying: Option<u32>,
    /// Robots on the track with you, and their pace [% of the reference
    /// robot's].
    pub opponents: u32,
    pub ai_level: u32,
    /// Every car's fuel at the start [% of its tank]; None: what the
    /// session needs (none in practice).
    pub fuel: Option<u32>,
    /// Your car's brake pads as the last `drive` session left them
    /// (APE-238); false: new.
    pub pads_carried: bool,
    /// Every car's brake fluid's age [months]; 0: fresh, as the car file
    /// gives it.
    pub fluid_months: u32,
}

impl Selection {
    /// "5 laps after 10 minutes of qualifying, 6 opponents at 95 %".
    pub fn session(&self) -> String {
        let mut s = self.laps.map_or("practice".into(), |n| format!("{n} lap{}", if n == 1 { "" } else { "s" }));
        if let Some(q) = self.qualifying {
            s.push_str(&format!(" after {q} minutes of qualifying"));
        }
        match self.opponents {
            0 => s.push_str(", alone"),
            n => s.push_str(&format!(", {n} opponent{} at {} %", if n == 1 { "" } else { "s" }, self.ai_level)),
        }
        if let Some(f) = self.fuel {
            s.push_str(&format!(", tanks {f} % full"));
        }
        if self.pads_carried {
            s.push_str(", pads carried over");
        }
        if self.fluid_months > 0 {
            s.push_str(&format!(", brake fluid {}", fluid_text(self.fluid_months)));
        }
        s
    }
}

/// A track as the front end shows it.
#[derive(Debug, Clone, PartialEq)]
pub struct TrackInfo {
    pub id: String,
    pub name: String,
    pub layout: String,
    pub length_m: f64,
    /// ISO 3166-1 alpha-2, or "--" for an invented track.
    pub country: String,
    pub credits: String,
    pub licence: String,
    /// The centreline seen from above, in driving order from the
    /// start/finish line [m] (x east, y north in the track's frame).
    pub map: Vec<[f64; 2]>,
    /// Lowest and highest point of the centreline [m].
    pub elevation: [f64; 2],
}

impl TrackInfo {
    /// Every track in the library, with its map from its track file.
    pub fn library(data: &Path) -> Result<Vec<TrackInfo>, String> {
        let lib = TrackLibrary::load(data).map_err(|e| e.to_string())?;
        lib.tracks
            .iter()
            .map(|t| {
                let text = std::fs::read_to_string(data.join(&t.file)).map_err(|e| format!("{}: {e}", t.file))?;
                let (map, elevation) = centreline(&text).map_err(|e| format!("{}: {e}", t.file))?;
                Ok(TrackInfo {
                    id: t.id.clone(),
                    name: t.name.clone(),
                    layout: t.layout.clone(),
                    length_m: t.length_m,
                    country: t.country.clone(),
                    credits: t.credits.clone(),
                    licence: t.licence.clone(),
                    map,
                    elevation,
                })
            })
            .collect()
    }

    /// "Brands Hatch Grand Prix"-style title: name and layout.
    pub fn title(&self) -> String {
        format!("{} {}", self.name, self.layout)
    }

    pub fn country_name(&self) -> &str {
        match self.country.as_str() {
            "--" => "Invented",
            "GB" => "Great Britain",
            other => other,
        }
    }
}

/// The track file's centreline, smoothed (centripetal Catmull-Rom through
/// its points, as the track is built) and resampled about every 10 m, and
/// its height range.
fn centreline(text: &str) -> Result<(Vec<[f64; 2]>, [f64; 2]), String> {
    let t: toml::Table = toml::from_str(text).map_err(|e| e.to_string())?;
    let points: Vec<[f64; 3]> = t
        .get("points")
        .and_then(toml::Value::as_array)
        .ok_or("no points")?
        .iter()
        .map(|p| {
            let v: Vec<f64> = p.as_array().into_iter().flatten().filter_map(|x| x.as_float().or_else(|| x.as_integer().map(|i| i as f64))).collect();
            if v.len() >= 3 { Ok([v[0], v[1], v[2]]) } else { Err(format!("point {p}: expected [x, y, z, ...]")) }
        })
        .collect::<Result<_, _>>()?;
    if points.len() < 3 {
        return Err("fewer than 3 points".into());
    }
    let n = points.len();
    let dist = |a: [f64; 3], b: [f64; 3]| ((a[0] - b[0]).powi(2) + (a[1] - b[1]).powi(2)).sqrt();
    let mut out = Vec::new();
    let (mut lo, mut hi) = (f64::INFINITY, f64::NEG_INFINITY);
    for i in 0..n {
        let p = [points[(i + n - 1) % n], points[i], points[(i + 1) % n], points[(i + 2) % n]];
        let steps = (dist(p[1], p[2]) / 10.0).ceil().max(1.0) as usize;
        for k in 0..steps {
            let q = catmull_rom(p, k as f64 / steps as f64);
            out.push([q[0], q[1]]);
            lo = lo.min(q[2]);
            hi = hi.max(q[2]);
        }
    }
    Ok((out, [lo, hi]))
}

/// Centripetal Catmull-Rom between p1 and p2 at `t` in 0..1.
fn catmull_rom(p: [[f64; 3]; 4], t: f64) -> [f64; 3] {
    let knot = |a: [f64; 3], b: [f64; 3]| ((a[0] - b[0]).powi(2) + (a[1] - b[1]).powi(2) + (a[2] - b[2]).powi(2)).sqrt().sqrt().max(1e-6);
    let t1 = knot(p[0], p[1]);
    let t2 = t1 + knot(p[1], p[2]);
    let t3 = t2 + knot(p[2], p[3]);
    let u = t1 + t * (t2 - t1);
    let lerp = |a: [f64; 3], b: [f64; 3], ta: f64, tb: f64| -> [f64; 3] { std::array::from_fn(|i| a[i] + (b[i] - a[i]) * (u - ta) / (tb - ta)) };
    let a1 = lerp(p[0], p[1], 0.0, t1);
    let a2 = lerp(p[1], p[2], t1, t2);
    let a3 = lerp(p[2], p[3], t2, t3);
    let b1 = lerp(a1, a2, 0.0, t2);
    let b2 = lerp(a2, a3, t1, t3);
    lerp(b1, b2, t1, t2)
}

/// A car as the front end shows it.
#[derive(Debug, Clone, PartialEq)]
pub struct CarInfo {
    /// Relative to data/.
    pub file: String,
    pub name: String,
    /// (label, value) pairs for the spec sheet. A value may have a second
    /// line after a newline: a note, drawn smaller and muted.
    pub specs: Vec<(String, String)>,
    /// The engine's torque curve, [rpm, N m].
    pub torque_curve: Vec<[f64; 2]>,
    pub rev_limit_rpm: f64,
    /// Forward gears (an H-pattern shifter is calibrated for the most any
    /// car has).
    pub gears: usize,
}

impl CarInfo {
    /// Every car file in data/cars, by name.
    pub fn all(data: &Path) -> Result<Vec<CarInfo>, String> {
        let dir = data.join("cars");
        let mut files: Vec<String> = std::fs::read_dir(&dir)
            .map_err(|e| format!("{}: {e}", dir.display()))?
            .filter_map(|e| e.ok())
            .map(|e| e.file_name().to_string_lossy().into_owned())
            .filter(|n| n.ends_with(".toml"))
            .map(|n| format!("cars/{n}"))
            .collect();
        files.sort();
        files.iter().map(|f| Self::load(data, f)).collect()
    }

    pub fn load(data: &Path, file: &str) -> Result<CarInfo, String> {
        let text = std::fs::read_to_string(data.join(file)).map_err(|e| format!("{file}: {e}"))?;
        let def = CarDefinition::load(data, file)?;
        Ok(Self::from_definition(file, &text, &def))
    }

    fn from_definition(file: &str, text: &str, def: &CarDefinition) -> CarInfo {
        let p = &def.params;
        let e = &p.engine;
        let power = |&[rpm, nm]: &[f64; 2]| nm * rpm * std::f64::consts::TAU / 60.0;
        let peak_power = e.torque_curve.iter().filter(|q| q[0] <= e.rev_limit_rpm + 1.0).max_by(|a, b| power(a).total_cmp(&power(b))).copied().unwrap_or([0.0, 0.0]);
        let peak_torque = e.torque_curve.iter().max_by(|a, b| a[1].total_cmp(&b[1])).copied().unwrap_or([0.0, 0.0]);
        let g = &p.gearbox;
        // At the limiter in top gear, on the rear tires' loaded radius.
        let radius = def.rear_tire.loaded_radius(def.static_load(false));
        let top = g.ratios.last().map(|r| e.rev_limit_rpm * std::f64::consts::TAU / 60.0 / (r * g.final_drive) * radius * 3.6);
        let kw = power(&peak_power) / 1e3;
        let mut specs = vec![
            ("Power".into(), format!("{kw:.0} kW ({:.0} PS) at {:.0} rpm", kw * 1.359_62, peak_power[0])),
            ("Torque".into(), format!("{:.0} N m at {:.0} rpm", peak_torque[1], peak_torque[0])),
            ("Rev limit".into(), format!("{:.0} rpm", e.rev_limit_rpm)),
            ("Mass".into(), format!("{:.0} kg with driver", p.mass.mass)),
            ("Weight on the front".into(), format!("{:.0} %", p.mass.weight_front * 100.0)),
            ("Gearbox".into(), gearbox_spec(p)),
            ("Wheelbase".into(), format!("{:.2} m", p.geometry.wheelbase)),
            ("Brake balance".into(), format!("{:.0} % front", p.brakes.front_bias() * 100.0)),
            aero_spec(&p.aero),
        ];
        if let Some(top) = top {
            specs.push(("Top speed".into(), format!("{top:.0} km/h at the limiter")));
        }
        CarInfo { file: file.into(), name: car_name(text, file), specs, torque_curve: e.torque_curve.clone(), rev_limit_rpm: e.rev_limit_rpm, gears: g.ratios.len() }
    }
}

/// The spec sheet's gearbox entry: a dog box (dogs that can bounce, or a
/// sequential barrel) or a road car's manual, whose shifts always go in
/// (APE-250); a car not driving its rear wheels says which it drives.
fn gearbox_spec(p: &CarParams) -> String {
    let g = &p.gearbox;
    let kind = if g.dog_bounce_energy.is_some() || g.barrel.is_some() { "dog box" } else { "manual" };
    let drive = match p.layout() {
        DriveLayout::Rear => "",
        DriveLayout::Front => "\nFront-wheel drive",
        DriveLayout::All => "\nAll-wheel drive",
    };
    format!("{}-speed {kind}{drive}", g.ratios.len())
}

/// The spec sheet's aero entry: the `[aero]` coefficients, the car at its
/// design ride height in straight air: downforce area and balance, the
/// drag area on the note line. With an aero map (APE-187) they change on
/// track: the label says they are the design height's and the note that
/// they vary (APE-212).
fn aero_spec(a: &AeroParams) -> (String, String) {
    let cda = format!("CdA {:.2} m\u{b2}", a.drag_area);
    if a.downforce_area() <= 0.0 {
        return ("Aero".into(), format!("No wings\n{cda}"));
    }
    let downforce = format!("ClA {:.2} m\u{b2}, {:.0} % front", a.downforce_area(), a.front_share() * 100.0);
    match a.map {
        Some(_) => (AERO_MAP_LABEL.into(), format!("{downforce}\n{cda}; {AERO_MAP_NOTE}")),
        None => ("Aero".into(), format!("{downforce}\n{cda}")),
    }
}

/// The aero entry's label and note for a car with an aero map.
pub const AERO_MAP_LABEL: &str = "Aero at design height";
pub const AERO_MAP_NOTE: &str = "varies with ride height";

/// A car's name from its file's first comment ("# Formula Ford 1600
/// (Kent) class car. ..." -> "Formula Ford 1600 (Kent)"), else from its
/// file name.
fn car_name(text: &str, file: &str) -> String {
    let first = text.lines().next().and_then(|l| l.strip_prefix('#')).map(str::trim).unwrap_or("");
    let sentence = first.split(". ").next().unwrap_or("").trim_end_matches('.');
    let name = sentence.trim_end_matches(" class car").trim_end_matches(" car").trim();
    if name.is_empty() {
        let stem = Path::new(file).file_stem().map(|s| s.to_string_lossy().into_owned()).unwrap_or_default();
        stem.replace('_', " ")
    } else {
        name.to_string()
    }
}

/// What an input led to.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Outcome {
    /// Still in the menu.
    Stay,
    /// Drive: the session to start.
    Drive(Selection),
    Quit,
    /// The settings were left changed: write them (then
    /// `Menu::settings_written`).
    SaveSettings,
    /// A calibration is to be saved: write it (`Menu::calibration`'s
    /// `write_into`, then `Menu::calibration_saved`).
    SaveCalibration,
    /// The controls screen opened: look for devices plugged in since.
    ScanDevices,
    /// Something to tell the player (why a calibration cannot start).
    Notice(String),
}

/// The front end's state.
#[derive(Debug, Clone)]
pub struct Menu {
    pub screen: Screen,
    pub tracks: Vec<TrackInfo>,
    pub cars: Vec<CarInfo>,
    pub settings: Settings,
    /// The settings as last read or written.
    pub saved: Settings,
    pub controls: ControlsInfo,
    /// There is a config to write the settings to.
    pub has_config: bool,
    /// The highlighted row of each screen.
    pub main_row: usize,
    pub track_row: usize,
    pub car_row: usize,
    pub settings_row: usize,
    pub controls_row: usize,
    /// The first row the track and car lists show (`TRACK_ROWS_SHOWN` and
    /// `CAR_ROWS_SHOWN` at a time), moved to keep the highlight in view.
    pub track_scroll: usize,
    pub car_scroll: usize,
    /// The chosen track and car (indices), and laps (0: practice).
    pub track: usize,
    pub car: usize,
    pub laps: u32,
    /// Qualifying [minutes, 0: none], robots and their level [%].
    pub qualifying: u32,
    pub opponents: u32,
    pub ai_level: u32,
    /// Fuel at the start [% of the tank, 0: auto].
    pub fuel: u32,
    /// Brake pads carried over (else new), the fluid's age [months].
    pub pads_carried: bool,
    pub fluid_months: u32,
    /// The latest poll of every input device (none without devices).
    pub devices: Vec<DeviceSample>,
    /// When they were polled [s].
    polled_at: f64,
    /// The calibration on the calibrate screen.
    pub calibration: Option<Calibration>,
}

impl Menu {
    /// A menu on `track_id` (or the library's first track) and the first
    /// car, settings from the config (`None`: there is none yet).
    pub fn new(tracks: Vec<TrackInfo>, cars: Vec<CarInfo>, config: Option<&str>, track_id: Option<&str>) -> Result<Self, String> {
        if tracks.is_empty() || cars.is_empty() {
            return Err("the front end needs at least one track and one car".into());
        }
        let settings = config.map(Settings::from_toml).transpose()?.unwrap_or_default();
        let track = track_id.and_then(|id| tracks.iter().position(|t| t.id == id)).unwrap_or(0);
        let mut menu = Self {
            screen: Screen::Main,
            controls: config.map(ControlsInfo::from_toml).unwrap_or_default(),
            has_config: config.is_some(),
            tracks,
            cars,
            settings,
            saved: settings,
            main_row: 0,
            track_row: track,
            car_row: 0,
            settings_row: 0,
            controls_row: 0,
            track_scroll: 0,
            car_scroll: 0,
            track,
            car: 0,
            laps: 0,
            qualifying: 0,
            opponents: 11,
            ai_level: 100,
            fuel: 0,
            pads_carried: false,
            fluid_months: 0,
            devices: Vec::new(),
            polled_at: 0.0,
            calibration: None,
        };
        menu.follow();
        Ok(menu)
    }

    pub fn selection(&self) -> Selection {
        Selection {
            track_id: self.tracks[self.track].id.clone(),
            car_file: self.cars[self.car].file.clone(),
            laps: (self.laps > 0).then_some(self.laps),
            qualifying: (self.qualifying > 0).then_some(self.qualifying),
            opponents: self.opponents,
            ai_level: self.ai_level,
            fuel: (self.fuel > 0).then_some(self.fuel),
            pads_carried: self.pads_carried,
            fluid_months: self.fluid_months,
        }
    }

    /// Change the session option `opt` a step by `dir` (-1, +1), stopping
    /// at the ends; `wrap` (select) goes round from the top to the bottom.
    fn change(&mut self, opt: TrackOption, dir: i32, wrap: bool) {
        let step = |v: u32, lo: u32, hi: u32, by: u32| -> u32 {
            if wrap && v + by > hi {
                return lo;
            }
            (v as i64 + i64::from(dir) * i64::from(by)).clamp(i64::from(lo), i64::from(hi)) as u32
        };
        match opt {
            TrackOption::Laps => self.laps = step(self.laps, 0, MAX_LAPS, 1),
            TrackOption::Qualifying => self.qualifying = step(self.qualifying, 0, MAX_QUALIFYING, QUALIFYING_STEP),
            TrackOption::Opponents => self.opponents = step(self.opponents, 0, MAX_OPPONENTS, 1),
            TrackOption::AiLevel => self.ai_level = step(self.ai_level, AI_LEVELS[0], AI_LEVELS[1], AI_LEVELS[2]),
            TrackOption::Fuel => self.fuel = step(self.fuel, 0, 100, FUEL_STEP),
            TrackOption::Pads => self.pads_carried = !self.pads_carried,
            TrackOption::Fluid => self.fluid_months = step(self.fluid_months, 0, MAX_FLUID_MONTHS, FLUID_STEP),
        }
    }

    pub fn settings_changed(&self) -> bool {
        self.settings != self.saved
    }

    /// The settings were written (or dropped, when there is no config).
    pub fn settings_written(&mut self) {
        self.saved = self.settings;
    }

    /// The track screen's option row `row` is on (None: a track).
    pub fn track_option(&self, row: usize) -> Option<TrackOption> {
        row.checked_sub(self.tracks.len()).and_then(|i| TrackOption::ALL.get(i).copied())
    }

    fn track_rows(&self) -> usize {
        self.tracks.len() + TrackOption::ALL.len()
    }

    /// The next row from `row` by `dir`, skipping the options that cannot
    /// be set yet; stays put at the ends.
    fn next_track_row(&self, row: usize, dir: i32) -> usize {
        let mut r = row as i32;
        loop {
            r += dir;
            if r < 0 || r >= self.track_rows() as i32 {
                return row;
            }
            if self.track_option(r as usize).is_none_or(TrackOption::enabled) {
                return r as usize;
            }
        }
    }

    /// Scroll the track and car lists to their highlighted rows (on the
    /// track screen's options: to the end of the tracks).
    fn follow(&mut self) {
        let track = self.track_row.min(self.tracks.len() - 1);
        self.track_scroll = scroll_to(self.track_scroll, track, self.tracks.len(), TRACK_ROWS_SHOWN);
        self.car_scroll = scroll_to(self.car_scroll, self.car_row, self.cars.len(), CAR_ROWS_SHOWN);
    }

    pub fn input(&mut self, input: Input) -> Outcome {
        let outcome = self.step(input);
        self.follow();
        outcome
    }

    /// A poll of every input device at `time` [s]: kept for the live
    /// readouts, and fed to the calibration under way.
    pub fn poll(&mut self, devices: Vec<DeviceSample>, time: f64) {
        if let Some(c) = &mut self.calibration {
            c.update(&devices, time);
        }
        self.devices = devices;
        self.polled_at = time;
    }

    /// A calibration is waiting for a button: the wheel's buttons are not
    /// the menu's meanwhile.
    pub fn wheel_buttons_taken(&self) -> bool {
        self.screen == Screen::Calibrate && self.calibration.as_ref().is_some_and(Calibration::listens_to_buttons)
    }

    /// The calibration was written into the config, now `text`: back to
    /// the controls screen, showing it.
    pub fn calibration_saved(&mut self, text: &str) {
        self.controls = ControlsInfo::from_toml(text);
        self.has_config = true;
        self.calibration = None;
        self.screen = Screen::Controls;
    }

    /// The forward gears an H-pattern shifter is asked for: the most any
    /// car has.
    pub fn max_gears(&self) -> u32 {
        self.cars.iter().map(|c| c.gears).max().unwrap_or(1) as u32
    }

    /// Start calibrating `kind`, if the devices it needs are there; the
    /// latest poll at `time` [s] starts it off.
    fn calibrate(&mut self, kind: Kind, time: f64) -> Outcome {
        let wheel = self.controls.wheel.clone().unwrap_or_default();
        if self.devices.is_empty() {
            return Outcome::Notice("No wheel, pedals or shifter connected".into());
        }
        if kind.needs_wheel() && calibrate::find(&self.devices, &wheel).is_none() {
            return Outcome::Notice(format!("Wheel \"{wheel}\" not connected: calibrate the wheel first"));
        }
        let mut c = Calibration::new(kind, &wheel, self.max_gears());
        c.update(&self.devices, time);
        self.calibration = Some(c);
        self.screen = Screen::Calibrate;
        Outcome::Stay
    }

    fn step(&mut self, input: Input) -> Outcome {
        let step = |row: usize, len: usize, dir: i32| (row as i32 + dir).clamp(0, len as i32 - 1) as usize;
        match self.screen {
            Screen::Main => {
                let n = MainItem::ALL.len();
                match input {
                    Input::Up => self.main_row = (self.main_row + n - 1) % n,
                    Input::Down => self.main_row = (self.main_row + 1) % n,
                    Input::Select => match MainItem::ALL[self.main_row] {
                        MainItem::Drive => return Outcome::Drive(self.selection()),
                        MainItem::Track => {
                            self.track_row = self.track;
                            self.screen = Screen::Track;
                        }
                        MainItem::Car => {
                            self.car_row = self.car;
                            self.screen = Screen::Car;
                        }
                        MainItem::Settings => self.screen = Screen::Settings,
                        MainItem::Controls => {
                            self.screen = Screen::Controls;
                            return Outcome::ScanDevices;
                        }
                        MainItem::Quit => return Outcome::Quit,
                    },
                    // Back on the main menu goes to Quit; again quits.
                    Input::Back if MainItem::ALL[self.main_row] == MainItem::Quit => return Outcome::Quit,
                    Input::Back => self.main_row = n - 1,
                    Input::Left | Input::Right => {}
                    Input::PageUp | Input::PageDown | Input::Home | Input::End => self.main_row = page(self.main_row, n, n, input).unwrap_or(self.main_row),
                }
            }
            Screen::Track => match input {
                Input::Up | Input::Down => {
                    self.track_row = self.next_track_row(self.track_row, if input == Input::Up { -1 } else { 1 });
                    // Highlighting a track picks it: the map and the
                    // details follow.
                    if self.track_row < self.tracks.len() {
                        self.track = self.track_row;
                    }
                }
                Input::Left | Input::Right if self.track_option(self.track_row).is_some() => {
                    let opt = self.track_option(self.track_row).expect("an option row");
                    self.change(opt, if input == Input::Left { -1 } else { 1 }, false);
                }
                Input::Select if self.track_option(self.track_row).is_some() => {
                    let opt = self.track_option(self.track_row).expect("an option row");
                    self.change(opt, 1, true);
                }
                Input::Select | Input::Back => self.screen = Screen::Main,
                Input::Left | Input::Right => {}
                // A page through the tracks; down a page or to the end
                // from the options stays put.
                Input::PageDown | Input::End if self.track_row >= self.tracks.len() => {}
                Input::PageUp | Input::PageDown | Input::Home | Input::End => {
                    self.track_row = page(self.track_row, self.tracks.len(), TRACK_ROWS_SHOWN, input).unwrap_or(self.track_row);
                    self.track = self.track_row;
                }
            },
            Screen::Car => match input {
                Input::Up | Input::Down => {
                    self.car_row = step(self.car_row, self.cars.len(), if input == Input::Up { -1 } else { 1 });
                    self.car = self.car_row;
                }
                Input::PageUp | Input::PageDown | Input::Home | Input::End => {
                    self.car_row = page(self.car_row, self.cars.len(), CAR_ROWS_SHOWN, input).unwrap_or(self.car_row);
                    self.car = self.car_row;
                }
                Input::Select | Input::Back => self.screen = Screen::Main,
                Input::Left | Input::Right => {}
            },
            Screen::Settings => {
                let field = Field::ALL[self.settings_row];
                match input {
                    Input::Up | Input::Down => self.settings_row = step(self.settings_row, Field::ALL.len(), if input == Input::Up { -1 } else { 1 }),
                    Input::PageUp | Input::PageDown | Input::Home | Input::End => {
                        self.settings_row = page(self.settings_row, Field::ALL.len(), Field::ALL.len(), input).unwrap_or(self.settings_row);
                    }
                    Input::Left => self.settings.change(field, -1),
                    Input::Right => self.settings.change(field, 1),
                    Input::Select if field.is_toggle() => self.settings.change(field, 1),
                    Input::Select => {}
                    Input::Back => {
                        self.screen = Screen::Main;
                        if self.settings_changed() {
                            return Outcome::SaveSettings;
                        }
                    }
                }
            }
            Screen::Controls => match input {
                Input::Up | Input::Down => self.controls_row = step(self.controls_row, Kind::ALL.len(), if input == Input::Up { -1 } else { 1 }),
                Input::PageUp | Input::PageDown | Input::Home | Input::End => {
                    self.controls_row = page(self.controls_row, Kind::ALL.len(), Kind::ALL.len(), input).unwrap_or(self.controls_row);
                }
                Input::Select => {
                    return self.calibrate(Kind::ALL[self.controls_row], self.polled_at);
                }
                Input::Back => self.screen = Screen::Main,
                Input::Left | Input::Right => {}
            },
            Screen::Calibrate => {
                let Some(c) = &mut self.calibration else {
                    self.screen = Screen::Controls;
                    return Outcome::Stay;
                };
                match c.input(input) {
                    Reply::Stay => {}
                    Reply::Save => return Outcome::SaveCalibration,
                    Reply::Cancel => {
                        self.calibration = None;
                        self.screen = Screen::Controls;
                    }
                }
            }
        }
        Outcome::Stay
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use Input::*;

    pub(crate) fn track(id: &str) -> TrackInfo {
        TrackInfo {
            id: id.into(),
            name: id.into(),
            layout: "Full".into(),
            length_m: 2000.0,
            country: "GB".into(),
            credits: String::new(),
            licence: String::new(),
            map: vec![[0.0, 0.0], [100.0, 0.0], [50.0, 50.0]],
            elevation: [0.0, 5.0],
        }
    }

    pub(crate) fn car(file: &str) -> CarInfo {
        CarInfo { file: file.into(), name: file.into(), specs: Vec::new(), torque_curve: Vec::new(), rev_limit_rpm: 7000.0, gears: 4 }
    }

    fn menu() -> Menu {
        Menu::new(vec![track("a"), track("b"), track("c")], vec![car("cars/x.toml"), car("cars/y.toml")], Some("ffb_gain = 0.5\n"), Some("b")).unwrap()
    }

    fn press(m: &mut Menu, inputs: &[Input]) -> Outcome {
        let mut last = Outcome::Stay;
        for &i in inputs {
            last = m.input(i);
        }
        last
    }

    #[test]
    fn every_screen_is_reached_and_left() {
        let mut m = menu();
        assert_eq!((m.screen, m.track), (Screen::Main, 1));
        press(&mut m, &[Down, Select]);
        assert_eq!(m.screen, Screen::Track);
        press(&mut m, &[Back, Down, Select]);
        assert_eq!(m.screen, Screen::Car);
        press(&mut m, &[Select, Down, Select]);
        assert_eq!(m.screen, Screen::Settings);
        assert_eq!(press(&mut m, &[Back]), Outcome::Stay, "nothing changed: nothing to save");
        assert_eq!(m.screen, Screen::Main);
        // The main menu wraps; Back goes to Quit, and again quits.
        press(&mut m, &[Up, Up, Up]);
        assert_eq!(MainItem::ALL[m.main_row], MainItem::Drive);
        press(&mut m, &[Up]);
        assert_eq!(MainItem::ALL[m.main_row], MainItem::Quit);
        press(&mut m, &[Down]);
        assert_eq!(press(&mut m, &[Back]), Outcome::Stay);
        assert_eq!(press(&mut m, &[Back]), Outcome::Quit);
        let mut m = menu();
        assert_eq!(press(&mut m, &[Up, Select]), Outcome::Quit);
    }

    #[test]
    fn track_screen_picks_the_track_and_laps_and_skips_what_is_not_there() {
        let mut m = menu();
        press(&mut m, &[Down, Select, Up]);
        assert_eq!((m.track_row, m.track), (0, 0));
        press(&mut m, &[Up]);
        assert_eq!(m.track_row, 0, "stays at the top");
        // Down past the tracks to Laps.
        press(&mut m, &[Down, Down, Down]);
        assert_eq!(m.track_option(m.track_row), Some(TrackOption::Laps));
        assert_eq!(m.track, 2, "the last track highlighted stays chosen");
        press(&mut m, &[Left, Right, Right, Right]);
        assert_eq!(m.laps, 3);
        press(&mut m, &[Left, Left, Left, Left]);
        assert_eq!(m.laps, 0, "0 is practice");
        press(&mut m, &[Right, Right, Right, Right, Right, Select, Back]);
        assert_eq!(m.screen, Screen::Main);
        assert_eq!(press(&mut m, &[Up, Select]), Outcome::Drive(Selection { track_id: "c".into(), car_file: "cars/x.toml".into(), laps: Some(6), qualifying: None, opponents: 11, ai_level: 100, fuel: None, pads_carried: false, fluid_months: 0 }));
        // Reopened, the highlight starts on the chosen track.
        press(&mut m, &[Down, Select]);
        assert_eq!(m.track_row, 2);
    }

    /// The session (APE-41): qualifying in 5-minute steps (select goes
    /// round to none), opponents 0 to 59, the AI level 50 to 110 % in
    /// 5s; all reach the selection.
    #[test]
    fn track_screen_sets_up_the_race() {
        let mut m = menu();
        press(&mut m, &[Down, Select, Home, Down, Down, Down, Right, Right, Down]);
        assert_eq!(m.track_option(m.track_row), Some(TrackOption::Qualifying));
        press(&mut m, &[Right, Right, Left, Right]);
        assert_eq!(m.qualifying, 10);
        for _ in 0..10 {
            m.input(Right);
        }
        assert_eq!(m.qualifying, MAX_QUALIFYING);
        press(&mut m, &[Select]);
        assert_eq!(m.qualifying, 0, "round to none");
        press(&mut m, &[Select, Select, Down]);
        assert_eq!(m.track_option(m.track_row), Some(TrackOption::Opponents));
        for _ in 0..70 {
            m.input(Right);
        }
        assert_eq!(m.opponents, MAX_OPPONENTS);
        for _ in 0..70 {
            m.input(Left);
        }
        assert_eq!(m.opponents, 0);
        press(&mut m, &[Right, Right, Right, Down, Left, Left]);
        assert_eq!((m.track_option(m.track_row), m.ai_level), (Some(TrackOption::AiLevel), 90));
        for _ in 0..20 {
            m.input(Right);
        }
        assert_eq!(m.ai_level, 110);
        press(&mut m, &[Back]);
        m.main_row = 0;
        let Outcome::Drive(sel) = m.input(Select) else { panic!() };
        assert_eq!((sel.laps, sel.qualifying, sel.opponents, sel.ai_level), (Some(2), Some(10), 3, 110));
        assert_eq!(sel.fuel, None, "auto");
    }

    /// The fuel (APE-220): auto, then a share of the tank in 10 % steps up
    /// to full; select goes round to auto.
    #[test]
    fn track_screen_sets_the_fuel() {
        let mut m = menu();
        press(&mut m, &[Down, Select, End, Down, Down, Down, Down, Down]);
        assert_eq!(m.track_option(m.track_row), Some(TrackOption::Fuel));
        press(&mut m, &[Right, Right, Right]);
        assert_eq!(m.fuel, 30);
        for _ in 0..20 {
            m.input(Right);
        }
        assert_eq!(m.fuel, 100);
        press(&mut m, &[Select]);
        assert_eq!(m.fuel, 0, "round to auto");
        press(&mut m, &[Right, Right, Back]);
        m.main_row = 0;
        let Outcome::Drive(sel) = m.input(Select) else { panic!() };
        assert_eq!(sel.fuel, Some(20));
        assert!(sel.session().ends_with(", tanks 20 % full"), "{}", sel.session());
    }

    /// The brakes (APE-238): pads new or carried over, either way round;
    /// the fluid fresh to two years old in three-month steps, select going
    /// round to fresh.
    #[test]
    fn track_screen_sets_the_pads_and_the_fluid() {
        let mut m = menu();
        press(&mut m, &[Down, Select, End, Down, Down, Down, Down, Down, Down]);
        assert_eq!(m.track_option(m.track_row), Some(TrackOption::Pads));
        press(&mut m, &[Right]);
        assert!(m.pads_carried);
        press(&mut m, &[Left]);
        assert!(!m.pads_carried, "a toggle either way");
        press(&mut m, &[Select, Down]);
        assert_eq!(m.track_option(m.track_row), Some(TrackOption::Fluid));
        press(&mut m, &[Right, Right]);
        assert_eq!(m.fluid_months, 6);
        for _ in 0..20 {
            m.input(Right);
        }
        assert_eq!(m.fluid_months, MAX_FLUID_MONTHS);
        press(&mut m, &[Select]);
        assert_eq!(m.fluid_months, 0, "round to fresh");
        press(&mut m, &[Right, Right, Right, Right, Back]);
        m.main_row = 0;
        let Outcome::Drive(sel) = m.input(Select) else { panic!() };
        assert_eq!((sel.pads_carried, sel.fluid_months), (true, 12));
        assert!(sel.session().ends_with(", pads carried over, brake fluid 1 year old"), "{}", sel.session());
        assert_eq!((fluid_text(0), fluid_text(3), fluid_text(24)), ("Fresh".into(), "3 months old".into(), "2 years old".into()));
    }

    #[test]
    fn car_screen_picks_the_car() {
        let mut m = menu();
        press(&mut m, &[Down, Down, Select, Down, Down, Select]);
        assert_eq!((m.screen, m.car), (Screen::Main, 1));
        m.main_row = 0;
        let Outcome::Drive(sel) = m.input(Select) else { panic!() };
        assert_eq!(sel.car_file, "cars/y.toml");
        assert_eq!(sel.laps, None);
    }

    #[test]
    fn settings_change_and_ask_to_be_saved_on_the_way_out() {
        let mut m = menu();
        press(&mut m, &[Down, Down, Down, Select]);
        assert_eq!(m.screen, Screen::Settings);
        // Quality down, the HUD off with select, the gain up twice.
        press(&mut m, &[Left, Down, Select]);
        while Field::ALL[m.settings_row] != Field::FfbGain {
            m.input(Down);
        }
        press(&mut m, &[Right, Right]);
        assert_eq!((m.settings.quality, m.settings.hud, m.settings.ffb_gain), (crate::quality::Quality::Medium, false, 0.6));
        assert!(m.settings_changed());
        assert_eq!(m.input(Back), Outcome::SaveSettings);
        m.settings_written();
        assert!(!m.settings_changed());
        // The last row is the last field.
        press(&mut m, &[Select]);
        for _ in 0..20 {
            m.input(Down);
        }
        assert_eq!(Field::ALL[m.settings_row], Field::Volume);
    }

    /// The controls screen (APE-200): it asks for a device scan, says why a
    /// calibration cannot start, runs one on the devices polled, and a
    /// saved one shows; Back cancels one.
    #[test]
    fn controls_screen_runs_a_calibration() {
        let mut m = menu();
        m.main_row = MainItem::ALL.iter().position(|i| *i == MainItem::Controls).unwrap();
        assert_eq!(m.input(Select), Outcome::ScanDevices);
        assert_eq!(m.screen, Screen::Controls);
        assert!(matches!(m.input(Select), Outcome::Notice(n) if n.contains("No wheel")));
        let mut wheel = DeviceSample::new("SIMAGIC Alpha");
        m.poll(vec![wheel.clone()], 0.0);
        // No wheel in this config: the buttons need one.
        press(&mut m, &[Down, Down]);
        assert!(matches!(m.input(Select), Outcome::Notice(n) if n.contains("calibrate the wheel first")));
        press(&mut m, &[Home, Select]);
        assert_eq!((m.screen, m.calibration.as_ref().map(|c| c.kind)), (Screen::Calibrate, Some(Kind::Wheel)));
        assert!(!m.wheel_buttons_taken());
        wheel.axes[0] = 0.3;
        m.poll(vec![wheel.clone()], 0.1);
        assert_eq!(m.input(Select), Outcome::SaveCalibration);
        let text = m.calibration.as_ref().unwrap().write_into(Some("ffb_gain = 0.5\n")).unwrap();
        m.calibration_saved(&text);
        assert_eq!((m.screen, m.controls.wheel.as_deref()), (Screen::Controls, Some("SIMAGIC Alpha")));
        // Now the buttons start, and take the wheel's buttons; Back leaves.
        press(&mut m, &[Down, Down, Select]);
        assert!(m.wheel_buttons_taken());
        press(&mut m, &[Back]);
        assert_eq!((m.screen, m.calibration.is_none()), (Screen::Controls, true));
        press(&mut m, &[Back]);
        assert_eq!(m.screen, Screen::Main);
        assert_eq!(m.max_gears(), 4);
    }

    /// A library of 20 tracks and 10 cars.
    pub(crate) fn long_menu() -> Menu {
        let tracks = (0..20).map(|i| track(&format!("t{i:02}"))).collect();
        let cars = (0..10).map(|i| car(&format!("cars/c{i}.toml"))).collect();
        Menu::new(tracks, cars, None, None).unwrap()
    }

    /// The rows a list shows.
    fn shown(first: usize, n: usize) -> std::ops::Range<usize> {
        first..first + n
    }

    #[test]
    fn scrolling_keeps_the_highlight_in_view_a_row_ahead() {
        // Down a list of 20, 6 shown: still until the highlight nears the
        // bottom, then a row at a time, the next row always in view.
        let mut first = 0;
        for cursor in 0..20 {
            let next = scroll_to(first, cursor, 20, 6);
            assert!(next == first || next == first + 1, "one row at a time");
            first = next;
            assert!(shown(first, 6).contains(&cursor));
            assert!(shown(first, 6).contains(&(cursor + 1).min(19)), "the row below in view at {cursor}");
            assert_eq!(first, cursor.saturating_sub(4).min(14));
        }
        // And back up: still until the highlight nears the top.
        for cursor in (0..20).rev() {
            first = scroll_to(first, cursor, 20, 6);
            assert!(shown(first, 6).contains(&cursor.saturating_sub(1)), "the row above in view at {cursor}");
        }
        assert_eq!(first, 0);
        // A jump (the screen reopened on a chosen row) scrolls straight to it.
        assert_eq!(scroll_to(0, 17, 20, 6), 13);
        // A short list never scrolls; a stale scroll past the end is pulled
        // back.
        assert_eq!(scroll_to(3, 5, 6, 6), 0);
        assert_eq!(scroll_to(40, 19, 20, 6), 14);
        assert_eq!(scroll_to(0, 0, 1, 1), 0);
    }

    #[test]
    fn long_track_and_car_lists_scroll_with_the_keys() {
        let mut m = long_menu();
        assert_eq!((m.track_scroll, m.car_scroll), (0, 0));
        press(&mut m, &[Down, Select]);
        assert_eq!(m.screen, Screen::Track);
        // To the last track: the list follows, the track is picked.
        for i in 1..20 {
            m.input(Down);
            assert_eq!(m.track, i);
            assert!(shown(m.track_scroll, TRACK_ROWS_SHOWN).contains(&i));
        }
        assert_eq!(m.track_scroll, 20 - TRACK_ROWS_SHOWN);
        // On to the laps: the list stays at its end.
        m.input(Down);
        assert_eq!(m.track_option(m.track_row), Some(TrackOption::Laps));
        assert_eq!((m.track, m.track_scroll), (19, 20 - TRACK_ROWS_SHOWN));
        // Back up to the top.
        for _ in 0..25 {
            m.input(Up);
        }
        assert_eq!((m.track_row, m.track_scroll), (0, 0));
        // Chosen far down, left and reopened: the list opens on it.
        for _ in 0..12 {
            m.input(Down);
        }
        let scroll = m.track_scroll;
        press(&mut m, &[Back]);
        m.track_scroll = 0;
        press(&mut m, &[Select]);
        assert_eq!((m.screen, m.track_row), (Screen::Track, 12));
        assert!(shown(m.track_scroll, TRACK_ROWS_SHOWN).contains(&12) && m.track_scroll <= scroll);

        // The car list: 4 at a time.
        let mut m = long_menu();
        press(&mut m, &[Down, Down, Select]);
        assert_eq!(m.screen, Screen::Car);
        for i in 1..10 {
            m.input(Down);
            assert_eq!(m.car, i);
            assert!(shown(m.car_scroll, CAR_ROWS_SHOWN).contains(&i));
        }
        assert_eq!(m.car_scroll, 10 - CAR_ROWS_SHOWN);
        m.input(Down);
        assert_eq!((m.car, m.car_scroll), (9, 6), "stays at the end");
        press(&mut m, &[Up, Up, Up]);
        assert_eq!((m.car, m.car_scroll), (6, 5));
    }

    #[test]
    fn page_keys_jump_through_long_lists() {
        assert_eq!(page(0, 20, 6, PageDown), Some(5));
        assert_eq!(page(17, 20, 6, PageDown), Some(19));
        assert_eq!(page(7, 20, 6, PageUp), Some(2));
        assert_eq!(page(3, 20, 6, PageUp), Some(0));
        assert_eq!((page(9, 20, 6, Home), page(9, 20, 6, End)), (Some(0), Some(19)));
        assert_eq!(page(4, 20, 6, Down), None);
        assert_eq!(page(0, 1, 1, PageDown), Some(0), "a page is at least a row");

        let mut m = long_menu();
        press(&mut m, &[Down, Select, PageDown]);
        assert_eq!((m.track_row, m.track), (TRACK_ROWS_SHOWN - 1, TRACK_ROWS_SHOWN - 1));
        assert!(shown(m.track_scroll, TRACK_ROWS_SHOWN).contains(&(TRACK_ROWS_SHOWN - 1)));
        press(&mut m, &[PageDown, PageDown, PageDown, PageDown]);
        assert_eq!(m.track, 19, "stops at the last track");
        assert_eq!(m.track_scroll, 20 - TRACK_ROWS_SHOWN);
        press(&mut m, &[Home]);
        assert_eq!((m.track, m.track_scroll), (0, 0));
        press(&mut m, &[End, Down]);
        assert_eq!(m.track_option(m.track_row), Some(TrackOption::Laps));
        press(&mut m, &[PageDown, End]);
        assert_eq!(m.track_option(m.track_row), Some(TrackOption::Laps), "down a page from the options stays");
        press(&mut m, &[PageUp]);
        assert_eq!((m.track_row, m.track), (20 - TRACK_ROWS_SHOWN, 20 - TRACK_ROWS_SHOWN), "up a page from the options: from the last track");
        press(&mut m, &[Back]);

        // The car list, 4 at a time: 3 rows a page.
        press(&mut m, &[Down, Select, PageDown]);
        assert_eq!((m.car_row, m.car), (3, 3));
        press(&mut m, &[End]);
        assert_eq!((m.car, m.car_scroll), (9, 10 - CAR_ROWS_SHOWN));
        press(&mut m, &[PageUp]);
        assert_eq!(m.car, 6);
        press(&mut m, &[Back]);
        // The main menu and the settings: Home and End to the first and
        // last row.
        press(&mut m, &[End]);
        assert_eq!(MainItem::ALL[m.main_row], MainItem::Quit);
        press(&mut m, &[Home]);
        assert_eq!(MainItem::ALL[m.main_row], MainItem::Drive);
        m.main_row = 3;
        press(&mut m, &[Select, End]);
        assert_eq!(Field::ALL[m.settings_row], Field::Volume);
        press(&mut m, &[PageUp]);
        assert_eq!(m.settings_row, 0);
    }

    #[test]
    fn library_tracks_have_maps_and_the_car_its_specs() {
        let data = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../data");
        let tracks = TrackInfo::library(&data).unwrap();
        assert!(tracks.len() >= 6);
        assert_eq!(tracks[0].id, "apex_park");
        for t in &tracks {
            // The map's length is the lap's, near enough (the library's is
            // the built track's).
            let len: f64 = t.map.iter().zip(t.map.iter().cycle().skip(1)).map(|(a, b)| (a[0] - b[0]).hypot(a[1] - b[1])).sum();
            assert!((len / t.length_m - 1.0).abs() < 0.03, "{}: map {len:.0} m, library {:.0} m", t.id, t.length_m);
            assert!(t.elevation[1] >= t.elevation[0]);
            assert!(!t.credits.is_empty() && !t.licence.is_empty());
        }
        let cars = CarInfo::all(&data).unwrap();
        let ff = cars.iter().find(|c| c.file == "cars/ff1600_placeholder.toml").unwrap();
        assert_eq!(ff.name, "Formula Ford 1600 (Kent)");
        let spec = |label: &str| ff.specs.iter().find(|s| s.0 == label).map(|s| s.1.clone()).unwrap();
        assert_eq!(spec("Power"), "80 kW (109 PS) at 6500 rpm");
        assert_eq!(spec("Mass"), "500 kg with driver");
        assert_eq!(spec("Weight on the front"), "40 %");
        assert!(spec("Top speed").starts_with("19"), "{}", spec("Top speed"));
        assert_eq!(spec("Aero"), "No wings\nCdA 0.55 m\u{b2}");
        assert_eq!(spec("Gearbox"), "4-speed dog box");
        // The front-drive road car (APE-250): a manual, its driven wheels
        // on the note line.
        let golf = cars.iter().find(|c| c.file == "cars/golf_gti_mk7.toml").unwrap();
        assert_eq!(golf.name, "VW Golf VII GTI Performance");
        let golf_spec = |label: &str| golf.specs.iter().find(|s| s.0 == label).map(|s| s.1.clone()).unwrap();
        assert_eq!(golf_spec("Gearbox"), "6-speed manual\nFront-wheel drive");
        assert_eq!(golf_spec("Power"), "169 kW (230 PS) at 4700 rpm");
        // The AV-21's aero map: the design-height values and a note that
        // they vary (APE-212).
        let av21 = cars.iter().find(|c| c.file == "cars/av21.toml").unwrap();
        let aero = av21.specs.iter().find(|s| s.0 == AERO_MAP_LABEL).map(|s| s.1.clone()).unwrap();
        assert_eq!(aero, format!("ClA 1.83 m\u{b2}, 36 % front\nCdA 0.86 m\u{b2}; {AERO_MAP_NOTE}"));
        assert_eq!(car_name("# Something\n", "cars/my_car.toml"), "Something");
        assert_eq!(car_name("[mass]\n", "cars/my_car.toml"), "my car");
    }
}
