pub mod calibrate;
pub mod draw;
pub mod input;
pub mod settings;

use apex_track::TrackLibrary;
use apex_vehicle::{CarDefinition, GRAVITY};
use apex_vehicle::car::AIR_DENSITY;
use apex_vehicle::drivetrain::{DriveLayout, ShiftMode};
use apex_vehicle::params::{AeroParams, CarParams};
use calibrate::{Calibration, DeviceSample, Kind, Reply};
use input::Input;
use settings::{ControlsInfo, Field, Settings};
use std::path::Path;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Screen {
    Main,
    Track,
    Car,
    Settings,
    Controls,
    Calibrate,
}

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

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TrackOption {
    Fuel,
    Pads,
    Fluid,
}

impl TrackOption {
    pub const ALL: [TrackOption; 3] = [TrackOption::Fuel, TrackOption::Pads, TrackOption::Fluid];

    pub fn label(self) -> &'static str {
        match self {
            TrackOption::Fuel => "Fuel",
            TrackOption::Pads => "Brake pads",
            TrackOption::Fluid => "Brake fluid",
        }
    }

    pub fn enabled(self) -> bool {
        true
    }
}

pub const FUEL_STEP: u32 = 10;
pub const MAX_FLUID_MONTHS: u32 = 24;
pub const FLUID_STEP: u32 = 3;

pub fn fluid_text(months: u32) -> String {
    match months {
        0 => "Fresh".into(),
        12 => "1 year old".into(),
        m if m % 12 == 0 => format!("{} years old", m / 12),
        m => format!("{m} months old"),
    }
}

pub const TRACK_ROWS_SHOWN: usize = 5;
pub const CAR_ROWS_SHOWN: usize = 4;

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

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Selection {
    pub track_id: String,
    pub car_file: String,
    pub fuel: Option<u32>,
    pub pads_carried: bool,
    pub fluid_months: u32,
}

impl Selection {
    pub fn session(&self) -> String {
        let mut s = String::from("practice");
        if let Some(f) = self.fuel {
            s.push_str(&format!(", tank {f} % full"));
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

#[derive(Debug, Clone, PartialEq)]
pub struct TrackInfo {
    pub id: String,
    pub name: String,
    pub layout: String,
    pub length_m: f64,
    pub country: String,
    pub credits: String,
    pub licence: String,
    pub map: Vec<[f64; 2]>,
    pub elevation: [f64; 2],
}

impl TrackInfo {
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

pub const DEFAULT_CAR: &str = "cars/ff1600_placeholder.toml";
pub const DOWNFORCE_SPEED_KMH: f64 = 200.0;

#[derive(Debug, Clone, PartialEq)]
pub struct CarInfo {
    pub file: String,
    pub name: String,
    pub power_kw: f64,
    pub specs: Vec<(String, String)>,
    pub torque_curve: Vec<[f64; 2]>,
    pub rev_limit_rpm: f64,
    pub gears: usize,
}

impl CarInfo {
    pub fn all(data: &Path) -> Result<Vec<CarInfo>, String> {
        let dir = data.join("cars");
        let files: Vec<String> = std::fs::read_dir(&dir)
            .map_err(|e| format!("{}: {e}", dir.display()))?
            .filter_map(|e| e.ok())
            .map(|e| e.file_name().to_string_lossy().into_owned())
            .filter(|n| n.ends_with(".toml"))
            .map(|n| format!("cars/{n}"))
            .collect();
        let mut cars = files.iter().map(|f| Self::load(data, f)).collect::<Result<Vec<_>, _>>()?;
        ladder_order(&mut cars);
        Ok(cars)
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
        let radius = def.rear_tire.loaded_radius(def.static_load(false));
        let top = g.ratios.last().map_or("none".to_string(), |r| format!("{:.0} km/h at the limiter", e.rev_limit_rpm * std::f64::consts::TAU / 60.0 / (r * g.final_drive) * radius * 3.6));
        let kw = power(&peak_power) / 1e3;
        let specs = vec![
            ("Power".into(), format!("{kw:.0} kW ({:.0} PS) at {:.0} rpm", kw * 1.359_62, peak_power[0])),
            ("Torque".into(), format!("{:.0} N m at {:.0} rpm", peak_torque[1], peak_torque[0])),
            ("Rev limit".into(), format!("{:.0} rpm", e.rev_limit_rpm)),
            ("Top speed".into(), top),
            ("Mass".into(), format!("{:.0} kg with driver", p.mass.mass)),
            ("Weight on the front".into(), format!("{:.0} %", p.mass.weight_front * 100.0)),
            ("Gearbox".into(), gearbox_spec(p)),
            ("Brake balance".into(), format!("{:.0} % front", p.brakes.front_bias() * 100.0)),
            downforce_spec(&p.aero),
            ("Drag".into(), format!("CdA {:.2} m\u{b2}", p.aero.drag_area)),
            ("Wheelbase".into(), format!("{:.2} m", p.geometry.wheelbase)),
            tire_spec(def),
        ];
        CarInfo { file: file.into(), name: car_name(text, file), power_kw: kw, specs, torque_curve: e.torque_curve.clone(), rev_limit_rpm: e.rev_limit_rpm, gears: g.ratios.len() }
    }
}

pub fn ladder_order(cars: &mut [CarInfo]) {
    cars.sort_by(|a, b| a.power_kw.total_cmp(&b.power_kw).then_with(|| a.file.cmp(&b.file)));
}

fn gearbox_spec(p: &CarParams) -> String {
    let g = &p.gearbox;
    let gate = if g.dog_bounce_energy.is_some() { "H-pattern dog box" } else { "H-pattern manual" };
    let (kind, shifting) = match g.shift {
        ShiftMode::Sequential => ("sequential", Some("Paddle shift")),
        ShiftMode::HPattern => (gate, None),
        ShiftMode::Either => (gate, Some("or sequential on the paddles")),
    };
    let drive = match p.layout() {
        DriveLayout::Rear => None,
        DriveLayout::Front => Some("Front-wheel drive"),
        DriveLayout::All => Some("All-wheel drive"),
    };
    let value = format!("{}-speed {kind}", g.ratios.len());
    match (shifting, drive) {
        (Some(s), Some(d)) => format!("{value}\n{s}, {}", d.to_lowercase()),
        (Some(n), None) | (None, Some(n)) => format!("{value}\n{n}"),
        (None, None) => value,
    }
}

pub fn downforce_n(a: &AeroParams, speed_kmh: f64) -> f64 {
    let v = speed_kmh / 3.6;
    0.5 * AIR_DENSITY * v * v * a.downforce_area()
}

fn downforce_spec(a: &AeroParams) -> (String, String) {
    let label = format!("Downforce at {DOWNFORCE_SPEED_KMH:.0} km/h");
    if a.downforce_area() <= 0.0 {
        return (label, "None\nNo wings".into());
    }
    let n = downforce_n(a, DOWNFORCE_SPEED_KMH);
    let shape = format!("ClA {:.2} m\u{b2}, {:.0} % front", a.downforce_area(), a.front_share() * 100.0);
    let note = match a.map {
        Some(_) => format!("{shape}, at design height"),
        None => shape,
    };
    (label, format!("{:.0} kg ({n:.0} N)\n{note}", n / GRAVITY))
}

fn tire_spec(def: &CarDefinition) -> (String, String) {
    let mm = |m: f64| (m * 1e3).round();
    let (front, rear) = (&def.front_tire, &def.rear_tire);
    let widths = format!("{:.0} mm front, {:.0} mm rear", mm(front.structure.tread_width), mm(rear.structure.tread_width));
    let (df, dr) = (mm(2.0 * front.mf.unloaded_radius), mm(2.0 * rear.mf.unloaded_radius));
    let size = if df == dr { format!("{df:.0} mm tall") } else { format!("{df:.0} mm tall front, {dr:.0} mm rear") };
    ("Tyres".into(), format!("{widths}\n{size}"))
}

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

#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Outcome {
    Stay,
    Drive(Selection),
    Quit,
    SaveSettings,
    SaveCalibration,
    ScanDevices,
    Notice(String),
}

#[derive(Debug, Clone)]
pub struct Menu {
    pub screen: Screen,
    pub tracks: Vec<TrackInfo>,
    pub cars: Vec<CarInfo>,
    pub settings: Settings,
    pub saved: Settings,
    pub controls: ControlsInfo,
    pub has_config: bool,
    pub main_row: usize,
    pub track_row: usize,
    pub car_row: usize,
    pub settings_row: usize,
    pub controls_row: usize,
    pub track_scroll: usize,
    pub car_scroll: usize,
    pub track: usize,
    pub car: usize,
    pub driven_car: Option<String>,
    pub fuel: u32,
    pub pads_carried: bool,
    pub fluid_months: u32,
    pub devices: Vec<DeviceSample>,
    polled_at: f64,
    pub calibration: Option<Calibration>,
}

impl Menu {
    pub fn new(tracks: Vec<TrackInfo>, cars: Vec<CarInfo>, config: Option<&str>, track_id: Option<&str>) -> Result<Self, String> {
        if tracks.is_empty() || cars.is_empty() {
            return Err("the front end needs at least one track and one car".into());
        }
        let settings = config.map(Settings::from_toml).transpose()?.unwrap_or_default();
        let track = track_id.and_then(|id| tracks.iter().position(|t| t.id == id)).unwrap_or(0);
        let driven_car = config.and_then(settings::last_car);
        let car = [driven_car.as_deref(), Some(DEFAULT_CAR)].into_iter().flatten().find_map(|file| cars.iter().position(|c| c.file == file)).unwrap_or(0);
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
            car_row: car,
            settings_row: 0,
            controls_row: 0,
            track_scroll: 0,
            car_scroll: 0,
            track,
            car,
            driven_car,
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
            fuel: (self.fuel > 0).then_some(self.fuel),
            pads_carried: self.pads_carried,
            fluid_months: self.fluid_months,
        }
    }

    fn change(&mut self, opt: TrackOption, dir: i32, wrap: bool) {
        let step = |v: u32, lo: u32, hi: u32, by: u32| -> u32 {
            if wrap && v + by > hi {
                return lo;
            }
            (v as i64 + i64::from(dir) * i64::from(by)).clamp(i64::from(lo), i64::from(hi)) as u32
        };
        match opt {
            TrackOption::Fuel => self.fuel = step(self.fuel, 0, 100, FUEL_STEP),
            TrackOption::Pads => self.pads_carried = !self.pads_carried,
            TrackOption::Fluid => self.fluid_months = step(self.fluid_months, 0, MAX_FLUID_MONTHS, FLUID_STEP),
        }
    }

    pub fn car_to_remember(&self) -> Option<&str> {
        let file = self.cars[self.car].file.as_str();
        (self.driven_car.as_deref() != Some(file)).then_some(file)
    }

    pub fn car_remembered(&mut self) {
        self.driven_car = Some(self.cars[self.car].file.clone());
    }

    pub fn settings_changed(&self) -> bool {
        self.settings != self.saved
    }

    pub fn settings_written(&mut self) {
        self.saved = self.settings;
    }

    pub fn track_option(&self, row: usize) -> Option<TrackOption> {
        row.checked_sub(self.tracks.len()).and_then(|i| TrackOption::ALL.get(i).copied())
    }

    fn track_rows(&self) -> usize {
        self.tracks.len() + TrackOption::ALL.len()
    }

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

    pub fn poll(&mut self, devices: Vec<DeviceSample>, time: f64) {
        if let Some(c) = &mut self.calibration {
            c.update(&devices, time);
        }
        self.devices = devices;
        self.polled_at = time;
    }

    pub fn wheel_buttons_taken(&self) -> bool {
        self.screen == Screen::Calibrate && self.calibration.as_ref().is_some_and(Calibration::listens_to_buttons)
    }

    pub fn calibration_saved(&mut self, text: &str) {
        self.controls = ControlsInfo::from_toml(text);
        self.has_config = true;
        self.calibration = None;
        self.screen = Screen::Controls;
    }

    pub fn max_gears(&self) -> u32 {
        self.cars.iter().map(|c| c.gears).max().unwrap_or(1) as u32
    }

    fn calibrate(&mut self, kind: Kind, time: f64) -> Outcome {
        let wheel = self.controls.wheel.clone().unwrap_or_default();
        if self.devices.is_empty() {
            return Outcome::Notice("No wheel, pedals or shifter connected".into());
        }
        if kind.needs_wheel() && calibrate::find(&self.devices, &wheel).is_none() {
            return Outcome::Notice(format!("Wheel \"{wheel}\" not connected: calibrate the wheel first"));
        }
        let mut c = Calibration::new(kind, &wheel, self.max_gears()).seeded(&self.controls);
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
                    Input::Back if MainItem::ALL[self.main_row] == MainItem::Quit => return Outcome::Quit,
                    Input::Back => self.main_row = n - 1,
                    Input::Left | Input::Right => {}
                    Input::PageUp | Input::PageDown | Input::Home | Input::End => self.main_row = page(self.main_row, n, n, input).unwrap_or(self.main_row),
                }
            }
            Screen::Track => match input {
                Input::Up | Input::Down => {
                    self.track_row = self.next_track_row(self.track_row, if input == Input::Up { -1 } else { 1 });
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
    use apex_core::fmath::PortableMath;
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
        CarInfo { file: file.into(), name: file.into(), power_kw: 80.0, specs: Vec::new(), torque_curve: Vec::new(), rev_limit_rpm: 7000.0, gears: 4 }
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
    fn track_screen_picks_the_track() {
        let mut m = menu();
        press(&mut m, &[Down, Select, Up]);
        assert_eq!((m.track_row, m.track), (0, 0));
        press(&mut m, &[Up]);
        assert_eq!(m.track_row, 0, "stays at the top");
        press(&mut m, &[Down, Down, Down]);
        assert_eq!(m.track_option(m.track_row), Some(TrackOption::Fuel));
        assert_eq!(m.track, 2, "the last track highlighted stays chosen");
        press(&mut m, &[Back]);
        assert_eq!(m.screen, Screen::Main);
        assert_eq!(press(&mut m, &[Up, Select]), Outcome::Drive(Selection { track_id: "c".into(), car_file: "cars/x.toml".into(), fuel: None, pads_carried: false, fluid_months: 0 }));
        press(&mut m, &[Down, Select]);
        assert_eq!(m.track_row, 2);
    }

    #[test]
    fn track_screen_sets_the_fuel() {
        let mut m = menu();
        press(&mut m, &[Down, Select, End, Down]);
        assert_eq!(m.track_option(m.track_row), Some(TrackOption::Fuel));
        press(&mut m, &[Right, Right, Right]);
        assert_eq!(m.fuel, 30);
        for _ in 0..20 {
            m.input(Right);
        }
        assert_eq!(m.fuel, 100);
        press(&mut m, &[Select]);
        assert_eq!(m.fuel, 0, "round to none");
        press(&mut m, &[Right, Right, Back]);
        m.main_row = 0;
        let Outcome::Drive(sel) = m.input(Select) else { panic!() };
        assert_eq!(sel.fuel, Some(20));
        assert_eq!(sel.session(), "practice, tank 20 % full");
    }

    #[test]
    fn track_screen_sets_the_pads_and_the_fluid() {
        let mut m = menu();
        press(&mut m, &[Down, Select, End, Down, Down]);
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
        assert_eq!(sel.session(), "practice");
    }

    #[test]
    fn settings_change_and_ask_to_be_saved_on_the_way_out() {
        let mut m = menu();
        press(&mut m, &[Down, Down, Down, Select]);
        assert_eq!(m.screen, Screen::Settings);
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
        press(&mut m, &[Select]);
        for _ in 0..20 {
            m.input(Down);
        }
        assert_eq!(Field::ALL[m.settings_row], Field::Volume);
    }

    #[test]
    fn controls_screen_runs_a_calibration() {
        let mut m = menu();
        m.main_row = MainItem::ALL.iter().position(|i| *i == MainItem::Controls).unwrap();
        assert_eq!(m.input(Select), Outcome::ScanDevices);
        assert_eq!(m.screen, Screen::Controls);
        assert!(matches!(m.input(Select), Outcome::Notice(n) if n.contains("No wheel")));
        let mut wheel = DeviceSample::new("SIMAGIC Alpha");
        m.poll(vec![wheel.clone()], 0.0);
        press(&mut m, &[Down, Down, Down]);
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
        press(&mut m, &[Down, Down, Down, Select]);
        assert!(m.wheel_buttons_taken());
        press(&mut m, &[Back]);
        assert_eq!((m.screen, m.calibration.is_none()), (Screen::Controls, true));
        press(&mut m, &[Back]);
        assert_eq!(m.screen, Screen::Main);
        assert_eq!(m.max_gears(), 4);
    }

    pub(crate) fn long_menu() -> Menu {
        let tracks = (0..20).map(|i| track(&format!("t{i:02}"))).collect();
        let cars = (0..10).map(|i| car(&format!("cars/c{i}.toml"))).collect();
        Menu::new(tracks, cars, None, None).unwrap()
    }

    fn shown(first: usize, n: usize) -> std::ops::Range<usize> {
        first..first + n
    }

    #[test]
    fn scrolling_keeps_the_highlight_in_view_a_row_ahead() {
        let mut first = 0;
        for cursor in 0..20 {
            let next = scroll_to(first, cursor, 20, 6);
            assert!(next == first || next == first + 1, "one row at a time");
            first = next;
            assert!(shown(first, 6).contains(&cursor));
            assert!(shown(first, 6).contains(&(cursor + 1).min(19)), "the row below in view at {cursor}");
            assert_eq!(first, cursor.saturating_sub(4).min(14));
        }
        for cursor in (0..20).rev() {
            first = scroll_to(first, cursor, 20, 6);
            assert!(shown(first, 6).contains(&cursor.saturating_sub(1)), "the row above in view at {cursor}");
        }
        assert_eq!(first, 0);
        assert_eq!(scroll_to(0, 17, 20, 6), 13);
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
        for i in 1..20 {
            m.input(Down);
            assert_eq!(m.track, i);
            assert!(shown(m.track_scroll, TRACK_ROWS_SHOWN).contains(&i));
        }
        assert_eq!(m.track_scroll, 20 - TRACK_ROWS_SHOWN);
        m.input(Down);
        assert_eq!(m.track_option(m.track_row), Some(TrackOption::Fuel));
        assert_eq!((m.track, m.track_scroll), (19, 20 - TRACK_ROWS_SHOWN));
        for _ in 0..25 {
            m.input(Up);
        }
        assert_eq!((m.track_row, m.track_scroll), (0, 0));
        for _ in 0..12 {
            m.input(Down);
        }
        let scroll = m.track_scroll;
        press(&mut m, &[Back]);
        m.track_scroll = 0;
        press(&mut m, &[Select]);
        assert_eq!((m.screen, m.track_row), (Screen::Track, 12));
        assert!(shown(m.track_scroll, TRACK_ROWS_SHOWN).contains(&12) && m.track_scroll <= scroll);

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
        assert_eq!(m.track_option(m.track_row), Some(TrackOption::Fuel));
        press(&mut m, &[PageDown, End]);
        assert_eq!(m.track_option(m.track_row), Some(TrackOption::Fuel), "down a page from the options stays");
        press(&mut m, &[PageUp]);
        assert_eq!((m.track_row, m.track), (20 - TRACK_ROWS_SHOWN, 20 - TRACK_ROWS_SHOWN), "up a page from the options: from the last track");
        press(&mut m, &[Back]);

        press(&mut m, &[Down, Select, PageDown]);
        assert_eq!((m.car_row, m.car), (3, 3));
        press(&mut m, &[End]);
        assert_eq!((m.car, m.car_scroll), (9, 10 - CAR_ROWS_SHOWN));
        press(&mut m, &[PageUp]);
        assert_eq!(m.car, 6);
        press(&mut m, &[Back]);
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
        assert!(!tracks.is_empty());
        assert_eq!(tracks[0].id, "zandvoort");
        for t in &tracks {
            let len: f64 = t.map.iter().zip(t.map.iter().cycle().skip(1)).map(|(a, b)| (a[0] - b[0]).phypot(a[1] - b[1])).sum();
            assert!((len / t.length_m - 1.0).abs() < 0.03, "{}: map {len:.0} m, library {:.0} m", t.id, t.length_m);
            assert!(t.elevation[1] >= t.elevation[0]);
            assert!(!t.credits.is_empty() && !t.licence.is_empty());
        }
        let cars = CarInfo::all(&data).unwrap();
        let ff = cars.iter().find(|c| c.file == "cars/ff1600_placeholder.toml").unwrap();
        assert_eq!(ff.name, "Formula Ford 1600 (Kent)");
        let spec = |label: &str| ff.specs.iter().find(|s| s.0 == label).map(|s| s.1.clone()).unwrap();
        assert_eq!(spec("Power"), "80 kW (108 PS) at 6000 rpm");
        assert_eq!(spec("Mass"), "500 kg with driver");
        assert_eq!(spec("Weight on the front"), "40 %");
        assert!(spec("Top speed").starts_with("19"), "{}", spec("Top speed"));
        assert_eq!(spec("Downforce at 200 km/h"), "None\nNo wings");
        assert_eq!(spec("Drag"), "CdA 0.55 m\u{b2}");
        assert_eq!(spec("Gearbox"), "4-speed H-pattern dog box\nor sequential on the paddles");
        assert_eq!(spec("Tyres"), "152 mm front, 178 mm rear\n533 mm tall front, 559 mm rear");
        let mut p = CarDefinition::load(&data, "cars/ff1600_placeholder.toml").unwrap().params;
        p.gearbox.shift = ShiftMode::Sequential;
        p.gearbox.ratios = vec![3.0, 2.2, 1.7, 1.4, 1.2, 1.05];
        assert_eq!(gearbox_spec(&p), "6-speed sequential\nPaddle shift");
        p.gearbox.shift = ShiftMode::HPattern;
        p.gearbox.ratios.truncate(4);
        assert_eq!(gearbox_spec(&p), "4-speed H-pattern dog box");
        p.gearbox.dog_bounce_energy = None;
        assert_eq!(gearbox_spec(&p), "4-speed H-pattern manual");
        let names: Vec<&str> = cars.iter().map(|c| c.name.as_str()).collect();
        assert_eq!(names, ["Formula Ford 1600 (Kent)", "F4"], "up the ladder by power");
        assert_eq!(car_name("# Something\n", "cars/my_car.toml"), "Something");
        assert_eq!(car_name("[mass]\n", "cars/my_car.toml"), "my car");
    }

    #[test]
    fn the_f4_page_reads_its_aero_gearbox_and_tyres_from_its_file() {
        let data = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../data");
        let cars = CarInfo::all(&data).unwrap();
        let f4 = cars.iter().find(|c| c.file == "cars/f4.toml").unwrap();
        let def = CarDefinition::load(&data, "cars/f4.toml").unwrap();
        let spec = |label: &str| f4.specs.iter().find(|s| s.0 == label).map(|s| s.1.clone()).unwrap_or_else(|| panic!("no {label}"));
        let n = 0.5 * AIR_DENSITY * (200.0f64 / 3.6).powi(2) * def.params.aero.downforce_area();
        assert!((downforce_n(&def.params.aero, 200.0) / n - 1.0).abs() < 1e-12);
        let downforce = spec("Downforce at 200 km/h");
        let (value, note) = downforce.split_once('\n').unwrap();
        assert_eq!(value, format!("{:.0} kg ({n:.0} N)", n / GRAVITY));
        assert!((150.0..230.0).contains(&(n / GRAVITY)), "{value}");
        assert!(note.starts_with(&format!("ClA {:.2} m\u{b2}", def.params.aero.downforce_area())) && note.ends_with("at design height"), "{note}");
        assert_eq!(spec("Gearbox"), format!("{}-speed sequential\nPaddle shift", def.params.gearbox.ratios.len()));
        assert_eq!(spec("Mass"), format!("{:.0} kg with driver", def.params.mass.mass));
        let widths = format!("{:.0} mm front, {:.0} mm rear", def.front_tire.structure.tread_width * 1e3, def.rear_tire.structure.tread_width * 1e3);
        assert_eq!(spec("Tyres").lines().next().unwrap(), widths);
        assert!(spec("Power").starts_with(&format!("{:.0} kW", f4.power_kw)));
        let top: f64 = spec("Top speed").split(' ').next().unwrap().parse().unwrap();
        assert!(top > 200.0, "{top}");
        assert_eq!(f4.specs.len() % 2, 0, "the grid's two columns are full");
    }

    fn ladder() -> Vec<CarInfo> {
        let mut f4 = car("cars/f4.toml");
        f4.power_kw = 120.0;
        let mut cars = vec![f4, car(DEFAULT_CAR)];
        ladder_order(&mut cars);
        cars
    }

    fn two_cars(config: Option<&str>) -> Menu {
        Menu::new(vec![track("a")], ladder(), config, None).unwrap()
    }

    #[test]
    fn two_cars_go_up_the_ladder_and_the_menu_starts_on_the_ff1600() {
        let m = two_cars(None);
        assert_eq!(m.cars.iter().map(|c| c.file.as_str()).collect::<Vec<_>>(), [DEFAULT_CAR, "cars/f4.toml"]);
        assert_eq!((m.car, m.car_row, m.driven_car.as_deref()), (0, 0, None));
        let mut cars = ladder();
        cars.reverse();
        let m = Menu::new(vec![track("a")], cars, Some("ffb_gain = 0.5\n"), None).unwrap();
        assert_eq!(m.cars[m.car].file, DEFAULT_CAR, "the FF1600 by file, wherever it is in the list");
        let mut even = ladder();
        even[1].power_kw = even[0].power_kw;
        ladder_order(&mut even);
        assert_eq!(even[0].file, "cars/f4.toml", "equal power: by file");
    }

    #[test]
    fn the_menu_starts_on_the_last_car_driven_and_remembers_a_new_one() {
        let config = "ffb_gain = 0.5\ncar = \"cars/f4.toml\"\n\n[display]\nhud = true\n";
        let mut m = two_cars(Some(config));
        assert_eq!((m.cars[m.car].file.as_str(), m.car_row), ("cars/f4.toml", 1));
        assert_eq!(m.car_to_remember(), None, "driving the car it started on writes nothing");
        let Outcome::Drive(sel) = m.input(Select) else { panic!() };
        assert_eq!(sel.car_file, "cars/f4.toml");
        press(&mut m, &[Down, Down, Select, Up, Select]);
        assert_eq!(m.cars[m.car].file, DEFAULT_CAR);
        assert_eq!(m.car_to_remember(), Some(DEFAULT_CAR));
        let text = settings::write_car(config, m.car_to_remember().unwrap()).unwrap();
        assert_eq!(text, config.replace("cars/f4.toml", DEFAULT_CAR), "the line rewritten in place");
        m.car_remembered();
        assert_eq!(m.car_to_remember(), None);
        let again = two_cars(Some(&text));
        assert_eq!(again.cars[again.car].file, DEFAULT_CAR);
        assert_eq!(Settings::from_toml(&text).unwrap(), Settings::from_toml(config).unwrap(), "the settings untouched");
    }

    #[test]
    fn a_saved_car_that_is_gone_falls_back_to_the_ff1600() {
        let m = two_cars(Some("car = \"cars/f3.toml\"\n"));
        assert_eq!((m.cars[m.car].file.as_str(), m.driven_car.as_deref()), (DEFAULT_CAR, Some("cars/f3.toml")));
        assert_eq!(m.car_to_remember(), Some(DEFAULT_CAR), "driving it replaces the stale entry");
        let m = two_cars(Some("car = 3\n"));
        assert_eq!((m.cars[m.car].file.as_str(), m.driven_car.as_deref()), (DEFAULT_CAR, None));
        let others = Menu::new(vec![track("a")], vec![car("cars/x.toml"), car("cars/y.toml")], Some("car = \"cars/gone.toml\"\n"), None).unwrap();
        assert_eq!(others.car, 0, "no FF1600 either: the first car");
        let text = settings::write_car("# mine\n[display]\nhud = true\n", "cars/f4.toml").unwrap();
        assert_eq!(text, "# mine\ncar = \"cars/f4.toml\"\n\n[display]\nhud = true\n");
    }
}
