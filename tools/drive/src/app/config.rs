#[cfg(windows)]
use apex_platform::dinput::{Device, InputState};
use crate::quality::{Preset, Quality};
use crate::menu::input::MenuButtons;
use apex_track::TrackLibrary;
use apex_render::{Grade, TripleScreen};
#[cfg(windows)]
use apex_render::RenderOptions;
use apex_render::sky::SkySettings;
use apex_render::sun::{DateTime, TimeZone, sun_position};
use apex_vehicle::params::SteeringParams;
use apex_vehicle::{DriverAids, PedalSensor, ShiftMode};
use serde::{Deserialize, Serialize};
use std::fs;
use std::path::Path;
use super::AnyResult;

pub(crate) const CONFIG_PATH: &str = "config/controls.toml";
#[cfg(windows)]
const PIPELINE_CACHE: &str = "out/pipeline-cache";
#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub(crate) struct PedalAxis {
    pub(crate) axis: usize,
    pub(crate) released: f64,
    pub(crate) pressed: f64,
}

impl PedalAxis {
    #[cfg(windows)]
    pub(crate) fn read(&self, s: &InputState) -> f64 {
        self.read_axes(&s.axes)
    }

    pub(crate) fn read_axes(&self, axes: &[f64]) -> f64 {
        let span = self.pressed - self.released;
        match axes.get(self.axis) {
            Some(&v) if span.abs() >= 1e-6 => ((v - self.released) / span).clamp(0.0, 1.0),
            _ => 0.0,
        }
    }
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub(crate) struct ShifterMap {
    pub(crate) device: String,
    pub(crate) gears: Vec<u32>,
    pub(crate) reverse: Option<u32>,
}

impl ShifterMap {
    pub(crate) fn lever(&self, mask: u128) -> i32 {
        let on = |b: u32| b < 128 && mask >> b & 1 == 1;
        if self.reverse.is_some_and(on) {
            return -1;
        }
        self.gears.iter().position(|&b| on(b)).map_or(0, |i| i as i32 + 1)
    }
}

pub(crate) fn shifter_for_car(shift: ShiftMode, shifter: Option<&ShifterMap>) -> (Option<&ShifterMap>, Option<&'static str>) {
    match (shift, shifter) {
        (ShiftMode::Sequential, Some(_)) => (None, Some("shifter: ignored, the car's gearbox is sequential; paddles and arrows shift")),
        (ShiftMode::HPattern, None) => (None, Some("shifter: none calibrated; paddles and arrows stand in for the car's H-pattern")),
        (_, map) => (map, None),
    }
}

#[cfg(windows)]
pub(crate) enum ShifterInput {
    Pedals,
    Wheel,
    Device(Device),
}

pub(crate) fn gear_label(gear: i32) -> String {
    match gear {
        0 => "N".into(),
        g if g < 0 => "R".into(),
        g => g.to_string(),
    }
}

#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub(crate) struct ControlsConfig {
    pub(crate) wheel_device: String,
    pub(crate) pedal_device: String,
    pub(crate) wheel_rotation_deg: f64,
    pub(crate) base_max_torque_nm: f64,
    pub(crate) ffb_gain: f64,
    pub(crate) ffb_max_output: f64,
    #[serde(default = "default_fov")]
    pub(crate) vertical_fov_deg: f64,
    #[serde(default)]
    pub(crate) brake_long_pedal: bool,
    #[serde(default = "default_pedal_reserve")]
    pub(crate) brake_pedal_reserve: f64,
    #[serde(default = "default_on")]
    pub(crate) abs: bool,
    #[serde(default = "default_on")]
    pub(crate) traction_control: bool,
    #[serde(default = "default_on")]
    pub(crate) stability_control: bool,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub(crate) car: Option<String>,
    pub(crate) throttle: PedalAxis,
    pub(crate) brake: PedalAxis,
    pub(crate) clutch: Option<PedalAxis>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub(crate) clutch_paddle: Option<PedalAxis>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub(crate) clutch_bite: Option<PedalAxis>,
    #[serde(default = "default_bite_point")]
    pub(crate) clutch_bite_point: f64,
    #[serde(default)]
    pub(crate) buttons: ButtonMap,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub(crate) shifter: Option<ShifterMap>,
    #[serde(default)]
    pub(crate) display: DisplayConfig,
    #[serde(default)]
    pub(crate) dash: DashConfig,
    #[serde(default)]
    pub(crate) audio: AudioConfig,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub(crate) menu_buttons: Option<MenuButtons>,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields, default)]
pub(crate) struct AudioConfig {
    pub(crate) volume: f64,
}

impl Default for AudioConfig {
    fn default() -> Self {
        Self { volume: crate::menu::settings::DEFAULT_VOLUME }
    }
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields, default)]
pub(crate) struct DashConfig {
    pub(crate) enabled: bool,
}

impl Default for DashConfig {
    fn default() -> Self {
        Self { enabled: true }
    }
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields, default)]
pub(crate) struct DisplayConfig {
    pub(crate) quality: Quality,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub(crate) msaa_samples: Option<u32>,
    pub(crate) hud: bool,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub(crate) shadows: Option<bool>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub(crate) ambient_occlusion: Option<bool>,
    pub(crate) auto_exposure: bool,
    pub(crate) head_movement: bool,
    pub(crate) contrast: f32,
    pub(crate) saturation: f32,
    pub(crate) triple_screen: TripleScreenConfig,
    pub(crate) sky: SkyConfig,
}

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
    pub(crate) fn preset(&self) -> Preset {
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

    #[cfg(windows)]
    pub(crate) fn render_options(&self) -> RenderOptions {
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
            pipeline_cache: Some(PIPELINE_CACHE),
            grade: Grade { contrast: self.contrast, saturation: self.saturation },
        }
    }
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields, default)]
pub(crate) struct SkyConfig {
    pub(crate) date: String,
    pub(crate) time: String,
    pub(crate) sun_elevation_deg: Option<f64>,
    pub(crate) sun_bearing_deg: Option<f64>,
    pub(crate) cloud_cover: f64,
    pub(crate) visibility_km: f64,
    pub(crate) rain: f64,
}

pub(crate) const DEFAULT_YEAR: i32 = 2026;

impl Default for SkyConfig {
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

#[derive(Debug, Clone, PartialEq)]
pub(crate) struct Place {
    pub(crate) id: String,
    pub(crate) location: [f64; 2],
    pub(crate) true_north_deg: f64,
    time_zone: TimeZone,
}

impl Place {
    pub(crate) fn of(data: &Path, track_id: Option<&str>) -> AnyResult<Self> {
        let lib = TrackLibrary::load(data)?;
        let entry = track_id.and_then(|id| lib.tracks.iter().find(|t| t.id == id)).unwrap_or(&lib.tracks[0]);
        let location = entry.location.ok_or_else(|| format!("track library: {} has no location (where the sun is seen from)", entry.id))?;
        let time_zone = TimeZone::from_name(entry.time_zone.as_deref().unwrap_or("UTC")).map_err(|e| format!("track library: {}: {e}", entry.id))?;
        Ok(Self { id: entry.id.clone(), location, true_north_deg: entry.true_north_deg, time_zone })
    }
}

impl SkyConfig {
    pub(crate) fn settings(&self, place: &Place) -> AnyResult<(SkySettings, String)> {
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
        let (cloud_cover, visibility_km) = if self.rain > 0.0 {
            (self.cloud_cover.max(0.85 + 0.15 * self.rain), self.visibility_km.min(40.0 / (1.0 + 12.0 * self.rain)))
        } else {
            (self.cloud_cover, self.visibility_km)
        };
        let settings = SkySettings {
            sun_elevation: elevation,
            sun_bearing: bearing + place.true_north_deg.to_radians(),
            cloud_cover,
            visibility: visibility_km * 1000.0,
        };
        Ok((settings, from))
    }
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields, default)]
pub(crate) struct TripleScreenConfig {
    pub(crate) enabled: bool,
    pub(crate) screen_width_mm: f64,
    pub(crate) bezel_mm: f64,
    pub(crate) distance_mm: f64,
    pub(crate) side_angle_deg: f64,
    pub(crate) eye_height_mm: f64,
    pub(crate) span_all_monitors: bool,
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
    pub(crate) fn geometry(&self) -> AnyResult<TripleScreen> {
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

#[derive(Debug, Clone, Default, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub(crate) struct ButtonMap {
    pub(crate) upshift: Option<u32>,
    pub(crate) downshift: Option<u32>,
    pub(crate) reset: Option<u32>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub(crate) starter: Option<u32>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub(crate) pause: Option<u32>,
}

impl ButtonMap {
    pub(crate) fn pressed(button: Option<u32>, now: u128, before: u128) -> bool {
        button.is_some_and(|b| b < 128 && (now & !before) >> b & 1 == 1)
    }

    pub(crate) fn held(button: Option<u32>, now: u128) -> bool {
        button.is_some_and(|b| b < 128 && now >> b & 1 == 1)
    }
}

pub(crate) fn default_fov() -> f64 {
    50.0
}

pub(crate) fn default_pedal_reserve() -> f64 {
    apex_vehicle::brakes::DEFAULT_PEDAL_RESERVE
}

fn default_on() -> bool {
    true
}

pub(crate) fn default_bite_point() -> f64 {
    crate::menu::settings::DEFAULT_BITE_POINT
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum ClutchSource {
    Automatic,
    Pedal,
    Paddle,
    TwoPaddles,
    PedalAndPaddle,
    PedalAndTwoPaddles,
}

impl ClutchSource {
    pub(crate) fn text(self) -> &'static str {
        match self {
            Self::Automatic => "automatic",
            Self::Pedal => "pedal",
            Self::Paddle => "paddle",
            Self::TwoPaddles => "two paddles (master and bite)",
            Self::PedalAndPaddle => "pedal and paddle",
            Self::PedalAndTwoPaddles => "pedal and two paddles (master and bite)",
        }
    }
}

impl ControlsConfig {
    pub(crate) fn car_ffb_gain(&self, steering: &SteeringParams) -> f64 {
        self.ffb_gain * steering.ffb_scale()
    }

    pub(crate) fn car_ffb_command_per_nm(&self, steering: &SteeringParams) -> f64 {
        self.car_ffb_gain(steering) / self.base_max_torque_nm
    }

    pub(crate) fn brake_pedal(&self) -> PedalSensor {
        if self.brake_long_pedal { PedalSensor::Travel { reserve: self.brake_pedal_reserve.clamp(0.0, 2.0) } } else { PedalSensor::Force }
    }

    pub(crate) fn driver_aids(&self) -> DriverAids {
        DriverAids { abs: self.abs, tc: self.traction_control, esc: self.stability_control }
    }

    pub(crate) fn clutch_source(&self) -> ClutchSource {
        let paddles = usize::from(self.clutch_paddle.is_some()) + usize::from(self.clutch_bite.is_some());
        match (self.clutch.is_some(), paddles) {
            (false, 0) => ClutchSource::Automatic,
            (true, 0) => ClutchSource::Pedal,
            (false, 1) => ClutchSource::Paddle,
            (false, _) => ClutchSource::TwoPaddles,
            (true, 1) => ClutchSource::PedalAndPaddle,
            (true, _) => ClutchSource::PedalAndTwoPaddles,
        }
    }

    pub(crate) fn wheel_clutch(&self) -> bool {
        self.clutch_paddle.is_some() || self.clutch_bite.is_some()
    }

    pub(crate) fn read_clutch(&self, pedals: &[f64], wheel: &[f64]) -> Option<f64> {
        let pedal = self.clutch.as_ref().map(|a| a.read_axes(pedals));
        let paddle = self.clutch_paddle.as_ref().map(|a| a.read_axes(wheel));
        let bite = self.clutch_bite.as_ref().map(|a| a.read_axes(wheel) * self.clutch_bite_point.clamp(0.0, 1.0));
        [pedal, paddle, bite].into_iter().flatten().reduce(f64::max)
    }
}

pub(crate) fn clutch_line(cfg: &ControlsConfig) -> String {
    let source = cfg.clutch_source();
    if source == ClutchSource::Automatic {
        return format!("automatic (no clutch in {CONFIG_PATH}; the Controls screen's Pedals and Clutch paddles steps find one)");
    }
    let mut parts = Vec::new();
    if let Some(a) = &cfg.clutch {
        parts.push(format!("pedal axis {}", a.axis));
    }
    if let Some(a) = &cfg.clutch_paddle {
        parts.push(format!("master paddle axis {} on the wheel", a.axis));
    }
    if let Some(a) = &cfg.clutch_bite {
        parts.push(format!("bite paddle axis {} on the wheel, held at {:.0} %", a.axis, cfg.clutch_bite_point * 100.0));
    }
    format!("{} ({}; the clutch follows whichever is down furthest)", source.text(), parts.join(", "))
}

struct RetiredKey {
    key: &'static str,
    replaced_by: &'static str,
}

const RETIRED_KEYS: &[RetiredKey] = &[RetiredKey { key: "ffb_damping", replaced_by: "the car's [steering.column] replaces it" }];

fn without_retired_keys(text: &str) -> Result<(toml::Table, Vec<&'static RetiredKey>), toml::de::Error> {
    let mut table: toml::Table = toml::from_str(text)?;
    let retired = RETIRED_KEYS.iter().filter(|r| table.remove(r.key).is_some()).collect();
    Ok((table, retired))
}

pub(crate) fn parse_config(text: &str) -> Result<ControlsConfig, toml::de::Error> {
    let (table, _) = without_retired_keys(text)?;
    toml::Value::Table(table).try_into()
}

pub(crate) fn retired_key_notes(text: &str) -> Vec<String> {
    let retired = without_retired_keys(text).map(|(_, r)| r).unwrap_or_default();
    retired.iter().map(|r| format!("{} in {CONFIG_PATH} is ignored now: {}; the line can go", r.key, r.replaced_by)).collect()
}

pub(crate) fn read_config_file() -> Option<ControlsConfig> {
    fs::read_to_string(CONFIG_PATH).ok().and_then(|s| parse_config(&s).ok())
}

pub(crate) fn check_config(text: &str) -> Result<(), String> {
    parse_config(text).map(|_| ()).map_err(|e| e.to_string())
}

pub(crate) fn save_config(cfg: &ControlsConfig) -> AnyResult<()> {
    fs::create_dir_all("config")?;
    let header = "# Written by `drive calibrate` / `drive calibrate-buttons` / `drive calibrate-shifter`.\n\
                  # Edit wheel_rotation_deg\n\
                  # to match the rotation set in SimPro Manager, and base_max_torque_nm to your\n\
                  # base's peak torque. ffb_max_output scales the rack force (a full\n\
                  # command reaches that share of the base's peak) and caps the total.\n\n";
    fs::write(CONFIG_PATH, format!("{header}{}", toml::to_string(cfg)?))?;
    Ok(())
}

pub(crate) fn render_only_config(cfg: Option<&ControlsConfig>) -> ControlsConfig {
    ControlsConfig {
        wheel_device: String::new(),
        pedal_device: String::new(),
        wheel_rotation_deg: 900.0,
        base_max_torque_nm: 1.0,
        ffb_gain: 0.0,
        ffb_max_output: 0.0,
        vertical_fov_deg: cfg.map_or(default_fov(), |c| c.vertical_fov_deg),
        brake_long_pedal: false,
        brake_pedal_reserve: default_pedal_reserve(),
        abs: true,
        traction_control: true,
        stability_control: true,
        car: None,
        throttle: PedalAxis { axis: 0, released: 0.0, pressed: 1.0 },
        brake: PedalAxis { axis: 0, released: 0.0, pressed: 1.0 },
        clutch: None,
        clutch_paddle: None,
        clutch_bite: None,
        clutch_bite_point: default_bite_point(),
        buttons: ButtonMap::default(),
        shifter: None,
        display: cfg.map(|c| c.display.clone()).unwrap_or_default(),
        dash: DashConfig { enabled: false },
        audio: cfg.map(|c| c.audio.clone()).unwrap_or_default(),
        menu_buttons: None,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const BEFORE_PADDLES: &str = "wheel_device = \"SIMAGIC\"\n\
pedal_device = \"PurrPRO\"\n\
wheel_rotation_deg = 900.0\n\
base_max_torque_nm = 12.0\n\
ffb_gain = 0.5\n\
ffb_max_output = 0.8\n\
\n\
[throttle]\n\
axis = 2\n\
released = -1.0\n\
pressed = 1.0\n\
\n\
[brake]\n\
axis = 5\n\
released = -1.0\n\
pressed = 0.4\n";

    fn parse(text: &str) -> ControlsConfig {
        toml::from_str(text).unwrap()
    }

    fn axes(pairs: &[(usize, f64)]) -> [f64; 8] {
        let mut a = [-1.0; 8];
        for &(i, v) in pairs {
            a[i] = v;
        }
        a
    }

    #[test]
    fn a_sequential_car_ignores_the_shifter_and_an_h_pattern_car_falls_back_to_the_paddles() {
        let map = ShifterMap { device: "SHIFTER".into(), gears: vec![1, 2, 3, 4], reverse: None };
        let (used, note) = shifter_for_car(ShiftMode::Sequential, Some(&map));
        assert!(used.is_none() && note.unwrap().contains("sequential"));
        assert_eq!(shifter_for_car(ShiftMode::Sequential, None), (None, None));
        for mode in [ShiftMode::HPattern, ShiftMode::Either] {
            let (used, note) = shifter_for_car(mode, Some(&map));
            assert!(used.is_some_and(|m| m.device == "SHIFTER") && note.is_none(), "{mode:?}");
        }
        assert_eq!(shifter_for_car(ShiftMode::Either, None), (None, None), "the FF1600's: paddles, as before");
        let (used, note) = shifter_for_car(ShiftMode::HPattern, None);
        assert!(used.is_none() && note.unwrap().contains("stand in"));
    }

    #[test]
    fn the_menus_last_car_loads_and_survives_a_calibration_save() {
        assert_eq!(parse(BEFORE_PADDLES).car, None);
        let text = crate::menu::settings::write_car(BEFORE_PADDLES, "cars/f4.toml").unwrap();
        let cfg = parse(&text);
        assert_eq!(cfg.car.as_deref(), Some("cars/f4.toml"));
        let saved = toml::to_string(&cfg).unwrap();
        assert_eq!(parse(&saved).car.as_deref(), Some("cars/f4.toml"), "{saved}");
        assert!(!toml::to_string(&parse(BEFORE_PADDLES)).unwrap().contains("car ="));
    }

    #[test]
    fn configs_from_before_the_paddles_load_and_work_unchanged() {
        let auto = parse(BEFORE_PADDLES);
        assert_eq!(auto.clutch_source(), ClutchSource::Automatic);
        assert_eq!(auto.read_clutch(&axes(&[(4, 1.0)]), &axes(&[(3, 1.0)])), None, "no clutch anywhere: automatic");
        assert!(!auto.wheel_clutch());
        assert_eq!(auto.clutch_bite_point, 0.6);
        assert!(clutch_line(&auto).starts_with("automatic"));

        let pedal = parse(&format!("{BEFORE_PADDLES}\n[clutch]\naxis = 4\nreleased = -1.0\npressed = 1.0\n"));
        assert_eq!(pedal.clutch_source(), ClutchSource::Pedal);
        assert_eq!(pedal.read_clutch(&axes(&[(4, 0.0)]), &axes(&[(3, 1.0)])), Some(0.5), "the rim is not read");
        assert!(!pedal.wheel_clutch());
        let saved = toml::to_string(&pedal).unwrap();
        assert!(!saved.contains("clutch_paddle") && !saved.contains("clutch_bite]"), "{saved}");
    }

    #[test]
    fn the_clutch_follows_whichever_pedal_or_paddle_is_down_furthest() {
        let both = format!(
            "clutch_bite_point = 0.65\n{BEFORE_PADDLES}\n[clutch_paddle]\naxis = 3\nreleased = -1.0\npressed = 1.0\n\n[clutch_bite]\naxis = 4\nreleased = -1.0\npressed = 1.0\n"
        );
        let cfg = parse(&both);
        assert_eq!(cfg.clutch_source(), ClutchSource::TwoPaddles);
        assert!(cfg.wheel_clutch());
        let pedals = axes(&[]);
        let read = |master: f64, bite: f64| cfg.read_clutch(&pedals, &axes(&[(3, master), (4, bite)])).unwrap();
        assert_eq!(read(-1.0, -1.0), 0.0, "both let go: engaged");
        assert_eq!(read(1.0, -1.0), 1.0, "master pulled: free");
        assert!((read(-1.0, 1.0) - 0.65).abs() < 1e-12, "bite pulled fully: at the bite point");
        assert!((read(1.0, 1.0) - 1.0).abs() < 1e-12, "both: the master wins");
        assert!((read(-1.0, 0.0) - 0.325).abs() < 1e-12, "bite half way: half the bite point");
        assert!((read(-0.2, 1.0) - 0.65).abs() < 1e-12, "master easing out past the bite: the bite holds");
        assert!(clutch_line(&cfg).contains("held at 65 %"), "{}", clutch_line(&cfg));

        let one = parse(&format!("{BEFORE_PADDLES}\n[clutch_paddle]\naxis = 3\nreleased = -1.0\npressed = 1.0\n"));
        assert_eq!(one.clutch_source(), ClutchSource::Paddle);
        assert_eq!(one.read_clutch(&pedals, &axes(&[(3, 0.0)])), Some(0.5));

        let all = parse(&format!("{both}\n[clutch]\naxis = 6\nreleased = 0.0\npressed = 1.0\n"));
        assert_eq!(all.clutch_source(), ClutchSource::PedalAndTwoPaddles);
        assert_eq!(all.read_clutch(&axes(&[(6, 0.9)]), &axes(&[(4, 1.0)])), Some(0.9), "the pedal down past the bite");
        assert_eq!(all.read_clutch(&axes(&[(6, 0.1)]), &axes(&[(4, 1.0)])), Some(0.65));
        let saved = parse(&toml::to_string(&all).unwrap());
        assert_eq!((saved.clutch_source(), saved.clutch_bite_point), (ClutchSource::PedalAndTwoPaddles, 0.65));
    }

    #[test]
    fn an_old_config_with_ffb_damping_loads_with_a_note_and_saves_without_it() {
        let old = BEFORE_PADDLES.replace("ffb_max_output = 0.8\n", "ffb_max_output = 0.8\nffb_damping = 0.015\n");
        let cfg = parse_config(&old).unwrap();
        assert_eq!(cfg.ffb_max_output, 0.8);
        assert!(check_config(&old).is_ok());
        let notes = retired_key_notes(&old);
        assert_eq!(notes.len(), 1);
        assert!(notes[0].starts_with("ffb_damping in config/controls.toml is ignored"), "{}", notes[0]);
        assert!(!toml::to_string(&cfg).unwrap().contains("ffb_damping"));
        assert!(retired_key_notes(BEFORE_PADDLES).is_empty());
        assert!(check_config(&format!("ffb_dampin = 0.015\n{BEFORE_PADDLES}")).is_err(), "other unknown keys still fail");
    }
}
