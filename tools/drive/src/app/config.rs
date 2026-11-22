use apex_platform::dinput::{Device, InputState};
use crate::quality::{Preset, Quality};
use crate::menu::input::MenuButtons;
use apex_track::TrackLibrary;
use apex_render::{Grade, RenderOptions, TripleScreen};
use apex_render::sky::SkySettings;
use apex_render::sun::{DateTime, TimeZone, sun_position};
use apex_vehicle::{DriverAids, PedalSensor};
use serde::{Deserialize, Serialize};
use std::fs;
use std::path::Path;
use super::AnyResult;

pub(crate) const CONFIG_PATH: &str = "config/controls.toml";
const PIPELINE_CACHE: &str = "out/pipeline-cache";
#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub(crate) struct PedalAxis {
    pub(crate) axis: usize,
    pub(crate) released: f64,
    pub(crate) pressed: f64,
}

impl PedalAxis {
    pub(crate) fn read(&self, s: &InputState) -> f64 {
        let span = self.pressed - self.released;
        match s.axes.get(self.axis) {
            Some(&v) if span.abs() >= 1e-6 => ((v - self.released) / span).clamp(0.0, 1.0),
            _ => 0.0,
        }
    }
}

#[derive(Debug, Clone, Serialize, Deserialize)]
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
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub(crate) ffb_damping: Option<f64>,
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
    pub(crate) throttle: PedalAxis,
    pub(crate) brake: PedalAxis,
    pub(crate) clutch: Option<PedalAxis>,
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

impl ControlsConfig {
    pub(crate) fn brake_pedal(&self) -> PedalSensor {
        if self.brake_long_pedal { PedalSensor::Travel { reserve: self.brake_pedal_reserve.clamp(0.0, 2.0) } } else { PedalSensor::Force }
    }

    pub(crate) fn driver_aids(&self) -> DriverAids {
        DriverAids { abs: self.abs, tc: self.traction_control, esc: self.stability_control }
    }
}

pub(crate) fn check_config(text: &str) -> Result<(), String> {
    toml::from_str::<ControlsConfig>(text).map(|_| ()).map_err(|e| e.to_string())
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
