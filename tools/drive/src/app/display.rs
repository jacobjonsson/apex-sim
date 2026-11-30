use apex_core::fmath::PortableMath;
use apex_core::math::Vec3;
use crate::quality::Quality;
use crate::head::HeadPose;
use crate::scene::{CarShape, Snapshot};
use crate::sound;
use apex_render::TripleScreen;
use std::path::PathBuf;
use super::config::DisplayConfig;

#[derive(Debug, Clone, Default)]
pub(crate) struct DisplayArgs {
    pub(crate) sound: sound::SoundArgs,
    pub(crate) volume_set: bool,
    pub(crate) triple: bool,
    pub(crate) quality: Option<Quality>,
    pub(crate) msaa: Option<u32>,
    pub(crate) no_hud: bool,
    pub(crate) no_shadows: bool,
    pub(crate) no_ao: bool,
    pub(crate) no_auto_exposure: bool,
    pub(crate) head_movement: bool,
    pub(crate) date: Option<String>,
    pub(crate) time: Option<String>,
    pub(crate) sun: Option<(f64, f64)>,
    pub(crate) clouds: Option<f64>,
    pub(crate) visibility: Option<f64>,
    pub(crate) rain: Option<f64>,
    pub(crate) size: Option<(u32, u32)>,
    pub(crate) shots: Option<PathBuf>,
    pub(crate) test_scene: bool,
    pub(crate) test_library: bool,
    pub(crate) camera: Option<String>,
    pub(crate) gpu_budget: Option<f64>,
    pub(crate) count_pixels: bool,
    pub(crate) skies: Option<String>,
    pub(crate) lap: bool,
    pub(crate) textures: Option<String>,
    pub(crate) model: Option<String>,
    pub(crate) repeatable: bool,
    pub(crate) record: super::record::Record,
    pub(crate) hold: Hold,
}

#[derive(Debug, Clone, Default)]
pub(crate) struct Hold {
    pub(crate) from_frame: u64,
    pub(crate) views: Vec<ShotView>,
}

impl Hold {
    pub(crate) fn view(&self, frame: u64) -> Option<ShotView> {
        let i = usize::try_from(frame.checked_sub(self.from_frame)?).ok()?;
        self.views.get(i).copied()
    }
}

pub(crate) struct Shot {
    pub(crate) at: f64,
    pub(crate) path: PathBuf,
    pub(crate) view: ShotView,
    pub(crate) min_steer: f64,
    pub(crate) until: f64,
    pub(crate) wheel_left: bool,
    pub(crate) diagnostic: apex_render::Diagnostic,
}

impl Shot {
    pub(crate) fn steered(&self, s: &Snapshot) -> bool {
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

#[derive(Debug, Clone, Copy)]
pub(crate) enum ShotView {
    Live,
    Cockpit,
    CockpitPosed(f64),
    HandsPosed(f64),
    Fixed(apex_render::Camera),
    Orbit { bearing: f64, distance: f64, height: f64, target: Vec3 },
    SunOrbit { bearing: f64, distance: f64, height: f64, target: Vec3 },
    Scenery(&'static str),
    Mirror(f64),
    Sparks { bearing: f64, distance: f64, height: f64, target: Vec3 },
}

impl ShotView {
    pub(crate) fn camera(&self, shape: &CarShape, s: &Snapshot, fov: f64, sun: Vec3, head: HeadPose) -> Option<apex_render::Camera> {
        match *self {
            ShotView::Live => None,
            ShotView::Cockpit | ShotView::CockpitPosed(_) => Some(shape.cockpit_camera(s, fov, head)),
            ShotView::HandsPosed(_) => Some(shape.orbit_camera(s, fov, 0.5, 0.8, 0.75, shape.steering_wheel() - Vec3::new(0.0, 0.0, shape.cg_height()))),
            ShotView::Fixed(c) => Some(c),
            ShotView::Orbit { bearing, distance, height, target } | ShotView::Sparks { bearing, distance, height, target } => {
                Some(shape.orbit_camera(s, fov, bearing, distance, height, target))
            }
            ShotView::SunOrbit { bearing, distance, height, target } => {
                let fwd = s.orientation.rotate(Vec3::X);
                let from_sun = sun.y.patan2(sun.x) - fwd.y.patan2(fwd.x);
                Some(shape.orbit_camera(s, fov, from_sun + bearing, distance, height, target))
            }
            ShotView::Scenery(_) => None,
            ShotView::Mirror(zoom) => {
                let eye = shape.cockpit_camera(s, fov, head).position;
                let look = s.pose().transform_point(shape.mirror() - Vec3::new(0.0, 0.0, shape.cg_height())) - eye;
                let heading = look.y.patan2(look.x);
                let pitch = -look.z.patan2(look.x.phypot(look.y));
                let orientation = apex_core::math::Quat::from_axis_angle(Vec3::Z, heading) * apex_core::math::Quat::from_axis_angle(Vec3::Y, pitch);
                Some(apex_render::Camera { position: eye, orientation, vertical_fov: zoom })
            }
        }
    }

    pub(crate) fn posed(&self) -> Option<f64> {
        match *self {
            ShotView::CockpitPosed(a) | ShotView::HandsPosed(a) => Some(a),
            _ => None,
        }
    }

    pub(crate) fn visor(&self) -> bool {
        matches!(self, ShotView::Cockpit | ShotView::CockpitPosed(_) | ShotView::Mirror(_))
    }

    pub(crate) fn moves_with_the_car(&self) -> bool {
        !matches!(self, ShotView::Fixed(_) | ShotView::Scenery(_))
    }

    fn own_projection(&self) -> bool {
        !matches!(self, ShotView::Live | ShotView::Cockpit | ShotView::CockpitPosed(_))
    }
}

pub(crate) const SPARKS_SHOT: usize = 15;
pub(crate) const SPARKS_BEHIND: f64 = 1.5;

pub(crate) fn frame_screens(triple: Option<TripleScreen>, view: Option<ShotView>, aspect: f64) -> Option<[apex_render::ScreenRect; 3]> {
    triple.filter(|_| !view.is_some_and(|v| v.own_projection())).map(|t| t.screens(aspect))
}

impl DisplayArgs {
    pub(crate) fn apply(&self, mut d: DisplayConfig) -> DisplayConfig {
        d.triple_screen.enabled |= self.triple;
        d.hud &= !self.no_hud;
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
