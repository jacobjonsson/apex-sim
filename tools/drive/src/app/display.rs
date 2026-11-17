//! The display options from the command line (`DisplayArgs`) over the
//! config's, and the preview's screenshots (`Shot`, `ShotView`).

use apex_core::math::Vec3;
use crate::quality::Quality;
use crate::head::HeadPose;
use crate::scene::{CarShape, Snapshot};
use crate::sound;
use apex_render::TripleScreen;
use std::path::PathBuf;
use super::config::DisplayConfig;

/// Display options from the command line, applied over `[display]`.
#[derive(Debug, Clone, Default)]
pub(crate) struct DisplayArgs {
    /// Sound is set up with the window (render loop), so it rides here.
    pub(crate) sound: sound::SoundArgs,
    /// `--volume` was given: it beats `[audio] volume`.
    pub(crate) volume_set: bool,
    pub(crate) triple: bool,
    pub(crate) quality: Option<Quality>,
    pub(crate) msaa: Option<u32>,
    pub(crate) no_hud: bool,
    pub(crate) no_shadows: bool,
    pub(crate) no_ao: bool,
    pub(crate) no_auto_exposure: bool,
    pub(crate) head_movement: bool,
    /// Date and local time, or the sun's elevation and bearing [deg]
    /// by hand; cloud cover, visibility [km].
    pub(crate) date: Option<String>,
    pub(crate) time: Option<String>,
    pub(crate) sun: Option<(f64, f64)>,
    pub(crate) clouds: Option<f64>,
    pub(crate) visibility: Option<f64>,
    pub(crate) rain: Option<f64>,
    pub(crate) size: Option<(u32, u32)>,
    pub(crate) shots: Option<PathBuf>,
    /// Mesh primitives by the start line (`test_scene.rs`).
    pub(crate) test_scene: bool,
    /// menu-preview: long lists made from the library (`--test-library`).
    pub(crate) test_library: bool,
    /// Cars on the track, the robot's included (`field.rs`).
    pub(crate) field: Option<usize>,
    /// `drive replay`: follow this car number from the start (APE-27).
    pub(crate) follow: Option<u32>,
    /// The view to start in (`--camera`): cockpit, chase or tv.
    pub(crate) camera: Option<String>,
    /// The GPU's budget per frame [ms] instead of the default.
    pub(crate) gpu_budget: Option<f64>,
    /// preview/bench: the pixels each of the scene pass's draw groups
    /// shades counted (`--count-pixels`, APE-135).
    pub(crate) count_pixels: bool,
    /// bench: the skies to run each preset under (`--skies`), names
    /// from [`BENCH_SKIES`] or `all`; None: the default ones.
    pub(crate) skies: Option<String>,
    /// bench: each run a whole lap, timed in stretches (`--lap`,
    /// APE-144).
    pub(crate) lap: bool,
    /// Where the photo-scanned texture sets are (`textures.rs`);
    /// "none": procedural only.
    pub(crate) textures: Option<String>,
    /// preview: physics in lockstep with the frames, each frame a
    /// fixed step of simulated time (`--repeatable`, APE-148).
    pub(crate) repeatable: bool,
    /// preview: the frames to a video or PNGs (`--video`, `--frames`,
    /// APE-352).
    pub(crate) record: super::video::Record,
}

/// A preview screenshot: when, where to, and from which camera.
pub(crate) struct Shot {
    pub(crate) at: f64,
    pub(crate) path: PathBuf,
    pub(crate) view: ShotView,
    /// From `at` until `until` [s], wait for the front wheels to be
    /// steered at least this much [rad] (a corner: wheels turned, body
    /// rolled); at `until` it is taken anyway. 0: no wait. Negative:
    /// wait for the steering wheel turned right past it [rad].
    pub(crate) min_steer: f64,
    pub(crate) until: f64,
    /// Wait for the steering wheel turned left by at least `min_steer`
    /// [rad] instead (cockpit views).
    pub(crate) wheel_left: bool,
}

impl Shot {
    /// Whether the car is steered as this shot waits for.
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

/// Where a screenshot is taken from.
#[derive(Debug, Clone, Copy)]
pub(crate) enum ShotView {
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
    pub(crate) fn camera(&self, shape: &CarShape, s: &Snapshot, fov: f64, sun: Vec3, head: HeadPose) -> Option<apex_render::Camera> {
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
                let look = s.pose().transform_point(shape.mirror() - Vec3::new(0.0, 0.0, shape.cg_height())) - eye;
                let heading = look.y.atan2(look.x);
                let pitch = -look.z.atan2(look.x.hypot(look.y));
                let orientation = apex_core::math::Quat::from_axis_angle(Vec3::Z, heading) * apex_core::math::Quat::from_axis_angle(Vec3::Y, pitch);
                Some(apex_render::Camera { position: eye, orientation, vertical_fov: zoom })
            }
        }
    }

    /// The steering-wheel angle a posed view draws [rad].
    pub(crate) fn posed(&self) -> Option<f64> {
        match *self {
            ShotView::CockpitPosed(a) | ShotView::HandsPosed(a) => Some(a),
            _ => None,
        }
    }

    /// Whether this view looks through the driver's visor.
    pub(crate) fn visor(&self) -> bool {
        matches!(self, ShotView::Cockpit | ShotView::CockpitPosed(_) | ShotView::Mirror(_))
    }

    /// Whether the camera rides with the car (rain streaks past it at
    /// the car's speed).
    pub(crate) fn moves_with_the_car(&self) -> bool {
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
pub(crate) const SPARKS_SHOT: usize = 15;
pub(crate) const SPARKS_BEHIND: f64 = 1.5;

/// The screens a frame is split into (`aspect`: one screen's width over
/// its height). A shot with its own camera is drawn with that camera's
/// one symmetric projection over the whole window, as on a single
/// screen: the triple projection would replace its field of view (a
/// mirror shot came out as the arm and dash, APE-116). The live view
/// and the driver's-eye shots keep the triple screens.
pub(crate) fn frame_screens(triple: Option<TripleScreen>, view: Option<ShotView>, aspect: f64) -> Option<[apex_render::ScreenRect; 3]> {
    triple.filter(|_| !view.is_some_and(|v| v.own_projection())).map(|t| t.screens(aspect))
}

impl DisplayArgs {
    pub(crate) fn apply(&self, mut d: DisplayConfig) -> DisplayConfig {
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
