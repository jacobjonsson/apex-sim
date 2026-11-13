//! Scenery (proving ground, track mesh, horizon towers), the cameras and
//! the dash, for the renderer. The car itself is `car_model.rs`.

use apex_core::math::{Quat, Transform, Vec3};
use apex_render::{BoxInstance, Camera, Material, MeshVertex, StaticMesh};
use apex_track::Track;
use crate::hud::HudData;
use apex_vehicle::{Car, CarDefinition, CarOutput};
use std::f64::consts::TAU;

/// One wheel as the renderer draws it (read from physics, never fed back).
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct WheelState {
    /// Suspension travel from design ride height [m], positive in bump.
    pub travel: f64,
    /// ISO inclination relative to the body [rad]: static camber plus the
    /// kinematic change with travel (positive = top of the wheel to +y).
    pub camber: f64,
    /// Road-wheel steer angle [rad], ISO (positive = left); bump steer at
    /// the rear.
    pub steer: f64,
    /// Rotation about the axle [rad], positive rolling forward, in [0, 2 pi).
    pub spin: f64,
    /// Spin rate [rad/s].
    pub omega: f64,
}

/// What the render thread needs from physics each frame.
#[derive(Debug, Clone, Copy, Default)]
pub struct Snapshot {
    pub position: Vec3,
    pub orientation: Quat,
    /// FL, FR, RL, RR.
    pub wheels: [WheelState; 4],
    /// Simulated time of this state [s] (the spin angles integrate over it).
    pub time: f64,
    pub rpm: f64,
    /// 0 = neutral / shifting.
    pub gear: i32,
    pub rev_limit: f64,
    /// Filled in by the physics loop (inputs, FFB and laps live there).
    pub hud: HudData,
    /// Latency stamp of the oldest input behind this state
    /// (`apex_core::latency`), for input-to-photon measurement.
    pub input_stamp: u64,
}

impl Snapshot {
    /// The car's state at simulated time `time`; the wheels' spin angles
    /// carry on from `prev` (the last snapshot), advanced by the mean spin
    /// rate over the time between them. Rendering only: nothing here goes
    /// back into physics.
    pub fn of(car: &Car, out: &CarOutput, time: f64, prev: &Snapshot) -> Self {
        let p = &car.definition().params;
        // A reset or a replay seek can step time backwards or far ahead:
        // the angle is only for show, so hold it then.
        let dt = time - prev.time;
        let dt = if (0.0..=0.1).contains(&dt) { dt } else { 0.0 };
        let wheels = std::array::from_fn(|i| {
            let c = &out.corners[i];
            let (axle, side) = (if i < 2 { &p.front } else { &p.rear }, if i.is_multiple_of(2) { 1.0 } else { -1.0 });
            let omega = car.wheel(i).omega();
            let prev = &prev.wheels[i];
            WheelState {
                travel: c.travel,
                camber: side * axle.static_camber_deg.to_radians() + car.corner_kinematics(i).pose(c.travel).camber,
                steer: c.steer_angle,
                spin: (prev.spin + 0.5 * (prev.omega + omega) * dt).rem_euclid(TAU),
                omega,
            }
        });
        Self {
            position: car.position,
            orientation: car.orientation,
            wheels,
            time,
            rpm: out.drivetrain.rpm,
            gear: out.drivetrain.gear,
            rev_limit: car.drivetrain().params().engine.rev_limit_rpm,
            hud: HudData::default(),
            input_stamp: apex_core::latency::NO_STAMP,
        }
    }

    /// Body frame (origin at the CG) in the world.
    pub fn pose(&self) -> Transform {
        Transform::new(self.position, self.orientation)
    }
}

const CONE: [f32; 3] = [0.9, 0.25, 0.02];
const WHITE: [f32; 3] = [0.8, 0.8, 0.8];
const TOWER: [f32; 3] = [0.25, 0.25, 0.28];

fn cone(x: f64, y: f64) -> BoxInstance {
    BoxInstance {
        center: Vec3::new(x, y, 0.25),
        orientation: Quat::IDENTITY,
        size: Vec3::new(0.3, 0.3, 0.5),
        color: CONE,
    }
}

/// The flat proving ground: a cone-lined straight, a skidpad circle, a
/// slalom and a start line.
pub fn proving_ground() -> Vec<BoxInstance> {
    let mut b = Vec::new();
    // 2 km straight, 14 m wide, cones every 25 m.
    for i in 0..=80 {
        let x = -50.0 + 25.0 * f64::from(i);
        b.push(cone(x, 7.0));
        b.push(cone(x, -7.0));
    }
    // Start line.
    b.push(BoxInstance {
        center: Vec3::new(0.0, 0.0, 0.005),
        orientation: Quat::IDENTITY,
        size: Vec3::new(0.5, 14.0, 0.01),
        color: WHITE,
    });
    // Skidpad: 40 m radius circle to the left of the straight.
    let (cx, cy, r) = (150.0, 60.0, 40.0);
    for i in 0..48 {
        let a = TAU * f64::from(i) / 48.0;
        b.push(cone(cx + r * a.cos(), cy + r * a.sin()));
    }
    // Slalom to the right: cones every 18 m.
    for i in 0..15 {
        b.push(cone(40.0 + 18.0 * f64::from(i), -40.0));
    }
    b.extend(towers(Vec3::new(600.0, 0.0, 0.0), 1200.0));
    b
}

/// Towers on a ring: something to judge yaw against at speed.
pub fn towers(centre: Vec3, radius: f64) -> Vec<BoxInstance> {
    (0..24)
        .map(|i| {
            let a = TAU * f64::from(i) / 24.0;
            let h = 30.0 + 50.0 * (0.5 + 0.5 * (3.0 * a).sin());
            BoxInstance {
                center: centre + Vec3::new(radius * a.cos(), radius * a.sin(), 0.5 * h),
                orientation: Quat::from_axis_angle(Vec3::Z, a),
                size: Vec3::new(25.0, 25.0, h),
                color: TOWER,
            }
        })
        .collect()
}

/// Scenery around a track: towers on a ring well outside it.
pub fn track_scenery(track: &Track) -> Vec<BoxInstance> {
    let st = track.stations();
    let (lo, hi) = st.iter().fold(((f64::MAX, f64::MAX), (f64::MIN, f64::MIN)), |(lo, hi), s| {
        ((lo.0.min(s.centre.x), lo.1.min(s.centre.y)), (hi.0.max(s.centre.x), hi.1.max(s.centre.y)))
    });
    let centre = Vec3::new(0.5 * (lo.0 + hi.0), 0.5 * (lo.1 + hi.1), 0.0);
    let radius = 0.5 * ((hi.0 - lo.0).hypot(hi.1 - lo.1)) + 600.0;
    towers(centre, radius)
}

/// The track surface as a static mesh.
pub fn track_mesh(track: &Track) -> StaticMesh {
    let (vertices, indices) = track.render_mesh();
    let origin = track.stations()[0].centre;
    let f = |v: Vec3| [v.x as f32, v.y as f32, v.z as f32];
    StaticMesh {
        origin,
        vertices: vertices
            .iter()
            .map(|v| MeshVertex { position: f(v.position - origin), normal: f(v.normal), color: v.color })
            .collect(),
        indices,
        material: Material::default(),
    }
}

/// Body-frame geometry of the car the cameras and dash need.
#[derive(Debug, Clone, Copy)]
pub struct CarShape {
    cg_height: f64,
}

impl CarShape {
    pub fn new(def: &CarDefinition) -> Self {
        Self { cg_height: def.params.mass.cg_height }
    }

    /// Driver's eye: just behind the CG, ~0.85 m above the ground.
    pub fn cockpit_camera(&self, s: &Snapshot, vertical_fov: f64) -> Camera {
        Camera {
            position: s.pose().transform_point(Vec3::new(-0.35, 0.0, 0.85 - self.cg_height)),
            orientation: s.orientation,
            vertical_fov,
        }
    }

    /// Behind and above, following heading only (no roll/pitch), so you can
    /// see what the car is doing.
    pub fn chase_camera(&self, s: &Snapshot, vertical_fov: f64) -> Camera {
        let fwd = s.orientation.rotate(Vec3::X);
        let yaw = fwd.y.atan2(fwd.x);
        let heading = Vec3::new(yaw.cos(), yaw.sin(), 0.0);
        Camera {
            position: s.position - heading * 6.5 + Vec3::Z * 2.3,
            orientation: Quat::from_axis_angle(Vec3::Z, yaw) * Quat::from_axis_angle(Vec3::Y, 0.18),
            vertical_fov,
        }
    }

    /// A camera on a circle around the car, following its heading (not
    /// its roll or pitch, so those show): `bearing` from straight ahead of
    /// the car (0 = in front looking back, positive = towards its left),
    /// `distance` from the CG, eye `height` above the CG, looking at
    /// `target` (body frame).
    pub fn orbit_camera(&self, s: &Snapshot, vertical_fov: f64, bearing: f64, distance: f64, height: f64, target: Vec3) -> Camera {
        let fwd = s.orientation.rotate(Vec3::X);
        let yaw = fwd.y.atan2(fwd.x) + bearing;
        let position = s.position + Vec3::new(yaw.cos(), yaw.sin(), 0.0) * distance + Vec3::Z * height;
        let look = s.pose().transform_point(target) - position;
        let heading = look.y.atan2(look.x);
        let pitch = -look.z.atan2(look.x.hypot(look.y));
        Camera {
            position,
            orientation: Quat::from_axis_angle(Vec3::Z, heading) * Quat::from_axis_angle(Vec3::Y, pitch),
            vertical_fov,
        }
    }
}

/// Engine speed at which dash shift light `i` (0..10, left to right) comes
/// on: lights 0-3 green, 4-6 yellow, 7-9 red. The HUD's rpm bar uses the
/// same bands.
pub fn shift_light_rpm(rev_limit: f64, i: u32) -> f64 {
    rev_limit - 2200.0 + 2000.0 * f64::from(i) / 9.0
}

/// Seven-segment patterns (a b c d e f g) for 0-9; index 10 is "-".
const SEGMENTS: [[bool; 7]; 12] = [
    [true, true, true, true, true, true, false],
    [false, true, true, false, false, false, false],
    [true, true, false, true, true, false, true],
    [true, true, true, true, false, false, true],
    [false, true, true, false, false, true, true],
    [true, false, true, true, false, true, true],
    [true, false, true, true, true, true, true],
    [true, true, true, false, false, false, false],
    [true, true, true, true, true, true, true],
    [true, true, true, true, false, true, true],
    [false, false, false, false, false, false, true],
    [false, false, false, false, true, false, true], // r (reverse)
];

const LIGHT_OFF: [f32; 3] = [0.03, 0.03, 0.03];
const PANEL: [f32; 3] = [0.01, 0.01, 0.012];

impl CarShape {
    /// A small dash in front of the driver: ten rev lights (green, yellow,
    /// red, all lit at the limiter) over a seven-segment gear digit.
    pub fn dash(&self, s: &Snapshot) -> Vec<BoxInstance> {
        let (q, pose) = (s.orientation, s.pose());
        // Dash plane ~0.7 m ahead of the eye, facing the driver; y is left.
        // Above the cockpit bodywork (top at 0.55 m) and below the sightline.
        let (x, z_lights, z_digit) = (0.40, 0.705, 0.645);
        let at = |y: f64, z: f64| pose.transform_point(Vec3::new(x, y, z - self.cg_height));
        let b = |y: f64, z: f64, size: Vec3, color| BoxInstance { center: at(y, z), orientation: q, size, color };

        let mut out = vec![b(0.0, 0.67, Vec3::new(0.004, 0.25, 0.115), PANEL)];
        for i in 0..10 {
            let lit = s.rpm >= shift_light_rpm(s.rev_limit, i) || s.rpm >= s.rev_limit - 50.0;
            let color = match (lit, i) {
                (false, _) => LIGHT_OFF,
                (true, 0..=3) => [0.05, 0.9, 0.1],
                (true, 4..=6) => [1.0, 0.75, 0.0],
                (true, _) => [1.0, 0.05, 0.02],
            };
            // Left to right as the driver sees it: +y is left.
            let y = 0.099 - 0.022 * f64::from(i);
            out.push(b(y, z_lights, Vec3::new(0.006, 0.016, 0.016), color));
        }

        let pattern = SEGMENTS[match s.gear {
            0 => 10,
            g if g < 0 => 11,
            g => g.min(9) as usize,
        }];
        let (w, h, t) = (0.026, 0.024, 0.006); // half-height h per stroke
        let horizontal = Vec3::new(0.006, w, t);
        let vertical = Vec3::new(0.006, t, h);
        // (y, z, size) for segments a..g; driver's right is -y.
        let segs = [
            (0.0, h, horizontal),
            (-w / 2.0, h / 2.0, vertical),
            (-w / 2.0, -h / 2.0, vertical),
            (0.0, -h, horizontal),
            (w / 2.0, -h / 2.0, vertical),
            (w / 2.0, h / 2.0, vertical),
            (0.0, 0.0, horizontal),
        ];
        for (on, (y, dz, size)) in pattern.iter().zip(segs) {
            let color = if *on { [1.0, 0.95, 0.85] } else { LIGHT_OFF };
            out.push(b(y, z_digit + dz, size, color));
        }
        out
    }
}