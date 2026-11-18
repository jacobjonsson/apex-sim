//! The proving ground, the track mesh and the cameras, for the renderer.
//! The car itself is `car_model.rs`, its cockpit (steering wheel and dash)
//! `cockpit.rs`; the scenery round a track `scenery.rs`.

use apex_core::math::{Quat, Transform, Vec3};
use apex_render::{BoxInstance, Camera, Detail, Material, MeshVertex, StaticMesh};
use apex_track::Track;
use crate::head::HeadPose;
use crate::hud::HudData;
use apex_vehicle::{Car, CarDefinition, CarOutput, Controls};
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
    /// Contact point on the ground, world frame [m].
    pub contact: Vec3,
    /// Velocity of the contact patch over the ground, world frame [m/s]
    /// (the wheel's centre's, near enough: spray and dust are thrown from
    /// it).
    pub velocity: Vec3,
    /// Friction power in the contact patch over the patch's speed over the
    /// ground [N = J/m]: the energy a sliding tire leaves on each metre of
    /// road, which its skid mark follows (a locked wheel marks as hard
    /// slowly as quickly).
    pub skid: f64,
    /// The brake disc's thermal glow (APE-222: its temperature through
    /// `apex_render::blackbody::glow`), the renderer's emissive units; 0
    /// below ~330 degC and for brakes without temperatures.
    pub disc_glow: [f32; 3],
}

/// What the render thread needs from physics each frame.
#[derive(Debug, Clone, Copy, Default)]
pub struct Snapshot {
    pub position: Vec3,
    pub orientation: Quat,
    /// The CG's velocity, world frame [m/s].
    pub velocity: Vec3,
    /// Specific force the driver feels, body frame [m/s^2] (1 g up at
    /// rest), smoothed over [`ACCELERATION_SMOOTHING`]: what moves the
    /// head (`head.rs`).
    pub acceleration: Vec3,
    /// FL, FR, RL, RR.
    pub wheels: [WheelState; 4],
    /// Simulated time of this state [s] (the spin angles integrate over it).
    pub time: f64,
    /// Steering-wheel angle [rad], ISO (positive = turned left): the
    /// driver's input, which the rim in the cockpit shows.
    pub steering_wheel_angle: f64,
    pub rpm: f64,
    /// 0 = neutral / shifting.
    pub gear: i32,
    pub rev_limit: f64,
    /// Filled in by the physics loop (inputs, FFB and laps live there).
    pub hud: HudData,
    /// Latency stamp of the oldest input behind this state
    /// (`apex_core::latency`), for input-to-photon measurement.
    pub input_stamp: u64,
    /// Race number (`livery.rs`: its colours and decals); 0: none.
    pub number: u32,
    /// The plank scraping the road (APE-236): what throws sparks.
    pub plank: PlankScrape,
}

/// A car's plank against the road, for the sparks (`effects.rs`).
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct PlankScrape {
    /// Material the skids have lost all told [m^3] (grows only).
    pub lost: f64,
    /// Where the skids last touched the ground (world [m]) and how fast
    /// they slid over it there (world [m/s]).
    pub point: Vec3,
    pub slide: Vec3,
}

/// Time constant of [`Snapshot::acceleration`]'s smoothing [s].
pub const ACCELERATION_SMOOTHING: f64 = 0.01;

impl Snapshot {
    /// The car's state at simulated time `time`, steered by `controls`;
    /// the wheels' spin angles
    /// carry on from `prev` (the last snapshot), advanced by the mean spin
    /// rate over the time between them. Rendering only: nothing here goes
    /// back into physics.
    pub fn of(car: &Car, out: &CarOutput, controls: &Controls, time: f64, prev: &Snapshot) -> Self {
        let p = &car.definition().params;
        // A reset or a replay seek can step time backwards or far ahead:
        // the angle is only for show, so hold it then.
        let dt = time - prev.time;
        let dt = if (0.0..=0.1).contains(&dt) { dt } else { 0.0 };
        let spin = car.state.orientation.rotate(car.state.angular_velocity);
        // The physics' specific force rings with the tires and springs from
        // step to step; a short low-pass keeps the motion and drops that.
        let acceleration = if dt > 0.0 && prev.acceleration != Vec3::ZERO {
            prev.acceleration + (out.acceleration - prev.acceleration) * (1.0 - (-dt / ACCELERATION_SMOOTHING).exp())
        } else {
            out.acceleration
        };
        let brakes = car.brake_temperatures();
        let wheels = std::array::from_fn(|i| {
            let c = &out.corners[i];
            let v = car.state.velocity + spin.cross(c.contact - car.state.position);
            let (axle, side) = (if i < 2 { &p.front } else { &p.rear }, if i.is_multiple_of(2) { 1.0 } else { -1.0 });
            let omega = car.wheel(i).omega();
            let prev = &prev.wheels[i];
            WheelState {
                travel: c.travel,
                camber: side * axle.static_camber_deg.to_radians() + car.corner_kinematics(i).pose(c.travel).camber,
                steer: c.steer_angle,
                spin: (prev.spin + 0.5 * (prev.omega + omega) * dt).rem_euclid(TAU),
                omega,
                contact: c.contact,
                velocity: v,
                skid: c.wheel.slip_power / v.x.hypot(v.y).max(1.0),
                disc_glow: match (brakes, if i < 2 { &p.brakes.front } else { &p.brakes.rear }) {
                    (Some(b), Some(a)) => apex_render::blackbody::glow(b[i].disc, a.disc.emissivity),
                    _ => [0.0; 3],
                },
            }
        });
        Self {
            position: car.state.position,
            orientation: car.state.orientation,
            velocity: car.state.velocity,
            acceleration,
            wheels,
            time,
            steering_wheel_angle: controls.steering_wheel_angle,
            rpm: out.drivetrain.rpm,
            gear: out.drivetrain.gear,
            rev_limit: car.model().drivetrain().engine.rev_limit_rpm,
            hud: HudData::default(),
            input_stamp: apex_core::latency::NO_STAMP,
            number: prev.number,
            plank: match out.aero.plank_skids {
                0 => PlankScrape { lost: car.plank_lost(), ..prev.plank },
                _ => PlankScrape { lost: car.plank_lost(), point: out.aero.plank_point, slide: out.aero.plank_slide },
            },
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

/// Towers on a ring round the proving ground: something to judge yaw
/// against at speed.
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

/// How each track surface reflects light; the colour comes from the
/// vertices, the detail from the procedural surface textures. Asphalt is
/// rough with a faint sheen at grazing angles, the painted kerbs and lines
/// smoother, grass rough. The verges are lit like the terrain they lead
/// into (the ground map's normals, sky and dryness), or the two would meet
/// in a visible seam.
pub fn surface_material(surface: apex_track::Material) -> Material {
    use apex_track::Material as Surface;
    match surface {
        Surface::Asphalt => Material::glossy([1.0; 3], 0.8).with_detail(Detail::Asphalt),
        Surface::Line => Material::glossy([1.0; 3], 0.55).with_detail(Detail::Line),
        Surface::Kerb => Material::glossy([1.0; 3], 0.55).with_detail(Detail::Kerb),
        Surface::Grass => Material::glossy([1.0; 3], 0.95).with_detail(Detail::Terrain),
        // Dusty stones: rough; their texture's own roughness varies it.
        Surface::Gravel => Material::glossy([1.0; 3], 0.85).with_detail(Detail::Gravel),
        // Asphalt without the rubber (its vertices sit off the track map).
        Surface::RunoffAsphalt => Material::glossy([1.0; 3], 0.8).with_detail(Detail::Asphalt),
    }
}

/// The track surface and terrain as static meshes, one per surface (each
/// with its [`surface_material`]; the terrain is grass). Every triangle's
/// vertices share a surface, so the split keeps the triangles whole. Track
/// vertices carry their track coordinates (offset, distance) as uv, for the
/// rubber. The grass casts no shadow: the ground's coarse caster stands
/// in for it in the cascades that need it (`horizon::ground_caster`).
pub fn track_meshes(track: &Track) -> Vec<StaticMesh> {
    let (vertices, indices) = track.render_mesh();
    let origin = track.stations()[0].centre;
    let f = |v: Vec3| [v.x as f32, v.y as f32, v.z as f32];
    let vertex = |v: &apex_track::RenderVertex| MeshVertex {
        position: f(v.position - origin),
        normal: f(v.normal),
        color: v.color,
        uv: [v.offset as f32, v.s as f32],
    };
    apex_track::Material::ALL
        .iter()
        .map(|&surface| {
            let mut remap = vec![u32::MAX; vertices.len()];
            let cast_shadows = surface != apex_track::Material::Grass;
            let mut mesh = StaticMesh { origin, material: surface_material(surface), cast_shadows, ..StaticMesh::default() };
            for tri in indices.as_chunks::<3>().0 {
                if vertices[tri[0] as usize].material != surface {
                    continue;
                }
                for &i in tri {
                    let i = i as usize;
                    if remap[i] == u32::MAX {
                        remap[i] = mesh.vertices.len() as u32;
                        mesh.vertices.push(vertex(&vertices[i]));
                    }
                    mesh.indices.push(remap[i]);
                }
            }
            mesh
        })
        .filter(|m| !m.indices.is_empty())
        .collect()
}

/// Body-frame geometry of the car the cameras and dash need.
#[derive(Debug, Clone, Copy)]
pub struct CarShape {
    cg_height: f64,
    /// The driver's eye and the left mirror's glass, ground frame.
    eye: Vec3,
    mirror: Vec3,
}

impl CarShape {
    /// The procedural car's eye and mirror (`cockpit::EYE`,
    /// `car_model::mirror_frame`); [`Self::with_view`] for a model's.
    pub fn new(def: &CarDefinition) -> Self {
        Self { cg_height: def.params.mass.cg_height, eye: crate::cockpit::EYE, mirror: crate::car_model::mirror_frame(1.0).0 }
    }

    /// With the eye and left mirror the car is drawn with
    /// (`CarMeshes::eye`, `CarMeshes::mirror_face`: a model's own).
    pub fn with_view(self, eye: Vec3, mirror: Vec3) -> Self {
        Self { eye, mirror, ..self }
    }

    /// The left mirror's glass, ground frame.
    pub fn mirror(&self) -> Vec3 {
        self.mirror
    }

    /// Height of the CG above the ground at design ride height [m].
    pub fn cg_height(&self) -> f64 {
        self.cg_height
    }

    /// Driver's eye (`cockpit::EYE`: just behind the CG, 0.85 m above the
    /// ground; a model's own), looking along the car; moved and tilted by
    /// `head` (the head's motion, `head.rs`; [`HeadPose::default`]: none).
    pub fn cockpit_camera(&self, s: &Snapshot, vertical_fov: f64, head: HeadPose) -> Camera {
        Camera {
            position: s.pose().transform_point(self.eye + head.offset - Vec3::new(0.0, 0.0, self.cg_height)),
            orientation: s.orientation * head.tilt,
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
