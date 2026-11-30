use apex_core::fmath::PortableMath;
use apex_core::math::{Quat, Transform, Vec3};
use apex_render::{BoxInstance, Camera, Detail, Material, MeshVertex, StaticMesh};
use apex_track::Track;
use crate::head::HeadPose;
use crate::hud::HudData;
use crate::wear::Wear;
use apex_vehicle::{Car, CarDefinition, CarOutput, Controls};
use std::collections::HashMap;
use std::f64::consts::TAU;

const GROUND_TILE: f64 = 128.0;

#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct WheelState {
    pub travel: f64,
    pub camber: f64,
    pub steer: f64,
    pub spin: f64,
    pub omega: f64,
    pub contact: Vec3,
    pub velocity: Vec3,
    pub skid: f64,
    pub disc_glow: [f32; 3],
}

#[derive(Debug, Clone, Copy, Default)]
pub struct Snapshot {
    pub position: Vec3,
    pub orientation: Quat,
    pub velocity: Vec3,
    pub acceleration: Vec3,
    pub wheels: [WheelState; 4],
    pub time: f64,
    pub steering_wheel_angle: f64,
    pub rpm: f64,
    pub gear: i32,
    pub rev_limit: f64,
    pub hud: HudData,
    pub input_stamp: u64,
    pub number: u32,
    pub plank: PlankScrape,
    pub wear: Wear,
}

#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct PlankScrape {
    pub lost: f64,
    pub point: Vec3,
    pub slide: Vec3,
}

pub const ACCELERATION_SMOOTHING: f64 = 0.01;

impl Snapshot {
    pub fn of(car: &Car, out: &CarOutput, controls: &Controls, time: f64, prev: &Snapshot) -> Self {
        let p = &car.definition().params;
        let dt = time - prev.time;
        let dt = if (0.0..=0.1).contains(&dt) { dt } else { 0.0 };
        let spin = car.state.orientation.rotate(car.state.angular_velocity);
        let acceleration = if dt > 0.0 && prev.acceleration != Vec3::ZERO {
            prev.acceleration + (out.acceleration - prev.acceleration) * (1.0 - (-dt / ACCELERATION_SMOOTHING).pexp())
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
                skid: c.wheel.slip_power / v.x.phypot(v.y).max(1.0),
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
            wear: prev.wear,
        }
    }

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

pub fn proving_ground() -> Vec<BoxInstance> {
    let mut b = Vec::new();
    for i in 0..=80 {
        let x = -50.0 + 25.0 * f64::from(i);
        b.push(cone(x, 7.0));
        b.push(cone(x, -7.0));
    }
    b.push(BoxInstance {
        center: Vec3::new(0.0, 0.0, 0.005),
        orientation: Quat::IDENTITY,
        size: Vec3::new(0.5, 14.0, 0.01),
        color: WHITE,
    });
    let (cx, cy, r) = (150.0, 60.0, 40.0);
    for i in 0..48 {
        let a = TAU * f64::from(i) / 48.0;
        b.push(cone(cx + r * a.pcos(), cy + r * a.psin()));
    }
    for i in 0..15 {
        b.push(cone(40.0 + 18.0 * f64::from(i), -40.0));
    }
    b.extend(towers(Vec3::new(600.0, 0.0, 0.0), 1200.0));
    b
}

pub fn towers(centre: Vec3, radius: f64) -> Vec<BoxInstance> {
    (0..24)
        .map(|i| {
            let a = TAU * f64::from(i) / 24.0;
            let h = 30.0 + 50.0 * (0.5 + 0.5 * (3.0 * a).psin());
            BoxInstance {
                center: centre + Vec3::new(radius * a.pcos(), radius * a.psin(), 0.5 * h),
                orientation: Quat::from_axis_angle(Vec3::Z, a),
                size: Vec3::new(25.0, 25.0, h),
                color: TOWER,
            }
        })
        .collect()
}

pub fn surface_material(surface: apex_track::Material) -> Material {
    use apex_track::Material as Surface;
    match surface {
        Surface::Asphalt => Material::glossy([1.0; 3], 0.8).with_detail(Detail::Asphalt),
        Surface::Line => Material::glossy([1.0; 3], 0.55).with_detail(Detail::Line),
        Surface::Kerb => Material::glossy([1.0; 3], 0.55).with_detail(Detail::Kerb),
        Surface::Grass => Material::glossy([1.0; 3], 0.95).with_detail(Detail::Terrain),
        Surface::Gravel => Material::glossy([1.0; 3], 0.85).with_detail(Detail::Gravel),
        Surface::RunoffAsphalt => Material::glossy([1.0; 3], 0.8).with_detail(Detail::Asphalt),
    }
}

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
    let tile_of = |tri: &[u32; 3]| {
        let c = tri.iter().fold(Vec3::ZERO, |a, &k| a + vertices[k as usize].position) * (1.0 / 3.0);
        ((c.x / GROUND_TILE).floor() as i64, (c.y / GROUND_TILE).floor() as i64)
    };
    let mut meshes = Vec::new();
    for &surface in &apex_track::Material::ALL {
        let tiled = surface == apex_track::Material::Grass;
        let mut by_tile: HashMap<(i64, i64), Vec<[u32; 3]>> = HashMap::new();
        for tri in indices.as_chunks::<3>().0.iter().filter(|t| vertices[t[0] as usize].material == surface) {
            by_tile.entry(if tiled { tile_of(tri) } else { (0, 0) }).or_default().push(*tri);
        }
        let mut tiles: Vec<_> = by_tile.into_iter().collect();
        tiles.sort_unstable_by_key(|(k, _)| *k);
        for (_, list) in tiles {
            let mut remap = HashMap::new();
            let mut mesh = StaticMesh { origin, material: surface_material(surface), cast_shadows: !tiled, ..StaticMesh::default() };
            for &i in list.iter().flatten() {
                let slot = *remap.entry(i).or_insert_with(|| {
                    mesh.vertices.push(vertex(&vertices[i as usize]));
                    mesh.vertices.len() as u32 - 1
                });
                mesh.indices.push(slot);
            }
            meshes.push(mesh);
        }
    }
    meshes
}

#[derive(Debug, Clone, Copy)]
pub struct CarShape {
    cg_height: f64,
    eye: Vec3,
    mirror: Vec3,
    steering_wheel: Vec3,
}

impl CarShape {
    pub fn new(def: &CarDefinition, eye: Vec3, mirror: Vec3, steering_wheel: Vec3) -> Self {
        Self { cg_height: def.params.mass.cg_height, eye, mirror, steering_wheel }
    }

    pub fn steering_wheel(&self) -> Vec3 {
        self.steering_wheel
    }

    pub fn mirror(&self) -> Vec3 {
        self.mirror
    }

    pub fn cg_height(&self) -> f64 {
        self.cg_height
    }

    pub fn cockpit_camera(&self, s: &Snapshot, vertical_fov: f64, head: HeadPose) -> Camera {
        Camera {
            position: s.pose().transform_point(self.eye + head.offset - Vec3::new(0.0, 0.0, self.cg_height)),
            orientation: s.orientation * head.tilt,
            vertical_fov,
        }
    }

    pub fn chase_camera(&self, s: &Snapshot, vertical_fov: f64) -> Camera {
        let fwd = s.orientation.rotate(Vec3::X);
        let yaw = fwd.y.patan2(fwd.x);
        let heading = Vec3::new(yaw.pcos(), yaw.psin(), 0.0);
        Camera {
            position: s.position - heading * 6.5 + Vec3::Z * 2.3,
            orientation: Quat::from_axis_angle(Vec3::Z, yaw) * Quat::from_axis_angle(Vec3::Y, 0.18),
            vertical_fov,
        }
    }

    pub fn orbit_camera(&self, s: &Snapshot, vertical_fov: f64, bearing: f64, distance: f64, height: f64, target: Vec3) -> Camera {
        let fwd = s.orientation.rotate(Vec3::X);
        let yaw = fwd.y.patan2(fwd.x) + bearing;
        let position = s.position + Vec3::new(yaw.pcos(), yaw.psin(), 0.0) * distance + Vec3::Z * height;
        let look = s.pose().transform_point(target) - position;
        let heading = look.y.patan2(look.x);
        let pitch = -look.z.patan2(look.x.phypot(look.y));
        Camera {
            position,
            orientation: Quat::from_axis_angle(Vec3::Z, heading) * Quat::from_axis_angle(Vec3::Y, pitch),
            vertical_fov,
        }
    }
}

pub fn shift_light_rpm(rev_limit: f64, i: u32) -> f64 {
    rev_limit - 2200.0 + 2000.0 * f64::from(i) / 9.0
}
