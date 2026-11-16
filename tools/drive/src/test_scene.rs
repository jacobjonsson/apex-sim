//! `--test-scene`: the procedural mesh primitives on a display plinth by the
//! start line, for checking the mesh pipeline and materials in preview
//! screenshots. Not part of normal driving: nothing here exists unless the
//! flag is given.
//!
//! Every primitive is uploaded once and drawn as instances: four tires from
//! one mesh (one spinning and steered), ten shift lights from one sphere,
//! and a row of brake discs at 400 to 1000 degC glowing as hot iron does
//! (APE-222, `apex_render::blackbody`).

use apex_core::math::{Quat, Transform, Vec3};
use apex_render::mesh::{LoftSection, TireShape, cuboid, lathe, loft, sphere, superellipse, tube};
use apex_render::{Camera, Material, Mesh, MeshId, MeshInstance, Renderer};
use apex_track::Track;
use std::f64::consts::FRAC_PI_2;

/// The primitives, in their own frames (z up, the wheel's axis along y).
pub struct Parts {
    pub plinth: Mesh,
    /// Roll-hoop-like frame of tubes.
    pub frame: Mesh,
    pub tire: Mesh,
    pub rim: Mesh,
    /// A turned trophy: a lathe with creases and smooth curves.
    pub trophy: Mesh,
    /// A nose-cone-like pod: a loft along a rising spine.
    pub pod: Mesh,
    pub light: Mesh,
    pub light_bar: Mesh,
    pub post: Mesh,
    pub cube: Mesh,
    /// A brake disc (the FF1600's size), along z: its turned grain goes
    /// round the instance's z.
    pub disc: Mesh,
}

/// Plinth top surface, length (along the track) and depth.
const PLINTH: Vec3 = Vec3::new(7.0, 2.4, 1.5);
/// The plinth's top sits this far above the ground under it [m].
const PLINTH_HEIGHT: f64 = 0.25;

/// Brake disc radius [m] and the discs' temperatures [degC], left to right
/// as the cameras see them.
const DISC_RADIUS: f64 = 0.115;
pub const DISC_TEMPERATURES_C: [f64; 6] = [400.0, 550.0, 650.0, 750.0, 850.0, 1000.0];
/// Oxidised iron (the FF1600's discs).
const DISC_EMISSIVITY: f64 = 0.55;

/// Formula Ford-sized wheel: 13 in rim, 0.27 m radius tire.
pub const TIRE: TireShape = TireShape { outer_radius: 0.27, rim_radius: 0.165, width: 0.165 };

pub fn parts() -> Parts {
    let mut frame = Mesh::new();
    let r = 0.018;
    let hoop = [
        Vec3::new(0.0, -0.32, 0.0),
        Vec3::new(0.0, -0.27, 0.62),
        Vec3::new(0.0, 0.27, 0.62),
        Vec3::new(0.0, 0.32, 0.0),
    ];
    for w in hoop.windows(2) {
        frame.append(&tube(w[0], w[1], r, 16));
    }
    // Joints: a ball at each bend hides the tube ends' overlap.
    for &p in &hoop[1..3] {
        frame.append(&sphere(r, 16).transformed(Quat::IDENTITY, p));
    }
    frame.append(&tube(Vec3::new(0.0, 0.0, 0.62), Vec3::new(-0.45, 0.0, 0.0), r, 16));

    // Rim: a dish from the hub out to the bead seat, slightly inside the
    // tire's bead so the two do not z-fight.
    let (rb, hw) = (TIRE.rim_radius - 0.002, 0.5 * 0.84 * TIRE.width - 0.002);
    // Open profile from the axis round to the axis: a solid hub.
    let rim_profile = [
        [0.0, -0.035],
        [0.05, -0.035],
        [0.11, -0.03],
        [rb - 0.01, -hw],
        [rb, -hw],
        [rb, hw],
        [rb - 0.01, hw],
        [0.11, 0.0],
        [0.05, 0.03],
        [0.03, 0.05],
        [0.0, 0.05],
    ];
    let rim = lathe(&rim_profile, 48, false).transformed(Quat::from_axis_angle(Vec3::X, -FRAC_PI_2), Vec3::ZERO);

    let trophy = lathe(
        &[
            [0.0, 0.0],
            [0.16, 0.0],
            [0.16, 0.05],
            [0.07, 0.09],
            [0.035, 0.16],
            [0.03, 0.28],
            [0.06, 0.34],
            [0.13, 0.42],
            [0.17, 0.52],
            [0.18, 0.62],
            [0.0, 0.62],
        ],
        48,
        false,
    );

    // A nose: superellipse sections shrinking and rising towards the tip.
    let sections: Vec<LoftSection> = (0..10)
        .map(|i| {
            let t = f64::from(i) / 9.0;
            let s = 1.0 - 0.75 * t * t;
            LoftSection {
                center: Vec3::new(1.3 * t, 0.0, 0.18 + 0.08 * t),
                outline: superellipse(0.24 * s, 0.17 * s, 2.6, 32),
            }
        })
        .collect();
    let pod = loft(&sections, true);

    Parts {
        plinth: cuboid(PLINTH),
        frame,
        tire: TIRE.mesh(64),
        rim,
        trophy,
        pod,
        light: sphere(0.035, 20),
        light_bar: tube(Vec3::new(-0.45, 0.0, 0.0), Vec3::new(0.45, 0.0, 0.0), 0.012, 12),
        post: tube(Vec3::ZERO, Vec3::new(0.0, 0.0, 0.45), 0.012, 12),
        cube: cuboid(Vec3::new(0.5, 0.5, 0.5)),
        disc: tube(Vec3::ZERO, Vec3::new(0.0, 0.0, 0.014), DISC_RADIUS, 48),
    }
}

/// Where the plinth's top centre is, facing along the track: on the left
/// of the start line, clear of the track edge. x along the track, y away
/// from it, z up.
pub fn anchor(track: Option<&Track>) -> Transform {
    match track {
        Some(t) => {
            let st = t.stations()[0];
            let p = st.centre + st.left * (st.half_width + 7.0);
            let ground = t.terrain().height(p.x, p.y).max(st.centre.z);
            let yaw = st.tangent.y.atan2(st.tangent.x);
            Transform::new(Vec3::new(p.x, p.y, ground + PLINTH_HEIGHT), Quat::from_axis_angle(Vec3::Z, yaw))
        }
        // Proving ground: beside the start line, outside the cones.
        None => Transform::new(Vec3::new(0.0, 15.0, PLINTH_HEIGHT), Quat::IDENTITY),
    }
}

/// Cameras for the screenshots: the whole plinth, the wheels close up, and
/// the row of hot brake discs.
pub fn cameras(anchor: &Transform, vertical_fov: f64) -> [Camera; 3] {
    let look = |eye: Vec3, pitch: f64| Camera {
        position: anchor.transform_point(eye),
        // Camera x looks along the anchor's +y (towards the plinth).
        orientation: anchor.rotation * Quat::from_axis_angle(Vec3::Z, FRAC_PI_2) * Quat::from_axis_angle(Vec3::Y, pitch),
        vertical_fov,
    };
    [look(Vec3::new(0.0, -5.6, 1.6), 0.2), look(Vec3::new(-0.2, -2.1, 0.75), 0.2), look(Vec3::new(1.7, -3.2, 0.6), 0.2)]
}

/// The uploaded primitives and where they stand.
pub struct TestScene {
    anchor: Transform,
    ids: Ids,
}

struct Ids {
    plinth: MeshId,
    frame: MeshId,
    tire: MeshId,
    rim: MeshId,
    trophy: MeshId,
    pod: MeshId,
    light: MeshId,
    light_bar: MeshId,
    post: MeshId,
    cube: MeshId,
    disc: MeshId,
}

const CONCRETE: Material = Material::matte([0.32, 0.31, 0.29]);
const RUBBER: Material = Material::glossy([0.03, 0.03, 0.032], 0.75);
const ALLOY: Material = Material::metal([0.62, 0.63, 0.66], 0.3);
const CHROME: Material = Material::metal([0.9, 0.9, 0.92], 0.12);
const GOLD: Material = Material::metal([0.95, 0.68, 0.25], 0.25);
const RED_PAINT: Material = Material::glossy([0.55, 0.02, 0.02], 0.25);
const BLUE_PAINT: Material = Material::glossy([0.02, 0.07, 0.4], 0.2);
const LIGHT_OFF: Material = Material::glossy([0.03, 0.03, 0.03], 0.3);
/// Cast iron, turned (the car's disc material).
const DISC: Material = Material::turned([0.30, 0.30, 0.31], 0.5);

impl TestScene {
    pub fn new(renderer: &mut Renderer, anchor: Transform) -> Result<Self, Box<dyn std::error::Error + Send + Sync>> {
        let p = parts();
        let mut add = |m: &Mesh| renderer.add_mesh(m);
        let ids = Ids {
            plinth: add(&p.plinth)?,
            frame: add(&p.frame)?,
            tire: add(&p.tire)?,
            rim: add(&p.rim)?,
            trophy: add(&p.trophy)?,
            pod: add(&p.pod)?,
            light: add(&p.light)?,
            light_bar: add(&p.light_bar)?,
            post: add(&p.post)?,
            cube: add(&p.cube)?,
            disc: add(&p.disc)?,
        };
        Ok(Self { anchor, ids })
    }

    /// Instances at `time` seconds (one wheel spins and steers).
    pub fn instances(&self, time: f64) -> Vec<MeshInstance> {
        let ids = &self.ids;
        let a = &self.anchor;
        let mut out = Vec::new();
        let mut put = |mesh, p: Vec3, q: Quat, material| {
            out.push(MeshInstance::new(mesh, a.transform_point(p), a.rotation * q, material));
        };
        put(ids.plinth, Vec3::new(0.0, 0.0, -0.5 * PLINTH.z), Quat::IDENTITY, CONCRETE);
        put(ids.cube, Vec3::new(-3.0, -0.3, 0.25), Quat::from_axis_angle(Vec3::Z, 0.5), RED_PAINT);
        put(ids.frame, Vec3::new(-2.0, 0.2, 0.0), Quat::from_axis_angle(Vec3::Z, 1.25), CHROME);
        // Wheels: one standing, one spinning and steered, two stacked flat.
        let r = TIRE.outer_radius;
        let spin = Quat::from_axis_angle(Vec3::Y, 2.0 * time);
        let steer = Quat::from_axis_angle(Vec3::Z, 0.35 * (0.8 * time).sin());
        let flat = Quat::from_axis_angle(Vec3::X, FRAC_PI_2);
        let wheels = [
            (Vec3::new(-1.15, -0.4, r), Quat::IDENTITY),
            (Vec3::new(-0.35, -0.4, r), steer * spin),
            (Vec3::new(-0.75, 0.55, 0.5 * TIRE.width), flat),
            (Vec3::new(-0.75, 0.55, 1.5 * TIRE.width), flat * Quat::from_axis_angle(Vec3::Y, 0.4)),
        ];
        for (p, q) in wheels {
            put(ids.tire, p, q, RUBBER);
            put(ids.rim, p, q, ALLOY);
        }
        // Shift lights on a bar: ten instances of one sphere, the first
        // seven lit as at high revs, left to right as the camera sees them.
        let bar = Vec3::new(0.55, 0.6, 0.45);
        put(ids.light_bar, bar, Quat::IDENTITY, CHROME);
        for x in [-0.42, 0.42] {
            put(ids.post, Vec3::new(bar.x + x, bar.y, 0.0), Quat::IDENTITY, CHROME);
        }
        for i in 0..10 {
            let colour = match i {
                0..=3 => Material::emissive([0.05, 0.9, 0.1]),
                4..=6 => Material::emissive([1.0, 0.6, 0.0]),
                _ => LIGHT_OFF,
            };
            put(ids.light, bar + Vec3::new(0.09 * f64::from(i) - 0.405, -0.04, 0.0), Quat::IDENTITY, colour);
        }
        put(ids.trophy, Vec3::new(1.5, -0.2, 0.0), Quat::IDENTITY, GOLD);
        put(ids.pod, Vec3::new(2.0, -0.1, 0.0), Quat::from_axis_angle(Vec3::Z, -0.3), BLUE_PAINT);
        // Brake discs standing along the front edge, faces to the cameras,
        // each as hot as `DISC_TEMPERATURES_C` says.
        let upright = Quat::from_axis_angle(Vec3::X, -FRAC_PI_2);
        for (k, c) in DISC_TEMPERATURES_C.into_iter().enumerate() {
            let glow = apex_render::blackbody::glow(c + 273.15, DISC_EMISSIVITY);
            put(ids.disc, Vec3::new(0.45 + 0.5 * k as f64, -0.95, DISC_RADIUS + 0.01), upright, Material { emissive: glow, ..DISC });
        }
        out
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn every_part_is_closed_with_outward_normals() {
        let p = parts();
        for (name, m) in [
            ("plinth", &p.plinth),
            ("frame", &p.frame),
            ("tire", &p.tire),
            ("rim", &p.rim),
            ("trophy", &p.trophy),
            ("pod", &p.pod),
            ("light", &p.light),
            ("light bar", &p.light_bar),
            ("post", &p.post),
            ("cube", &p.cube),
            ("disc", &p.disc),
        ] {
            assert!(m.signed_volume() > 0.0, "{name} inside out");
            assert!(m.min_normal_agreement() > 0.0, "{name}: a normal points inwards");
            assert!(m.max_normal_length_error() < 1e-5, "{name}");
            assert_eq!(m.degenerate_triangles(), 0, "{name}");
            // The frame's tubes meet but are separate closed parts.
            assert_eq!(m.open_edges(), 0, "{name} not closed");
        }
        // The rim sits inside the tire's bead, so the two never overlap.
        let rim_r = p.rim.vertices.iter().map(|v| f64::from(v.position[0]).hypot(f64::from(v.position[2]))).fold(0.0, f64::max);
        assert!(rim_r < TIRE.rim_radius);
    }

    #[test]
    fn anchor_is_off_the_track_and_cameras_look_at_it() {
        let a = anchor(None);
        // The last camera looks at the row of discs, the others the plinth.
        let discs = a.transform_point(Vec3::new(0.45 + 0.25 * (DISC_TEMPERATURES_C.len() - 1) as f64, -0.95, DISC_RADIUS));
        for (k, cam) in cameras(&a, 0.9).into_iter().enumerate() {
            let target = if k == 2 { discs } else { a.translation };
            let to_plinth = (target - cam.position).try_normalize().unwrap();
            let view = cam.orientation.rotate(Vec3::X);
            assert!(view.dot(to_plinth) > 0.9, "camera {k} looks at its target");
            assert!(cam.position.z > a.translation.z, "from above its top");
        }
        // On the proving ground: outside the straight's cones (y = +-7).
        assert!(a.translation.y - 0.5 * PLINTH.y > 7.0);
    }
}
