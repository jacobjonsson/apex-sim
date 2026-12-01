use crate::{Mesh, MeshId, MeshVertex};
use apex_core::math::{Quat, Transform, Vec3};

pub const INFLUENCES: usize = 4;
pub const MAX_JOINTS: usize = 256;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum SkinBlend {
    #[default]
    Linear,
    DualQuaternion,
}

#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct Influence {
    pub joints: [u16; INFLUENCES],
    pub weights: [f32; INFLUENCES],
}

impl Influence {
    pub fn one(joint: u16) -> Self {
        Self { joints: [joint, 0, 0, 0], weights: [1.0, 0.0, 0.0, 0.0] }
    }
}

#[derive(Debug, Clone)]
pub struct SkinnedMesh {
    pub mesh: Mesh,
    pub influences: Vec<Influence>,
    pub joint_count: usize,
    pub blend: SkinBlend,
    pub bounds: (Vec3, f64),
}

#[derive(Debug, Clone, Copy)]
pub struct SkinPose<'a> {
    pub meshes: &'a [MeshId],
    pub joints: &'a [Transform],
}

impl SkinnedMesh {
    pub fn check(&self) -> Result<(), String> {
        let n = self.mesh.vertices.len();
        if self.influences.len() != n {
            return Err(format!("skinned mesh: {} influences for {n} vertices", self.influences.len()));
        }
        if self.joint_count == 0 || self.joint_count > MAX_JOINTS {
            return Err(format!("skinned mesh: {} joints (1 ..= {MAX_JOINTS})", self.joint_count));
        }
        if let Some(i) = self.mesh.indices.iter().find(|&&i| i as usize >= n) {
            return Err(format!("skinned mesh: index {i} past its {n} vertices"));
        }
        for (k, inf) in self.influences.iter().enumerate() {
            if inf.weights.iter().any(|w| !w.is_finite() || *w < 0.0) {
                return Err(format!("skinned mesh: vertex {k} has a weight that is negative or not finite: {:?}", inf.weights));
            }
            if inf.weights.iter().sum::<f32>() <= 0.0 {
                return Err(format!("skinned mesh: vertex {k} has no weight"));
            }
            if let Some((j, _)) = inf.joints.iter().zip(&inf.weights).find(|(j, w)| **w > 0.0 && usize::from(**j) >= self.joint_count) {
                return Err(format!("skinned mesh: vertex {k} uses joint {j} of {}", self.joint_count));
            }
        }
        let (c, r) = self.bounds;
        if !(r > 0.0 && r.is_finite() && c.x.is_finite() && c.y.is_finite() && c.z.is_finite()) {
            return Err(format!("skinned mesh: bounds {:?} must be a sphere with a positive radius", self.bounds));
        }
        Ok(())
    }

    pub fn normalized_influences(&self) -> impl Iterator<Item = Influence> + '_ {
        self.influences.iter().map(|inf| {
            let sum: f32 = inf.weights.iter().sum();
            let mut out = *inf;
            for (j, w) in out.joints.iter_mut().zip(out.weights.iter_mut()) {
                *w /= sum;
                if *w == 0.0 {
                    *j = 0;
                }
            }
            out
        })
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub(crate) struct DualQuat {
    pub real: Quat,
    pub dual: Quat,
}

impl DualQuat {
    pub(crate) fn of(t: &Transform) -> Self {
        let q = t.rotation.normalized();
        let p = Quat { w: 0.0, x: t.translation.x, y: t.translation.y, z: t.translation.z };
        Self { real: q, dual: scale(p * q, 0.5) }
    }
}

fn scale(q: Quat, k: f64) -> Quat {
    Quat { w: q.w * k, x: q.x * k, y: q.y * k, z: q.z * k }
}

fn add(a: Quat, b: Quat) -> Quat {
    Quat { w: a.w + b.w, x: a.x + b.x, y: a.y + b.y, z: a.z + b.z }
}

fn f64x3(p: [f32; 3]) -> Vec3 {
    Vec3::new(f64::from(p[0]), f64::from(p[1]), f64::from(p[2]))
}

fn f32x3(v: Vec3) -> [f32; 3] {
    [v.x as f32, v.y as f32, v.z as f32]
}

pub fn skin_vertices(mesh: &SkinnedMesh, joints: &[Transform], out: &mut Vec<MeshVertex>) {
    out.clear();
    let dqs: Vec<DualQuat> = joints.iter().map(DualQuat::of).collect();
    for (v, inf) in mesh.mesh.vertices.iter().zip(mesh.normalized_influences()) {
        let (p, n) = (f64x3(v.position), f64x3(v.normal));
        let used = inf.joints.iter().zip(inf.weights).filter(|(_, w)| *w > 0.0).map(|(&j, w)| (usize::from(j), f64::from(w)));
        let (position, normal) = match mesh.blend {
            SkinBlend::Linear => {
                let (mut p2, mut n2) = (Vec3::ZERO, Vec3::ZERO);
                for (j, w) in used {
                    let t = joints.get(j).copied().unwrap_or(Transform::IDENTITY);
                    p2 += t.transform_point(p) * w;
                    n2 += t.rotation.rotate(n) * w;
                }
                (p2, n2)
            }
            SkinBlend::DualQuaternion => {
                let mut first: Option<Quat> = None;
                let mut b = DualQuat { real: Quat { w: 0.0, x: 0.0, y: 0.0, z: 0.0 }, dual: Quat { w: 0.0, x: 0.0, y: 0.0, z: 0.0 } };
                for (j, w) in used {
                    let d = dqs.get(j).copied().unwrap_or(DualQuat::of(&Transform::IDENTITY));
                    let lead = *first.get_or_insert(d.real);
                    let w = if lead.dot(d.real) < 0.0 { -w } else { w };
                    b = DualQuat { real: add(b.real, scale(d.real, w)), dual: add(b.dual, scale(d.dual, w)) };
                }
                let len = b.real.dot(b.real).sqrt();
                let (real, dual) = (scale(b.real, 1.0 / len), scale(b.dual, 1.0 / len));
                let t = scale(dual * real.conjugate(), 2.0);
                (real.rotate(p) + Vec3::new(t.x, t.y, t.z), real.rotate(n))
            }
        };
        let normal = normal.try_normalize().unwrap_or(n);
        out.push(MeshVertex { position: f32x3(position), normal: f32x3(normal), ..*v });
    }
}

pub fn joint_spheres(mesh: &SkinnedMesh) -> Vec<Option<(Vec3, f64)>> {
    let mut sums = vec![(Vec3::ZERO, 0usize); mesh.joint_count];
    for (v, inf) in mesh.mesh.vertices.iter().zip(&mesh.influences) {
        for (&j, &w) in inf.joints.iter().zip(&inf.weights) {
            if w > 0.0 && usize::from(j) < mesh.joint_count {
                let s = &mut sums[usize::from(j)];
                s.0 += f64x3(v.position);
                s.1 += 1;
            }
        }
    }
    let centres: Vec<Option<Vec3>> = sums.iter().map(|&(sum, n)| (n > 0).then(|| sum / n as f64)).collect();
    let mut radii = vec![0.0f64; mesh.joint_count];
    for (v, inf) in mesh.mesh.vertices.iter().zip(&mesh.influences) {
        for (&j, &w) in inf.joints.iter().zip(&inf.weights) {
            if let Some(Some(c)) = (w > 0.0).then(|| centres.get(usize::from(j)).copied().flatten()) {
                let r = &mut radii[usize::from(j)];
                *r = r.max((f64x3(v.position) - c).length());
            }
        }
    }
    centres.into_iter().zip(radii).map(|(c, r)| c.map(|c| (c, r))).collect()
}

pub fn posed_bounds(spheres: &[Option<(Vec3, f64)>], joints: &[Transform]) -> Option<(Vec3, f64)> {
    let (mut lo, mut hi) = (Vec3::new(f64::MAX, f64::MAX, f64::MAX), Vec3::new(f64::MIN, f64::MIN, f64::MIN));
    let posed = |k: usize, s: &Option<(Vec3, f64)>| s.map(|(c, r)| (joints.get(k).copied().unwrap_or(Transform::IDENTITY).transform_point(c), r));
    let mut any = false;
    for (k, s) in spheres.iter().enumerate() {
        if let Some((c, r)) = posed(k, s) {
            lo = Vec3::new(lo.x.min(c.x - r), lo.y.min(c.y - r), lo.z.min(c.z - r));
            hi = Vec3::new(hi.x.max(c.x + r), hi.y.max(c.y + r), hi.z.max(c.z + r));
            any = true;
        }
    }
    if !any {
        return None;
    }
    let centre = (lo + hi) * 0.5;
    let radius = spheres.iter().enumerate().filter_map(|(k, s)| posed(k, s)).map(|(c, r)| (c - centre).length() + r).fold(0.0, f64::max);
    Some((centre, radius))
}

pub(crate) fn joint_record(t: &Transform) -> [f32; 8] {
    let q = t.rotation.normalized();
    let p = t.translation;
    [q.x as f32, q.y as f32, q.z as f32, q.w as f32, p.x as f32, p.y as f32, p.z as f32, 0.0]
}

#[repr(C)]
#[derive(Debug, Clone, Copy, PartialEq)]
pub(crate) struct SkinSource {
    pub position: [f32; 3],
    pub normal: [f32; 3],
    pub color: [f32; 3],
    pub uv: [f32; 2],
    pub joints: [u32; 2],
    pub weights: [f32; 4],
}

pub(crate) fn sources(mesh: &SkinnedMesh) -> Vec<SkinSource> {
    mesh.mesh
        .vertices
        .iter()
        .zip(mesh.normalized_influences())
        .map(|(v, inf)| {
            let j = inf.joints.map(u32::from);
            SkinSource { position: v.position, normal: v.normal, color: v.color, uv: v.uv, joints: [j[0] | j[1] << 16, j[2] | j[3] << 16], weights: inf.weights }
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::mesh::cuboid;
    use apex_core::fmath::PortableMath;

    fn bar(blend: SkinBlend) -> SkinnedMesh {
        let mut mesh = Mesh::new();
        for k in 0..=20 {
            let x = f64::from(k) * 0.05;
            for a in 0..8 {
                let t = f64::from(a) * std::f64::consts::TAU / 8.0;
                let (s, c) = t.psin_cos();
                mesh.vertices.push(MeshVertex { position: [x as f32, (0.05 * c) as f32, (0.05 * s) as f32], normal: [0.0, c as f32, s as f32], color: [1.0; 3], uv: [0.0; 2] });
            }
        }
        for k in 0..20u32 {
            for a in 0..8u32 {
                let (i0, i1) = (k * 8 + a, k * 8 + (a + 1) % 8);
                mesh.indices.extend([i0, i1, i1 + 8, i0, i1 + 8, i0 + 8]);
            }
        }
        let influences = mesh
            .vertices
            .iter()
            .map(|v| {
                let t = ((v.position[0] - 0.4) / 0.2).clamp(0.0, 1.0);
                Influence { joints: [0, 1, 0, 0], weights: [1.0 - t, t, 0.0, 0.0] }
            })
            .collect();
        SkinnedMesh { mesh, influences, joint_count: 2, blend, bounds: (Vec3::new(0.5, 0.0, 0.0), 1.2) }
    }

    fn about(origin: Vec3, rotation: Quat) -> Transform {
        Transform { translation: origin - rotation.rotate(origin), rotation }
    }

    #[test]
    fn the_rest_pose_leaves_every_vertex_where_it_was() {
        for blend in [SkinBlend::Linear, SkinBlend::DualQuaternion] {
            let m = bar(blend);
            m.check().unwrap();
            let mut out = Vec::new();
            skin_vertices(&m, &[Transform::IDENTITY; 2], &mut out);
            for (a, b) in out.iter().zip(&m.mesh.vertices) {
                assert!(a.position.iter().zip(b.position).all(|(x, y)| (x - y).abs() < 1e-6), "{blend:?}");
                assert!(a.normal.iter().zip(b.normal).all(|(x, y)| (x - y).abs() < 1e-6), "{blend:?}");
                assert_eq!((a.color, a.uv), (b.color, b.uv));
            }
        }
    }

    #[test]
    fn a_vertex_on_one_joint_moves_rigidly_with_it() {
        let m = bar(SkinBlend::DualQuaternion);
        let pose = [Transform::IDENTITY, about(Vec3::new(0.5, 0.0, 0.0), Quat::from_axis_angle(Vec3::Z, 1.0))];
        for blend in [SkinBlend::Linear, SkinBlend::DualQuaternion] {
            let mut out = Vec::new();
            skin_vertices(&SkinnedMesh { blend, ..m.clone() }, &pose, &mut out);
            for (v, s) in m.mesh.vertices.iter().zip(&out) {
                let p = f64x3(v.position);
                let want = if p.x < 0.4 { p } else if p.x > 0.6 { pose[1].transform_point(p) } else { continue };
                assert!((f64x3(s.position) - want).length() < 1e-5, "{blend:?}: {p:?} went to {:?}, not {want:?}", s.position);
            }
        }
    }

    #[test]
    fn a_twisted_joint_keeps_its_volume_with_dual_quaternions_and_loses_it_linearly() {
        let m = bar(SkinBlend::Linear);
        let pose = [Transform::IDENTITY, Transform { translation: Vec3::ZERO, rotation: Quat::from_axis_angle(Vec3::X, 0.9 * std::f64::consts::PI) }];
        let radius_at_middle = |blend| {
            let mut out = Vec::new();
            skin_vertices(&SkinnedMesh { blend, ..m.clone() }, &pose, &mut out);
            out.iter().filter(|v| (v.position[0] - 0.5).abs() < 1e-3).map(|v| f64::from(v.position[1]).phypot(f64::from(v.position[2]))).fold(f64::MAX, f64::min)
        };
        let (linear, dual) = (radius_at_middle(SkinBlend::Linear), radius_at_middle(SkinBlend::DualQuaternion));
        assert!(linear < 0.02, "linear blending collapses a half-turn twist: {linear}");
        assert!((dual - 0.05).abs() < 1e-4, "dual quaternions keep the radius: {dual}");
    }

    #[test]
    fn a_bent_joint_keeps_unit_normals_and_blends_smoothly() {
        let m = bar(SkinBlend::DualQuaternion);
        let pose = [Transform::IDENTITY, about(Vec3::new(0.5, 0.0, 0.0), Quat::from_axis_angle(Vec3::Z, 1.2))];
        let mut out = Vec::new();
        skin_vertices(&m, &pose, &mut out);
        assert!(out.iter().all(|v| (f64x3(v.normal).length() - 1.0).abs() < 1e-5));
        for ring in out.chunks(8).collect::<Vec<_>>().windows(2) {
            let step = (f64x3(ring[0][0].position) - f64x3(ring[1][0].position)).length();
            assert!(step < 0.06, "neighbouring rings {step} apart");
        }
    }

    #[test]
    fn the_posed_bounds_hold_every_skinned_vertex() {
        let m = bar(SkinBlend::DualQuaternion);
        let spheres = joint_spheres(&m);
        for pose in [[Transform::IDENTITY; 2], [Transform::IDENTITY, about(Vec3::new(0.5, 0.0, 0.0), Quat::from_axis_angle(Vec3::Z, 1.5))]] {
            let (c, r) = posed_bounds(&spheres, &pose).unwrap();
            let mut out = Vec::new();
            skin_vertices(&m, &pose, &mut out);
            assert!(out.iter().all(|v| (f64x3(v.position) - c).length() <= r + 1e-9), "a vertex outside the bounds");
            assert!(r < 0.75, "the bounds are tight enough to cull by: {r}");
        }
        assert_eq!(posed_bounds(&[None, None], &[Transform::IDENTITY; 2]), None);
    }

    #[test]
    fn a_skinned_mesh_says_what_is_wrong_with_it() {
        let good = bar(SkinBlend::Linear);
        let mut few = good.clone();
        few.influences.pop();
        assert!(few.check().unwrap_err().contains("influences"));
        let mut far = good.clone();
        far.influences[3] = Influence::one(7);
        assert!(far.check().unwrap_err().contains("joint 7"));
        let mut none = good.clone();
        none.influences[0].weights = [0.0; 4];
        assert!(none.check().unwrap_err().contains("no weight"));
        let mut nan = good.clone();
        nan.influences[0].weights[1] = f32::NAN;
        assert!(nan.check().is_err());
        let mut index = good.clone();
        index.mesh.indices.push(10_000);
        assert!(index.check().unwrap_err().contains("index"));
        assert!(SkinnedMesh { joint_count: MAX_JOINTS + 1, ..good.clone() }.check().is_err());
        assert!(SkinnedMesh { bounds: (Vec3::ZERO, 0.0), ..good.clone() }.check().is_err());
        let cube = cuboid(Vec3::new(1.0, 1.0, 1.0));
        let n = cube.vertices.len();
        SkinnedMesh { mesh: cube, influences: vec![Influence::one(0); n], joint_count: 1, blend: SkinBlend::Linear, bounds: (Vec3::ZERO, 1.0) }.check().unwrap();
    }

    #[test]
    fn influences_are_normalised_and_unused_joints_zeroed_for_the_gpu() {
        let mut m = bar(SkinBlend::Linear);
        m.influences[0] = Influence { joints: [1, 5, 0, 0], weights: [2.0, 0.0, 0.0, 0.0] };
        m.joint_count = 6;
        let s = sources(&m);
        assert_eq!(s[0].joints, [1, 0]);
        assert_eq!(s[0].weights, [1.0, 0.0, 0.0, 0.0]);
        assert_eq!(std::mem::size_of::<SkinSource>(), 68);
        let r = joint_record(&Transform { translation: Vec3::new(1.0, 2.0, 3.0), rotation: Quat::from_axis_angle(Vec3::Z, 0.5) });
        assert!((r[2] - (0.25f64).psin() as f32).abs() < 1e-7 && r[4] == 1.0 && r[6] == 3.0);
    }
}
