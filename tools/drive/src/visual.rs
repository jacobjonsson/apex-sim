//! A car drawn from a glTF model (APE-192): `[visual] model` in the car
//! file names a `.glb` whose parts replace the procedural car's
//! (`car_model.rs`). tools/blender/game_model.py writes them from the
//! scripted Blender cars; a model made by hand goes the same way, through
//! Blender's glTF exporter. The physics never sees it.
//!
//! The parts, by node name (each node with everything under it):
//!
//! - `body`, `body_lod1`, `body_lod2`: what rides on the sprung body, in
//!   the car's ground frame (x forward, y left, z up, the origin on the
//!   ground under the CG at design ride height; `apex_render::gltf` turns
//!   glTF's +y up into it). A missing coarser level is the next finer
//!   one. With a model body the procedural body, suspension, driver's
//!   arms and cockpit are not drawn: the model brings its own.
//! - `wheel_front`, `wheel_rear` (and `_lod1`, `_lod2`): the left wheel of
//!   each axle in its own frame, as the node places it: the axle along
//!   its y, the outboard face to +y, the origin at the wheel's centre. The
//!   sim poses all four (`CarModel::wheel_pose`: the right ones turned
//!   half round). Without them the procedural wheels are drawn.
//! - `steering_wheel`: turns with the steering about its node's x (along
//!   the column, forwards), as the driver turns it: positive to the left.
//! - `mirror_left`, `mirror_right`: the mirrors' glass. On the driver's
//!   car their faces towards the eye show the renderer's mirror images.
//! - `eye`: the driver's eye, for the cockpit camera.
//!
//! Materials as glTF's metallic-roughness ones (`Material::textured` with
//! the file's images as layers of the car's arrays, resampled to
//! [`SKIN_SIZE`]), with the sim's meaning for some names: `mirror*` is
//! mirror glass, `rain_light` is dark until the rain lights come on (its
//! emission is the lit lamp's). Emission is scaled by [`EMISSIVE_SCALE`].
//! Not drawn as the file says, with a warning: alpha masks and blending
//! (drawn opaque), emissive images (the factor alone) and double-sided
//! materials (one-sided, as the renderer culls back faces).

use crate::car_model::SKIN_SIZE;
use apex_core::math::{Transform, Vec3};
use apex_render::gltf::{Affine, AlphaMode, Gltf, GltfMaterial, resample};
use apex_render::{Detail, Material, Mesh, MeshTextures, MeshVertex, TextureLayers};
use std::collections::HashMap;
use std::path::Path;

/// glTF's emission (Blender's emission strength, 1 as bright as a white
/// surface lit to 1) in the renderer's units (1 as bright as a sunlit
/// white card): the AV-21's rain light, strength 6 in Blender, comes out
/// as bright as the procedural car's lit lamp (3).
pub const EMISSIVE_SCALE: f32 = 0.5;

/// How a piece of the model is shaded.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Shading {
    /// As the file says.
    Plain(Material),
    /// The rain light: `unlit` until the rain lights come on.
    RainLight { unlit: Material, lit: Material },
    /// Mirror glass: plain silvered glass (the driver's own car shows the
    /// mirror images on [`MirrorFace::quad`]s in front of it).
    Mirror,
}

impl Shading {
    /// This shading with its texture layers moved up by `base` (where the
    /// model's images land in the car's arrays: after the procedural
    /// car's).
    pub fn offset(self, base: TextureLayers) -> Self {
        let shift = |m: Material| {
            if m.detail != Detail::Textured {
                return m;
            }
            let b = [base.color, base.orm, base.normal].map(|l| f32::from(l.unwrap_or(0)));
            let mut p = m.detail_params;
            for (v, b) in p.iter_mut().zip(b) {
                if *v >= 0.0 {
                    *v += b;
                }
            }
            Material { detail_params: p, ..m }
        };
        match self {
            Shading::Plain(m) => Shading::Plain(shift(m)),
            Shading::RainLight { unlit, lit } => Shading::RainLight { unlit: shift(unlit), lit: shift(lit) },
            Shading::Mirror => Shading::Mirror,
        }
    }
}

/// A mesh of one material.
#[derive(Debug, Clone)]
pub struct Piece {
    pub mesh: Mesh,
    pub shading: Shading,
}

/// A mirror's glass as the driver sees it: the centre of its face, its
/// right and up as seen from in front (ground frame), its half width and
/// height [m].
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct MirrorFace {
    pub centre: Vec3,
    pub right: Vec3,
    pub up: Vec3,
    pub half: (f64, f64),
}

impl MirrorFace {
    pub fn normal(&self) -> Vec3 {
        self.right.cross(self.up)
    }

    /// The face a millimetre proud of the glass, uv 0..1 left to right and
    /// bottom to top as seen from in front (what `Material::mirror` maps
    /// the image by).
    pub fn quad(&self) -> Mesh {
        let n = self.normal();
        let mut m = Mesh::new();
        for (u, v) in [(0.0, 0.0), (1.0, 0.0), (1.0, 1.0), (0.0, 1.0)] {
            let p = self.centre + n * 0.001 + self.right * ((2.0 * u - 1.0) * self.half.0) + self.up * ((2.0 * v - 1.0) * self.half.1);
            m.vertices.push(MeshVertex { position: f32x3(p), normal: f32x3(n), color: [1.0; 3], uv: [u as f32, v as f32] });
        }
        m.indices.extend([0, 1, 2, 0, 2, 3]);
        m
    }

    /// The face of `glass` (ground frame) that looks towards `eye`: the
    /// faces turned to the eye, their area-weighted normal and centre, and
    /// how far they reach across and up.
    fn of(glass: &[Piece], eye: Vec3) -> Option<MirrorFace> {
        let (mut n, mut c, mut area) = (Vec3::ZERO, Vec3::ZERO, 0.0);
        let mut faces = Vec::new();
        for p in glass {
            let v = |i: u32| vec3(p.mesh.vertices[i as usize].position);
            for t in p.mesh.indices.as_chunks::<3>().0 {
                let (a, b, cc) = (v(t[0]), v(t[1]), v(t[2]));
                let cross = (b - a).cross(cc - a);
                let centre = (a + b + cc) / 3.0;
                let Some(dir) = cross.try_normalize() else { continue };
                if dir.dot((eye - centre).try_normalize()?) > 0.5 {
                    let w = 0.5 * cross.length();
                    n += dir * w;
                    c += centre * w;
                    area += w;
                    faces.push([a, b, cc]);
                }
            }
        }
        if area <= 0.0 {
            return None;
        }
        let (n, centre) = (n.try_normalize()?, c / area);
        let right = Vec3::Z.cross(n).try_normalize()?;
        let up = n.cross(right);
        let (mut hw, mut hh) = (0.0f64, 0.0f64);
        for p in faces.iter().flatten() {
            hw = hw.max((*p - centre).dot(right).abs());
            hh = hh.max((*p - centre).dot(up).abs());
        }
        Some(MirrorFace { centre, right, up, half: (hw, hh) })
    }
}

/// A model's parts, as `CarMeshes` draws them.
#[derive(Debug, Clone, Default)]
pub struct VisualModel {
    /// Full, mid and far ([`crate::car_model::Lod`]), ground frame.
    pub body: Option<[Vec<Piece>; 3]>,
    /// By level, then front and rear: the left wheel in its own frame.
    pub wheels: Option<[[Vec<Piece>; 2]; 3]>,
    /// Its pivot (ground frame, x along the column) and the pieces in it.
    pub steering_wheel: Option<(Transform, Vec<Piece>)>,
    /// The glass, left then right (ground frame), and its faces.
    pub mirror_glass: Vec<Piece>,
    pub mirrors: Option<[MirrorFace; 2]>,
    pub eye: Option<Vec3>,
    /// The model's images, [`SKIN_SIZE`] square; its materials' layers
    /// count from 0 in these (see [`Shading::offset`]).
    pub textures: MeshTextures,
    /// What the file asks for that is not drawn as asked (see the module
    /// docs), and nodes that are not parts.
    pub warnings: Vec<String>,
}

/// Reads a part by node name, in its own frame or the scene's (see
/// `VisualModel::from_gltf`).
type PartReader<'a> = dyn FnMut(&str, bool, &mut VisualModel) -> Result<Option<Vec<Piece>>, String> + 'a;

/// The node names that are parts (see the module docs).
const PARTS: [&str; 12] = [
    "body",
    "body_lod1",
    "body_lod2",
    "wheel_front",
    "wheel_front_lod1",
    "wheel_front_lod2",
    "wheel_rear",
    "wheel_rear_lod1",
    "wheel_rear_lod2",
    "steering_wheel",
    "mirror_left",
    "mirror_right",
];

/// Where the driver's eye is when the model has none: the procedural
/// car's (`cockpit::EYE`), for finding the mirror faces.
fn default_eye() -> Vec3 {
    crate::cockpit::EYE
}

impl VisualModel {
    /// Read the model at `path`.
    pub fn load(path: &Path) -> Result<VisualModel, String> {
        let g = Gltf::load(path)?;
        VisualModel::from_gltf(&g).map_err(|e| format!("{}: {e}", path.display()))
    }

    pub fn from_gltf(g: &Gltf) -> Result<VisualModel, String> {
        let mut out = VisualModel { textures: MeshTextures { size: SKIN_SIZE, ..MeshTextures::default() }, ..VisualModel::default() };
        let mut layers = Layers::default();
        let mut shadings: Vec<Option<Shading>> = vec![None; g.materials.len()];
        let mut default_shading = None;
        let mut warned = vec![false; g.materials.len()];

        // A part: its node and everything under it, in `frame` (None: the
        // node's own), grouped by material.
        let mut part = |name: &str, own_frame: bool, out: &mut VisualModel| -> Result<Option<Vec<Piece>>, String> {
            let Some(k) = g.find(name) else { return Ok(None) };
            let to_part = if own_frame { g.world(k).inverse().ok_or_else(|| format!("node {name} is squashed flat"))? } else { Affine::IDENTITY };
            let mut by_material: Vec<(Option<usize>, Mesh)> = Vec::new();
            for n in subtree(g, k) {
                for p in g.primitives_in(n, &to_part.then(&g.world(n))) {
                    match by_material.iter_mut().find(|(m, _)| *m == p.material) {
                        Some((_, mesh)) => mesh.append(&p.mesh),
                        None => by_material.push((p.material, p.mesh)),
                    }
                }
            }
            let mut pieces = Vec::new();
            for (m, mesh) in by_material {
                let shading = match m {
                    Some(m) => {
                        if !warned[m] {
                            warned[m] = true;
                            out.warnings.extend(unsupported(&g.materials[m]));
                        }
                        *shadings[m].get_or_insert_with(|| shading(&g.materials[m], layers.of(g, &g.materials[m], &mut out.textures)))
                    }
                    None => *default_shading.get_or_insert_with(|| shading(&GltfMaterial::default(), TextureLayers::default())),
                };
                pieces.push(Piece { mesh, shading });
            }
            Ok(Some(pieces))
        };

        let levels = |name: &str, own: bool, out: &mut VisualModel, part: &mut PartReader| -> Result<Option<[Vec<Piece>; 3]>, String> {
            let Some(full) = part(name, own, out)? else { return Ok(None) };
            let mid = part(&format!("{name}_lod1"), own, out)?.unwrap_or_else(|| full.clone());
            let far = part(&format!("{name}_lod2"), own, out)?.unwrap_or_else(|| mid.clone());
            Ok(Some([full, mid, far]))
        };
        out.body = levels("body", false, &mut out, &mut part)?;
        let front = levels("wheel_front", true, &mut out, &mut part)?;
        let rear = levels("wheel_rear", true, &mut out, &mut part)?;
        out.wheels = match (front, rear) {
            (Some([f0, f1, f2]), Some([r0, r1, r2])) => Some([[f0, r0], [f1, r1], [f2, r2]]),
            (None, None) => None,
            _ => return Err("a model with wheels needs both wheel_front and wheel_rear".into()),
        };
        if let Some(pieces) = part("steering_wheel", true, &mut out)? {
            let pivot = g.world(g.find("steering_wheel").expect("found above")).rigid();
            out.steering_wheel = Some((pivot, pieces));
        }
        out.eye = g.find("eye").map(|k| g.world(k).translation);
        let eye = out.eye.unwrap_or_else(default_eye);
        let left = part("mirror_left", false, &mut out)?;
        let right = part("mirror_right", false, &mut out)?;
        if let (Some(l), Some(r)) = (left, right) {
            match (MirrorFace::of(&l, eye), MirrorFace::of(&r, eye)) {
                (Some(fl), Some(fr)) => out.mirrors = Some([fl, fr]),
                _ => out.warnings.push("a mirror's glass has no face towards the eye: no mirror images".into()),
            }
            out.mirror_glass = l.into_iter().chain(r).collect();
        }
        if out.body.is_none() && out.wheels.is_none() {
            return Err("no body and no wheels: nothing to draw (see the naming rules in visual.rs)".into());
        }
        for (k, n) in g.nodes.iter().enumerate() {
            if n.parent.is_none() && n.name != "eye" && !PARTS.contains(&n.name.as_str()) && !subtree(g, k).iter().all(|&d| g.nodes[d].primitives.is_empty()) {
                out.warnings.push(format!("node {} is not a part (not drawn)", n.name));
            }
        }
        Ok(out)
    }

    /// How many triangles each level draws, wheels four times over.
    pub fn triangles(&self) -> [usize; 3] {
        let count = |p: &[Piece]| p.iter().map(|p| p.mesh.triangle_count()).sum::<usize>();
        std::array::from_fn(|l| {
            self.body.as_ref().map_or(0, |b| count(&b[l])) + self.wheels.as_ref().map_or(0, |w| 2 * (count(&w[l][0]) + count(&w[l][1]))) + if l == 0 { self.steering_wheel.as_ref().map_or(0, |s| count(&s.1)) + count(&self.mirror_glass) } else { 0 }
        })
    }
}

/// `k` and every node under it.
fn subtree(g: &Gltf, k: usize) -> Vec<usize> {
    let mut out = vec![k];
    let mut i = 0;
    while i < out.len() {
        let p = out[i];
        out.extend(g.nodes.iter().enumerate().filter(|(_, n)| n.parent == Some(p)).map(|(c, _)| c));
        i += 1;
    }
    out
}

/// The file's images as layers of the car's arrays, each made once.
#[derive(Default)]
struct Layers {
    color: HashMap<usize, u16>,
    orm: HashMap<(Option<usize>, Option<usize>), u16>,
    normal: HashMap<usize, u16>,
}

fn byte(v: f32) -> u8 {
    (v.clamp(0.0, 1.0) * 255.0).round() as u8
}

impl Layers {
    fn of(&mut self, g: &Gltf, m: &GltfMaterial, t: &mut MeshTextures) -> TextureLayers {
        let size = t.size;
        let color = m.base_color_texture.map(|i| {
            *self.color.entry(i).or_insert_with(|| {
                t.color.push(resample(&g.images[i], size).iter().map(|p| p.map(byte)).collect());
                (t.color.len() - 1) as u16
            })
        });
        let orm = (m.occlusion_texture.is_some() || m.metallic_roughness_texture.is_some()).then(|| {
            let key = (m.occlusion_texture, m.metallic_roughness_texture);
            *self.orm.entry(key).or_insert_with(|| {
                let occ = key.0.map(|i| resample(&g.images[i], size));
                let mr = key.1.map(|i| resample(&g.images[i], size));
                let texels = (0..size * size)
                    .map(|k| {
                        let o = occ.as_ref().map_or(1.0, |o| o[k][0]);
                        let (r, me) = mr.as_ref().map_or((1.0, 1.0), |mr| (mr[k][1], mr[k][2]));
                        [byte(o), byte(r), byte(me), 255]
                    })
                    .collect();
                t.orm.push(texels);
                (t.orm.len() - 1) as u16
            })
        });
        let normal = m.normal_texture.map(|i| {
            *self.normal.entry(i).or_insert_with(|| {
                t.normal.push(resample(&g.images[i], size).iter().map(|p| [byte(p[0]), byte(p[1])]).collect());
                (t.normal.len() - 1) as u16
            })
        });
        TextureLayers { color, orm, normal }
    }
}

/// What a glTF material is drawn as (see the module docs).
fn shading(m: &GltfMaterial, layers: TextureLayers) -> Shading {
    if m.name.starts_with("mirror") {
        return Shading::Mirror;
    }
    let emissive = m.emissive.map(|c| c * EMISSIVE_SCALE);
    let base = if m.transmission > 0.5 {
        Material::glass(m.roughness)
    } else {
        let mut mat = Material::glossy([m.base_color[0], m.base_color[1], m.base_color[2]], m.roughness);
        mat.metallic = m.metallic;
        mat.clearcoat = m.clearcoat;
        mat.emissive = emissive;
        if layers != TextureLayers::default() { mat.textured(layers) } else { mat }
    };
    if m.name == "rain_light" {
        return Shading::RainLight { unlit: Material { emissive: [0.0; 3], ..base }, lit: base };
    }
    Shading::Plain(base)
}

/// Warnings for what `m` asks that is not drawn as asked.
fn unsupported(m: &GltfMaterial) -> Vec<String> {
    let mut w = Vec::new();
    match m.alpha_mode {
        AlphaMode::Opaque => {}
        AlphaMode::Mask(_) => w.push(format!("material {}: alpha mask drawn opaque", m.name)),
        AlphaMode::Blend => w.push(format!("material {}: alpha blending drawn opaque", m.name)),
    }
    if m.emissive_texture.is_some() {
        w.push(format!("material {}: emissive image ignored (its factor alone)", m.name));
    }
    if m.double_sided {
        w.push(format!("material {}: double-sided, drawn one-sided", m.name));
    }
    w
}

fn vec3(v: [f32; 3]) -> Vec3 {
    Vec3::new(f64::from(v[0]), f64::from(v[1]), f64::from(v[2]))
}

fn f32x3(v: Vec3) -> [f32; 3] {
    [v.x as f32, v.y as f32, v.z as f32]
}
