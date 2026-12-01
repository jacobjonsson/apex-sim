use apex_core::fmath::PortableMath;
use crate::car_model::SKIN_SIZE;
use apex_core::math::{Transform, Vec3};
use apex_render::gltf::{Affine, AlphaMode, Gltf, GltfMaterial, resample};
use apex_render::skin::Influence;
use apex_render::{Alpha, Detail, Material, Mesh, MeshTextures, MeshVertex, TextureLayers};
use std::collections::HashMap;
use std::path::Path;

pub const EMISSIVE_SCALE: f32 = 0.5;

#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Shading {
    Plain(Material),
    RainLight { unlit: Material, lit: Material },
    Mirror,
}

impl Shading {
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
            let glow_layer = m.glow_layer.map(|l| l + base.color.unwrap_or(0));
            Material { detail_params: p, glow_layer, ..m }
        };
        match self {
            Shading::Plain(m) => Shading::Plain(shift(m)),
            Shading::RainLight { unlit, lit } => Shading::RainLight { unlit: shift(unlit), lit: shift(lit) },
            Shading::Mirror => Shading::Mirror,
        }
    }
}

#[derive(Debug, Clone)]
pub struct Piece {
    pub mesh: Mesh,
    pub shading: Shading,
}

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

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Mark {
    pub frame: Transform,
    pub scale: f64,
}

#[derive(Debug, Clone, Default, PartialEq)]
pub struct WheelDisplay {
    pub shift_lights: Vec<Mark>,
    pub gear_digit: Option<Mark>,
    pub grip: Option<Mark>,
}

#[derive(Debug, Clone, Default)]
pub struct VisualModel {
    pub body: Option<Vec<Piece>>,
    pub driver: bool,
    pub suspension: bool,
    pub display: WheelDisplay,
    pub wheels: Option<[Vec<Piece>; 2]>,
    pub steering_wheel: Option<(Transform, Vec<Piece>)>,
    pub mirror_glass: Vec<Piece>,
    pub mirrors: Option<[MirrorFace; 2]>,
    pub eye: Option<Vec3>,
    pub textures: MeshTextures,
    pub warnings: Vec<String>,
}

const PARTS: [&str; 9] = [
    "body",
    "driver",
    "suspension",
    "wheel_front",
    "wheel_rear",
    "steering_wheel",
    "mirror_left",
    "mirror_right",
    "eye",
];

const MAX_SHIFT_LIGHTS: usize = 32;

fn default_eye() -> Vec3 {
    crate::cockpit::EYE
}

impl VisualModel {
    pub fn load(path: &Path) -> Result<VisualModel, String> {
        let g = Gltf::load(path)?;
        VisualModel::from_gltf(&g).map_err(|e| format!("{}: {e}", path.display()))
    }

    pub fn from_gltf(g: &Gltf) -> Result<VisualModel, String> {
        let mut out = VisualModel::default();
        let mut reader = Reader::new(g);
        let mut part = |name: &str, own_frame: bool, _: &mut VisualModel| reader.part(name, own_frame);

        out.body = part("body", false, &mut out)?;
        for rigid in ["driver", "suspension"] {
            let Some(k) = g.find(rigid) else { continue };
            if rigid == "driver" {
                out.driver = true;
            } else {
                out.suspension = true;
            }
            if out.body.is_none() {
                return Err(format!("node {rigid} rides on the body: a model with it needs a body"));
            }
            if under(g, k, "body") {
                continue;
            }
            let pieces = part(rigid, false, &mut out)?.unwrap_or_default();
            out.body.get_or_insert_with(Vec::new).extend(pieces);
        }
        let front = part("wheel_front", true, &mut out)?;
        let rear = part("wheel_rear", true, &mut out)?;
        out.wheels = match (front, rear) {
            (Some(f), Some(r)) => Some([f, r]),
            (None, None) => None,
            _ => return Err("a model with wheels needs both wheel_front and wheel_rear".into()),
        };
        if let Some(pieces) = part("steering_wheel", true, &mut out)? {
            let k = g.find("steering_wheel").expect("found above");
            let pivot = g.world(k).rigid();
            out.steering_wheel = Some((pivot, pieces));
            out.display = wheel_display(g, k)?;
        } else if g.find("gear_digit").is_some() || g.find("shift_light_0").is_some() {
            out.warnings.push("gear_digit and shift_light_N mark places on the steering_wheel: without it they are not drawn".into());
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
            if n.parent.is_none() && !PARTS.contains(&n.name.as_str()) && !subtree(g, k).iter().all(|&d| g.nodes[d].primitives.is_empty()) {
                out.warnings.push(format!("node {} is not a part (not drawn)", n.name));
            }
        }
        out.textures = reader.textures;
        Ok(out)
    }

    pub fn triangles(&self) -> usize {
        let count = |p: &[Piece]| p.iter().map(|p| p.mesh.triangle_count()).sum::<usize>();
        self.body.as_ref().map_or(0, |b| count(b)) + self.wheels.as_ref().map_or(0, |w| 2 * (count(&w[0]) + count(&w[1]))) + self.steering_wheel.as_ref().map_or(0, |s| count(&s.1)) + count(&self.mirror_glass)
    }

}

pub struct Reader<'a> {
    g: &'a Gltf,
    layers: Layers,
    shadings: Vec<Option<Shading>>,
    default_shading: Option<Shading>,
    pub textures: MeshTextures,
}

impl<'a> Reader<'a> {
    pub fn new(g: &'a Gltf) -> Self {
        Reader { g, layers: Layers::default(), shadings: vec![None; g.materials.len()], default_shading: None, textures: MeshTextures { size: SKIN_SIZE, ..MeshTextures::default() } }
    }

    pub fn part(&mut self, name: &str, own_frame: bool) -> Result<Option<Vec<Piece>>, String> {
        let g = self.g;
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
                    let (layers, textures) = (&mut self.layers, &mut self.textures);
                    *self.shadings[m].get_or_insert_with(|| shading(&g.materials[m], layers.of(g, &g.materials[m], textures)))
                }
                None => *self.default_shading.get_or_insert_with(|| shading(&GltfMaterial::default(), TextureLayers::default())),
            };
            pieces.push(Piece { mesh, shading });
        }
        Ok(Some(pieces))
    }
}

impl Reader<'_> {
    pub fn skinned(&mut self, node: usize) -> Vec<(Mesh, Vec<Influence>, Shading)> {
        let g = self.g;
        g.nodes[node]
            .primitives
            .iter()
            .filter_map(|p| {
                let influences = p.influences.clone()?;
                let shading = match p.material {
                    Some(m) => {
                        let (layers, textures) = (&mut self.layers, &mut self.textures);
                        *self.shadings[m].get_or_insert_with(|| shading(&g.materials[m], layers.of(g, &g.materials[m], textures)))
                    }
                    None => *self.default_shading.get_or_insert_with(|| shading(&GltfMaterial::default(), TextureLayers::default())),
                };
                Some((p.mesh.clone(), influences, shading))
            })
            .collect()
    }
}

fn under(g: &Gltf, k: usize, name: &str) -> bool {
    let mut p = g.nodes[k].parent;
    while let Some(i) = p {
        if g.nodes[i].name == name {
            return true;
        }
        p = g.nodes[i].parent;
    }
    false
}

fn wheel_display(g: &Gltf, wheel: usize) -> Result<WheelDisplay, String> {
    let to_wheel = g.world(wheel).inverse().ok_or("node steering_wheel is squashed flat")?;
    let mark = |name: &str| -> Result<Option<Mark>, String> {
        let Some(k) = g.find(name) else { return Ok(None) };
        if !under(g, k, "steering_wheel") {
            return Err(format!("node {name} marks a place on the steering wheel: put it under steering_wheel"));
        }
        let local = to_wheel.then(&g.world(k));
        let scale = local.determinant().abs().pcbrt();
        if scale.is_nan() || scale <= 1e-6 {
            return Err(format!("node {name} is squashed flat"));
        }
        Ok(Some(Mark { frame: local.rigid(), scale }))
    };
    let mut shift_lights = Vec::new();
    while let Some(m) = mark(&format!("shift_light_{}", shift_lights.len()))? {
        shift_lights.push(m);
        if shift_lights.len() > MAX_SHIFT_LIGHTS {
            return Err(format!("more than {MAX_SHIFT_LIGHTS} shift lights"));
        }
    }
    Ok(WheelDisplay { shift_lights, gear_digit: mark("gear_digit")?, grip: mark("grip_left")? })
}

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

#[derive(Default)]
struct Layers {
    color: HashMap<usize, u16>,
    glow: HashMap<usize, u16>,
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
        let glow = m.emissive_texture.map(|i| {
            *self.glow.entry(i).or_insert_with(|| {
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
        TextureLayers { color, orm, normal, glow }
    }
}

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
    let base = Material { alpha: alpha(m), two_sided: m.double_sided, ..base };
    if m.name == "rain_light" {
        return Shading::RainLight { unlit: Material { emissive: [0.0; 3], ..base }, lit: base };
    }
    Shading::Plain(base)
}

fn alpha(m: &GltfMaterial) -> Alpha {
    let opacity = m.base_color[3];
    match m.alpha_mode {
        AlphaMode::Opaque => Alpha::Opaque,
        AlphaMode::Mask(cutoff) if opacity > 0.0 => Alpha::CutBelow(cutoff / opacity),
        AlphaMode::Mask(_) => Alpha::CutBelow(f32::INFINITY),
        AlphaMode::Blend => Alpha::Blend(opacity),
    }
}

fn vec3(v: [f32; 3]) -> Vec3 {
    Vec3::new(f64::from(v[0]), f64::from(v[1]), f64::from(v[2]))
}

fn f32x3(v: Vec3) -> [f32; 3] {
    [v.x as f32, v.y as f32, v.z as f32]
}

#[cfg(test)]
mod tests {
    use super::*;
    use apex_core::math::Mat3;
    use apex_render::gltf::{Node, Primitive};
    use apex_render::mesh::cuboid;

    fn plain(s: Shading) -> Material {
        match s {
            Shading::Plain(m) => m,
            other => panic!("not plain: {other:?}"),
        }
    }

    fn node(name: &str, parent: Option<usize>, at: Vec3, scale: f64, solid: bool) -> Node {
        let linear = Mat3::from_rows(Vec3::new(scale, 0.0, 0.0), Vec3::new(0.0, scale, 0.0), Vec3::new(0.0, 0.0, scale));
        let primitives = if solid { vec![Primitive { mesh: cuboid(Vec3::new(0.1, 0.1, 0.1)), material: None, influences: None }] } else { Vec::new() };
        Node { name: name.into(), parent, local: Affine { linear, translation: at }, primitives, skin: None }
    }

    fn cockpit_model(lights: usize) -> Gltf {
        let mut nodes = vec![
            node("body", None, Vec3::ZERO, 1.0, true),
            node("driver", None, Vec3::new(-0.3, 0.0, 0.6), 1.0, true),
            node("steering_wheel", None, Vec3::new(0.45, 0.0, 0.62), 1.0, true),
            node("gear_digit", Some(2), Vec3::new(-0.01, 0.0, 0.02), 2.0, false),
        ];
        for i in 0..lights {
            nodes.push(node(&format!("shift_light_{i}"), Some(2), Vec3::new(-0.01, 0.05 - 0.01 * i as f64, 0.05), 1.0, false));
        }
        Gltf { nodes, ..Gltf::default() }
    }

    #[test]
    fn a_model_marks_the_wheels_lights_and_digit_and_says_what_it_brings() {
        let v = VisualModel::from_gltf(&cockpit_model(12)).unwrap();
        assert!(v.driver && !v.suspension, "a driver node, no suspension node");
        assert_eq!(v.body.as_ref().unwrap().iter().map(|p| p.mesh.triangle_count()).sum::<usize>(), 24, "the driver rides with the body");
        assert_eq!(v.display.shift_lights.len(), 12);
        let first = v.display.shift_lights[0];
        assert!((first.frame.translation - Vec3::new(-0.01, 0.05, 0.05)).length() < 1e-12, "in the wheel's frame: {first:?}");
        let digit = v.display.gear_digit.unwrap();
        assert!((digit.scale - 2.0).abs() < 1e-12 && (digit.frame.translation - Vec3::new(-0.01, 0.0, 0.02)).length() < 1e-12, "{digit:?}");
        assert!(v.warnings.is_empty(), "{:?}", v.warnings);
    }

    #[test]
    fn marks_off_the_wheel_or_without_it_are_refused_or_warned() {
        let mut g = cockpit_model(2);
        g.nodes[3].parent = None;
        assert!(VisualModel::from_gltf(&g).unwrap_err().contains("under steering_wheel"));
        let mut g = cockpit_model(2);
        g.nodes[2].name = "wheel".into();
        let v = VisualModel::from_gltf(&g).unwrap();
        assert!(v.steering_wheel.is_none() && v.display == WheelDisplay::default());
        assert!(v.warnings.iter().any(|w| w.contains("without it they are not drawn")), "{:?}", v.warnings);
        let mut g = cockpit_model(0);
        g.nodes[0].name = "shell".into();
        assert!(VisualModel::from_gltf(&g).unwrap_err().contains("needs a body"));
    }

    #[test]
    fn alpha_modes_reach_the_material() {
        let opaque = GltfMaterial { base_color: [1.0, 1.0, 1.0, 0.5], ..GltfMaterial::default() };
        assert_eq!(plain(shading(&opaque, TextureLayers::default())).alpha, Alpha::Opaque);
        let mask = GltfMaterial { alpha_mode: AlphaMode::Mask(0.3), ..opaque.clone() };
        assert_eq!(plain(shading(&mask, TextureLayers::default())).alpha, Alpha::CutBelow(0.6), "the factor folded into the cutoff");
        let blend = GltfMaterial { alpha_mode: AlphaMode::Blend, ..opaque.clone() };
        let m = plain(shading(&blend, TextureLayers::default()));
        assert_eq!(m.alpha, Alpha::Blend(0.5));
        assert!(m.see_through() && !m.cut_out());
        let two = GltfMaterial { double_sided: true, ..GltfMaterial::default() };
        let m = plain(shading(&two, TextureLayers::default()));
        assert!(m.two_sided && m.cut_out());
    }

    #[test]
    fn an_emissive_image_is_a_glow_layer_shifted_with_the_colours() {
        let lamp = GltfMaterial { emissive: [2.0; 3], emissive_texture: Some(0), ..GltfMaterial::default() };
        let layers = TextureLayers { color: Some(0), glow: Some(1), ..TextureLayers::default() };
        let m = plain(shading(&lamp, layers));
        assert_eq!(m.glow_layer, Some(1));
        assert_eq!(m.emissive, [2.0 * EMISSIVE_SCALE; 3]);
        let shifted = plain(Shading::Plain(m).offset(TextureLayers { color: Some(5), ..TextureLayers::default() }));
        assert_eq!(shifted.glow_layer, Some(6));
        assert_eq!(shifted.detail_params[0], 5.0);
    }
}
