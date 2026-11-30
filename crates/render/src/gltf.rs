use crate::json::Json;
use crate::png::{Image, decode_png};
use crate::skin::{INFLUENCES, Influence};
use crate::{Mesh, MeshVertex, decode_jpeg};
use apex_core::math::{Mat3, Quat, Transform, Vec3};

#[derive(Debug, Clone, Default)]
pub struct Gltf {
    pub nodes: Vec<Node>,
    pub materials: Vec<GltfMaterial>,
    pub images: Vec<Image>,
    pub skins: Vec<Skin>,
}

#[derive(Debug, Clone)]
pub struct Skin {
    pub name: String,
    pub joints: Vec<usize>,
    pub inverse_bind: Vec<Affine>,
}

#[derive(Debug, Clone)]
pub struct Node {
    pub name: String,
    pub parent: Option<usize>,
    pub local: Affine,
    pub primitives: Vec<Primitive>,
    pub skin: Option<usize>,
}

#[derive(Debug, Clone)]
pub struct Primitive {
    pub mesh: Mesh,
    pub material: Option<usize>,
    pub influences: Option<Vec<Influence>>,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Affine {
    pub linear: Mat3,
    pub translation: Vec3,
}

impl Affine {
    pub const IDENTITY: Affine = Affine { linear: Mat3::IDENTITY, translation: Vec3::ZERO };

    pub fn transform_point(&self, p: Vec3) -> Vec3 {
        self.linear.mul_vec(p) + self.translation
    }

    pub fn then(&self, inner: &Affine) -> Affine {
        Affine { linear: self.linear.mul_mat(&inner.linear), translation: self.transform_point(inner.translation) }
    }

    pub fn inverse(&self) -> Option<Affine> {
        let det = self.determinant();
        if det.abs() < 1e-30 {
            return None;
        }
        let [a, b, c] = self.linear.rows;
        let linear = Mat3::from_rows(b.cross(c) / det, c.cross(a) / det, a.cross(b) / det).transpose();
        Some(Affine { linear, translation: -linear.mul_vec(self.translation) })
    }

    pub fn determinant(&self) -> f64 {
        let [a, b, c] = self.linear.rows;
        a.dot(b.cross(c))
    }

    pub fn rigid(&self) -> Transform {
        let x = self.linear.column(0).try_normalize().unwrap_or(Vec3::X);
        let y0 = self.linear.column(1);
        let y = (y0 - x * x.dot(y0)).try_normalize().unwrap_or(Vec3::Y);
        let z = x.cross(y);
        let m = Mat3::from_rows(Vec3::new(x.x, y.x, z.x), Vec3::new(x.y, y.y, z.y), Vec3::new(x.z, y.z, z.z));
        Transform::new(self.translation, Quat::from_mat3(&m))
    }

    fn normal_matrix(&self) -> Mat3 {
        let [a, b, c] = self.linear.rows;
        let det = a.dot(b.cross(c));
        if det.abs() < 1e-30 {
            return Mat3::IDENTITY;
        }
        Mat3::from_rows(b.cross(c) / det, c.cross(a) / det, a.cross(b) / det)
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub enum AlphaMode {
    #[default]
    Opaque,
    Mask(f32),
    Blend,
}

#[derive(Debug, Clone, PartialEq)]
pub struct GltfMaterial {
    pub name: String,
    pub base_color: [f32; 4],
    pub base_color_texture: Option<usize>,
    pub metallic: f32,
    pub roughness: f32,
    pub metallic_roughness_texture: Option<usize>,
    pub normal_texture: Option<usize>,
    pub normal_scale: f32,
    pub occlusion_texture: Option<usize>,
    pub occlusion_strength: f32,
    pub emissive: [f32; 3],
    pub emissive_texture: Option<usize>,
    pub alpha_mode: AlphaMode,
    pub double_sided: bool,
    pub clearcoat: f32,
    pub clearcoat_roughness: f32,
    pub transmission: f32,
}

impl Default for GltfMaterial {
    fn default() -> Self {
        Self {
            name: String::new(),
            base_color: [1.0; 4],
            base_color_texture: None,
            metallic: 1.0,
            roughness: 1.0,
            metallic_roughness_texture: None,
            normal_texture: None,
            normal_scale: 1.0,
            occlusion_texture: None,
            occlusion_strength: 1.0,
            emissive: [0.0; 3],
            emissive_texture: None,
            alpha_mode: AlphaMode::Opaque,
            double_sided: false,
            clearcoat: 0.0,
            clearcoat_roughness: 0.0,
            transmission: 0.0,
        }
    }
}

fn axes(v: [f64; 3]) -> Vec3 {
    Vec3::new(v[0], -v[2], v[1])
}

fn axes_mat(m: [[f64; 3]; 3]) -> Mat3 {
    let c = Mat3::from_rows(Vec3::X, -Vec3::Z, Vec3::Y);
    let m = Mat3::from_rows(Vec3::new(m[0][0], m[0][1], m[0][2]), Vec3::new(m[1][0], m[1][1], m[1][2]), Vec3::new(m[2][0], m[2][1], m[2][2]));
    c.mul_mat(&m).mul_mat(&c.transpose())
}

const GLB_MAGIC: u32 = 0x4654_6C67;
const CHUNK_JSON: u32 = 0x4E4F_534A;
const CHUNK_BIN: u32 = 0x004E_4942;

fn u32_at(b: &[u8], i: usize) -> Result<u32, String> {
    b.get(i..i + 4).map(|s| u32::from_le_bytes([s[0], s[1], s[2], s[3]])).ok_or_else(|| "glTF: file cut short".to_string())
}

impl Gltf {
    pub fn load(path: &std::path::Path) -> Result<Gltf, String> {
        let bytes = std::fs::read(path).map_err(|e| format!("reading {}: {e}", path.display()))?;
        Gltf::parse_glb(&bytes).map_err(|e| format!("{}: {e}", path.display()))
    }

    pub fn parse_glb(b: &[u8]) -> Result<Gltf, String> {
        if u32_at(b, 0)? != GLB_MAGIC {
            return Err("glTF: not a .glb file (no glTF magic)".into());
        }
        if u32_at(b, 4)? != 2 {
            return Err(format!("glTF: version {} (only 2 is read)", u32_at(b, 4)?));
        }
        let total = (u32_at(b, 8)? as usize).min(b.len());
        let (mut json, mut bin) = (None, None);
        let mut at = 12;
        while at + 8 <= total {
            let len = u32_at(b, at)? as usize;
            let kind = u32_at(b, at + 4)?;
            let data = b.get(at + 8..at + 8 + len).ok_or("glTF: a chunk runs past the end")?;
            match kind {
                CHUNK_JSON => json = Some(data),
                CHUNK_BIN => bin = Some(data),
                _ => {}
            }
            at += 8 + len.next_multiple_of(4);
        }
        let json = json.ok_or("glTF: no JSON chunk")?;
        let text = std::str::from_utf8(json).map_err(|_| "glTF: the JSON chunk is not UTF-8")?;
        Gltf::from_json(&Json::parse(text)?, bin.unwrap_or(&[]))
    }

    fn from_json(j: &Json, bin: &[u8]) -> Result<Gltf, String> {
        let version = j.get("asset").and_then(|a| a.get("version")).and_then(Json::as_str).unwrap_or("");
        if !version.starts_with("2.") {
            return Err(format!("glTF: asset version {version:?} (only 2.x is read)"));
        }
        for (k, b) in j.get("buffers").map(Json::items).unwrap_or(&[]).iter().enumerate() {
            if b.get("uri").is_some() {
                return Err(format!("glTF: buffer {k} is in a file of its own (only .glb with everything inside is read)"));
            }
        }
        let file = File { j, bin };
        let images = j.get("images").map(Json::items).unwrap_or(&[]).iter().enumerate().map(|(k, im)| file.image(k, im)).collect::<Result<Vec<_>, _>>()?;
        let materials = j.get("materials").map(Json::items).unwrap_or(&[]).iter().map(|m| file.material(m)).collect::<Result<Vec<_>, _>>()?;
        let meshes = j.get("meshes").map(Json::items).unwrap_or(&[]);
        let nodes_json = j.get("nodes").map(Json::items).unwrap_or(&[]);
        let mut nodes = Vec::with_capacity(nodes_json.len());
        for (k, n) in nodes_json.iter().enumerate() {
            let primitives = match n.get("mesh") {
                Some(m) => {
                    let m = m.as_usize().and_then(|m| meshes.get(m)).ok_or_else(|| format!("glTF: node {k}: no such mesh"))?;
                    m.get("primitives").map(Json::items).unwrap_or(&[]).iter().map(|p| file.primitive(p, materials.len())).collect::<Result<Vec<_>, _>>()?
                }
                None => Vec::new(),
            };
            let name = n.get("name").and_then(Json::as_str).map(str::to_string).unwrap_or_else(|| format!("node{k}"));
            let skin = n.get("skin").and_then(Json::as_usize);
            if skin.is_some() && primitives.iter().any(|p| p.influences.is_none()) {
                return Err(format!("glTF: node {name} has a skin but a primitive without joints and weights"));
            }
            nodes.push(Node { name, parent: None, local: node_pose(n)?, primitives, skin });
        }
        for (k, n) in nodes_json.iter().enumerate() {
            for c in n.get("children").map(Json::items).unwrap_or(&[]) {
                let c = c.as_usize().filter(|&c| c < nodes.len()).ok_or_else(|| format!("glTF: node {k}: bad child"))?;
                if nodes[c].parent.is_some() || c == k {
                    return Err(format!("glTF: node {c} has more than one parent"));
                }
                nodes[c].parent = Some(k);
            }
        }
        for k in 0..nodes.len() {
            let (mut p, mut steps) = (nodes[k].parent, 0);
            while let Some(q) = p {
                steps += 1;
                if steps > nodes.len() {
                    return Err(format!("glTF: node {k}'s parents loop"));
                }
                p = nodes[q].parent;
            }
        }
        let skins = j.get("skins").map(Json::items).unwrap_or(&[]).iter().enumerate().map(|(k, s)| file.skin(k, s, nodes.len())).collect::<Result<Vec<_>, _>>()?;
        for (k, n) in nodes.iter().enumerate() {
            let Some(s) = n.skin else { continue };
            let skin = skins.get(s).ok_or_else(|| format!("glTF: node {k} names skin {s}, which is not there"))?;
            let most = n.primitives.iter().flat_map(|p| p.influences.iter().flatten()).flat_map(|i| i.joints.iter().zip(i.weights).filter(|(_, w)| *w > 0.0).map(|(j, _)| *j)).max();
            if most.is_some_and(|j| usize::from(j) >= skin.joints.len()) {
                return Err(format!("glTF: node {} uses joint {} of its skin's {}", n.name, most.unwrap_or(0), skin.joints.len()));
            }
        }
        Ok(Gltf { nodes, materials, images, skins })
    }

    pub fn skin_pose(&self, skin: usize, world: impl Fn(usize) -> Affine) -> Vec<Affine> {
        let s = &self.skins[skin];
        s.joints.iter().zip(&s.inverse_bind).map(|(&j, ib)| world(j).then(ib)).collect()
    }

    pub fn find(&self, name: &str) -> Option<usize> {
        self.nodes.iter().position(|n| n.name == name)
    }

    pub fn world(&self, k: usize) -> Affine {
        let n = &self.nodes[k];
        match n.parent {
            Some(p) => self.world(p).then(&n.local),
            None => n.local,
        }
    }

    pub fn primitives_in(&self, k: usize, frame: &Affine) -> Vec<Primitive> {
        let nm = frame.normal_matrix();
        let flip = frame.determinant() < 0.0;
        self.nodes[k]
            .primitives
            .iter()
            .map(|p| {
                let mut mesh = p.mesh.clone();
                for v in &mut mesh.vertices {
                    let pos = frame.transform_point(vec3(v.position));
                    let n = nm.mul_vec(vec3(v.normal)).try_normalize().unwrap_or(Vec3::Z);
                    v.position = f32x3(pos);
                    v.normal = f32x3(n);
                }
                if flip {
                    for t in mesh.indices.as_chunks_mut::<3>().0 {
                        t.swap(1, 2);
                    }
                }
                Primitive { mesh, material: p.material, influences: p.influences.clone() }
            })
            .collect()
    }
}

fn vec3(v: [f32; 3]) -> Vec3 {
    Vec3::new(f64::from(v[0]), f64::from(v[1]), f64::from(v[2]))
}

fn f32x3(v: Vec3) -> [f32; 3] {
    [v.x as f32, v.y as f32, v.z as f32]
}

fn node_pose(n: &Json) -> Result<Affine, String> {
    if let Some(m) = n.get("matrix") {
        let m = m.as_f64s::<16>().ok_or("glTF: a node's matrix is not 16 numbers")?;
        let lin = std::array::from_fn(|r| std::array::from_fn(|c| m[4 * c + r]));
        return Ok(Affine { linear: axes_mat(lin), translation: axes([m[12], m[13], m[14]]) });
    }
    let t = n.get("translation").map(|v| v.as_f64s::<3>().ok_or("glTF: bad translation")).transpose()?.unwrap_or([0.0; 3]);
    let r = n.get("rotation").map(|v| v.as_f64s::<4>().ok_or("glTF: bad rotation")).transpose()?.unwrap_or([0.0, 0.0, 0.0, 1.0]);
    let s = n.get("scale").map(|v| v.as_f64s::<3>().ok_or("glTF: bad scale")).transpose()?.unwrap_or([1.0; 3]);
    let v = axes([r[0], r[1], r[2]]);
    let q = Quat { w: r[3], x: v.x, y: v.y, z: v.z }.try_normalized().unwrap_or(Quat::IDENTITY);
    let scale = Mat3::diagonal(Vec3::new(s[0], s[2], s[1]));
    Ok(Affine { linear: q.to_mat3().mul_mat(&scale), translation: axes(t) })
}

struct File<'a> {
    j: &'a Json,
    bin: &'a [u8],
}

struct Accessor<'a> {
    data: &'a [u8],
    count: usize,
    stride: usize,
    component: u32,
    components: usize,
    normalized: bool,
}

impl Accessor<'_> {
    fn get(&self, i: usize, c: usize) -> f64 {
        let size = component_size(self.component);
        let at = i * self.stride + c * size;
        let b = &self.data[at..at + size];
        let (v, max) = match self.component {
            5120 => (f64::from(b[0] as i8), 127.0),
            5121 => (f64::from(b[0]), 255.0),
            5122 => (f64::from(i16::from_le_bytes([b[0], b[1]])), 32767.0),
            5123 => (f64::from(u16::from_le_bytes([b[0], b[1]])), 65535.0),
            5125 => (f64::from(u32::from_le_bytes([b[0], b[1], b[2], b[3]])), 4_294_967_295.0),
            _ => (f64::from(f32::from_le_bytes([b[0], b[1], b[2], b[3]])), 1.0),
        };
        if self.normalized && self.component != 5126 { (v / max).max(-1.0) } else { v }
    }

    fn index(&self, i: usize) -> u32 {
        self.get(i, 0) as u32
    }
}

fn component_size(c: u32) -> usize {
    match c {
        5120 | 5121 => 1,
        5122 | 5123 => 2,
        _ => 4,
    }
}

fn texture(f: &File, info: Option<&Json>) -> Result<Option<usize>, String> {
    let Some(info) = info else { return Ok(None) };
    if info.get("texCoord").and_then(Json::as_usize).unwrap_or(0) != 0 {
        return Err("glTF: a texture on a second set of texture coordinates (only TEXCOORD_0 is read)".into());
    }
    let t = info.get("index").and_then(Json::as_usize).ok_or("glTF: a texture reference without an index")?;
    let tex = f.j.get("textures").map(Json::items).unwrap_or(&[]).get(t).ok_or("glTF: no such texture")?;
    Ok(tex.get("source").and_then(Json::as_usize))
}

impl File<'_> {
    fn view(&self, k: usize) -> Result<(&[u8], usize), String> {
        let v = self.j.get("bufferViews").map(Json::items).unwrap_or(&[]).get(k).ok_or_else(|| format!("glTF: no buffer view {k}"))?;
        if v.get("buffer").and_then(Json::as_usize).unwrap_or(0) != 0 {
            return Err("glTF: only buffer 0 (the .glb's binary chunk) is read".into());
        }
        let off = v.get("byteOffset").and_then(Json::as_usize).unwrap_or(0);
        let len = v.get("byteLength").and_then(Json::as_usize).ok_or("glTF: a buffer view without a length")?;
        let data = self.bin.get(off..off + len).ok_or_else(|| format!("glTF: buffer view {k} runs past the binary chunk"))?;
        Ok((data, v.get("byteStride").and_then(Json::as_usize).unwrap_or(0)))
    }

    fn accessor(&self, k: usize) -> Result<Accessor<'_>, String> {
        let a = self.j.get("accessors").map(Json::items).unwrap_or(&[]).get(k).ok_or_else(|| format!("glTF: no accessor {k}"))?;
        if a.get("sparse").is_some() {
            return Err(format!("glTF: accessor {k} is sparse (not read)"));
        }
        let count = a.get("count").and_then(Json::as_usize).ok_or("glTF: an accessor without a count")?;
        let component = a.get("componentType").and_then(Json::as_usize).ok_or("glTF: an accessor without a component type")? as u32;
        if !matches!(component, 5120..=5123 | 5125 | 5126) {
            return Err(format!("glTF: accessor {k}: component type {component}"));
        }
        let components = match a.get("type").and_then(Json::as_str) {
            Some("SCALAR") => 1,
            Some("VEC2") => 2,
            Some("VEC3") => 3,
            Some("VEC4") => 4,
            Some("MAT4") => 16,
            t => return Err(format!("glTF: accessor {k}: type {t:?} (scalars, vectors and 4x4 matrices only)")),
        };
        let view = a.get("bufferView").and_then(Json::as_usize).ok_or_else(|| format!("glTF: accessor {k} has no buffer view"))?;
        let (data, stride) = self.view(view)?;
        let off = a.get("byteOffset").and_then(Json::as_usize).unwrap_or(0);
        let elem = component_size(component) * components;
        let stride = if stride == 0 { elem } else { stride };
        let need = if count == 0 { 0 } else { off + (count - 1) * stride + elem };
        if need > data.len() || stride < elem {
            return Err(format!("glTF: accessor {k} runs past its buffer view"));
        }
        let normalized = a.get("normalized").and_then(Json::as_bool).unwrap_or(false);
        Ok(Accessor { data: &data[off..], count, stride, component, components, normalized })
    }

    fn image(&self, k: usize, im: &Json) -> Result<Image, String> {
        if im.get("uri").is_some() {
            return Err(format!("glTF: image {k} is in a file of its own (only images inside the .glb are read)"));
        }
        let view = im.get("bufferView").and_then(Json::as_usize).ok_or_else(|| format!("glTF: image {k} has no buffer view"))?;
        let (data, _) = self.view(view)?;
        let decoded = if data.starts_with(&[0x89, b'P', b'N', b'G']) {
            decode_png(data)
        } else if data.starts_with(&[0xFF, 0xD8]) {
            decode_jpeg(data)
        } else {
            Err(format!("{:?} (only PNG and JPEG are read)", im.get("mimeType").and_then(Json::as_str).unwrap_or("unknown type")))
        };
        decoded.map_err(|e| format!("glTF: image {k}: {e}"))
    }

    fn material(&self, m: &Json) -> Result<GltfMaterial, String> {
        let d = GltfMaterial::default();
        let pbr = m.get("pbrMetallicRoughness");
        let pbr_f = |key: &str, default: f32| pbr.and_then(|p| p.get(key)).and_then(Json::as_f64).map_or(default, |v| v as f32);
        let ext = |name: &str| m.get("extensions").and_then(|e| e.get(name));
        let base = pbr.and_then(|p| p.get("baseColorFactor")).and_then(Json::as_f64s::<4>).map_or(d.base_color, |c| c.map(|v| v as f32));
        let emissive_factor = m.get("emissiveFactor").and_then(Json::as_f64s::<3>).map_or([0.0; 3], |c| c.map(|v| v as f32));
        let strength = ext("KHR_materials_emissive_strength").and_then(|e| e.get("emissiveStrength")).and_then(Json::as_f64).unwrap_or(1.0) as f32;
        let cutoff = m.get("alphaCutoff").and_then(Json::as_f64).unwrap_or(0.5) as f32;
        let alpha_mode = match m.get("alphaMode").and_then(Json::as_str).unwrap_or("OPAQUE") {
            "OPAQUE" => AlphaMode::Opaque,
            "MASK" => AlphaMode::Mask(cutoff),
            "BLEND" => AlphaMode::Blend,
            other => return Err(format!("glTF: alphaMode {other:?}")),
        };
        let normal = m.get("normalTexture");
        let occlusion = m.get("occlusionTexture");
        let coat = ext("KHR_materials_clearcoat");
        let coat_f = |key: &str| coat.and_then(|c| c.get(key)).and_then(Json::as_f64).unwrap_or(0.0) as f32;
        Ok(GltfMaterial {
            name: m.get("name").and_then(Json::as_str).unwrap_or("").to_string(),
            base_color: base,
            base_color_texture: texture(self, pbr.and_then(|p| p.get("baseColorTexture")))?,
            metallic: pbr_f("metallicFactor", d.metallic),
            roughness: pbr_f("roughnessFactor", d.roughness),
            metallic_roughness_texture: texture(self, pbr.and_then(|p| p.get("metallicRoughnessTexture")))?,
            normal_texture: texture(self, normal)?,
            normal_scale: normal.and_then(|n| n.get("scale")).and_then(Json::as_f64).unwrap_or(1.0) as f32,
            occlusion_texture: texture(self, occlusion)?,
            occlusion_strength: occlusion.and_then(|n| n.get("strength")).and_then(Json::as_f64).unwrap_or(1.0) as f32,
            emissive: emissive_factor.map(|c| c * strength),
            emissive_texture: texture(self, m.get("emissiveTexture"))?,
            alpha_mode,
            double_sided: m.get("doubleSided").and_then(Json::as_bool).unwrap_or(false),
            clearcoat: coat_f("clearcoatFactor"),
            clearcoat_roughness: coat_f("clearcoatRoughnessFactor"),
            transmission: ext("KHR_materials_transmission").and_then(|t| t.get("transmissionFactor")).and_then(Json::as_f64).unwrap_or(0.0) as f32,
        })
    }

    fn primitive(&self, p: &Json, materials: usize) -> Result<Primitive, String> {
        let mode = p.get("mode").and_then(Json::as_usize).unwrap_or(4);
        if mode != 4 {
            return Err(format!("glTF: primitive mode {mode} (only triangles are read)"));
        }
        let attrs = p.get("attributes").ok_or("glTF: a primitive without attributes")?;
        let attr = |name: &str| attrs.get(name).and_then(Json::as_usize).map(|k| self.accessor(k)).transpose();
        let pos = attr("POSITION")?.ok_or("glTF: a primitive without positions")?;
        let normal = attr("NORMAL")?.ok_or("glTF: a primitive without normals (export them)")?;
        let uv = attr("TEXCOORD_0")?;
        let color = attr("COLOR_0")?;
        let n = pos.count;
        if pos.components != 3 || normal.components != 3 || normal.count != n {
            return Err("glTF: positions and normals must be 3-vectors, one each per vertex".into());
        }
        if uv.as_ref().is_some_and(|a| a.components != 2 || a.count != n) || color.as_ref().is_some_and(|a| a.components < 3 || a.count != n) {
            return Err("glTF: texture coordinates or colours do not match the vertices".into());
        }
        let vertices = (0..n)
            .map(|i| {
                let v3 = |a: &Accessor| [a.get(i, 0), a.get(i, 1), a.get(i, 2)];
                MeshVertex {
                    position: f32x3(axes(v3(&pos))),
                    normal: f32x3(axes(v3(&normal)).try_normalize().unwrap_or(Vec3::Z)),
                    color: color.as_ref().map_or([1.0; 3], |c| v3(c).map(|v| v as f32)),
                    uv: uv.as_ref().map_or([0.0; 2], |a| [a.get(i, 0) as f32, a.get(i, 1) as f32]),
                }
            })
            .collect();
        let indices: Vec<u32> = match p.get("indices").and_then(Json::as_usize) {
            Some(k) => {
                let a = self.accessor(k)?;
                if a.components != 1 || !matches!(a.component, 5121 | 5123 | 5125) {
                    return Err("glTF: indices must be unsigned integer scalars".into());
                }
                (0..a.count).map(|i| a.index(i)).collect()
            }
            None => (0..n as u32).collect(),
        };
        if !indices.len().is_multiple_of(3) || indices.iter().any(|&i| i as usize >= n) {
            return Err("glTF: a primitive's indices are not whole triangles of its vertices".into());
        }
        let material = p.get("material").and_then(Json::as_usize);
        if material.is_some_and(|m| m >= materials) {
            return Err("glTF: a primitive names a material that is not there".into());
        }
        if attrs.get("JOINTS_1").is_some() || attrs.get("WEIGHTS_1").is_some() {
            return Err(format!("glTF: more than {INFLUENCES} joints a vertex (JOINTS_1): limit the influences to {INFLUENCES} when exporting"));
        }
        let influences = match (attr("JOINTS_0")?, attr("WEIGHTS_0")?) {
            (None, None) => None,
            (Some(j), Some(w)) => {
                if j.components != INFLUENCES || w.components != INFLUENCES || j.count != n || w.count != n || !matches!(j.component, 5121 | 5123) {
                    return Err("glTF: JOINTS_0 and WEIGHTS_0 must be four unsigned bytes or shorts and four weights per vertex".into());
                }
                Some(
                    (0..n)
                        .map(|i| Influence { joints: std::array::from_fn(|c| j.get(i, c) as u16), weights: std::array::from_fn(|c| w.get(i, c) as f32) })
                        .collect(),
                )
            }
            _ => return Err("glTF: a primitive has joints without weights, or weights without joints".into()),
        };
        Ok(Primitive { mesh: Mesh { vertices, indices }, material, influences })
    }

    fn skin(&self, k: usize, s: &Json, nodes: usize) -> Result<Skin, String> {
        let joints: Vec<usize> = s
            .get("joints")
            .map(Json::items)
            .unwrap_or(&[])
            .iter()
            .map(|j| j.as_usize().filter(|&j| j < nodes).ok_or_else(|| format!("glTF: skin {k} names a joint that is not a node")))
            .collect::<Result<_, _>>()?;
        if joints.is_empty() || joints.len() > crate::skin::MAX_JOINTS {
            return Err(format!("glTF: skin {k} has {} joints (1 ..= {})", joints.len(), crate::skin::MAX_JOINTS));
        }
        let inverse_bind = match s.get("inverseBindMatrices").and_then(Json::as_usize) {
            None => vec![Affine::IDENTITY; joints.len()],
            Some(a) => {
                let a = self.accessor(a)?;
                if a.components != 16 || a.count != joints.len() || a.component != 5126 {
                    return Err(format!("glTF: skin {k}'s inverse bind matrices must be one float 4x4 matrix per joint"));
                }
                (0..a.count)
                    .map(|i| {
                        let m: [f64; 16] = std::array::from_fn(|c| a.get(i, c));
                        let lin = std::array::from_fn(|r| std::array::from_fn(|c| m[4 * c + r]));
                        Affine { linear: axes_mat(lin), translation: axes([m[12], m[13], m[14]]) }
                    })
                    .collect()
            }
        };
        let name = s.get("name").and_then(Json::as_str).unwrap_or("").to_string();
        Ok(Skin { name, joints, inverse_bind })
    }
}

pub fn resample(image: &Image, size: usize) -> Vec<[f32; 4]> {
    let (mut w, mut h) = (image.width.max(1), image.height.max(1));
    let mut px: Vec<[f32; 4]> = (0..w * h)
        .map(|i| {
            let (x, y) = (i % w, i / w);
            let c = |k: usize| image.at(x, y, k.min(image.channels - 1));
            match image.channels {
                1 => [c(0), c(0), c(0), 1.0],
                2 => [c(0), c(0), c(0), c(1)],
                3 => [c(0), c(1), c(2), 1.0],
                _ => [c(0), c(1), c(2), c(3)],
            }
        })
        .collect();
    while w >= 2 * size || h >= 2 * size {
        let (nw, nh) = (if w >= 2 * size { w / 2 } else { w }, if h >= 2 * size { h / 2 } else { h });
        let (fx, fy) = (w / nw, h / nh);
        let mut next = vec![[0.0f32; 4]; nw * nh];
        for y in 0..nh {
            for x in 0..nw {
                let mut acc = [0.0f32; 4];
                for dy in 0..fy {
                    for dx in 0..fx {
                        let p = px[(y * fy + dy) * w + x * fx + dx];
                        for c in 0..4 {
                            acc[c] += p[c];
                        }
                    }
                }
                next[y * nw + x] = acc.map(|a| a / (fx * fy) as f32);
            }
        }
        (w, h, px) = (nw, nh, next);
    }
    if w == size && h == size {
        return px;
    }
    let mut out = Vec::with_capacity(size * size);
    for y in 0..size {
        let sy = ((y as f32 + 0.5) * h as f32 / size as f32 - 0.5).clamp(0.0, (h - 1) as f32);
        let (y0, ty) = (sy.floor() as usize, sy.fract());
        let y1 = (y0 + 1).min(h - 1);
        for x in 0..size {
            let sx = ((x as f32 + 0.5) * w as f32 / size as f32 - 0.5).clamp(0.0, (w - 1) as f32);
            let (x0, tx) = (sx.floor() as usize, sx.fract());
            let x1 = (x0 + 1).min(w - 1);
            let at = |xx: usize, yy: usize| px[yy * w + xx];
            let (a, b, c, d) = (at(x0, y0), at(x1, y0), at(x0, y1), at(x1, y1));
            out.push(std::array::from_fn(|k| (a[k] * (1.0 - tx) + b[k] * tx) * (1.0 - ty) + (c[k] * (1.0 - tx) + d[k] * tx) * ty));
        }
    }
    out
}

#[cfg(test)]
pub(crate) mod tests {
    use super::*;
    use crate::encode_png;

    pub(crate) fn glb(json: &str, bin: &[u8]) -> Vec<u8> {
        let mut j = json.as_bytes().to_vec();
        while !j.len().is_multiple_of(4) {
            j.push(b' ');
        }
        let mut b = bin.to_vec();
        while !b.len().is_multiple_of(4) {
            b.push(0);
        }
        let mut out = Vec::new();
        out.extend(GLB_MAGIC.to_le_bytes());
        out.extend(2u32.to_le_bytes());
        out.extend(((12 + 8 + j.len() + 8 + b.len()) as u32).to_le_bytes());
        out.extend((j.len() as u32).to_le_bytes());
        out.extend(CHUNK_JSON.to_le_bytes());
        out.extend(j);
        out.extend((b.len() as u32).to_le_bytes());
        out.extend(CHUNK_BIN.to_le_bytes());
        out.extend(b);
        out
    }

    fn f32s(v: &[f32]) -> Vec<u8> {
        v.iter().flat_map(|x| x.to_le_bytes()).collect()
    }

    fn triangle_file(node_extra: &str) -> Vec<u8> {
        let pos = f32s(&[0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, -1.0]);
        let nrm = f32s(&[0.0, 1.0, 0.0, 0.0, 1.0, 0.0, 0.0, 1.0, 0.0]);
        let uv = f32s(&[0.0, 1.0, 1.0, 1.0, 0.0, 0.0]);
        let idx: Vec<u8> = [0u16, 1, 2].iter().flat_map(|i| i.to_le_bytes()).chain([0, 0]).collect();
        let png = encode_png(2, 2, &[255, 0, 0, 255, 0, 255, 0, 255, 0, 0, 255, 255, 255, 255, 255, 255]);
        let mut bin = Vec::new();
        for part in [&pos, &nrm, &uv, &idx, &png] {
            bin.extend(part.iter());
        }
        let o = [0, 36, 72, 96, 104];
        let json = format!(
            r#"{{"asset":{{"version":"2.0"}},"scene":0,"scenes":[{{"nodes":[0]}}],
            "nodes":[{{"name":"car","children":[1]}},{{"name":"part","mesh":0{node_extra}}}],
            "meshes":[{{"primitives":[{{"attributes":{{"POSITION":0,"NORMAL":1,"TEXCOORD_0":2}},"indices":3,"material":0}}]}}],
            "materials":[{{"name":"paint","pbrMetallicRoughness":{{"baseColorFactor":[0.5,0.5,0.5,1],"baseColorTexture":{{"index":0}},"metallicFactor":0.25,"roughnessFactor":0.75}},
              "emissiveFactor":[1,0.5,0],"extensions":{{"KHR_materials_emissive_strength":{{"emissiveStrength":4}},"KHR_materials_clearcoat":{{"clearcoatFactor":1,"clearcoatRoughnessFactor":0.03}}}},
              "alphaMode":"MASK","alphaCutoff":0.3}}],
            "textures":[{{"source":0}}],"images":[{{"bufferView":4,"mimeType":"image/png"}}],
            "buffers":[{{"byteLength":{len}}}],
            "bufferViews":[{{"buffer":0,"byteOffset":{},"byteLength":36}},{{"buffer":0,"byteOffset":{},"byteLength":36}},{{"buffer":0,"byteOffset":{},"byteLength":24}},
              {{"buffer":0,"byteOffset":{},"byteLength":6}},{{"buffer":0,"byteOffset":{},"byteLength":{}}}],
            "accessors":[{{"bufferView":0,"componentType":5126,"count":3,"type":"VEC3"}},{{"bufferView":1,"componentType":5126,"count":3,"type":"VEC3"}},
              {{"bufferView":2,"componentType":5126,"count":3,"type":"VEC2"}},{{"bufferView":3,"componentType":5123,"count":3,"type":"SCALAR"}}]}}"#,
            o[0],
            o[1],
            o[2],
            o[3],
            o[4],
            png.len(),
            len = bin.len()
        );
        glb(&json, &bin)
    }

    #[test]
    fn reads_a_mesh_its_material_and_image_in_the_sims_axes() {
        let g = Gltf::parse_glb(&triangle_file("")).unwrap();
        assert_eq!(g.nodes.len(), 2);
        let k = g.find("part").unwrap();
        assert_eq!(g.nodes[k].parent, g.find("car"));
        let p = &g.nodes[k].primitives[0];
        assert_eq!(p.mesh.vertices[2].position, [0.0, 1.0, 0.0]);
        assert_eq!(p.mesh.vertices[0].normal, [0.0, 0.0, 1.0]);
        assert_eq!(p.mesh.vertices[1].uv, [1.0, 1.0]);
        assert_eq!(p.mesh.vertices[0].color, [1.0; 3]);
        assert_eq!(p.mesh.indices, vec![0, 1, 2]);
        assert!(p.mesh.min_normal_agreement() > 0.99);
        let m = &g.materials[p.material.unwrap()];
        assert_eq!((m.name.as_str(), m.metallic, m.roughness, m.base_color_texture), ("paint", 0.25, 0.75, Some(0)));
        assert_eq!(m.emissive, [4.0, 2.0, 0.0]);
        assert_eq!((m.clearcoat, m.clearcoat_roughness), (1.0, 0.03));
        assert_eq!(m.alpha_mode, AlphaMode::Mask(0.3));
        assert_eq!((g.images[0].width, g.images[0].height), (2, 2));
        assert_eq!(g.images[0].at(1, 0, 1), 1.0);
    }

    #[test]
    fn poses_nodes_in_the_sims_axes() {
        let s = std::f64::consts::FRAC_1_SQRT_2;
        let g = Gltf::parse_glb(&triangle_file(&format!(r#","rotation":[0,{s},0,{s}],"translation":[0,0,-2],"scale":[-1,1,1]"#))).unwrap();
        let k = g.find("part").unwrap();
        let w = g.world(k);
        let close = |a: Vec3, b: Vec3| (a - b).length() < 1e-9;
        assert!(close(w.translation, Vec3::new(0.0, 2.0, 0.0)));
        assert!(close(w.linear.mul_vec(Vec3::X), Vec3::new(0.0, -1.0, 0.0)));
        assert!(w.determinant() < 0.0);
        let p = &g.primitives_in(k, &w)[0];
        assert_eq!(p.mesh.indices, vec![0, 2, 1]);
        assert!(p.mesh.min_normal_agreement() > 0.99);
        assert!((vec3(p.mesh.vertices[1].position) - Vec3::new(0.0, 1.0, 0.0)).length() < 1e-6);
        let g2 = Gltf::parse_glb(&triangle_file(r#","matrix":[1,0,0,0, 0,1,0,0, 0,0,1,0, 0,0,-2,1]"#)).unwrap();
        assert!(close(g2.world(g2.find("part").unwrap()).translation, Vec3::new(0.0, 2.0, 0.0)));
        let g3 = Gltf::parse_glb(&triangle_file(&format!(r#","rotation":[0,{s},0,{s}],"scale":[2,2,2]"#))).unwrap();
        let rigid = g3.world(g3.find("part").unwrap()).rigid();
        assert!(close(rigid.rotation.rotate(Vec3::X), Vec3::Y) && close(rigid.rotation.rotate(Vec3::Z), Vec3::Z));
        let back = w.inverse().unwrap().then(&w);
        for v in [Vec3::X, Vec3::Y, Vec3::Z, Vec3::new(0.3, -2.0, 5.0)] {
            assert!(close(back.transform_point(v), v));
        }
    }

    fn skinned_file(extra_attributes: &str, joints_of_far_end: u8) -> Vec<u8> {
        let pos = f32s(&[0.0, 0.0, 0.0, 2.0, 0.0, 0.0, 2.0, 1.0, 0.0, 0.0, 1.0, 0.0]);
        let nrm = f32s(&[0.0, 0.0, 1.0, 0.0, 0.0, 1.0, 0.0, 0.0, 1.0, 0.0, 0.0, 1.0]);
        let joints: Vec<u8> = [0, joints_of_far_end, joints_of_far_end, 0].iter().flat_map(|&j| [j, 0, 0, 0]).collect();
        let weights = f32s(&[1.0, 0.0, 0.0, 0.0, 0.75, 0.25, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0]);
        let idx: Vec<u8> = [0u16, 1, 2, 0, 2, 3].iter().flat_map(|i| i.to_le_bytes()).collect();
        let mut ibm = vec![1.0f32, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0];
        ibm.extend([1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, -1.0, 0.0, 0.0, 1.0]);
        let ibm = f32s(&ibm);
        let mut bin = Vec::new();
        let mut views = Vec::new();
        for part in [&pos, &nrm, &joints, &weights, &idx, &ibm] {
            views.push(format!(r#"{{"buffer":0,"byteOffset":{},"byteLength":{}}}"#, bin.len(), part.len()));
            bin.extend(part.iter());
            bin.resize(bin.len().next_multiple_of(4), 0);
        }
        let json = format!(
            r#"{{"asset":{{"version":"2.0"}},
            "nodes":[{{"name":"arm","mesh":0,"skin":0}},{{"name":"shoulder","children":[2]}},{{"name":"elbow","translation":[1,0,0]}}],
            "skins":[{{"name":"rig","joints":[1,2],"inverseBindMatrices":5}}],
            "meshes":[{{"primitives":[{{"attributes":{{"POSITION":0,"NORMAL":1,"JOINTS_0":2,"WEIGHTS_0":3{extra_attributes}}},"indices":4}}]}}],
            "buffers":[{{"byteLength":{}}}],"bufferViews":[{}],
            "accessors":[{{"bufferView":0,"componentType":5126,"count":4,"type":"VEC3"}},{{"bufferView":1,"componentType":5126,"count":4,"type":"VEC3"}},
              {{"bufferView":2,"componentType":5121,"count":4,"type":"VEC4"}},{{"bufferView":3,"componentType":5126,"count":4,"type":"VEC4"}},
              {{"bufferView":4,"componentType":5123,"count":6,"type":"SCALAR"}},{{"bufferView":5,"componentType":5126,"count":2,"type":"MAT4"}}]}}"#,
            bin.len(),
            views.join(",")
        );
        glb(&json, &bin)
    }

    #[test]
    fn reads_a_skin_its_joints_and_weights_in_the_sims_axes() {
        let g = Gltf::parse_glb(&skinned_file("", 1)).unwrap();
        let arm = g.find("arm").unwrap();
        assert_eq!(g.nodes[arm].skin, Some(0));
        let skin = &g.skins[0];
        assert_eq!((skin.name.as_str(), skin.joints.clone()), ("rig", vec![g.find("shoulder").unwrap(), g.find("elbow").unwrap()]));
        assert!((skin.inverse_bind[1].translation - Vec3::new(-1.0, 0.0, 0.0)).length() < 1e-9);
        let p = &g.nodes[arm].primitives[0];
        let inf = p.influences.as_ref().unwrap();
        assert_eq!(inf[1], Influence { joints: [1, 0, 0, 0], weights: [0.75, 0.25, 0.0, 0.0] });
        assert_eq!(p.mesh.vertices[2].position, [2.0, 0.0, 1.0]);
        let rest = g.skin_pose(0, |k| g.world(k));
        assert!(rest.iter().all(|m| (m.linear.mul_vec(Vec3::new(0.3, 0.7, 1.1)) - Vec3::new(0.3, 0.7, 1.1)).length() < 1e-9 && m.translation.length() < 1e-9));
        let bend = Quat::from_axis_angle(Vec3::Z, std::f64::consts::FRAC_PI_2);
        let elbow = g.find("elbow").unwrap();
        let posed = g.skin_pose(0, |k| if k == elbow { Affine { linear: bend.to_mat3(), translation: Vec3::new(1.0, 0.0, 0.0) } } else { g.world(k) });
        let mesh = crate::skin::SkinnedMesh {
            mesh: p.mesh.clone(),
            influences: inf.clone(),
            joint_count: 2,
            blend: crate::skin::SkinBlend::Linear,
            bounds: (Vec3::new(1.0, 0.0, 0.5), 3.0),
        };
        mesh.check().unwrap();
        let mut out = Vec::new();
        crate::skin::skin_vertices(&mesh, &posed.iter().map(Affine::rigid).collect::<Vec<_>>(), &mut out);
        assert!((vec3(out[2].position) - Vec3::new(1.0, 1.0, 1.0)).length() < 1e-6, "{:?}", out[2].position);
        assert!((vec3(out[1].position) - Vec3::new(1.25, 0.75, 0.0)).length() < 1e-6, "{:?}", out[1].position);
    }

    #[test]
    fn reads_a_skin_as_blender_exports_it_and_bends_it_at_the_elbow() {
        let g = Gltf::parse_glb(include_bytes!("testdata/skinned_arm.glb")).unwrap();
        let arm = g.find("arm").unwrap();
        let skin = g.nodes[arm].skin.expect("the arm is skinned");
        let names: Vec<&str> = g.skins[skin].joints.iter().map(|&j| g.nodes[j].name.as_str()).collect();
        assert_eq!(names, ["upper", "lower"]);
        let rest = g.skin_pose(skin, |k| g.world(k));
        for m in &rest {
            assert!((m.linear.mul_vec(Vec3::new(0.2, -0.4, 0.9)) - Vec3::new(0.2, -0.4, 0.9)).length() < 1e-5 && m.translation.length() < 1e-5, "{m:?}");
        }
        let p = &g.nodes[arm].primitives[0];
        let mesh = crate::skin::SkinnedMesh {
            mesh: p.mesh.clone(),
            influences: p.influences.clone().unwrap(),
            joint_count: 2,
            blend: crate::skin::SkinBlend::DualQuaternion,
            bounds: (Vec3::new(0.3, 0.0, 0.0), 0.7),
        };
        mesh.check().unwrap();
        let elbow = Vec3::new(0.3, 0.0, 0.0);
        let bend = Quat::from_axis_angle(Vec3::Z, std::f64::consts::FRAC_PI_2);
        let lower = g.find("lower").unwrap();
        let about = Affine { linear: bend.to_mat3(), translation: elbow - bend.rotate(elbow) };
        let posed = g.skin_pose(skin, |k| if k == lower { about.then(&g.world(k)) } else { g.world(k) });
        let mut out = Vec::new();
        crate::skin::skin_vertices(&mesh, &posed.iter().map(Affine::rigid).collect::<Vec<_>>(), &mut out);
        for (v, o) in p.mesh.vertices.iter().zip(&out) {
            let (x, at) = (f64::from(v.position[0]), vec3(o.position));
            if x < 0.1 {
                assert!((at - vec3(v.position)).length() < 1e-4, "the upper arm stays: {:?} -> {at:?}", v.position);
            }
            if x > 0.59 {
                assert!((at - Vec3::new(0.3, 0.3, 0.0)).length() < 0.06, "the forearm's end turned up: {:?} -> {at:?}", v.position);
            }
        }
    }

    #[test]
    fn refuses_skins_it_cannot_draw() {
        let e = Gltf::parse_glb(&skinned_file(r#","JOINTS_1":2,"WEIGHTS_1":3"#, 1)).unwrap_err();
        assert!(e.contains("JOINTS_1"), "{e}");
        let e = Gltf::parse_glb(&skinned_file("", 7)).unwrap_err();
        assert!(e.contains("joint 7"), "{e}");
        let e = Gltf::parse_glb(&skinned_file("", 1).replace_json(r#""WEIGHTS_0":3"#, r#""TANGENT_X":3"#)).unwrap_err();
        assert!(e.contains("without weights"), "{e}");
    }

    trait ReplaceJson {
        fn replace_json(&self, from: &str, to: &str) -> Vec<u8>;
    }

    impl ReplaceJson for Vec<u8> {
        fn replace_json(&self, from: &str, to: &str) -> Vec<u8> {
            let len = u32::from_le_bytes(self[12..16].try_into().unwrap()) as usize;
            let json = std::str::from_utf8(&self[20..20 + len]).unwrap().replace(from, to);
            let bin_at = 20 + len;
            let bin_len = u32::from_le_bytes(self[bin_at..bin_at + 4].try_into().unwrap()) as usize;
            glb(&json, &self[bin_at + 8..bin_at + 8 + bin_len])
        }
    }

    #[test]
    fn refuses_what_it_cannot_read() {
        assert!(Gltf::parse_glb(b"not a glb file").is_err());
        let ok = triangle_file("");
        let cut = &ok[..ok.len() - 200];
        assert!(Gltf::parse_glb(cut).is_err());
        for bad in [
            r#"{"asset":{"version":"1.0"}}"#,
            r#"{"asset":{"version":"2.0"},"buffers":[{"uri":"x.bin","byteLength":4}]}"#,
            r#"{"asset":{"version":"2.0"},"nodes":[{"children":[1]},{"children":[0]}]}"#,
            r#"{"asset":{"version":"2.0"},"nodes":[{"mesh":3}]}"#,
        ] {
            assert!(Gltf::parse_glb(&glb(bad, &[])).is_err(), "{bad}");
        }
    }

    #[test]
    fn resampling_keeps_the_average_and_fills_channels() {
        let w = 64;
        let samples: Vec<u16> = (0..w * w).map(|i| if (i % w + i / w) % 2 == 0 { 65535 } else { 0 }).collect();
        let img = Image { width: w, height: w, channels: 1, samples };
        let small = resample(&img, 8);
        assert_eq!(small.len(), 64);
        for t in &small {
            assert!((t[0] - 0.5).abs() < 1e-3 && t[0] == t[2] && t[3] == 1.0);
        }
        let big = resample(&Image { width: 2, height: 1, channels: 3, samples: vec![0, 0, 0, 65535, 65535, 65535] }, 4);
        assert_eq!(big.len(), 16);
        assert!(big[0][0] == 0.0 && big[3][0] == 1.0 && big[1][0] < big[2][0]);
    }
}
