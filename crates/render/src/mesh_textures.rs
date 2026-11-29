use crate::bc::{self, BlockFormat};
use crate::texture::{BlockArray, Rgba8, downsample, srgb_to_linear, srgb8, unorm8};

#[derive(Debug, Clone, PartialEq, Default)]
pub struct MeshTextures {
    pub size: usize,
    pub color: Vec<Vec<Rgba8>>,
    pub orm: Vec<Vec<Rgba8>>,
    pub normal: Vec<Vec<[u8; 2]>>,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct TextureLayers {
    pub color: Option<u16>,
    pub orm: Option<u16>,
    pub normal: Option<u16>,
    pub glow: Option<u16>,
}

impl TextureLayers {
    pub(crate) const fn as_params(self) -> [f32; 3] {
        const fn f(l: Option<u16>) -> f32 {
            match l {
                Some(l) => l as f32,
                None => -1.0,
            }
        }
        [f(self.color), f(self.orm), f(self.normal)]
    }
}

#[derive(Debug, Clone, PartialEq)]
pub struct PackedMeshTextures {
    pub color: BlockArray,
    pub orm: BlockArray,
    pub normal: BlockArray,
}

impl PackedMeshTextures {
    pub fn bytes(&self) -> usize {
        self.color.bytes() + self.orm.bytes() + self.normal.bytes()
    }
}

impl MeshTextures {
    pub const WHITE: Rgba8 = [255, 255, 255, 255];
    pub const NEUTRAL_ORM: Rgba8 = [255, 255, 255, 255];
    pub const FLAT: [u8; 2] = [128, 128];

    pub fn check(&self) -> Result<(), String> {
        if self.size < 4 || !self.size.is_power_of_two() {
            return Err(format!("mesh textures: size {} is not a power of two of at least 4", self.size));
        }
        let n = self.size * self.size;
        let wrong = |slot: &str, lens: Vec<usize>| {
            lens.iter().position(|&l| l != n).map(|k| format!("mesh textures: {slot} layer {k} is not {0} x {0}", self.size))
        };
        let errors = [
            wrong("colour", self.color.iter().map(Vec::len).collect()),
            wrong("orm", self.orm.iter().map(Vec::len).collect()),
            wrong("normal", self.normal.iter().map(Vec::len).collect()),
        ];
        match errors.into_iter().flatten().next() {
            Some(e) => Err(e),
            None => Ok(()),
        }
    }

    pub fn pack(&self) -> Result<PackedMeshTextures, String> {
        self.check()?;
        let size = self.size;
        let stand_in = |t: Rgba8| vec![vec![t; 16]];
        let (color, orm) = (
            if self.color.is_empty() { stand_in(Self::WHITE) } else { self.color.clone() },
            if self.orm.is_empty() { stand_in(Self::NEUTRAL_ORM) } else { self.orm.clone() },
        );
        let normal = if self.normal.is_empty() { vec![vec![Self::FLAT; 16]] } else { self.normal.clone() };
        let side = |layers: usize, stand: bool| if stand && layers == 1 { 4 } else { size };
        let (cs, os, ns) = (side(color.len(), self.color.is_empty()), side(orm.len(), self.orm.is_empty()), side(normal.len(), self.normal.is_empty()));
        let (color, orm, normal) = std::thread::scope(|s| {
            let color: Vec<_> = color.iter().map(|l| s.spawn(move || color_mips(l, cs).iter().enumerate().map(|(k, m)| encode(m, (cs >> k).max(1), bc::encode_bc3)).collect::<Vec<_>>())).collect();
            let orm: Vec<_> = orm.iter().map(|l| s.spawn(move || orm_mips(l, os).iter().enumerate().map(|(k, m)| encode(m, (os >> k).max(1), bc::encode_bc3)).collect::<Vec<_>>())).collect();
            let normal: Vec<_> = normal.iter().map(|l| s.spawn(move || normal_mips(l, ns).iter().enumerate().map(|(k, m)| encode(m, (ns >> k).max(1), bc::encode_bc5)).collect::<Vec<_>>())).collect();
            let join = |jobs: Vec<std::thread::ScopedJoinHandle<'_, Vec<Vec<u8>>>>| jobs.into_iter().map(|j| j.join().expect("mesh texture packing panicked")).collect::<Vec<_>>();
            (join(color), join(orm), join(normal))
        });
        Ok(PackedMeshTextures {
            color: BlockArray { format: BlockFormat::Bc3, size: cs, layers: color },
            orm: BlockArray { format: BlockFormat::Bc3, size: os, layers: orm },
            normal: BlockArray { format: BlockFormat::Bc5, size: ns, layers: normal },
        })
    }
}

fn encode<T: Copy + Send + Sync>(texels: &[T], side: usize, format: fn(&[T], usize) -> Vec<u8>) -> Vec<u8> {
    const TILE: usize = 256;
    if side <= TILE {
        return format(texels, side);
    }
    let tiles = side / TILE;
    let tile_bytes: Vec<Vec<u8>> = std::thread::scope(|s| {
        let jobs: Vec<_> = (0..tiles * tiles)
            .map(|t| {
                let (tx, ty) = (t % tiles, t / tiles);
                s.spawn(move || {
                    let tile: Vec<T> = (0..TILE * TILE).map(|k| texels[(ty * TILE + k / TILE) * side + tx * TILE + k % TILE]).collect();
                    format(&tile, TILE)
                })
            })
            .collect();
        jobs.into_iter().map(|j| j.join().expect("block compression panicked")).collect()
    });
    let (blocks, block_bytes) = (TILE / 4, tile_bytes[0].len() / (TILE / 4 * TILE / 4));
    let row = blocks * block_bytes;
    let mut out = Vec::with_capacity(tile_bytes.len() * tile_bytes[0].len());
    for ty in 0..tiles {
        for by in 0..blocks {
            for tx in 0..tiles {
                out.extend_from_slice(&tile_bytes[ty * tiles + tx][by * row..(by + 1) * row]);
            }
        }
    }
    out
}

fn mips<const N: usize, T>(level: Vec<[f32; N]>, side: usize, encode: impl Fn([f32; N]) -> T) -> Vec<Vec<T>> {
    let mut out = Vec::new();
    let (mut level, mut side) = (level, side);
    loop {
        out.push(level.iter().map(|&t| encode(t)).collect());
        if side == 1 {
            return out;
        }
        level = downsample(&level, side);
        side /= 2;
    }
}

fn color_mips(layer: &[Rgba8], side: usize) -> Vec<Vec<Rgba8>> {
    static TABLES: std::sync::OnceLock<([f32; 256], Vec<u8>)> = std::sync::OnceLock::new();
    const STEPS: usize = 16384;
    let (to_linear, to_srgb) = TABLES.get_or_init(|| {
        (std::array::from_fn(|c| srgb_to_linear(c as u8)), (0..=STEPS).map(|k| srgb8(k as f32 / STEPS as f32)).collect())
    });
    let encode = |v: f32| to_srgb[(v.clamp(0.0, 1.0) * STEPS as f32 + 0.5) as usize];
    let linear = layer.iter().map(|t| [to_linear[usize::from(t[0])], to_linear[usize::from(t[1])], to_linear[usize::from(t[2])], f32::from(t[3]) / 255.0]).collect();
    mips(linear, side, |t| [encode(t[0]), encode(t[1]), encode(t[2]), unorm8(t[3])])
}

fn orm_mips(layer: &[Rgba8], side: usize) -> Vec<Vec<Rgba8>> {
    let linear = layer.iter().map(|t| t.map(|c| f32::from(c) / 255.0)).collect();
    mips(linear, side, |t| t.map(unorm8))
}

pub fn decode_normal(t: [u8; 2]) -> [f32; 3] {
    let (x, y) = (f32::from(t[0]) / 255.0 * 2.0 - 1.0, f32::from(t[1]) / 255.0 * 2.0 - 1.0);
    [x, y, (1.0 - x * x - y * y).max(0.0).sqrt()]
}

pub fn encode_normal(n: [f32; 3]) -> [u8; 2] {
    let len = (n[0] * n[0] + n[1] * n[1] + n[2] * n[2]).sqrt().max(1e-12);
    [unorm8(0.5 + 0.5 * n[0] / len), unorm8(0.5 + 0.5 * n[1] / len)]
}

fn normal_mips(layer: &[[u8; 2]], side: usize) -> Vec<Vec<[u8; 2]>> {
    let vectors = layer.iter().map(|&t| decode_normal(t)).collect();
    mips(vectors, side, encode_normal)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn textures(size: usize) -> MeshTextures {
        let n = size * size;
        MeshTextures {
            size,
            color: vec![vec![[255, 0, 0, 255]; n], vec![[0, 0, 255, 255]; n]],
            orm: vec![vec![[255, 128, 0, 0]; n]],
            normal: vec![vec![MeshTextures::FLAT; n]],
        }
    }

    #[test]
    fn packs_every_layer_with_its_mips() {
        let p = textures(64).pack().unwrap();
        assert_eq!(p.color.layers.len(), 2);
        assert_eq!(p.orm.layers.len(), 1);
        assert_eq!(p.normal.layers.len(), 1);
        for a in [&p.color, &p.orm, &p.normal] {
            assert_eq!(a.size, 64);
            assert_eq!(a.mips(), 7, "64 down to 1");
            for layer in &a.layers {
                for (k, mip) in layer.iter().enumerate() {
                    assert_eq!(mip.len(), bc::image_bytes(a.format, (64 >> k).max(1)));
                }
            }
        }
        let red = bc::decode_bc3(&p.color.layers[0][0], 64);
        assert!(red.iter().all(|t| t[0] > 250 && t[1] < 5 && t[2] < 5), "first colour layer red");
    }

    #[test]
    fn empty_slots_get_a_neutral_stand_in() {
        let t = MeshTextures { size: 32, color: vec![vec![[10, 20, 30, 255]; 1024]], ..Default::default() };
        let p = t.pack().unwrap();
        assert_eq!((p.orm.size, p.orm.layers.len()), (4, 1));
        assert_eq!((p.normal.size, p.normal.layers.len()), (4, 1));
        let n = bc::decode_bc5(&p.normal.layers[0][0], 4);
        assert!(n.iter().all(|t| t[0].abs_diff(128) <= 1 && t[1].abs_diff(128) <= 1), "flat normal: {n:?}");
    }

    #[test]
    fn rejects_bad_sizes() {
        assert!(MeshTextures { size: 48, ..Default::default() }.check().is_err());
        let mut t = textures(16);
        t.orm[0].pop();
        assert!(t.pack().is_err());
    }

    #[test]
    fn colour_mips_average_in_linear_light() {
        let side = 4;
        let layer: Vec<Rgba8> = (0..side * side).map(|k| if k % 2 == 0 { [0, 0, 0, 255] } else { [255, 255, 255, 255] }).collect();
        let m = color_mips(&layer, side);
        assert_eq!(m.len(), 3);
        assert!((186..=190).contains(&m[2][0][0]), "{:?}", m[2][0]);
    }

    #[test]
    fn normal_mips_stay_unit_and_cancel_opposite_tilts() {
        let side = 4;
        let left = encode_normal([-0.6, 0.0, 0.8]);
        let right = encode_normal([0.6, 0.0, 0.8]);
        let layer: Vec<[u8; 2]> = (0..side * side).map(|k| if k % 2 == 0 { left } else { right }).collect();
        let m = normal_mips(&layer, side);
        let last = decode_normal(m[2][0]);
        assert!(last[0].abs() < 0.02 && last[1].abs() < 0.02 && last[2] > 0.99, "{last:?}");
    }

    #[test]
    fn tiled_compression_matches_the_whole_image() {
        let side = 1024;
        let texels: Vec<Rgba8> = (0..side * side).map(|k| [(k % side) as u8, (k / side) as u8, (k * 7 % 251) as u8, (k % 13) as u8]).collect();
        assert_eq!(encode(&texels, side, bc::encode_bc3), bc::encode_bc3(&texels, side));
        let pairs: Vec<[u8; 2]> = texels.iter().map(|t| [t[0], t[2]]).collect();
        assert_eq!(encode(&pairs, side, bc::encode_bc5), bc::encode_bc5(&pairs, side));
    }

    #[test]
    fn layers_as_the_shaders_read_them() {
        let l = TextureLayers { color: Some(3), orm: None, normal: Some(0), glow: Some(1) };
        assert_eq!(l.as_params(), [3.0, -1.0, 0.0]);
    }
}
