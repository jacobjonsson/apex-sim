use crate::atmosphere::{AerialPerspective, Atmosphere, BOTTOM_RADIUS, Scattering, SkyView};
use apex_core::math::Vec3;
use std::f64::consts::PI;
use std::sync::OnceLock;

pub type Rgb = [f64; 3];

pub const SUN_ANGULAR_RADIUS: f64 = 0.004_65;

pub const ENV_SIZE: u32 = 256;

pub const ENV_MIPS: u32 = 6;

const SUN_WHITE: Rgb = [1.0, 0.97, 0.92];

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SkySettings {
    pub sun_elevation: f64,
    pub sun_bearing: f64,
    pub cloud_cover: f64,
    pub visibility: f64,
}

impl Default for SkySettings {
    fn default() -> Self {
        let s = crate::shadow::sun_direction();
        Self { sun_elevation: s.z.asin(), sun_bearing: s.x.atan2(s.y), cloud_cover: 0.25, visibility: 30_000.0 }
    }
}

impl SkySettings {
    pub fn sun_direction(&self) -> Vec3 {
        let (se, ce) = self.sun_elevation.sin_cos();
        let (sb, cb) = self.sun_bearing.sin_cos();
        Vec3::new(sb * ce, cb * ce, se)
    }
}

fn toa_irradiance() -> Rgb {
    static TOA: OnceLock<Rgb> = OnceLock::new();
    *TOA.get_or_init(|| {
        let d = SkySettings::default();
        let t = Atmosphere::with_visibility(d.visibility).transmittance_to_top(BOTTOM_RADIUS, d.sun_direction().z);
        [0, 1, 2].map(|k| PI * SUN_WHITE[k] / t[k])
    })
}

pub const CLOUD_ALTITUDE: f64 = 1_500.0;
pub const CLOUD_PERIOD: f64 = 20_000.0;
pub const CLOUD_MAP_SIZE: usize = 512;
pub const CLOUD_DETAIL: f64 = 6.0;
pub const CLOUD_DETAIL_AMOUNT: f64 = 0.15;
pub const CLOUD_SOFTNESS: f64 = 0.25;
pub const CLOUD_SUN_PROBE: f64 = 250.0;
pub const CLOUD_TAU: f64 = 10.0;
pub const CLOUD_MAX_SLANT: f64 = 1.0 / 0.3;
pub const CLOUD_FADE: [f64; 2] = [30_000.0, 90_000.0];

#[derive(Debug)]
pub struct CloudMap {
    pub size: usize,
    pub texels: Vec<u16>,
}

impl CloudMap {
    pub fn shared() -> &'static Self {
        static MAP: OnceLock<CloudMap> = OnceLock::new();
        MAP.get_or_init(|| Self::generate(CLOUD_MAP_SIZE))
    }

    fn generate(size: usize) -> Self {
        let hash = |x: i64, y: i64, octave: u32| {
            let mut h = (x as u64).wrapping_mul(0x9e37_79b9_7f4a_7c15) ^ (y as u64).wrapping_mul(0xc2b2_ae3d_27d4_eb4f) ^ (u64::from(octave) << 7);
            h ^= h >> 31;
            h = h.wrapping_mul(0xbf58_476d_1ce4_e5b9);
            h ^= h >> 29;
            (h >> 11) as f64 / (1u64 << 53) as f64
        };
        let quintic = |t: f64| t * t * t * (t * (t * 6.0 - 15.0) + 10.0);
        let mut v = vec![0.0f64; size * size];
        let mut amplitude = 1.0;
        for octave in 0..6u32 {
            let cells = 8i64 << octave;
            let scale = cells as f64 / size as f64;
            for y in 0..size {
                for x in 0..size {
                    let (fx, fy) = (x as f64 * scale, y as f64 * scale);
                    let (ix, iy) = (fx.floor() as i64, fy.floor() as i64);
                    let (tx, ty) = (quintic(fx - ix as f64), quintic(fy - iy as f64));
                    let c = |dx: i64, dy: i64| hash((ix + dx).rem_euclid(cells), (iy + dy).rem_euclid(cells), octave);
                    let a = c(0, 0) + (c(1, 0) - c(0, 0)) * tx;
                    let b = c(0, 1) + (c(1, 1) - c(0, 1)) * tx;
                    v[y * size + x] += amplitude * (a + (b - a) * ty);
                }
            }
            amplitude *= 0.5;
        }
        let (lo, hi) = v.iter().fold((f64::MAX, f64::MIN), |(l, h), &x| (l.min(x), h.max(x)));
        let texels = v.iter().map(|&x| ((x - lo) / (hi - lo) * 65535.0).round() as u16).collect();
        Self { size, texels }
    }

    pub fn sample(&self, u: f64, v: f64) -> f64 {
        let n = self.size as f64;
        let (fx, fy) = (u * n - 0.5, v * n - 0.5);
        let (x0, y0) = (fx.floor(), fy.floor());
        let (tx, ty) = (fx - x0, fy - y0);
        let at = |x: f64, y: f64| {
            let m = self.size as i64;
            let (x, y) = ((x as i64).rem_euclid(m) as usize, (y as i64).rem_euclid(m) as usize);
            f64::from(self.texels[y * self.size + x]) / 65535.0
        };
        let a = at(x0, y0) + (at(x0 + 1.0, y0) - at(x0, y0)) * tx;
        let b = at(x0, y0 + 1.0) + (at(x0 + 1.0, y0 + 1.0) - at(x0, y0 + 1.0)) * tx;
        a + (b - a) * ty
    }

    pub fn mips(&self) -> Vec<Vec<u16>> {
        let mut levels = vec![self.texels.clone()];
        let mut n = self.size;
        while n > 1 {
            let prev = levels.last().expect("level 0");
            let m = n / 2;
            let next = (0..m * m)
                .map(|i| {
                    let (x, y) = (2 * (i % m), 2 * (i / m));
                    let s: u32 = [(0, 0), (1, 0), (0, 1), (1, 1)].iter().map(|&(dx, dy)| u32::from(prev[(y + dy) * n + x + dx])).sum();
                    ((s + 2) / 4) as u16
                })
                .collect();
            levels.push(next);
            n = m;
        }
        levels
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Clouds {
    pub cover: f64,
    pub threshold: f64,
    pub offset: [f64; 2],
    pub sun: Vec3,
    pub sun_light: Rgb,
    pub ambient: Rgb,
    pub mean_sun: f64,
}

impl Clouds {
    pub fn new(cover: f64, sun: Vec3, sun_light: Rgb, ambient: Rgb) -> Self {
        let cover = cover.clamp(0.0, 1.0);
        let map = CloudMap::shared();
        let mut c = Self { cover, threshold: 2.0, offset: [0.0; 2], sun, sun_light, ambient, mean_sun: 1.0 };
        if cover <= 0.0 {
            return c;
        }
        let n = 64;
        let mut values: Vec<f64> = (0..n * n).map(|i| map.sample((i % n) as f64 / n as f64, (i / n) as f64 / n as f64)).collect();
        values.sort_by(f64::total_cmp);
        let q = values[(((1.0 - cover) * values.len() as f64) as usize).min(values.len() - 1)];
        c.threshold = q - 0.196 * CLOUD_SOFTNESS;
        let around = |i: usize| {
            let (u, v) = ((i % n) as f64 / n as f64, (i / n) as f64 / n as f64);
            (-2..=2)
                .flat_map(|dy| (-2..=2).map(move |dx| (dx, dy)))
                .map(|(dx, dy)| map.sample(u + f64::from(dx) * 0.004, v + f64::from(dy) * 0.004))
                .fold(f64::MIN, f64::max)
        };
        let clearest = (0..n * n).min_by(|&a, &b| around(a).total_cmp(&around(b))).unwrap_or(0);
        let gap = [(clearest % n) as f64 / n as f64 * CLOUD_PERIOD, (clearest / n) as f64 / n as f64 * CLOUD_PERIOD];
        let through = c.sun_point([0.0, 0.0], 0.0);
        c.offset = [through[0] - gap[0], through[1] - gap[1]];
        let m = 128;
        let sum: f64 = (0..m * m)
            .map(|i| c.sun_transmittance_at([(i % m) as f64 / m as f64 * CLOUD_PERIOD, (i / m) as f64 / m as f64 * CLOUD_PERIOD]))
            .sum();
        c.mean_sun = sum / (m * m) as f64;
        c
    }

    fn sun_point(&self, p: [f64; 2], z: f64) -> [f64; 2] {
        let k = (CLOUD_ALTITUDE - z) / self.sun.z.max(0.05);
        [p[0] + self.sun.x * k, p[1] + self.sun.y * k]
    }

    pub fn density(&self, p: [f64; 2]) -> f64 {
        if self.cover <= 0.0 {
            return 0.0;
        }
        let map = CloudMap::shared();
        let (u, v) = ((p[0] - self.offset[0]) / CLOUD_PERIOD, (p[1] - self.offset[1]) / CLOUD_PERIOD);
        let base = map.sample(u, v);
        let detail = map.sample(u * CLOUD_DETAIL + 0.37, v * CLOUD_DETAIL + 0.71);
        smoothstep(self.threshold, self.threshold + CLOUD_SOFTNESS, base + CLOUD_DETAIL_AMOUNT * (detail - 0.5))
    }

    pub fn sun_transmittance(&self, p: [f64; 2], z: f64) -> f64 {
        if self.sun.z <= 0.0 {
            return 1.0;
        }
        self.sun_transmittance_at(self.sun_point(p, z))
    }

    fn sun_transmittance_at(&self, on_layer: [f64; 2]) -> f64 {
        let slant = (1.0 / self.sun.z.max(1e-3)).min(CLOUD_MAX_SLANT);
        (-self.density(on_layer) * CLOUD_TAU * slant).exp()
    }

    pub fn shade(&self, atmosphere: &Atmosphere, clear: Rgb, eye: [f64; 2], dir: Vec3) -> (Rgb, f64) {
        if self.cover <= 0.0 || dir.z <= 0.0 {
            return (clear, 1.0);
        }
        let t = layer_distance(dir.z);
        let p = [eye[0] + dir.x * t, eye[1] + dir.y * t];
        let tau = self.density(p) * CLOUD_TAU;
        let alpha = (1.0 - (-tau * (1.0 / dir.z).min(CLOUD_MAX_SLANT)).exp()) * (1.0 - smoothstep(CLOUD_FADE[0], CLOUD_FADE[1], t));
        let flat = Vec3::new(self.sun.x, self.sun.y, 0.0).try_normalize().unwrap_or(Vec3::X);
        let shading = self.density([p[0] + flat.x * CLOUD_SUN_PROBE, p[1] + flat.y * CLOUD_SUN_PROBE]);
        let light = self.light(tau, shading, dir);
        let through = atmosphere.transmittance_over(t, CLOUD_ALTITUDE);
        let c = [0, 1, 2].map(|k| clear[k] * (1.0 - alpha * through[k]) + alpha * through[k] * light[k]);
        (c, 1.0 - alpha)
    }

    fn light(&self, tau: f64, shading: f64, dir: Vec3) -> Rgb {
        let cos_sun = dir.dot(self.sun);
        let base = 0.1 + 0.5 * (-0.15 * tau).exp();
        let side = 0.25 + 0.65 * (0.5 - 0.5 * cos_sun);
        let low = (1.0 - dir.z).powi(2);
        let shade = 0.45 + 0.55 * (-1.5 * shading).exp();
        let g: f64 = 0.7;
        let forward = (1.0 - g * g) / (1.0 + g * g - 2.0 * g * cos_sun).powf(1.5);
        let silver = 0.08 * forward * (-0.3 * tau).exp();
        let k = (base + (side - base) * low) * shade + silver;
        [0, 1, 2].map(|c| self.sun_light[c] / PI * k + self.ambient[c] * 0.7)
    }
}

pub fn layer_distance(mu: f64) -> f64 {
    let r = BOTTOM_RADIUS;
    let c = CLOUD_ALTITUDE * (2.0 * r + CLOUD_ALTITUDE);
    let rm = r * mu.max(0.0);
    c / (rm + (rm * rm + c).sqrt())
}

#[derive(Debug, Clone)]
pub struct Sky {
    pub settings: SkySettings,
    pub sun: Vec3,
    pub atmosphere: Atmosphere,
    pub sun_irradiance: Rgb,
    pub ground_albedo: Rgb,
    pub view: SkyView,
    pub aerial: AerialPerspective,
    pub clouds: Clouds,
    sky_up: Rgb,
    ground: Rgb,
}

impl Default for Sky {
    fn default() -> Self {
        Self::new(&SkySettings::default())
    }
}

impl Sky {
    pub fn new(settings: &SkySettings) -> Self {
        let sun = settings.sun_direction();
        let atmosphere = Atmosphere::with_visibility(settings.visibility);
        let scattering = Scattering::new(&atmosphere, sun);
        let toa = toa_irradiance();
        let times = |c: Rgb| [0, 1, 2].map(|k| c[k] * toa[k]);
        let sun_irradiance = times(scattering.sun_transmittance(0.0));
        let mut view = SkyView::build(&scattering);
        view.table.texels.iter_mut().for_each(|t| *t = times(*t));
        let mut aerial = AerialPerspective::build(&scattering);
        aerial.texels.iter_mut().for_each(|t| *t = times(*t));
        let clear_up = hemisphere_irradiance(|d| view.radiance(d));
        let clouds =
            Clouds::new(settings.cloud_cover, sun, times(scattering.sun_transmittance(CLOUD_ALTITUDE)), clear_up.map(|e| e / PI));
        let mut sky = Self {
            settings: *settings,
            sun,
            atmosphere,
            sun_irradiance,
            ground_albedo: [0.07, 0.09, 0.05],
            view,
            aerial,
            clouds,
            sky_up: [0.0; 3],
            ground: [0.0; 3],
        };
        sky.sky_up = hemisphere_irradiance(|d| sky.sky_above(d));
        let sun_on_ground = sky.sun.z.max(0.0) * sky.clouds.mean_sun;
        sky.ground = [0, 1, 2].map(|k| sky.ground_albedo[k] * (sky.sun_irradiance[k] * sun_on_ground + sky.sky_up[k]) / PI);
        sky
    }

    pub fn radiance(&self, dir: Vec3) -> Rgb {
        let above = smoothstep(-0.035, 0.0, dir.z);
        if above <= 0.0 {
            return self.ground;
        }
        let horizon = Vec3::new(dir.x, dir.y, dir.z.max(0.0)).try_normalize().unwrap_or(Vec3::Z);
        lerp(self.ground, self.sky_above(horizon), above)
    }

    fn sky_above(&self, dir: Vec3) -> Rgb {
        let clear = self.view.radiance(dir);
        self.clouds.shade(&self.atmosphere, clear, [0.0, 0.0], dir).0
    }

    pub fn sky_irradiance_up(&self) -> Rgb {
        self.sky_up
    }

    pub fn ground_radiance(&self) -> Rgb {
        self.ground
    }

    pub fn sun_radiance(&self) -> Rgb {
        let solid_angle = PI * SUN_ANGULAR_RADIUS * SUN_ANGULAR_RADIUS;
        scale(self.sun_irradiance, 1.0 / solid_angle)
    }
}

fn hemisphere_irradiance(f: impl Fn(Vec3) -> Rgb) -> Rgb {
    let (nt, np) = (48, 96);
    let mut e = [0.0; 3];
    for i in 0..nt {
        let mu = (i as f64 + 0.5) / nt as f64;
        let s = (1.0 - mu * mu).sqrt();
        for j in 0..np {
            let phi = (j as f64 + 0.5) / np as f64 * std::f64::consts::TAU;
            e = add(e, scale(f(Vec3::new(s * phi.cos(), s * phi.sin(), mu)), mu));
        }
    }
    scale(e, std::f64::consts::TAU / (nt * np) as f64)
}

#[derive(Debug, Clone)]
pub struct EnvMap {
    pub size: u32,
    pub mips: u32,
    pub texels: Vec<Vec<[f32; 3]>>,
    pub sh: [[f32; 3]; 9],
}

impl EnvMap {
    pub fn build(sky: &Sky, size: u32, mips: u32) -> Self {
        Self::build_from(&|d| sky.radiance(d), size, mips)
    }

    pub fn build_from(radiance: &(impl Fn(Vec3) -> Rgb + Sync), size: u32, mips: u32) -> Self {
        let mips = mips.clamp(1, size.max(1).ilog2() + 1);
        let mut texels = vec![Vec::new(); (6 * mips) as usize];
        std::thread::scope(|scope| {
            let handles: Vec<_> = (0..6)
                .map(|face| {
                    scope.spawn(move || {
                        (0..mips)
                            .map(|mip| {
                                let n = (size >> mip).max(1);
                                let roughness = if mips > 1 { f64::from(mip) / f64::from(mips - 1) } else { 0.0 };
                                let samples = match mip {
                                    0 => 1,
                                    1 => 32,
                                    _ => 64,
                                };
                                let mut out = Vec::with_capacity((n * n) as usize);
                                for y in 0..n {
                                    for x in 0..n {
                                        let d = texel_direction(face, x, y, n);
                                        let c = prefilter(radiance, d, roughness, samples);
                                        out.push(c.map(|v| v as f32));
                                    }
                                }
                                out
                            })
                            .collect::<Vec<_>>()
                    })
                })
                .collect();
            for (face, h) in handles.into_iter().enumerate() {
                for (mip, data) in h.join().expect("prefilter thread").into_iter().enumerate() {
                    texels[mip + face * mips as usize] = data;
                }
            }
        });
        let sh = irradiance_sh(radiance);
        Self { size, mips, texels, sh }
    }

    pub fn mip(&self, face: u32, mip: u32) -> &[[f32; 3]] {
        &self.texels[(mip + face * self.mips) as usize]
    }

    pub fn diffuse(&self, n: Vec3) -> Rgb {
        let y = sh_basis(n);
        let mut c = [0.0; 3];
        for (yi, ci) in y.iter().zip(&self.sh) {
            for k in 0..3 {
                c[k] += yi * f64::from(ci[k]);
            }
        }
        c
    }
}

pub fn texel_direction(face: u32, x: u32, y: u32, n: u32) -> Vec3 {
    let u = 2.0 * (f64::from(x) + 0.5) / f64::from(n) - 1.0;
    let v = 2.0 * (f64::from(y) + 0.5) / f64::from(n) - 1.0;
    face_direction(face, u, v)
}

fn face_direction(face: u32, u: f64, v: f64) -> Vec3 {
    let d = match face {
        0 => Vec3::new(1.0, -v, -u),
        1 => Vec3::new(-1.0, -v, u),
        2 => Vec3::new(u, 1.0, v),
        3 => Vec3::new(u, -1.0, -v),
        4 => Vec3::new(u, -v, 1.0),
        _ => Vec3::new(-u, -v, -1.0),
    };
    d.try_normalize().unwrap_or(Vec3::Z)
}

pub fn direction_face(d: Vec3) -> (u32, f64, f64) {
    let (ax, ay, az) = (d.x.abs(), d.y.abs(), d.z.abs());
    if ax >= ay && ax >= az {
        if d.x > 0.0 { (0, -d.z / ax, -d.y / ax) } else { (1, d.z / ax, -d.y / ax) }
    } else if ay >= az {
        if d.y > 0.0 { (2, d.x / ay, d.z / ay) } else { (3, d.x / ay, -d.z / ay) }
    } else if d.z > 0.0 {
        (4, d.x / az, -d.y / az)
    } else {
        (5, -d.x / az, -d.y / az)
    }
}

fn prefilter(radiance: &impl Fn(Vec3) -> Rgb, n: Vec3, roughness: f64, samples: u32) -> Rgb {
    if samples <= 1 || roughness <= 0.0 {
        return radiance(n);
    }
    let a = roughness * roughness;
    let helper = if n.z.abs() < 0.999 { Vec3::Z } else { Vec3::X };
    let t = helper.cross(n).try_normalize().unwrap_or(Vec3::X);
    let b = n.cross(t);
    let mut sum = [0.0; 3];
    let mut weight = 0.0;
    for i in 0..samples {
        let (e1, e2) = (f64::from(i) / f64::from(samples), radical_inverse(i));
        let phi = std::f64::consts::TAU * e1;
        let cos_t = ((1.0 - e2) / (1.0 + (a * a - 1.0) * e2)).sqrt();
        let sin_t = (1.0 - cos_t * cos_t).max(0.0).sqrt();
        let h = t * (sin_t * phi.cos()) + b * (sin_t * phi.sin()) + n * cos_t;
        let l = h * (2.0 * h.dot(n)) - n;
        let ndl = l.dot(n);
        if ndl > 0.0 {
            sum = add(sum, scale(radiance(l), ndl));
            weight += ndl;
        }
    }
    if weight > 0.0 { scale(sum, 1.0 / weight) } else { radiance(n) }
}

fn radical_inverse(i: u32) -> f64 {
    f64::from(i.reverse_bits()) / 4_294_967_296.0
}

fn sh_basis(d: Vec3) -> [f64; 9] {
    let (x, y, z) = (d.x, d.y, d.z);
    [
        0.282_095,
        0.488_603 * y,
        0.488_603 * z,
        0.488_603 * x,
        1.092_548 * x * y,
        1.092_548 * y * z,
        0.315_392 * (3.0 * z * z - 1.0),
        1.092_548 * x * z,
        0.546_274 * (x * x - y * y),
    ]
}

fn irradiance_sh(radiance: &impl Fn(Vec3) -> Rgb) -> [[f32; 3]; 9] {
    let (nt, np) = (96, 192);
    let mut l = [[0.0f64; 3]; 9];
    let d_omega = 2.0 / nt as f64 * std::f64::consts::TAU / np as f64;
    for i in 0..nt {
        let mu = -1.0 + 2.0 * (i as f64 + 0.5) / nt as f64;
        let s = (1.0 - mu * mu).sqrt();
        for j in 0..np {
            let phi = (j as f64 + 0.5) / np as f64 * std::f64::consts::TAU;
            let d = Vec3::new(s * phi.cos(), s * phi.sin(), mu);
            let c = radiance(d);
            for (lk, y) in l.iter_mut().zip(sh_basis(d)) {
                for k in 0..3 {
                    lk[k] += c[k] * y * d_omega;
                }
            }
        }
    }
    let band = |i: usize| match i {
        0 => 1.0,
        1..=3 => 2.0 / 3.0,
        _ => 0.25,
    };
    std::array::from_fn(|i| l[i].map(|v| (v * band(i)) as f32))
}

fn add(a: Rgb, b: Rgb) -> Rgb {
    [a[0] + b[0], a[1] + b[1], a[2] + b[2]]
}

fn scale(a: Rgb, s: f64) -> Rgb {
    a.map(|v| v * s)
}

fn lerp(a: Rgb, b: Rgb, t: f64) -> Rgb {
    [0, 1, 2].map(|k| a[k] + (b[k] - a[k]) * t)
}

fn smoothstep(e0: f64, e1: f64, x: f64) -> f64 {
    let t = ((x - e0) / (e1 - e0)).clamp(0.0, 1.0);
    t * t * (3.0 - 2.0 * t)
}

pub fn f16_bits(x: f32) -> u16 {
    if x.is_nan() {
        return 0x7e00;
    }
    let x = x.clamp(-65504.0, 65504.0);
    let b = x.to_bits();
    let sign = ((b >> 16) & 0x8000) as u16;
    let e = ((b >> 23) & 0xff) as i32;
    let m = b & 0x007f_ffff;
    let e16 = e - 127 + 15;
    let round = |value: u32, shift: u32| {
        let kept = value >> shift;
        let rem = value & ((1 << shift) - 1);
        let half = 1 << (shift - 1);
        if rem > half || (rem == half && kept & 1 == 1) { kept + 1 } else { kept }
    };
    if e16 <= 0 {
        if e16 < -10 {
            return sign;
        }
        return sign | round(m | 0x0080_0000, (14 - e16) as u32) as u16;
    }
    sign | round(((e16 as u32) << 23) | m, 13) as u16
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn half_floats_round_correctly() {
        assert_eq!(f16_bits(0.0), 0);
        assert_eq!(f16_bits(1.0), 0x3c00);
        assert_eq!(f16_bits(0.5), 0x3800);
        assert_eq!(f16_bits(-2.0), 0xc000);
        assert_eq!(f16_bits(65504.0), 0x7bff);
        assert_eq!(f16_bits(1e9), 0x7bff, "clamped, not infinite");
        assert_eq!(f16_bits(2f32.powi(-24)), 0x0001);
        assert_eq!(f16_bits(2f32.powi(-14) - 2f32.powi(-24)), 0x03ff);
        assert_eq!(f16_bits(1.0 + 2f32.powi(-11)), 0x3c00);
        assert_eq!(f16_bits(1.0 + 3.0 * 2f32.powi(-11)), 0x3c02);
        assert_eq!(f16_bits(0.1), 0x2e66);
    }

    #[test]
    fn cube_faces_round_trip_like_the_hardware() {
        for face in 0..6 {
            for (x, y) in [(0, 0), (3, 1), (7, 7), (2, 6)] {
                let d = texel_direction(face, x, y, 8);
                assert!((d.length() - 1.0).abs() < 1e-12);
                let (f, u, v) = direction_face(d);
                assert_eq!(f, face);
                let (fx, fy) = ((u + 1.0) * 4.0 - 0.5, (v + 1.0) * 4.0 - 0.5);
                assert!((fx - f64::from(x)).abs() < 1e-9 && (fy - f64::from(y)).abs() < 1e-9, "face {face} ({x}, {y}): {fx} {fy}");
            }
        }
        assert!(texel_direction(4, 4, 4, 9).z > 0.999);
        assert!(texel_direction(0, 4, 4, 9).x > 0.999);
        assert!(texel_direction(3, 4, 4, 9).y < -0.999);
    }

    fn lum(c: Rgb) -> f64 {
        0.2126 * c[0] + 0.7152 * c[1] + 0.0722 * c[2]
    }

    fn clear() -> Sky {
        Sky::new(&SkySettings { cloud_cover: 0.0, ..SkySettings::default() })
    }

    #[test]
    fn the_sky_is_blue_above_and_brightest_round_the_sun() {
        let sky = clear();
        let up = sky.radiance(Vec3::Z);
        let away = Vec3::new(-sky.sun.x, -sky.sun.y, 0.05).try_normalize().unwrap();
        let horizon = sky.radiance(away);
        assert!(up[2] > up[1] && up[1] > up[0], "zenith {up:?}");
        assert!(lum(horizon) > lum(up), "the horizon is brighter: {horizon:?} vs {up:?}");
        let near_sun = sky.radiance((sky.sun + Vec3::new(0.0, 0.0, 0.03)).try_normalize().unwrap());
        assert!(lum(near_sun) > 3.0 * lum(up), "aureole {near_sun:?}");
        let down = sky.radiance(-Vec3::Z);
        assert!(lum(down) < 0.6 * lum(horizon), "ground {down:?}");
        let e_sky = lum(sky.sky_irradiance_up());
        let e_sun = lum(sky.sun_irradiance) * sky.sun.z;
        let ratio = e_sky / e_sun;
        assert!((0.12..0.35).contains(&ratio), "sky / sun irradiance {ratio}");
        assert!((0.08..0.25).contains(&lum(up)), "zenith {}", lum(up));
    }

    #[test]
    fn the_midday_sun_is_the_white_point_and_lower_suns_are_dimmer_and_warmer() {
        let sky = clear();
        for (e, w) in sky.sun_irradiance.iter().zip(SUN_WHITE) {
            assert!((e - PI * w).abs() < 1e-3, "{:?}", sky.sun_irradiance);
        }
        let low = Sky::new(&SkySettings { sun_elevation: 8f64.to_radians(), cloud_cover: 0.0, ..SkySettings::default() });
        let (s, l) = (sky.sun_irradiance, low.sun_irradiance);
        assert!(lum(l) < 0.75 * lum(s), "{l:?} vs {s:?}");
        assert!(l[2] / l[0] < 0.8 * s[2] / s[0], "warmer: {l:?} vs {s:?}");
        assert!(lum(low.sky_irradiance_up()) < lum(sky.sky_irradiance_up()));
        let hazy = Sky::new(&SkySettings { visibility: 8_000.0, cloud_cover: 0.0, ..SkySettings::default() });
        assert!(lum(hazy.sun_irradiance) < 0.95 * lum(s));
        assert!(lum(hazy.sky_irradiance_up()) > lum(sky.sky_irradiance_up()));
        let (h, c) = (hazy.radiance(Vec3::Z), sky.radiance(Vec3::Z));
        assert!(h[0] / h[2] > c[0] / c[2], "hazy zenith {h:?} vs {c:?}");
        let east = SkySettings { sun_elevation: 0.0, sun_bearing: PI / 2.0, ..SkySettings::default() }.sun_direction();
        assert!((east.x - 1.0).abs() < 1e-12 && east.y.abs() < 1e-12);
        let d = SkySettings::default().sun_direction();
        assert!((d - crate::shadow::sun_direction()).length() < 1e-12);
    }

    #[test]
    fn clouds_cover_their_share_and_let_the_origin_sun_through() {
        let sky = Sky::default();
        let c = &sky.clouds;
        let n = 200;
        let at = |i: usize, step: f64| [(i % n) as f64 * step, (i / n) as f64 * step];
        let covered = (0..n * n).filter(|&i| c.density(at(i, CLOUD_PERIOD / n as f64)) > 0.1).count() as f64 / (n * n) as f64;
        assert!((covered - c.cover).abs() < 0.05, "covered {covered} of the map for cover {}", c.cover);
        assert!(c.sun_transmittance([0.0, 0.0], 0.0) > 0.99);
        let shaded = (0..n * n).map(|i| c.sun_transmittance(at(i, 100.0), 0.0)).fold(1.0f64, f64::min);
        assert!(shaded < 0.01, "{shaded}");
        assert!((0.6..0.9).contains(&c.mean_sun), "{}", c.mean_sun);
        let clear_sky = clear();
        let mut cloudy = None;
        let mut blue = None;
        for i in 0..2000 {
            let a = f64::from(i) * 0.137;
            let r = 1.6 * f64::from(i) / 2000.0;
            let d = Vec3::new(r * a.cos(), r * a.sin(), 1.0).try_normalize().unwrap();
            let (_, through) = c.shade(&sky.atmosphere, [0.0; 3], [0.0, 0.0], d);
            if through < 0.01 {
                cloudy = Some(d);
            } else if through > 0.999 {
                blue = Some(d);
            }
        }
        let (cloudy, blue) = (cloudy.expect("a cloud"), blue.expect("a gap"));
        let (s, b) = (sky.radiance(cloudy), clear_sky.radiance(cloudy));
        assert!(s[0] / s[2] > 1.25 * b[0] / b[2], "cloud {s:?} vs clear {b:?}");
        assert!(lum(s) > lum(b), "a cloud is brighter than the blue: {s:?} vs {b:?}");
        let (s, b) = (sky.radiance(blue), clear_sky.radiance(blue));
        assert!((0..3).all(|k| (s[k] - b[k]).abs() < 1e-9), "{s:?} vs {b:?}");
        let none = Clouds::new(0.0, sky.sun, [1.0; 3], [0.1; 3]);
        assert_eq!(none.density([123.0, 456.0]), 0.0);
        assert_eq!(none.shade(&sky.atmosphere, [0.2; 3], [0.0; 2], Vec3::Z), ([0.2; 3], 1.0));
    }

    #[test]
    fn the_cloud_map_wraps_and_its_mips_average() {
        let map = CloudMap::shared();
        for (u, v) in [(0.1, 0.2), (0.999, 0.5), (0.0, 0.0)] {
            assert!((map.sample(u, v) - map.sample(u + 1.0, v - 2.0)).abs() < 1e-12);
        }
        let n = map.size;
        let diff = |a: usize, b: usize| (0..n).map(|y| (f64::from(map.texels[y * n + a]) - f64::from(map.texels[y * n + b])).abs()).sum::<f64>();
        assert!(diff(n - 1, 0) < 2.0 * diff(0, 1), "{} vs {}", diff(n - 1, 0), diff(0, 1));
        let mips = map.mips();
        assert_eq!(mips.len(), 10);
        assert_eq!(mips[9].len(), 1);
        let mean = map.texels.iter().map(|&t| f64::from(t)).sum::<f64>() / map.texels.len() as f64;
        assert!((f64::from(mips[9][0]) - mean).abs() < 2.0);
    }

    #[test]
    fn irradiance_harmonics_match_a_direct_integral() {
        let env = EnvMap { size: 1, mips: 1, texels: Vec::new(), sh: irradiance_sh(&|_| [0.5; 3]) };
        for n in [Vec3::Z, -Vec3::Z, Vec3::X, Vec3::new(0.3, -0.5, 0.8).try_normalize().unwrap()] {
            let c = env.diffuse(n);
            assert!(c.iter().all(|&v| (v - 0.5).abs() < 0.01), "{n:?}: {c:?}");
        }
        let sky = Sky::default();
        let env = EnvMap { size: 1, mips: 1, texels: Vec::new(), sh: irradiance_sh(&|d| sky.radiance(d)) };
        let direct = sky.sky_irradiance_up().map(|v| v / std::f64::consts::PI);
        let sh = env.diffuse(Vec3::Z);
        for k in 0..3 {
            assert!((sh[k] - direct[k]).abs() < 0.06 * direct[k], "channel {k}: SH {} vs integral {}", sh[k], direct[k]);
        }
        assert!(env.diffuse(-Vec3::Z)[1] < 0.8 * sh[1], "{:?} vs {sh:?}", env.diffuse(-Vec3::Z));
    }

    #[test]
    fn prefiltered_mips_blur_the_sky_towards_its_average() {
        let sky = clear();
        let env = EnvMap::build(&sky, 16, 4);
        assert_eq!(env.texels.len(), 24);
        assert_eq!(env.mip(4, 0).len(), 256);
        assert_eq!(env.mip(4, 3).len(), 4);
        let d = texel_direction(4, 5, 9, 16);
        let c = sky.radiance(d);
        let m = env.mip(4, 0)[9 * 16 + 5];
        assert!((0..3).all(|k| (f64::from(m[k]) - c[k]).abs() < 1e-6));
        let (face, u, v) = direction_face(sky.sun);
        let at = |mip: u32| {
            let n = 16 >> mip;
            let x = (((u + 1.0) * 0.5 * f64::from(n)) as u32).min(n - 1);
            let y = (((v + 1.0) * 0.5 * f64::from(n)) as u32).min(n - 1);
            env.mip(face, mip)[(y * n + x) as usize][1]
        };
        assert!(at(3) < at(0), "sun side {} -> {}", at(0), at(3));
        let down = |mip: u32| {
            let n = 16 >> mip;
            env.mip(5, mip)[((n / 2) * n + n / 2) as usize][1]
        };
        assert!(down(3) >= down(0) * 0.999, "{} -> {}", down(0), down(3));
    }
}
