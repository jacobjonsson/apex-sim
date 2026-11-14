//! The sky: a physically based atmosphere ([`crate::atmosphere`]) with the
//! sun in it and a layer of fair-weather cumulus, as a background and as a
//! light source (image-based lighting), built on the CPU when it is set.
//!
//! [`SkySettings`] says where the sun is, how much cloud there is and how
//! hazy the air is. [`Sky::new`] works out from them:
//! - the sun's light at the ground (the atmosphere reddens and dims it);
//! - the clear sky's radiance over the hemisphere ([`SkyView`]) and the
//!   haze between the eye and a distant surface ([`AerialPerspective`]),
//!   which the shaders sample as textures;
//! - the clouds ([`Clouds`]): a noise map stretched over a layer 1.5 km up,
//!   shaded by a simple model the shaders repeat exactly, so the sky drawn
//!   behind the cars, the light it gives and the sun's shadows agree.
//!
//! [`Sky::radiance`] is the whole sky as seen from the world origin, and
//! below the horizon the land it lights. From it [`EnvMap::build`] makes
//! what the shaders light with:
//! - a cubemap whose mip `k` is the sky prefiltered for GGX roughness
//!   `k / (mips - 1)` (split-sum, Karis 2013); reflections pick the mip by
//!   roughness;
//! - nine spherical-harmonic coefficients of the irradiance (Ramamoorthi
//!   and Hanrahan 2001), divided by pi: a Lambertian surface of albedo `a`
//!   with normal `n` reflects `a * sum(c_i Y_i(n))` of sky light.
//!
//! The sun disc itself is not in the map: it is the directional light the
//! shaders evaluate (and shadow) analytically, and the sky pass draws it.
//!
//! Units: radiance relative to a white Lambertian surface square to the
//! midday sun ([`SkySettings::default`]), which is 1: the sun's irradiance
//! there is pi. The sun at the top of the atmosphere is white balanced so
//! that its light at the ground comes out the colour the scene was tuned
//! in (a camera set to daylight); lower suns and hazier air make it dimmer
//! and warmer from there.

use crate::atmosphere::{AerialPerspective, Atmosphere, BOTTOM_RADIUS, Scattering, SkyView};
use apex_core::math::Vec3;
use std::f64::consts::PI;
use std::sync::OnceLock;

/// Linear RGB.
pub type Rgb = [f64; 3];

/// The sun's angular radius [rad] (0.27 deg).
pub const SUN_ANGULAR_RADIUS: f64 = 0.004_65;

/// Mip 0's face size of the environment cubemap [texels]: 0.35 deg per
/// texel, enough for reflections (the background is drawn per pixel).
pub const ENV_SIZE: u32 = 256;

/// Mip levels of the environment cubemap: 256 .. 8, roughness 0, 0.2 .. 1.
pub const ENV_MIPS: u32 = 6;

/// Colour of the midday sun at the ground: the scene's white point.
const SUN_WHITE: Rgb = [1.0, 0.97, 0.92];

/// What the sky looks like: the sun's position, the cloud and the haze.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SkySettings {
    /// The sun's elevation above the horizon [rad].
    pub sun_elevation: f64,
    /// The sun's bearing, clockwise from north (+y) through east (+x)
    /// [rad].
    pub sun_bearing: f64,
    /// Share of the sky the cloud layer covers, 0 (clear) .. 1 (overcast).
    pub cloud_cover: f64,
    /// Meteorological visibility at the ground [m]: how far you see before
    /// the haze swallows a dark object (2 % contrast left).
    pub visibility: f64,
}

impl Default for SkySettings {
    /// The sun where the shadows have always had it
    /// ([`crate::shadow::SUN`]: 56 deg up, to the north-east), a quarter of
    /// the sky in fair-weather cumulus and 30 km visibility (a good English
    /// summer day).
    fn default() -> Self {
        let s = crate::shadow::sun_direction();
        Self { sun_elevation: s.z.asin(), sun_bearing: s.x.atan2(s.y), cloud_cover: 0.25, visibility: 30_000.0 }
    }
}

impl SkySettings {
    /// Unit vector towards the sun (world: x east, y north, z up).
    pub fn sun_direction(&self) -> Vec3 {
        let (se, ce) = self.sun_elevation.sin_cos();
        let (sb, cb) = self.sun_bearing.sin_cos();
        Vec3::new(sb * ce, cb * ce, se)
    }
}

/// The sun's irradiance at the top of the atmosphere: white balanced so
/// that the default sun, through the default haze, reaches the ground as
/// `SUN_WHITE * pi`. Fixed, whatever the settings: another sun or more
/// haze changes the light from there.
fn toa_irradiance() -> Rgb {
    static TOA: OnceLock<Rgb> = OnceLock::new();
    *TOA.get_or_init(|| {
        let d = SkySettings::default();
        let t = Atmosphere::with_visibility(d.visibility).transmittance_to_top(BOTTOM_RADIUS, d.sun_direction().z);
        [0, 1, 2].map(|k| PI * SUN_WHITE[k] / t[k])
    })
}

/// Height of the cloud layer above the ground (the track) [m].
pub const CLOUD_ALTITUDE: f64 = 1_500.0;
/// The cloud map repeats every this many metres.
pub const CLOUD_PERIOD: f64 = 20_000.0;
/// Size of the cloud map [texels] (39 m each).
pub const CLOUD_MAP_SIZE: usize = 512;
/// The cloud map again, this many times smaller, roughens the edges.
pub const CLOUD_DETAIL: f64 = 6.0;
/// How much the detail moves the noise.
pub const CLOUD_DETAIL_AMOUNT: f64 = 0.15;
/// Width of the noise band over which a cloud thickens from nothing to
/// full: wide, so a cloud is thin at its edges and thick in its middle.
pub const CLOUD_SOFTNESS: f64 = 0.25;
/// How far towards the sun a cloud looks for more cloud shading it [m].
pub const CLOUD_SUN_PROBE: f64 = 250.0;
/// Optical depth of a full cloud, straight through.
pub const CLOUD_TAU: f64 = 10.0;
/// The steepest slant counted through the layer (1 / sin of the angle):
/// cumulus are about as tall as they are wide.
pub const CLOUD_MAX_SLANT: f64 = 1.0 / 0.3;
/// Clouds fade out between these distances [m] (the map gets too fine to
/// draw out there, and the haze has them anyway).
pub const CLOUD_FADE: [f64; 2] = [30_000.0, 90_000.0];

/// Periodic fractal noise (6 octaves of value noise, quintic), 0 .. 1,
/// shared by the CPU and the GPU's cloud texture.
#[derive(Debug)]
pub struct CloudMap {
    pub size: usize,
    /// Row by row, 0 .. 65535.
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

    /// Bilinear, wrapping, with texel centres at (i + 0.5) / size like the
    /// hardware's; u and v in map widths.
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

    /// Mip chain (box filtered) for the GPU, level 0 first.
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

/// The layer of cumulus: where the cloud map passes a threshold, cloud.
/// The shaders repeat [`Clouds::density`], [`Clouds::shade`] and
/// [`Clouds::sun_transmittance`] (`cloud_density`, `shade_clouds`,
/// `cloud_shadow`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Clouds {
    /// Share of the sky covered, 0 .. 1.
    pub cover: f64,
    /// Noise value where the clouds start (from the cover's quantile).
    pub threshold: f64,
    /// World xy of the cloud map's corner [m]: chosen so the world
    /// origin's sun shines through a gap.
    pub offset: [f64; 2],
    /// Towards the sun.
    pub sun: Vec3,
    /// The sun's irradiance at the layer.
    pub sun_light: Rgb,
    /// The clear sky's irradiance / pi at the layer: what lights the clouds
    /// besides the sun.
    pub ambient: Rgb,
    /// Mean share of the sun's light the layer lets through to the ground.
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
        // The noise value exceeded by `cover` of the map, where a cloud is
        // just visible (density 0.1: a fifth of the way into the soft band).
        let n = 64;
        let mut values: Vec<f64> = (0..n * n).map(|i| map.sample((i % n) as f64 / n as f64, (i / n) as f64 / n as f64)).collect();
        values.sort_by(f64::total_cmp);
        let q = values[(((1.0 - cover) * values.len() as f64) as usize).min(values.len() - 1)];
        c.threshold = q - 0.196 * CLOUD_SOFTNESS;
        // Shift the map so its clearest spot is where the sun's ray from
        // the world origin crosses the layer: the test scenes and the start
        // line keep their sunshine, the rest of a circuit gets shadows.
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

    /// Where the sun's ray from world point (xy, z) crosses the layer.
    fn sun_point(&self, p: [f64; 2], z: f64) -> [f64; 2] {
        let k = (CLOUD_ALTITUDE - z) / self.sun.z.max(0.05);
        [p[0] + self.sun.x * k, p[1] + self.sun.y * k]
    }

    /// Cloud density at world xy on the layer, 0 (clear) .. 1 (full).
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

    /// Share of the sun's direct light that reaches world point (xy, z)
    /// through the layer.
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

    /// The sky along unit `dir` (upwards) from an eye at world xy `eye` on
    /// the ground, `clear` the clear sky there: the cloud in front of it,
    /// lit and seen through the haze. Returns the radiance and the share of
    /// what is behind the cloud (the sun's disc) that gets through.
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

    /// Radiance of a cloud of optical depth `tau` seen along `dir` from
    /// below, with `shading` the density of the cloud between it and the
    /// sun. Its base, lit by light diffusing through it, is darker the
    /// thicker it is; low down you see its sides, bright with the sun
    /// behind you; the parts with more cloud on their sun side are in its
    /// shade; thin edges round the sun glow (forward scattering); and the
    /// sky lights it all a little.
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

/// Distance along a ray from the ground with zenith cosine `mu` to the
/// cloud layer [m] (a spherical Earth: finite at the horizon). Written
/// without the difference of two near-equal squares, so the shaders get it
/// right in f32 too.
pub fn layer_distance(mu: f64) -> f64 {
    let r = BOTTOM_RADIUS;
    let c = CLOUD_ALTITUDE * (2.0 * r + CLOUD_ALTITUDE);
    let rm = r * mu.max(0.0);
    c / (rm + (rm * rm + c).sqrt())
}

/// The sky: the atmosphere and clouds lit by the sun, and what the shaders
/// need of it.
#[derive(Debug, Clone)]
pub struct Sky {
    pub settings: SkySettings,
    /// Unit vector towards the sun (world, z up).
    pub sun: Vec3,
    pub atmosphere: Atmosphere,
    /// The sun's irradiance on a surface square to it at the ground,
    /// linear RGB (pi for the default sun: a white surface facing it has
    /// radiance 1); clouds not counted.
    pub sun_irradiance: Rgb,
    /// Albedo of the land below the horizon (grass and tarmac, seen from a
    /// distance): what reflections pointing down see.
    pub ground_albedo: Rgb,
    /// The clear sky (radiance, not per unit sun).
    pub view: SkyView,
    /// The haze in front of distant surfaces (radiance, not per unit sun).
    pub aerial: AerialPerspective,
    pub clouds: Clouds,
    /// Irradiance of the sky (clouds and all) on level ground, and the
    /// ground's radiance below the horizon.
    sky_up: Rgb,
    ground: Rgb,
}

impl Default for Sky {
    fn default() -> Self {
        Self::new(&SkySettings::default())
    }
}

impl Sky {
    /// Work the sky out (~0.1 s: the atmosphere's tables in parallel).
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

    /// Radiance of the sky (without the sun's disc) seen along unit vector
    /// `dir` (world, z up) from the world origin.
    pub fn radiance(&self, dir: Vec3) -> Rgb {
        // The ground meets the sky in a band of haze ~2 deg deep.
        let above = smoothstep(-0.035, 0.0, dir.z);
        if above <= 0.0 {
            return self.ground;
        }
        let horizon = Vec3::new(dir.x, dir.y, dir.z.max(0.0)).try_normalize().unwrap_or(Vec3::Z);
        lerp(self.ground, self.sky_above(horizon), above)
    }

    /// The sky above the horizon: clear sky and clouds.
    fn sky_above(&self, dir: Vec3) -> Rgb {
        let clear = self.view.radiance(dir);
        self.clouds.shade(&self.atmosphere, clear, [0.0, 0.0], dir).0
    }

    /// Irradiance of the sky alone (no sun) on a level surface facing up.
    pub fn sky_irradiance_up(&self) -> Rgb {
        self.sky_up
    }

    /// Radiance of the land below the horizon: Lambertian, lit by the sun
    /// (through the clouds, on average) and the sky.
    pub fn ground_radiance(&self) -> Rgb {
        self.ground
    }

    /// Radiance of the sun's disc (uniform), linear RGB.
    pub fn sun_radiance(&self) -> Rgb {
        let solid_angle = PI * SUN_ANGULAR_RADIUS * SUN_ANGULAR_RADIUS;
        scale(self.sun_irradiance, 1.0 / solid_angle)
    }
}

/// Irradiance on a level surface facing up from radiance `f` over the
/// upper hemisphere (midpoint rule in cos theta and phi).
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

/// The prefiltered environment: cubemap mips and irradiance coefficients.
#[derive(Debug, Clone)]
pub struct EnvMap {
    /// Mip 0's face size [texels].
    pub size: u32,
    pub mips: u32,
    /// One entry per subresource in Direct3D order (`mip + face * mips`;
    /// faces +x, -x, +y, -y, +z, -z), texels row by row, linear RGB.
    pub texels: Vec<Vec<[f32; 3]>>,
    /// Irradiance / pi as order-2 spherical harmonics (see the module docs).
    pub sh: [[f32; 3]; 9],
}

impl EnvMap {
    /// Prefilter `sky` into a `size`^2 cubemap with `mips` levels. A few
    /// tens of ms at 256^2 (the faces run in parallel).
    pub fn build(sky: &Sky, size: u32, mips: u32) -> Self {
        Self::build_from(&|d| sky.radiance(d), size, mips)
    }

    /// The same for any radiance function of direction.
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

    /// The faces of mip `mip`, in order.
    pub fn mip(&self, face: u32, mip: u32) -> &[[f32; 3]] {
        &self.texels[(mip + face * self.mips) as usize]
    }

    /// Irradiance / pi for unit normal `n`, from the coefficients.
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

/// Unit direction through the centre of texel (x, y) of a `n`^2 cube face
/// (Direct3D's face order and orientation: the same table the hardware
/// samples with).
pub fn texel_direction(face: u32, x: u32, y: u32, n: u32) -> Vec3 {
    let u = 2.0 * (f64::from(x) + 0.5) / f64::from(n) - 1.0;
    let v = 2.0 * (f64::from(y) + 0.5) / f64::from(n) - 1.0;
    face_direction(face, u, v)
}

/// Direction for face coordinates u (right) and v (down) in -1..1.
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

/// The face and its (u, v) a direction lands on: the inverse of
/// `face_direction`, as the hardware picks it (the major axis).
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

/// The sky seen through a GGX lobe of `roughness` (perceptual, alpha =
/// roughness^2) around `n`, with the view along the normal (the split-sum
/// approximation): importance-sampled, weighted by N.L.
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

/// Van der Corput radical inverse in base 2 (Hammersley's second
/// coordinate).
fn radical_inverse(i: u32) -> f64 {
    f64::from(i.reverse_bits()) / 4_294_967_296.0
}

/// The nine real SH basis functions at unit vector `d`.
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

/// Project the sky onto SH9, convolve with the clamped cosine and divide
/// by pi: coefficients of irradiance / pi.
fn irradiance_sh(radiance: &impl Fn(Vec3) -> Rgb) -> [[f32; 3]; 9] {
    // Midpoint rule on a fine latitude-longitude grid.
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
    // Clamped-cosine convolution (A_l = pi, 2pi/3, pi/4), then / pi.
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

/// IEEE half-precision bits of `x`, rounded to nearest even; values past
/// the largest half (65504) clamp to it.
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
        // Subnormal: the implicit bit joins the mantissa.
        return sign | round(m | 0x0080_0000, (14 - e16) as u32) as u16;
    }
    // A carry out of the mantissa rounds up into the exponent, as it should.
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
        // Smallest subnormal 2^-24, and the largest one.
        assert_eq!(f16_bits(2f32.powi(-24)), 0x0001);
        assert_eq!(f16_bits(2f32.powi(-14) - 2f32.powi(-24)), 0x03ff);
        // 1 + 2^-11 is halfway between 1 and the next half: ties to even.
        assert_eq!(f16_bits(1.0 + 2f32.powi(-11)), 0x3c00);
        assert_eq!(f16_bits(1.0 + 3.0 * 2f32.powi(-11)), 0x3c02);
        // 0.1 -> 0x2e66 (0.0999755859375).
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
        // +z is up (sky), and the face centres point along their axes.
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
        // Below the horizon: the ground, much darker than the sky.
        let down = sky.radiance(-Vec3::Z);
        assert!(lum(down) < 0.6 * lum(horizon), "ground {down:?}");
        // Sky light on level ground is ~20-30 % of the sun's.
        let e_sky = lum(sky.sky_irradiance_up());
        let e_sun = lum(sky.sun_irradiance) * sky.sun.z;
        let ratio = e_sky / e_sun;
        assert!((0.12..0.35).contains(&ratio), "sky / sun irradiance {ratio}");
        // The zenith of a clear midday sky is ~0.1-0.2 of a sunlit white
        // card (measured skies: 4-8 kcd/m2 against ~100 klx of sun).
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
        // The sky under a low sun is dimmer than at midday.
        assert!(lum(low.sky_irradiance_up()) < lum(sky.sky_irradiance_up()));
        // Hazier air: less sun, more sky light, and a whiter sky.
        let hazy = Sky::new(&SkySettings { visibility: 8_000.0, cloud_cover: 0.0, ..SkySettings::default() });
        assert!(lum(hazy.sun_irradiance) < 0.95 * lum(s));
        assert!(lum(hazy.sky_irradiance_up()) > lum(sky.sky_irradiance_up()));
        let (h, c) = (hazy.radiance(Vec3::Z), sky.radiance(Vec3::Z));
        assert!(h[0] / h[2] > c[0] / c[2], "hazy zenith {h:?} vs {c:?}");
        // The settings' bearing: 90 deg is east.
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
        // The sun reaches the world origin, and the land under a cloud is
        // in its shadow somewhere.
        assert!(c.sun_transmittance([0.0, 0.0], 0.0) > 0.99);
        let shaded = (0..n * n).map(|i| c.sun_transmittance(at(i, 100.0), 0.0)).fold(1.0f64, f64::min);
        assert!(shaded < 0.01, "{shaded}");
        assert!((0.6..0.9).contains(&c.mean_sun), "{}", c.mean_sun);
        // A cloud overhead is greyer and brighter than the blue around it,
        // and the sky is the clear sky where there is none.
        let clear_sky = clear();
        let mut cloudy = None;
        let mut blue = None;
        for i in 0..2000 {
            // A spiral over the sky from 30 deg up to the zenith.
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
        // No cloud cover: the clear sky.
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
        // Seamless: neighbours across the wrap differ like any others.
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
        // A uniform sky of radiance L lights every surface with pi L: the
        // coefficients give back L in every direction.
        let env = EnvMap { size: 1, mips: 1, texels: Vec::new(), sh: irradiance_sh(&|_| [0.5; 3]) };
        for n in [Vec3::Z, -Vec3::Z, Vec3::X, Vec3::new(0.3, -0.5, 0.8).try_normalize().unwrap()] {
            let c = env.diffuse(n);
            assert!(c.iter().all(|&v| (v - 0.5).abs() < 0.01), "{n:?}: {c:?}");
        }
        // The real sky, facing up: the harmonics agree with integrating the
        // sky directly (order 2 is accurate to a few percent for diffuse
        // light).
        let sky = Sky::default();
        let env = EnvMap { size: 1, mips: 1, texels: Vec::new(), sh: irradiance_sh(&|d| sky.radiance(d)) };
        let direct = sky.sky_irradiance_up().map(|v| v / std::f64::consts::PI);
        let sh = env.diffuse(Vec3::Z);
        for k in 0..3 {
            assert!((sh[k] - direct[k]).abs() < 0.06 * direct[k], "channel {k}: SH {} vs integral {}", sh[k], direct[k]);
        }
        // A surface facing down sees the ground: darker than facing up.
        assert!(env.diffuse(-Vec3::Z)[1] < 0.8 * sh[1], "{:?} vs {sh:?}", env.diffuse(-Vec3::Z));
    }

    #[test]
    fn prefiltered_mips_blur_the_sky_towards_its_average() {
        let sky = clear();
        let env = EnvMap::build(&sky, 16, 4);
        assert_eq!(env.texels.len(), 24);
        assert_eq!(env.mip(4, 0).len(), 256);
        assert_eq!(env.mip(4, 3).len(), 4);
        // Mip 0 is the sky itself.
        let d = texel_direction(4, 5, 9, 16);
        let c = sky.radiance(d);
        let m = env.mip(4, 0)[9 * 16 + 5];
        assert!((0..3).all(|k| (f64::from(m[k]) - c[k]).abs() < 1e-6));
        // Rougher mips spread the aureole: the texel nearest the sun gets
        // dimmer, the zenith texel of the down face gets lighter (the ground
        // is dark, its blur takes in sky).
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
