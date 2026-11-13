//! The sky as a light source (image-based lighting), built on the CPU once.
//!
//! [`Sky`] is a simple analytic clear sky: a blue gradient from a hazy
//! horizon to a deeper zenith, a bright aureole round the sun, and below the
//! horizon the ground it lights. It is a stand-in until a physically based
//! sky model (APE-53) replaces [`Sky::radiance`]; everything downstream only
//! needs that function.
//!
//! From it [`EnvMap::build`] makes what the shaders light with:
//! - a cubemap whose mip `k` is the sky prefiltered for GGX roughness
//!   `k / (mips - 1)` (split-sum, Karis 2013): mip 0 is the mirror image,
//!   also drawn as the background; reflections pick the mip by roughness;
//! - nine spherical-harmonic coefficients of the irradiance (Ramamoorthi
//!   and Hanrahan 2001), divided by pi: a Lambertian surface of albedo `a`
//!   with normal `n` reflects `a * sum(c_i Y_i(n))` of sky light.
//!
//! The sun disc itself is not in the map: it is the directional light the
//! shaders evaluate (and shadow) analytically, and the background shader
//! draws it.
//!
//! Units: radiance relative to a white Lambertian surface square to the sun,
//! which is 1. The sun's irradiance at normal incidence is therefore pi.

use apex_core::math::Vec3;

/// Linear RGB.
pub type Rgb = [f64; 3];

/// The sun's angular radius [rad] (0.27 deg).
pub const SUN_ANGULAR_RADIUS: f64 = 0.004_65;

/// Mip 0's face size of the environment cubemap [texels]: 0.35 deg per
/// texel, fine enough for the background behind the cars.
pub const ENV_SIZE: u32 = 256;

/// Mip levels of the environment cubemap: 256 .. 8, roughness 0, 0.2 .. 1.
pub const ENV_MIPS: u32 = 6;

/// A clear sky lit by the sun.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Sky {
    /// Unit vector towards the sun (world, z up).
    pub sun: Vec3,
    /// The sun's irradiance on a surface square to it, linear RGB (pi:
    /// a white surface facing it has radiance 1).
    pub sun_irradiance: Rgb,
    /// Sky radiance straight up and at the horizon (away from the sun).
    pub zenith: Rgb,
    pub horizon: Rgb,
    /// Peak radiance of the aureole, the forward-scattering glow round the
    /// sun, just outside the disc.
    pub aureole: Rgb,
    /// Albedo of the land below the horizon (grass and tarmac, seen from a
    /// distance): what reflections pointing down see.
    pub ground_albedo: Rgb,
}

impl Default for Sky {
    /// A clear midday sky with the sun where the shadows say it is
    /// ([`crate::shadow::SUN`], 56 deg up). The radiances follow measured
    /// clear skies relative to a sunlit white card: the zenith ~0.15, the
    /// horizon about twice that, so sky light is ~20 % of the sun's on
    /// level ground.
    fn default() -> Self {
        Self {
            sun: crate::shadow::sun_direction(),
            sun_irradiance: scale([1.0, 0.97, 0.92], std::f64::consts::PI),
            zenith: [0.07, 0.13, 0.31],
            horizon: [0.30, 0.36, 0.44],
            aureole: [1.6, 1.5, 1.3],
            ground_albedo: [0.07, 0.09, 0.05],
        }
    }
}

impl Sky {
    /// Radiance of the sky (without the sun's disc) seen along unit vector
    /// `dir` (world, z up).
    pub fn radiance(&self, dir: Vec3) -> Rgb {
        self.radiance_over(dir, self.ground_radiance())
    }

    /// `radiance` with the ground's radiance worked out already (it takes
    /// an integral over the sky).
    fn radiance_over(&self, dir: Vec3, ground: Rgb) -> Rgb {
        // The ground meets the sky in a band of haze ~2 deg deep.
        let above = smoothstep(-0.035, 0.0, dir.z);
        if above <= 0.0 {
            return ground;
        }
        lerp(ground, self.sky_above(dir), above)
    }

    /// Irradiance of the sky alone (no sun) on a level surface facing up.
    pub fn sky_irradiance_up(&self) -> Rgb {
        // Midpoint rule over the upper hemisphere in (cos theta, phi).
        let (nt, np) = (64, 128);
        let mut e = [0.0; 3];
        for i in 0..nt {
            let mu = (i as f64 + 0.5) / nt as f64;
            let s = (1.0 - mu * mu).sqrt();
            for j in 0..np {
                let phi = (j as f64 + 0.5) / np as f64 * std::f64::consts::TAU;
                let d = Vec3::new(s * phi.cos(), s * phi.sin(), mu);
                // The sky part only: no ground blend above the horizon.
                e = add(e, scale(self.sky_above(d), mu));
            }
        }
        scale(e, std::f64::consts::TAU / (nt * np) as f64)
    }

    /// Radiance of the land below the horizon: Lambertian, lit by the sun
    /// and the sky.
    pub fn ground_radiance(&self) -> Rgb {
        let e_sky = self.sky_irradiance_up();
        let e = add(scale(self.sun_irradiance, self.sun.z.max(0.0)), e_sky);
        let a = self.ground_albedo;
        [a[0] * e[0], a[1] * e[1], a[2] * e[2]].map(|x| x / std::f64::consts::PI)
    }

    /// The sky above the horizon, without the blend into the ground (which
    /// needs the sky's own irradiance: no recursion).
    fn sky_above(&self, dir: Vec3) -> Rgb {
        let h = dir.z.max(0.0);
        // Pale haze in the lowest ~10 deg, deep blue above ~25 deg.
        let t = (1.0 - h).powi(5);
        let c = add(scale(self.zenith, 1.0 - t), scale(self.horizon, t));
        // Brighter towards the sun (scattering favours small angles), and
        // the aureole right round it.
        let cos_gamma = dir.dot(self.sun).clamp(-1.0, 1.0);
        let gamma = cos_gamma.acos();
        let c = scale(c, 1.0 + 0.35 * cos_gamma.max(0.0).powi(2));
        let glow = 0.85 * (-gamma / 0.07).exp() + 0.15 * (-gamma / 0.5).exp();
        add(c, scale(self.aureole, glow))
    }

    /// Radiance of the sun's disc (uniform), linear RGB.
    pub fn sun_radiance(&self) -> Rgb {
        let solid_angle = std::f64::consts::PI * SUN_ANGULAR_RADIUS * SUN_ANGULAR_RADIUS;
        scale(self.sun_irradiance, 1.0 / solid_angle)
    }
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
        let mips = mips.clamp(1, size.max(1).ilog2() + 1);
        let mut texels = vec![Vec::new(); (6 * mips) as usize];
        let ground = sky.ground_radiance();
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
                                        let c = prefilter(sky, ground, d, roughness, samples);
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
        let sh = irradiance_sh(sky, ground);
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
fn prefilter(sky: &Sky, ground: Rgb, n: Vec3, roughness: f64, samples: u32) -> Rgb {
    if samples <= 1 || roughness <= 0.0 {
        return sky.radiance_over(n, ground);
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
            sum = add(sum, scale(sky.radiance_over(l, ground), ndl));
            weight += ndl;
        }
    }
    if weight > 0.0 { scale(sum, 1.0 / weight) } else { sky.radiance_over(n, ground) }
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
fn irradiance_sh(sky: &Sky, ground: Rgb) -> [[f32; 3]; 9] {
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
            let c = sky.radiance_over(d, ground);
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

    #[test]
    fn the_sky_is_blue_above_and_brightest_round_the_sun() {
        let sky = Sky::default();
        let up = sky.radiance(Vec3::Z);
        let away = Vec3::new(-sky.sun.x, -sky.sun.y, 0.05).try_normalize().unwrap();
        let horizon = sky.radiance(away);
        assert!(up[2] > up[1] && up[1] > up[0], "zenith {up:?}");
        let lum = |c: Rgb| 0.2126 * c[0] + 0.7152 * c[1] + 0.0722 * c[2];
        assert!(lum(horizon) > lum(up), "the horizon is brighter: {horizon:?} vs {up:?}");
        let near_sun = sky.radiance((sky.sun + Vec3::new(0.0, 0.0, 0.03)).try_normalize().unwrap());
        assert!(lum(near_sun) > 3.0 * lum(up), "aureole {near_sun:?}");
        // Below the horizon: the ground, much darker than the sky.
        let down = sky.radiance(-Vec3::Z);
        assert!(lum(down) < 0.6 * lum(horizon), "ground {down:?}");
        // Sky light on level ground is ~20 % of the sun's.
        let e_sky = lum(sky.sky_irradiance_up());
        let e_sun = lum(sky.sun_irradiance) * sky.sun.z;
        let ratio = e_sky / e_sun;
        assert!((0.12..0.35).contains(&ratio), "sky / sun irradiance {ratio}");
    }

    #[test]
    fn irradiance_harmonics_match_a_direct_integral() {
        // A uniform sky of radiance L lights every surface with pi L: the
        // coefficients give back L in every direction.
        let grey = Sky {
            zenith: [0.5; 3],
            horizon: [0.5; 3],
            aureole: [0.0; 3],
            sun_irradiance: [0.0; 3],
            // Below the horizon: no brightening towards it either.
            sun: -Vec3::Z,
            ground_albedo: [1.0; 3], // white: ground radiance = E / pi = 0.5 too
        };
        let env = EnvMap { size: 1, mips: 1, texels: Vec::new(), sh: irradiance_sh(&grey, grey.ground_radiance()) };
        for n in [Vec3::Z, -Vec3::Z, Vec3::X, Vec3::new(0.3, -0.5, 0.8).try_normalize().unwrap()] {
            let c = env.diffuse(n);
            assert!(c.iter().all(|&v| (v - 0.5).abs() < 0.01), "{n:?}: {c:?}");
        }
        // The real sky, facing up: the harmonics agree with integrating the
        // sky and the ground below directly (order 2 is accurate to a few
        // percent for diffuse light).
        let sky = Sky::default();
        let env = EnvMap { size: 1, mips: 1, texels: Vec::new(), sh: irradiance_sh(&sky, sky.ground_radiance()) };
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
        let sky = Sky::default();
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
