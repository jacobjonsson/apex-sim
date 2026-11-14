//! A physically based atmosphere, evaluated on the CPU when the sky is set.
//!
//! Rayleigh scattering by air, Mie scattering by aerosols (haze) and ozone
//! absorption over a spherical Earth, with Bruneton's (2017) clear-sky
//! coefficients at three wavelengths standing in for red, green and blue
//! (680, 550 and 440 nm), and Hillaire's (2020) method: single scattering
//! ray-marched through the medium, every higher order folded into one
//! isotropic term per altitude and sun angle (the multiple-scattering table).
//!
//! What it makes, all for an observer at the bottom of the atmosphere (the
//! track: altitude differences of a circuit are tens of metres, against a
//! haze scale height of 1.2 km):
//! - [`SkyView`]: the clear sky's radiance over the upper hemisphere,
//!   relative to the sun's azimuth (the sky is symmetric about the sun's
//!   vertical plane);
//! - [`AerialPerspective`]: the light scattered into a view ray between the
//!   eye and a surface (the haze in front of distant things), by direction
//!   and distance. The light the haze takes away on the way (transmittance)
//!   the shaders work out from [`Atmosphere::optical_depth`], which is exact
//!   for the flat, exponential atmosphere a few kilometres look through.
//!
//! Units: radiance per unit irradiance at the top of the atmosphere (the
//! sky module scales by the sun's).

use crate::sky::Rgb;
use apex_core::math::Vec3;
use std::f64::consts::PI;

/// Radius of the ground [m].
pub const BOTTOM_RADIUS: f64 = 6_360_000.0;
/// Radius of the top of the atmosphere [m].
pub const TOP_RADIUS: f64 = 6_460_000.0;

/// Rayleigh, Mie (haze) and ozone, as densities times coefficients at
/// ground level (ozone: at its peak).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Atmosphere {
    /// Scattering (= extinction) by air at sea level [1/m].
    pub rayleigh: Rgb,
    /// Its density's scale height [m].
    pub rayleigh_height: f64,
    /// Scattering and extinction by aerosols at ground level [1/m] (grey).
    pub mie_scattering: f64,
    pub mie_extinction: f64,
    pub mie_height: f64,
    /// Asymmetry of the aerosols' phase function (Cornette-Shanks): how
    /// strongly they scatter forwards (the glow round the sun).
    pub mie_g: f64,
    /// Absorption by ozone at the peak of its layer [1/m].
    pub ozone: Rgb,
    /// The ozone layer's density: a tent from 10 to 40 km, peak at 25 km.
    pub ozone_center: f64,
    pub ozone_half_width: f64,
    /// Albedo of the ground under the atmosphere (light it reflects back
    /// up to be scattered again).
    pub ground_albedo: Rgb,
}

/// Meteorological visibility (the distance at which a black object's
/// contrast falls to 2 %) of Bruneton's clear atmosphere, ~ 270 km.
const CLEAR_MIE_EXTINCTION: f64 = 4.44e-6;
/// Single-scattering albedo of the aerosols (scattering / extinction).
const MIE_ALBEDO: f64 = 3.996 / 4.44;

impl Default for Atmosphere {
    fn default() -> Self {
        Self {
            rayleigh: [5.802e-6, 13.558e-6, 33.1e-6],
            rayleigh_height: 8_000.0,
            mie_scattering: CLEAR_MIE_EXTINCTION * MIE_ALBEDO,
            mie_extinction: CLEAR_MIE_EXTINCTION,
            mie_height: 1_200.0,
            mie_g: 0.8,
            ozone: [0.650e-6, 1.881e-6, 0.085e-6],
            ozone_center: 25_000.0,
            ozone_half_width: 15_000.0,
            ground_albedo: [0.1, 0.12, 0.07],
        }
    }
}

impl Atmosphere {
    /// The clear atmosphere with aerosols added (or removed) until the
    /// meteorological visibility at ground level is `visibility` [m]
    /// (Koschmieder: 2 % contrast at 3.912 / extinction, in green light).
    pub fn with_visibility(visibility: f64) -> Self {
        let a = Self::default();
        let total = 3.912 / visibility.max(100.0);
        let mie = (total - a.rayleigh[1]).max(CLEAR_MIE_EXTINCTION * 0.1);
        Self { mie_extinction: mie, mie_scattering: mie * MIE_ALBEDO, ..a }
    }

    /// Visibility at ground level [m] (the inverse of `with_visibility`).
    pub fn visibility(&self) -> f64 {
        3.912 / (self.rayleigh[1] + self.mie_extinction)
    }

    /// Rayleigh and Mie density (relative to the ground's) and ozone's
    /// (relative to its peak) at altitude `h` [m].
    fn densities(&self, h: f64) -> (f64, f64, f64) {
        let h = h.max(-500.0);
        let ozone = (1.0 - (h - self.ozone_center).abs() / self.ozone_half_width).max(0.0);
        ((-h / self.rayleigh_height).exp(), (-h / self.mie_height).exp(), ozone)
    }

    /// Extinction coefficient at altitude `h` [1/m].
    pub fn extinction(&self, h: f64) -> Rgb {
        let (r, m, o) = self.densities(h);
        [0, 1, 2].map(|k| self.rayleigh[k] * r + self.mie_extinction * m + self.ozone[k] * o)
    }

    /// Rayleigh and Mie scattering coefficients at altitude `h` [1/m].
    fn scattering(&self, h: f64) -> (Rgb, f64) {
        let (r, m, _) = self.densities(h);
        (self.rayleigh.map(|v| v * r), self.mie_scattering * m)
    }

    /// Optical depth of a straight path of length `distance` that climbs
    /// `rise` [m] from the bottom of the atmosphere, in a flat exponential
    /// atmosphere (Rayleigh and Mie; the ozone is far above): exact for
    /// what a camera on the ground sees within a few tens of kilometres.
    /// The shaders' `optical_depth` is the same formula.
    pub fn optical_depth(&self, distance: f64, rise: f64) -> Rgb {
        let layer = |height: f64| {
            let x = rise / height;
            // (1 - exp(-x)) / x, which is 1 for a level path.
            let f = if x.abs() < 1e-4 { 1.0 - 0.5 * x } else { (1.0 - (-x).exp()) / x };
            distance * f
        };
        let (r, m) = (layer(self.rayleigh_height), layer(self.mie_height));
        [0, 1, 2].map(|k| self.rayleigh[k] * r + self.mie_extinction * m)
    }

    /// Transmittance along the same path.
    pub fn transmittance_over(&self, distance: f64, rise: f64) -> Rgb {
        self.optical_depth(distance, rise).map(|t| (-t).exp())
    }

    /// Transmittance from radius `r` along zenith cosine `mu` to the top of
    /// the atmosphere, by direct integration (0 if the ray hits the ground).
    pub fn transmittance_to_top(&self, r: f64, mu: f64) -> Rgb {
        if hits_ground(r, mu) {
            return [0.0; 3];
        }
        let d = distance_to_top(r, mu);
        let n = 64;
        let dt = d / f64::from(n);
        let mut tau = [0.0; 3];
        for i in 0..n {
            let t = (f64::from(i) + 0.5) * dt;
            let e = self.extinction(altitude(r, mu, t));
            for k in 0..3 {
                tau[k] += e[k] * dt;
            }
        }
        tau.map(|t| (-t).exp())
    }
}

/// Altitude above the ground at distance `t` along a ray from radius `r`
/// with zenith cosine `mu`.
fn altitude(r: f64, mu: f64, t: f64) -> f64 {
    (r * r + t * t + 2.0 * r * mu * t).max(0.0).sqrt() - BOTTOM_RADIUS
}

fn distance_to_top(r: f64, mu: f64) -> f64 {
    let disc = r * r * (mu * mu - 1.0) + TOP_RADIUS * TOP_RADIUS;
    (-r * mu + disc.max(0.0).sqrt()).max(0.0)
}

fn hits_ground(r: f64, mu: f64) -> bool {
    mu < 0.0 && r * r * (mu * mu - 1.0) + BOTTOM_RADIUS * BOTTOM_RADIUS >= 0.0
}

fn distance_to_ground(r: f64, mu: f64) -> f64 {
    let disc = r * r * (mu * mu - 1.0) + BOTTOM_RADIUS * BOTTOM_RADIUS;
    (-r * mu - disc.max(0.0).sqrt()).max(0.0)
}

/// Rayleigh's phase function.
pub fn rayleigh_phase(nu: f64) -> f64 {
    3.0 / (16.0 * PI) * (1.0 + nu * nu)
}

/// Cornette-Shanks phase function for aerosols of asymmetry `g`.
pub fn mie_phase(nu: f64, g: f64) -> f64 {
    let k = 3.0 / (8.0 * PI) * (1.0 - g * g) / (2.0 + g * g);
    k * (1.0 + nu * nu) / (1.0 + g * g - 2.0 * g * nu).max(1e-9).powf(1.5)
}

/// A table over [0, 1]^2 with its corners on texel centres, looked up
/// bilinearly.
#[derive(Debug, Clone)]
pub struct Table2 {
    pub width: usize,
    pub height: usize,
    /// Row by row.
    pub texels: Vec<Rgb>,
}

impl Table2 {
    fn build(width: usize, height: usize, f: impl Fn(f64, f64) -> Rgb + Sync) -> Self {
        let rows = parallel_rows(height, |y| {
            let v = y as f64 / (height - 1) as f64;
            (0..width).map(|x| f(x as f64 / (width - 1) as f64, v)).collect::<Vec<Rgb>>()
        });
        Self { width, height, texels: rows.into_iter().flatten().collect() }
    }

    pub fn sample(&self, u: f64, v: f64) -> Rgb {
        let fx = u.clamp(0.0, 1.0) * (self.width - 1) as f64;
        let fy = v.clamp(0.0, 1.0) * (self.height - 1) as f64;
        let (x0, y0) = ((fx as usize).min(self.width - 2), (fy as usize).min(self.height - 2));
        let (tx, ty) = (fx - x0 as f64, fy - y0 as f64);
        let at = |x: usize, y: usize| self.texels[y * self.width + x];
        let top = lerp(at(x0, y0), at(x0 + 1, y0), tx);
        let bottom = lerp(at(x0, y0 + 1), at(x0 + 1, y0 + 1), tx);
        lerp(top, bottom, ty)
    }
}

/// Transmittance to the top of the atmosphere by radius and zenith cosine,
/// in Bruneton's parametrisation (rays that miss the ground only).
#[derive(Debug, Clone)]
struct TransmittanceTable(Table2);

impl TransmittanceTable {
    fn build(atmosphere: &Atmosphere) -> Self {
        let h = (TOP_RADIUS * TOP_RADIUS - BOTTOM_RADIUS * BOTTOM_RADIUS).sqrt();
        Self(Table2::build(256, 64, |x_mu, x_r| {
            let rho = h * x_r;
            let r = (rho * rho + BOTTOM_RADIUS * BOTTOM_RADIUS).sqrt();
            let (d_min, d_max) = (TOP_RADIUS - r, rho + h);
            let d = d_min + x_mu * (d_max - d_min);
            let mu = if d == 0.0 { 1.0 } else { ((h * h - rho * rho - d * d) / (2.0 * r * d)).clamp(-1.0, 1.0) };
            atmosphere.transmittance_to_top(r, mu)
        }))
    }

    /// Transmittance towards the sun from radius `r` at zenith cosine `mu`
    /// (0 once the ground is in the way).
    fn sun(&self, r: f64, mu: f64) -> Rgb {
        let r = r.clamp(BOTTOM_RADIUS, TOP_RADIUS);
        if hits_ground(r, mu) {
            return [0.0; 3];
        }
        let h = (TOP_RADIUS * TOP_RADIUS - BOTTOM_RADIUS * BOTTOM_RADIUS).sqrt();
        let rho = (r * r - BOTTOM_RADIUS * BOTTOM_RADIUS).max(0.0).sqrt();
        let (d_min, d_max) = (TOP_RADIUS - r, rho + h);
        let d = distance_to_top(r, mu);
        self.0.sample((d - d_min) / (d_max - d_min), rho / h)
    }
}

/// Every order of scattering past the first, as isotropic light per unit
/// scattering coefficient, by altitude and sun zenith cosine (Hillaire 2020,
/// section 5.5).
#[derive(Debug, Clone)]
struct MultipleScattering(Table2);

impl MultipleScattering {
    fn build(atmosphere: &Atmosphere, transmittance: &TransmittanceTable) -> Self {
        const SQRT_DIRECTIONS: usize = 8;
        const STEPS: usize = 20;
        let iso = 1.0 / (4.0 * PI);
        Self(Table2::build(32, 32, |x_mu_s, x_h| {
            let mu_s = 2.0 * x_mu_s - 1.0;
            let r = BOTTOM_RADIUS + x_h * (TOP_RADIUS - BOTTOM_RADIUS) + 1.0;
            let sun = Vec3::new((1.0 - mu_s * mu_s).max(0.0).sqrt(), 0.0, mu_s);
            let (mut l2, mut f_ms) = ([0.0; 3], [0.0; 3]);
            for i in 0..SQRT_DIRECTIONS {
                for j in 0..SQRT_DIRECTIONS {
                    // Stratified uniform directions over the sphere.
                    let mu = 1.0 - 2.0 * (i as f64 + 0.5) / SQRT_DIRECTIONS as f64;
                    let phi = 2.0 * PI * (j as f64 + 0.5) / SQRT_DIRECTIONS as f64;
                    let s = (1.0 - mu * mu).max(0.0).sqrt();
                    let dir = Vec3::new(s * phi.cos(), s * phi.sin(), mu);
                    let nu = dir.dot(sun);
                    let ground = hits_ground(r, mu);
                    let t_max = if ground { distance_to_ground(r, mu) } else { distance_to_top(r, mu) };
                    let dt = t_max / STEPS as f64;
                    let mut throughput = [1.0; 3];
                    let (mut l, mut f) = ([0.0; 3], [0.0; 3]);
                    for k in 0..STEPS {
                        let t = (k as f64 + 0.3) * dt;
                        let rt = (r * r + t * t + 2.0 * r * mu * t).sqrt();
                        let h = rt - BOTTOM_RADIUS;
                        let mu_st = (r * mu_s + t * nu) / rt;
                        let (sr, sm) = atmosphere.scattering(h);
                        let ext = atmosphere.extinction(h);
                        let ts = transmittance.sun(rt, mu_st);
                        for c in 0..3 {
                            let sigma_s = sr[c] + sm;
                            let step = (-ext[c] * dt).exp();
                            let integral = (1.0 - step) / ext[c].max(1e-12);
                            l[c] += throughput[c] * sigma_s * ts[c] * iso * integral;
                            f[c] += throughput[c] * sigma_s * integral;
                            throughput[c] *= step;
                        }
                    }
                    if ground {
                        // Light the ground reflects (Lambertian) towards the
                        // point.
                        let rt = BOTTOM_RADIUS;
                        let mu_st = (r * mu_s + t_max * nu) / (r * r + t_max * t_max + 2.0 * r * mu * t_max).sqrt();
                        let ts = transmittance.sun(rt, mu_st);
                        for c in 0..3 {
                            l[c] += throughput[c] * ts[c] * mu_st.max(0.0) * atmosphere.ground_albedo[c] / PI;
                        }
                    }
                    for c in 0..3 {
                        l2[c] += l[c];
                        f_ms[c] += f[c];
                    }
                }
            }
            // Mean over directions: the uniform phase times the sphere's
            // solid angle is 1 / count. Then the geometric series of every
            // further order.
            let n = (SQRT_DIRECTIONS * SQRT_DIRECTIONS) as f64;
            [0, 1, 2].map(|c| (l2[c] / n) / (1.0 - f_ms[c] / n).max(1e-3))
        }))
    }

    fn at(&self, h: f64, mu_s: f64) -> Rgb {
        self.0.sample(0.5 + 0.5 * mu_s, h / (TOP_RADIUS - BOTTOM_RADIUS))
    }
}

/// Everything precomputed for one atmosphere and sun.
#[derive(Debug)]
pub struct Scattering<'a> {
    atmosphere: &'a Atmosphere,
    transmittance: TransmittanceTable,
    multiple: MultipleScattering,
    /// Unit vector towards the sun (z up).
    sun: Vec3,
}

impl<'a> Scattering<'a> {
    pub fn new(atmosphere: &'a Atmosphere, sun: Vec3) -> Self {
        let transmittance = TransmittanceTable::build(atmosphere);
        let multiple = MultipleScattering::build(atmosphere, &transmittance);
        Self { atmosphere, transmittance, multiple, sun }
    }

    /// Transmittance towards the sun from altitude `h`.
    pub fn sun_transmittance(&self, h: f64) -> Rgb {
        self.transmittance.sun(BOTTOM_RADIUS + h, self.sun.z)
    }

    /// Light scattered into the ray from the bottom of the atmosphere (1 m
    /// up) along unit `dir`, accumulated at each distance in `stops`
    /// (ascending) [m], with the transmittance so far. A stop past the
    /// atmosphere or into the ground gets what the whole ray gathers.
    fn march(&self, dir: Vec3, stops: &[f64], sub_steps: usize) -> Vec<(Rgb, Rgb)> {
        let a = self.atmosphere;
        let r = BOTTOM_RADIUS + 1.0;
        let mu = dir.z;
        let nu = dir.dot(self.sun).clamp(-1.0, 1.0);
        let mu_s = self.sun.z;
        let (phase_r, phase_m) = (rayleigh_phase(nu), mie_phase(nu, a.mie_g));
        let end = if hits_ground(r, mu) { distance_to_ground(r, mu) } else { distance_to_top(r, mu) };
        let mut out = Vec::with_capacity(stops.len());
        let (mut light, mut throughput) = ([0.0; 3], [1.0; 3]);
        let mut t0 = 0.0;
        for &stop in stops {
            let t1 = stop.min(end);
            if t1 > t0 {
                let dt = (t1 - t0) / sub_steps as f64;
                for k in 0..sub_steps {
                    let t = t0 + (k as f64 + 0.5) * dt;
                    let rt = (r * r + t * t + 2.0 * r * mu * t).sqrt();
                    let h = rt - BOTTOM_RADIUS;
                    let mu_st = (r * mu_s + t * nu) / rt;
                    let (sr, sm) = a.scattering(h);
                    let ext = a.extinction(h);
                    let ts = self.transmittance.sun(rt, mu_st);
                    let ms = self.multiple.at(h, mu_st);
                    for c in 0..3 {
                        let source = ts[c] * (sr[c] * phase_r + sm * phase_m) + ms[c] * (sr[c] + sm);
                        let step = (-ext[c] * dt).exp();
                        // Exact over the step for a constant source.
                        light[c] += throughput[c] * source * (1.0 - step) / ext[c].max(1e-12);
                        throughput[c] *= step;
                    }
                }
                t0 = t1;
            }
            out.push((light, throughput));
        }
        out
    }

    /// Radiance of the clear sky along unit `dir` (upwards), per unit
    /// irradiance at the top of the atmosphere.
    pub fn sky(&self, dir: Vec3) -> Rgb {
        // Quadratic stops: fine near the eye, where the haze is.
        let end = distance_to_top(BOTTOM_RADIUS + 1.0, dir.z.max(0.0));
        let n = 48;
        let stops: Vec<f64> = (1..=n).map(|i| end * (f64::from(i) / f64::from(n)).powi(2)).collect();
        self.march(Vec3::new(dir.x, dir.y, dir.z.max(0.0)), &stops, 2).last().map(|s| s.0).unwrap_or([0.0; 3])
    }
}

/// Unit view direction for a sky-table coordinate: `u` the azimuth from the
/// sun's over 0 .. pi, `v` the elevation as v^2 * pi / 2 (fine near the
/// horizon). The sun is at azimuth 0.
fn sky_direction(sun: Vec3, u: f64, v: f64) -> Vec3 {
    let elevation = v * v * PI / 2.0;
    let azimuth = sun.y.atan2(sun.x) + u * PI;
    let c = elevation.cos();
    Vec3::new(c * azimuth.cos(), c * azimuth.sin(), elevation.sin())
}

/// The table coordinates of unit `dir` (z clamped to the horizon): the
/// inverse of `sky_direction`. Shared with the shaders (`sky_uv`).
pub fn sky_coordinates(sun: Vec3, dir: Vec3) -> (f64, f64) {
    let elevation = dir.z.clamp(0.0, 1.0).asin();
    (relative_azimuth(sun, dir), (elevation / (PI / 2.0)).sqrt())
}

/// Angle between the horizontal parts of `dir` and the sun, over pi: 0
/// towards the sun, 1 away from it.
fn relative_azimuth(sun: Vec3, dir: Vec3) -> f64 {
    let (a, b) = ((dir.x, dir.y), (sun.x, sun.y));
    let la = (a.0 * a.0 + a.1 * a.1).sqrt();
    let lb = (b.0 * b.0 + b.1 * b.1).sqrt();
    if la < 1e-9 || lb < 1e-9 {
        return 0.0;
    }
    ((a.0 * b.0 + a.1 * b.1) / (la * lb)).clamp(-1.0, 1.0).acos() / PI
}

/// The clear sky's radiance over the upper hemisphere (per unit irradiance
/// at the top of the atmosphere): u the azimuth from the sun's, v the
/// square root of the elevation over 90 deg.
#[derive(Debug, Clone)]
pub struct SkyView {
    pub sun: Vec3,
    pub table: Table2,
}

/// Size of the sky table [texels]: 0.7 deg of azimuth; elevation from a
/// few thousandths of a degree at the horizon to 1.4 deg at the zenith.
pub const SKY_VIEW_SIZE: [usize; 2] = [256, 128];

impl SkyView {
    pub fn build(scattering: &Scattering) -> Self {
        let sun = scattering.sun;
        let table = Table2::build(SKY_VIEW_SIZE[0], SKY_VIEW_SIZE[1], |u, v| scattering.sky(sky_direction(sun, u, v)));
        Self { sun, table }
    }

    /// Radiance along unit `dir` (below the horizon: at the horizon).
    pub fn radiance(&self, dir: Vec3) -> Rgb {
        let (u, v) = sky_coordinates(self.sun, dir);
        self.table.sample(u, v)
    }
}

/// Light scattered into view rays from the eye up to a distance (per unit
/// irradiance at the top of the atmosphere), over azimuth from the sun's
/// (0 .. pi), elevation (all of it, as `0.5 + 0.5 sign(s) sqrt(|s|)` of its
/// sine s) and distance (as the square root of distance over
/// [`AERIAL_RANGE`]).
#[derive(Debug, Clone)]
pub struct AerialPerspective {
    pub sun: Vec3,
    /// Azimuth, elevation, distance texels.
    pub size: [usize; 3],
    /// Distance slice by slice, each row by row (Direct3D's 3D layout).
    pub texels: Vec<Rgb>,
}

/// Farthest distance the aerial perspective table covers [m].
pub const AERIAL_RANGE: f64 = 32_000.0;
pub const AERIAL_SIZE: [usize; 3] = [32, 32, 32];

impl AerialPerspective {
    pub fn build(scattering: &Scattering) -> Self {
        let [nu, nv, nw] = AERIAL_SIZE;
        let sun = scattering.sun;
        let stops: Vec<f64> = (0..nw).map(|k| AERIAL_RANGE * (k as f64 / (nw - 1) as f64).powi(2)).collect();
        let rows = parallel_rows(nv, |y| {
            let v = y as f64 / (nv - 1) as f64;
            (0..nu)
                .map(|x| {
                    let u = x as f64 / (nu - 1) as f64;
                    let s = 2.0 * v - 1.0;
                    let sin_e = s.signum() * s * s;
                    let azimuth = sun.y.atan2(sun.x) + u * PI;
                    let c = (1.0 - sin_e * sin_e).max(0.0).sqrt();
                    let dir = Vec3::new(c * azimuth.cos(), c * azimuth.sin(), sin_e);
                    scattering.march_above_ground(dir, &stops)
                })
                .collect::<Vec<_>>()
        });
        let mut texels = vec![[0.0; 3]; nu * nv * nw];
        for (y, row) in rows.iter().enumerate() {
            for (x, column) in row.iter().enumerate() {
                for (w, light) in column.iter().enumerate() {
                    texels[(w * nv + y) * nu + x] = *light;
                }
            }
        }
        Self { sun, size: AERIAL_SIZE, texels }
    }

    /// In-scattered light between the eye and a point `distance` [m] along
    /// unit `dir`, trilinear like the hardware's.
    pub fn inscatter(&self, dir: Vec3, distance: f64) -> Rgb {
        let [nu, nv, nw] = self.size;
        let s = dir.z.clamp(-1.0, 1.0);
        let (u, v) = (relative_azimuth(self.sun, dir), 0.5 + 0.5 * s.signum() * s.abs().sqrt());
        let w = (distance / AERIAL_RANGE).clamp(0.0, 1.0).sqrt();
        let f = [u * (nu - 1) as f64, v * (nv - 1) as f64, w * (nw - 1) as f64];
        let i0 = [0, 1, 2].map(|k| (f[k] as usize).min(self.size[k] - 2));
        let t = [0, 1, 2].map(|k| f[k] - i0[k] as f64);
        let at = |x: usize, y: usize, z: usize| self.texels[(z * nv + y) * nu + x];
        let mut c = [0.0; 3];
        for dz in 0..2 {
            for dy in 0..2 {
                for dx in 0..2 {
                    let wt = (if dx == 1 { t[0] } else { 1.0 - t[0] })
                        * (if dy == 1 { t[1] } else { 1.0 - t[1] })
                        * (if dz == 1 { t[2] } else { 1.0 - t[2] });
                    let s = at(i0[0] + dx, i0[1] + dy, i0[2] + dz);
                    for k in 0..3 {
                        c[k] += wt * s[k];
                    }
                }
            }
        }
        c
    }
}

impl Scattering<'_> {
    /// Like `march`, but a ray below the horizon is not stopped by the
    /// ground: it ends at a surface on a hillside or in a dip, which the
    /// atmosphere's bottom (the eye's altitude) does not know about.
    fn march_above_ground(&self, dir: Vec3, stops: &[f64]) -> Vec<Rgb> {
        let a = self.atmosphere;
        let r = BOTTOM_RADIUS + 1.0;
        let nu = dir.dot(self.sun).clamp(-1.0, 1.0);
        let (phase_r, phase_m) = (rayleigh_phase(nu), mie_phase(nu, a.mie_g));
        let mut out = Vec::with_capacity(stops.len());
        let (mut light, mut throughput) = ([0.0; 3], [1.0; 3]);
        let mut t0 = 0.0;
        for &t1 in stops {
            if t1 > t0 {
                let n = 4;
                let dt = (t1 - t0) / f64::from(n);
                for k in 0..n {
                    let t = t0 + (f64::from(k) + 0.5) * dt;
                    // Flat over a few kilometres, like the transmittance the
                    // shaders work out.
                    let h = t * dir.z;
                    let rt = (r + h).max(BOTTOM_RADIUS);
                    let (sr, sm) = a.scattering(h);
                    let ext = a.extinction(h);
                    let ts = self.transmittance.sun(rt, self.sun.z);
                    let ms = self.multiple.at(h.max(0.0), self.sun.z);
                    for c in 0..3 {
                        let source = ts[c] * (sr[c] * phase_r + sm * phase_m) + ms[c] * (sr[c] + sm);
                        let step = (-ext[c] * dt).exp();
                        light[c] += throughput[c] * source * (1.0 - step) / ext[c].max(1e-12);
                        throughput[c] *= step;
                    }
                }
                t0 = t1;
            }
            out.push(light);
        }
        out
    }
}

/// Run `f` for rows 0 .. n on the machine's threads, in order.
fn parallel_rows<T: Send>(n: usize, f: impl Fn(usize) -> T + Sync) -> Vec<T> {
    let threads = std::thread::available_parallelism().map_or(4, |p| p.get()).clamp(1, 16).min(n.max(1));
    let chunk = n.div_ceil(threads);
    std::thread::scope(|scope| {
        let handles: Vec<_> = (0..threads)
            .map(|k| {
                let f = &f;
                scope.spawn(move || (k * chunk..((k + 1) * chunk).min(n)).map(f).collect::<Vec<T>>())
            })
            .collect();
        handles.into_iter().flat_map(|h| h.join().expect("atmosphere thread")).collect()
    })
}

fn lerp(a: Rgb, b: Rgb, t: f64) -> Rgb {
    [0, 1, 2].map(|k| a[k] + (b[k] - a[k]) * t)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn lum(c: Rgb) -> f64 {
        0.2126 * c[0] + 0.7152 * c[1] + 0.0722 * c[2]
    }

    #[test]
    fn visibility_sets_the_haze() {
        let a = Atmosphere::with_visibility(30_000.0);
        assert!((a.visibility() - 30_000.0).abs() < 1.0);
        // Contrast of a black object at that distance, level: 2 %.
        let t = a.transmittance_over(30_000.0, 0.0)[1];
        assert!((t - 0.02).abs() < 1e-3, "{t}");
        assert!(Atmosphere::default().visibility() > 200_000.0, "clear air sees far");
    }

    #[test]
    fn flat_optical_depth_matches_integration() {
        let a = Atmosphere::with_visibility(30_000.0);
        for (d, rise) in [(5_000.0, 0.0), (5_000.0, 300.0), (20_000.0, -80.0), (1.0, 0.5)] {
            let n = 10_000;
            let mut tau = [0.0; 3];
            for i in 0..n {
                let t = (f64::from(i) + 0.5) / f64::from(n);
                let e = a.extinction(rise * t);
                for k in 0..3 {
                    tau[k] += e[k] * d / f64::from(n);
                }
            }
            let f = a.optical_depth(d, rise);
            for k in 0..3 {
                assert!((f[k] - tau[k]).abs() < 1e-4 * tau[k].max(1e-6), "{d} {rise}: {f:?} vs {tau:?}");
            }
        }
    }

    #[test]
    fn the_sun_reddens_towards_the_horizon() {
        let a = Atmosphere::default();
        let high = a.transmittance_to_top(BOTTOM_RADIUS, 0.9);
        let low = a.transmittance_to_top(BOTTOM_RADIUS, 0.1);
        assert!(high[2] < high[1] && high[1] < high[0], "{high:?}");
        assert!(low[2] / low[0] < 0.5 * high[2] / high[0], "{low:?} vs {high:?}");
        // Straight up through the clear atmosphere: Rayleigh's ~ 0.1 in
        // green, plus ozone and a little haze.
        assert!((0.82..0.90).contains(&a.transmittance_to_top(BOTTOM_RADIUS, 1.0)[1]));
        assert_eq!(a.transmittance_to_top(BOTTOM_RADIUS, -0.2), [0.0; 3]);
        // The table agrees with direct integration.
        let table = TransmittanceTable::build(&a);
        for (h, mu) in [(0.0, 0.83), (1500.0, 0.3), (0.0, 0.05), (10_000.0, 0.6)] {
            let direct = a.transmittance_to_top(BOTTOM_RADIUS + h, mu);
            let t = table.sun(BOTTOM_RADIUS + h, mu);
            for k in 0..3 {
                assert!((t[k] - direct[k]).abs() < 0.01, "h {h} mu {mu}: {t:?} vs {direct:?}");
            }
        }
    }

    #[test]
    fn the_clear_sky_is_blue_and_brightest_round_the_sun() {
        let a = Atmosphere::with_visibility(30_000.0);
        let sun = Vec3::new(0.33, 0.44, 0.83).try_normalize().unwrap();
        let s = Scattering::new(&a, sun);
        let up = s.sky(Vec3::Z);
        assert!(up[2] > up[1] && up[1] > up[0], "zenith {up:?}");
        let away = s.sky(Vec3::new(-sun.x, -sun.y, 0.05).try_normalize().unwrap());
        assert!(lum(away) > lum(up), "the horizon is brighter: {away:?} vs {up:?}");
        let near = s.sky((sun + Vec3::new(0.0, 0.0, 0.03)).try_normalize().unwrap());
        assert!(lum(near) > 3.0 * lum(up), "aureole {near:?} vs {up:?}");
        // The horizon is whiter than the zenith (the haze).
        assert!(away[0] / away[2] > up[0] / up[2]);
        // The table gives back what it was built from.
        let view = SkyView::build(&s);
        for d in [Vec3::Z, Vec3::new(0.2, -0.9, 0.3), Vec3::new(-0.6, 0.1, 0.02)] {
            let d = d.try_normalize().unwrap();
            let (t, direct) = (view.radiance(d), s.sky(d));
            assert!((lum(t) - lum(direct)).abs() < 0.03 * lum(direct), "{d:?}: {t:?} vs {direct:?}");
        }
    }

    #[test]
    fn haze_builds_with_distance_towards_the_horizon_sky() {
        let a = Atmosphere::with_visibility(30_000.0);
        let sun = Vec3::new(0.33, 0.44, 0.83).try_normalize().unwrap();
        let s = Scattering::new(&a, sun);
        let ap = AerialPerspective::build(&s);
        let dir = Vec3::new(-sun.x, -sun.y, 0.0).try_normalize().unwrap();
        let near = ap.inscatter(dir, 100.0);
        let mid = ap.inscatter(dir, 3_000.0);
        let far = ap.inscatter(dir, AERIAL_RANGE);
        assert!(lum(near) < lum(mid) && lum(mid) < lum(far));
        assert!(ap.inscatter(dir, 0.0) == [0.0; 3]);
        // Short paths: in-scattering grows in proportion with distance.
        let ratio = lum(ap.inscatter(dir, 1_000.0)) / lum(ap.inscatter(dir, 500.0));
        assert!((1.8..2.05).contains(&ratio), "{ratio}");
        // A long level path's haze plus what it still lets through of the
        // sky beyond is about the horizon sky.
        let t = a.transmittance_over(AERIAL_RANGE, 0.0);
        let horizon = s.sky(dir);
        let seen = [0, 1, 2].map(|k| far[k] + t[k] * horizon[k]);
        assert!((lum(seen) - lum(horizon)).abs() < 0.15 * lum(horizon), "{seen:?} vs {horizon:?}");
        // Brighter looking towards the sun (the aerosols scatter forwards).
        let towards = ap.inscatter(Vec3::new(sun.x, sun.y, 0.0).try_normalize().unwrap(), 3_000.0);
        assert!(lum(towards) > lum(mid));
    }

    #[test]
    fn phase_functions_are_normalised() {
        let n = 20_000;
        let (mut r, mut m) = (0.0, 0.0);
        for i in 0..n {
            let nu = -1.0 + 2.0 * (f64::from(i) + 0.5) / f64::from(n);
            r += rayleigh_phase(nu) * 2.0 * PI * 2.0 / f64::from(n);
            m += mie_phase(nu, 0.8) * 2.0 * PI * 2.0 / f64::from(n);
        }
        assert!((r - 1.0).abs() < 1e-3 && (m - 1.0).abs() < 0.01, "{r} {m}");
    }
}
