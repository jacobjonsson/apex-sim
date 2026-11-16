//! Thermal glow (APE-222): what a hot surface emits in visible light, as an
//! emissive colour in the renderer's units (1 = a sunlit white card's
//! luminance, ~100 klx / pi = 31.8 kcd/m^2; see [`crate::Material`]).
//!
//! Planck's law times the surface's emissivity (grey: the same at every
//! wavelength), weighted by the CIE 1931 2-degree colour matching functions
//! (Wyman, Sloan and Shirley's multi-lobe fit, 2013), integrated over 360 to
//! 830 nm and turned into linear sRGB. Nothing here is tuned to look hot:
//! a black body at 525 degC (the Draper point) is a dull red just visible in
//! the dark (~0.008 cd/m^2), at 700 degC 1.4 cd/m^2 (a red glow at dusk, lost
//! in daylight), at 1000 degC 440 cd/m^2 (orange, seen in a wheel's shade).

/// Luminance of a sunlit white card [cd/m^2]: the renderer's emissive 1.
pub const WHITE_CARD_CD_M2: f64 = 1e5 / std::f64::consts::PI;

/// Luminous efficacy at 555 nm [lm/W].
const KM: f64 = 683.0;
/// Planck's constant [J s], the speed of light [m/s], Boltzmann's
/// constant [J/K].
const H: f64 = 6.626_070_15e-34;
const C: f64 = 2.997_924_58e8;
const K: f64 = 1.380_649e-23;

/// A piecewise Gaussian lobe of the fit.
fn lobe(l: f64, mu: f64, s1: f64, s2: f64) -> f64 {
    let t = (l - mu) / if l < mu { s1 } else { s2 };
    (-0.5 * t * t).exp()
}

/// CIE 1931 x, y, z bar at `l` [nm] (Wyman, Sloan, Shirley 2013).
fn cie(l: f64) -> [f64; 3] {
    [
        1.056 * lobe(l, 599.8, 37.9, 31.0) + 0.362 * lobe(l, 442.0, 16.0, 26.7) - 0.065 * lobe(l, 501.1, 20.4, 26.2),
        0.821 * lobe(l, 568.8, 46.9, 40.5) + 0.286 * lobe(l, 530.9, 16.3, 31.1),
        1.217 * lobe(l, 437.0, 11.8, 36.0) + 0.681 * lobe(l, 459.0, 26.0, 13.8),
    ]
}

/// Black body spectral radiance at `l` [nm] and `t` [K] [W/(sr m^2 nm)].
fn planck(l: f64, t: f64) -> f64 {
    let m = l * 1e-9;
    let x = H * C / (m * K * t);
    if x > 700.0 {
        return 0.0;
    }
    2.0 * H * C * C / m.powi(5) / x.exp_m1() * 1e-9
}

/// CIE XYZ of a black body at `t` [K], Y its luminance [cd/m^2].
pub fn black_body_xyz(t: f64) -> [f64; 3] {
    if t.is_nan() || t <= 0.0 {
        return [0.0; 3];
    }
    let mut xyz = [0.0; 3];
    // 1 nm steps: the functions are smooth on that scale.
    for n in 360..=830 {
        let l = f64::from(n);
        let p = planck(l, t);
        for (a, b) in xyz.iter_mut().zip(cie(l)) {
            *a += KM * b * p;
        }
    }
    xyz
}

/// Emitted radiance of a grey surface of `emissivity` at `t` [K], linear
/// sRGB in the renderer's units (out-of-gamut deep red clipped at 0,
/// anything under 1e-9 dropped).
pub fn glow(t: f64, emissivity: f64) -> [f32; 3] {
    // Below 600 K (327 degC) under 1e-12 of a white card: skip the sum.
    if t.is_nan() || t < 600.0 {
        return [0.0; 3];
    }
    let [x, y, z] = black_body_xyz(t).map(|v| v * emissivity.clamp(0.0, 1.0) / WHITE_CARD_CD_M2);
    let rgb = [3.2406 * x - 1.5372 * y - 0.4986 * z, -0.9689 * x + 1.8758 * y + 0.0415 * z, 0.0557 * x - 0.2040 * y + 1.0570 * z];
    // Below a billionth of a white card (3e-5 cd/m^2) nothing shows at any
    // exposure the renderer uses.
    rgb.map(|c| if c > 1e-9 { c as f32 } else { 0.0 })
}

#[cfg(test)]
mod tests {
    use super::*;

    const ZERO_CELSIUS: f64 = 273.15;

    fn luminance(c: f64) -> f64 {
        black_body_xyz(c + ZERO_CELSIUS)[1]
    }

    /// The fit's y bar peaks near 1 at 555 nm, and integrates (x 683) to
    /// the photopic luminous efficacy of a 6500 K black body's light
    /// (~95 lm/W of total radiance... checked here as the sun-like ratio
    /// of luminance to sigma T^4 / pi).
    #[test]
    fn colour_matching_and_planck() {
        let [_, y, _] = cie(555.0);
        assert!((y - 1.0).abs() < 0.02, "{y}");
        // Wien's displacement: the peak at 2.898e6 nm K / T.
        let t = 5800.0;
        let peak = (300..3000).map(|n| (n, planck(f64::from(n), t))).max_by(|a, b| a.1.total_cmp(&b.1)).unwrap().0;
        assert!((f64::from(peak) - 2.898e6 / t).abs() < 3.0, "{peak}");
        // A 5800 K black body: ~93 lm per watt radiated (all wavelengths).
        let radiance = 5.670_374e-8 * t.powi(4) / std::f64::consts::PI;
        let efficacy = black_body_xyz(t)[1] / radiance;
        assert!((85.0..100.0).contains(&efficacy), "{efficacy} lm/W");
    }

    /// The Draper point (525 degC): a glow the dark-adapted eye just sees
    /// (~1e-2 cd/m^2); invisible in daylight until well past 700 degC.
    #[test]
    fn glow_is_visible_only_when_red_hot() {
        assert!(luminance(400.0) < 1e-4, "{}", luminance(400.0));
        let draper = luminance(525.0);
        assert!((1e-3..0.1).contains(&draper), "{draper}");
        let red = luminance(700.0);
        assert!((0.5..20.0).contains(&red), "{red}");
        let orange = luminance(1000.0);
        assert!((100.0..2000.0).contains(&orange), "{orange}");
        // Against a sunlit white card: nothing below 700 degC.
        assert!(glow(973.15, 1.0).iter().all(|&c| c < 1e-3), "{:?}", glow(973.15, 1.0));
        // Red first, then orange: red dominates, green follows, blue last.
        for c in [700.0, 900.0, 1100.0] {
            let [r, g, b] = glow(c + ZERO_CELSIUS, 1.0);
            assert!(r > 2.0 * g && g >= b, "{c} degC: {r} {g} {b}");
        }
        let [r9, g9, _] = glow(900.0 + ZERO_CELSIUS, 1.0);
        let [r11, g11, _] = glow(1100.0 + ZERO_CELSIUS, 1.0);
        assert!(g11 / r11 > g9 / r9, "hotter is yellower");
        // Emissivity scales it; cold or nonsense emits nothing.
        let half = glow(1200.0, 0.5);
        let full = glow(1200.0, 1.0);
        assert!((half[0] / full[0] - 0.5).abs() < 1e-5);
        assert_eq!(glow(f64::NAN, 1.0), [0.0; 3]);
        assert_eq!(glow(293.15, 1.0), [0.0; 3]);
    }
}
