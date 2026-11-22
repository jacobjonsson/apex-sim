pub const WHITE_CARD_CD_M2: f64 = 1e5 / std::f64::consts::PI;

const KM: f64 = 683.0;
const H: f64 = 6.626_070_15e-34;
const C: f64 = 2.997_924_58e8;
const K: f64 = 1.380_649e-23;

fn lobe(l: f64, mu: f64, s1: f64, s2: f64) -> f64 {
    let t = (l - mu) / if l < mu { s1 } else { s2 };
    (-0.5 * t * t).exp()
}

fn cie(l: f64) -> [f64; 3] {
    [
        1.056 * lobe(l, 599.8, 37.9, 31.0) + 0.362 * lobe(l, 442.0, 16.0, 26.7) - 0.065 * lobe(l, 501.1, 20.4, 26.2),
        0.821 * lobe(l, 568.8, 46.9, 40.5) + 0.286 * lobe(l, 530.9, 16.3, 31.1),
        1.217 * lobe(l, 437.0, 11.8, 36.0) + 0.681 * lobe(l, 459.0, 26.0, 13.8),
    ]
}

fn planck(l: f64, t: f64) -> f64 {
    let m = l * 1e-9;
    let x = H * C / (m * K * t);
    if x > 700.0 {
        return 0.0;
    }
    2.0 * H * C * C / m.powi(5) / x.exp_m1() * 1e-9
}

pub fn black_body_xyz(t: f64) -> [f64; 3] {
    if t.is_nan() || t <= 0.0 {
        return [0.0; 3];
    }
    let mut xyz = [0.0; 3];
    for n in 360..=830 {
        let l = f64::from(n);
        let p = planck(l, t);
        for (a, b) in xyz.iter_mut().zip(cie(l)) {
            *a += KM * b * p;
        }
    }
    xyz
}

pub fn glow(t: f64, emissivity: f64) -> [f32; 3] {
    if t.is_nan() || t < 600.0 {
        return [0.0; 3];
    }
    let [x, y, z] = black_body_xyz(t).map(|v| v * emissivity.clamp(0.0, 1.0) / WHITE_CARD_CD_M2);
    let rgb = [3.2406 * x - 1.5372 * y - 0.4986 * z, -0.9689 * x + 1.8758 * y + 0.0415 * z, 0.0557 * x - 0.2040 * y + 1.0570 * z];
    rgb.map(|c| if c > 1e-9 { c as f32 } else { 0.0 })
}

#[cfg(test)]
mod tests {
    use super::*;

    const ZERO_CELSIUS: f64 = 273.15;

    fn luminance(c: f64) -> f64 {
        black_body_xyz(c + ZERO_CELSIUS)[1]
    }

    #[test]
    fn colour_matching_and_planck() {
        let [_, y, _] = cie(555.0);
        assert!((y - 1.0).abs() < 0.02, "{y}");
        let t = 5800.0;
        let peak = (300..3000).map(|n| (n, planck(f64::from(n), t))).max_by(|a, b| a.1.total_cmp(&b.1)).unwrap().0;
        assert!((f64::from(peak) - 2.898e6 / t).abs() < 3.0, "{peak}");
        let radiance = 5.670_374e-8 * t.powi(4) / std::f64::consts::PI;
        let efficacy = black_body_xyz(t)[1] / radiance;
        assert!((85.0..100.0).contains(&efficacy), "{efficacy} lm/W");
    }

    #[test]
    fn glow_is_visible_only_when_red_hot() {
        assert!(luminance(400.0) < 1e-4, "{}", luminance(400.0));
        let draper = luminance(525.0);
        assert!((1e-3..0.1).contains(&draper), "{draper}");
        let red = luminance(700.0);
        assert!((0.5..20.0).contains(&red), "{red}");
        let orange = luminance(1000.0);
        assert!((100.0..2000.0).contains(&orange), "{orange}");
        assert!(glow(973.15, 1.0).iter().all(|&c| c < 1e-3), "{:?}", glow(973.15, 1.0));
        for c in [700.0, 900.0, 1100.0] {
            let [r, g, b] = glow(c + ZERO_CELSIUS, 1.0);
            assert!(r > 2.0 * g && g >= b, "{c} degC: {r} {g} {b}");
        }
        let [r9, g9, _] = glow(900.0 + ZERO_CELSIUS, 1.0);
        let [r11, g11, _] = glow(1100.0 + ZERO_CELSIUS, 1.0);
        assert!(g11 / r11 > g9 / r9, "hotter is yellower");
        let half = glow(1200.0, 0.5);
        let full = glow(1200.0, 1.0);
        assert!((half[0] / full[0] - 0.5).abs() < 1e-5);
        assert_eq!(glow(f64::NAN, 1.0), [0.0; 3]);
        assert_eq!(glow(293.15, 1.0), [0.0; 3]);
    }
}
