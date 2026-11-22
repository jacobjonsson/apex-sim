pub const GRID: usize = 64;
pub const BASE_EXPOSURE: f64 = 1.8;
pub const REFERENCE_KEY: f64 = -3.8;
pub const COMPENSATION: f64 = 0.75;
pub const MIN_EXPOSURE: f64 = BASE_EXPOSURE / 2.0;
pub const MAX_EXPOSURE: f64 = BASE_EXPOSURE * 16.0;
pub const TAU_OPEN: f64 = 1.5;
pub const TAU_CLOSE: f64 = 0.5;
const TRIM_DARK: f64 = 0.05;
const TRIM_BRIGHT: f64 = 0.15;

pub fn scene_key(cells: &[[f32; 2]]) -> Option<f64> {
    scene_key_in(cells, &mut Vec::new())
}

pub fn scene_key_in(cells: &[[f32; 2]], by: &mut Vec<(f64, f64, u32)>) -> Option<f64> {
    by.clear();
    by.extend(cells.iter().enumerate().filter(|(_, c)| c[0].is_finite() && c[1] > 0.0).map(|(i, c)| (f64::from(c[0]), f64::from(c[1]), i as u32)));
    let total: f64 = by.iter().map(|c| c.1).sum();
    if total <= 0.0 {
        return None;
    }
    by.sort_unstable_by(|a, b| a.0.total_cmp(&b.0).then(a.2.cmp(&b.2)));
    let (lo, hi) = (TRIM_DARK * total, (1.0 - TRIM_BRIGHT) * total);
    let (mut seen, mut sum, mut weight) = (0.0, 0.0, 0.0);
    for &(key, w, _) in by.iter() {
        let kept = (seen + w).min(hi) - seen.max(lo);
        if kept > 0.0 {
            sum += key * kept;
            weight += kept;
        }
        seen += w;
    }
    (weight > 0.0).then(|| sum / weight)
}

pub fn target_exposure(key: f64) -> f64 {
    (BASE_EXPOSURE * (COMPENSATION * (REFERENCE_KEY - key)).exp2()).clamp(MIN_EXPOSURE, MAX_EXPOSURE)
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct AutoExposure {
    exposure: f64,
    key: Option<f64>,
    range: Option<(f64, f64)>,
    key_sum: f64,
    keys: u64,
}

impl Default for AutoExposure {
    fn default() -> Self {
        Self { exposure: BASE_EXPOSURE, key: None, range: None, key_sum: 0.0, keys: 0 }
    }
}

impl AutoExposure {
    pub fn exposure(&self) -> f64 {
        self.exposure
    }

    pub fn key(&self) -> Option<f64> {
        self.key
    }

    pub fn range(&self) -> Option<(f64, f64)> {
        self.range
    }

    pub fn mean_key(&self) -> Option<f64> {
        (self.keys > 0).then(|| self.key_sum / self.keys as f64)
    }

    pub fn update(&mut self, cells: &[[f32; 2]], dt: f64) {
        self.update_in(cells, &mut Vec::new(), dt);
    }

    pub fn update_in(&mut self, cells: &[[f32; 2]], by: &mut Vec<(f64, f64, u32)>, dt: f64) {
        let Some(key) = scene_key_in(cells, by) else { return };
        let target = target_exposure(key);
        if self.key.is_none() {
            self.exposure = target;
        } else {
            let tau = if target > self.exposure { TAU_OPEN } else { TAU_CLOSE };
            let k = 1.0 - (-dt.clamp(0.0, 0.25) / tau).exp();
            self.exposure = (self.exposure.log2() + (target.log2() - self.exposure.log2()) * k).exp2();
        }
        self.key = Some(key);
        self.key_sum += key;
        self.keys += 1;
        let (lo, hi) = self.range.unwrap_or((self.exposure, self.exposure));
        self.range = Some((lo.min(self.exposure), hi.max(self.exposure)));
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn uniform(key: f32) -> Vec<[f32; 2]> {
        vec![[key, 1.0]; GRID * GRID]
    }

    #[test]
    fn the_midday_scene_gets_the_base_exposure_and_darker_ones_part_of_the_difference() {
        assert!((target_exposure(REFERENCE_KEY) - BASE_EXPOSURE).abs() < 1e-12);
        assert!((target_exposure(REFERENCE_KEY - 2.0) / BASE_EXPOSURE - 2f64.powf(1.5)).abs() < 1e-9);
        assert_eq!(target_exposure(REFERENCE_KEY - 20.0), MAX_EXPOSURE);
        assert_eq!(target_exposure(REFERENCE_KEY + 20.0), MIN_EXPOSURE);
    }

    #[test]
    fn bright_and_dark_outliers_barely_move_the_key() {
        let mut cells = uniform(-2.0);
        assert!((scene_key(&cells).unwrap() + 2.0).abs() < 1e-9);
        for c in cells.iter_mut().take(GRID * GRID / 10) {
            c[0] = 6.0;
        }
        for c in cells.iter_mut().skip(GRID * GRID / 10).take(GRID * GRID / 25) {
            c[0] = -12.0;
        }
        assert!((scene_key(&cells).unwrap() + 2.0).abs() < 1e-9, "{:?}", scene_key(&cells));
        let doubled: Vec<[f32; 2]> = uniform(-2.0).iter().enumerate().map(|(i, c)| [if i % 2 == 0 { -1.0 } else { -3.0 }, c[1]]).collect();
        assert!((scene_key(&doubled).unwrap() + 2.0).abs() < 0.2);
        let leaning: Vec<[f32; 2]> = doubled.iter().map(|c| [c[0], if c[0] > -2.0 { 3.0 } else { 1.0 }]).collect();
        assert!(scene_key(&leaning).unwrap() > -1.6, "{:?}", scene_key(&leaning));
        assert_eq!(scene_key(&[]), None);
        assert_eq!(scene_key(&[[1.0, 0.0]]), None);
    }

    #[test]
    fn it_snaps_at_first_then_follows_slowly_and_opens_slower_than_it_closes() {
        let mut a = AutoExposure::default();
        a.update(&uniform(REFERENCE_KEY as f32 - 2.0), 1.0 / 240.0);
        let dark = target_exposure(REFERENCE_KEY - 2.0);
        assert!((a.exposure() - dark).abs() < 1e-5, "snaps to the first scene");
        let mut t = 0.0;
        while t < 0.5 {
            a.update(&uniform(REFERENCE_KEY as f32), 1.0 / 240.0);
            t += 1.0 / 240.0;
        }
        let stops_left = (a.exposure() / BASE_EXPOSURE).log2();
        assert!((0.4..0.65).contains(&stops_left), "{stops_left} of 1.5 stops left after 0.5 s");
        for _ in 0..240 * 5 {
            a.update(&uniform(REFERENCE_KEY as f32), 1.0 / 240.0);
        }
        assert!((a.exposure() - BASE_EXPOSURE).abs() < 1e-3);
        for _ in 0..48 {
            a.update(&uniform(REFERENCE_KEY as f32 - 3.0), 1.0 / 240.0);
        }
        let opened = (a.exposure() / BASE_EXPOSURE).log2();
        assert!(opened > 0.0 && opened < 0.4, "{opened} stops");
        let (lo, hi) = a.range().unwrap();
        assert!(lo <= BASE_EXPOSURE + 1e-3 && (hi - dark).abs() < 1e-5);
        let before = a;
        a.update(&[[0.0, 0.0]; 4], 0.1);
        assert_eq!(a, before);
    }
}
