//! Auto exposure: how much the scene's radiance is scaled before the tone
//! curve, following the light the way a driver's eyes do.
//!
//! The GPU measures the scene (`ps_luminance` in the shaders): the log2
//! luminance of a [`GRID`] x [`GRID`] grid of cells over the window, each
//! with a weight, most in the middle of the view a little below centre
//! (where the road is). [`AutoExposure::update`] takes that a frame or two
//! later:
//! - the scene's key is the weighted mean of the cells' log luminance with
//!   the darkest 5 % and the brightest 15 % of the weight left out, so the
//!   sun, a patch of bright sky or a dark stand alongside barely move it;
//! - the exposure it calls for makes up only part of a change in light
//!   ([`COMPENSATION`] of it, in stops): evening still looks like evening
//!   and a cloud's shadow is still a shadow, only not near black; clamped
//!   to [`MIN_EXPOSURE`] .. [`MAX_EXPOSURE`];
//! - the exposure follows it smoothly in stops, opening up over
//!   [`TAU_OPEN`] (into shade) and closing down faster over [`TAU_CLOSE`]
//!   (back into sun), so a passing shadow or a gantry does not pump it.
//!
//! At the default midday sun the scene's key is [`REFERENCE_KEY`], which
//! gets the fixed exposure the scene was tuned with, [`BASE_EXPOSURE`].

/// Cells per side of the luminance grid.
pub const GRID: usize = 64;
/// The exposure the scene was tuned with (fixed until APE-105), and what
/// the midday scene gets.
pub const BASE_EXPOSURE: f64 = 1.8;
/// The midday scene's key: log2 of its trimmed mean luminance (measured
/// with `drive preview --clouds 0`: Brands Hatch GP -3.83, Apex Park
/// -3.75).
pub const REFERENCE_KEY: f64 = -3.8;
/// Share of a change in the scene's light (in stops) the exposure makes up.
pub const COMPENSATION: f64 = 0.75;
/// Exposure range: one stop below the midday exposure to four above.
pub const MIN_EXPOSURE: f64 = BASE_EXPOSURE / 2.0;
pub const MAX_EXPOSURE: f64 = BASE_EXPOSURE * 16.0;
/// Time constants [s]: opening up (the scene got darker), closing down.
pub const TAU_OPEN: f64 = 1.5;
pub const TAU_CLOSE: f64 = 0.5;
/// Shares of the weight left out at the dark and the bright end.
const TRIM_DARK: f64 = 0.05;
const TRIM_BRIGHT: f64 = 0.15;

/// The scene's key from the grid's cells (log2 luminance, weight): the
/// trimmed weighted mean. None without any weight.
pub fn scene_key(cells: &[[f32; 2]]) -> Option<f64> {
    scene_key_in(cells, &mut Vec::new())
}

/// The same, sorted in `by` (refilled: the caller keeps it, so a frame
/// allocates nothing; APE-326): each cell's key, weight and index.
pub fn scene_key_in(cells: &[[f32; 2]], by: &mut Vec<(f64, f64, u32)>) -> Option<f64> {
    by.clear();
    by.extend(cells.iter().enumerate().filter(|(_, c)| c[0].is_finite() && c[1] > 0.0).map(|(i, c)| (f64::from(c[0]), f64::from(c[1]), i as u32)));
    let total: f64 = by.iter().map(|c| c.1).sum();
    if total <= 0.0 {
        return None;
    }
    // By key, equal keys in the grid's order: the order a stable sort
    // gives, from a sort that needs no buffer.
    by.sort_unstable_by(|a, b| a.0.total_cmp(&b.0).then(a.2.cmp(&b.2)));
    let (lo, hi) = (TRIM_DARK * total, (1.0 - TRIM_BRIGHT) * total);
    let (mut seen, mut sum, mut weight) = (0.0, 0.0, 0.0);
    for &(key, w, _) in by.iter() {
        // The part of this cell's weight inside [lo, hi].
        let kept = (seen + w).min(hi) - seen.max(lo);
        if kept > 0.0 {
            sum += key * kept;
            weight += kept;
        }
        seen += w;
    }
    (weight > 0.0).then(|| sum / weight)
}

/// The exposure a scene of this key calls for.
pub fn target_exposure(key: f64) -> f64 {
    (BASE_EXPOSURE * (COMPENSATION * (REFERENCE_KEY - key)).exp2()).clamp(MIN_EXPOSURE, MAX_EXPOSURE)
}

/// The exposure over time.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct AutoExposure {
    exposure: f64,
    /// The latest scene key; None before the first measurement.
    key: Option<f64>,
    /// Lowest and highest exposure used since the first measurement.
    range: Option<(f64, f64)>,
    /// Sum and count of the scene keys measured.
    key_sum: f64,
    keys: u64,
}

impl Default for AutoExposure {
    fn default() -> Self {
        Self { exposure: BASE_EXPOSURE, key: None, range: None, key_sum: 0.0, keys: 0 }
    }
}

impl AutoExposure {
    /// The exposure to draw with.
    pub fn exposure(&self) -> f64 {
        self.exposure
    }

    /// The latest scene key (log2 luminance).
    pub fn key(&self) -> Option<f64> {
        self.key
    }

    /// Lowest and highest exposure used so far.
    pub fn range(&self) -> Option<(f64, f64)> {
        self.range
    }

    /// Mean of the scene keys measured so far.
    pub fn mean_key(&self) -> Option<f64> {
        (self.keys > 0).then(|| self.key_sum / self.keys as f64)
    }

    /// Take a measurement of the scene, `dt` [s] after the last one. The
    /// first is taken as it is (no fade in from the default).
    pub fn update(&mut self, cells: &[[f32; 2]], dt: f64) {
        self.update_in(cells, &mut Vec::new(), dt);
    }

    /// The same, sorting the cells in `by` (`scene_key_in`).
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
        // Two stops darker: 1.5 stops more exposure.
        assert!((target_exposure(REFERENCE_KEY - 2.0) / BASE_EXPOSURE - 2f64.powf(1.5)).abs() < 1e-9);
        // Clamped both ways.
        assert_eq!(target_exposure(REFERENCE_KEY - 20.0), MAX_EXPOSURE);
        assert_eq!(target_exposure(REFERENCE_KEY + 20.0), MIN_EXPOSURE);
    }

    #[test]
    fn bright_and_dark_outliers_barely_move_the_key() {
        let mut cells = uniform(-2.0);
        assert!((scene_key(&cells).unwrap() + 2.0).abs() < 1e-9);
        // A tenth of the view is the sun's glare, 4 % a black stand.
        for c in cells.iter_mut().take(GRID * GRID / 10) {
            c[0] = 6.0;
        }
        for c in cells.iter_mut().skip(GRID * GRID / 10).take(GRID * GRID / 25) {
            c[0] = -12.0;
        }
        assert!((scene_key(&cells).unwrap() + 2.0).abs() < 1e-9, "{:?}", scene_key(&cells));
        // Weights count: the same cells weighted by half or by twice.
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
        // Into the sun: two stops brighter. Half a second (one time
        // constant closing) gets most of the way, not all.
        let mut t = 0.0;
        while t < 0.5 {
            a.update(&uniform(REFERENCE_KEY as f32), 1.0 / 240.0);
            t += 1.0 / 240.0;
        }
        let stops_left = (a.exposure() / BASE_EXPOSURE).log2();
        assert!((0.4..0.65).contains(&stops_left), "{stops_left} of 1.5 stops left after 0.5 s");
        // Settles.
        for _ in 0..240 * 5 {
            a.update(&uniform(REFERENCE_KEY as f32), 1.0 / 240.0);
        }
        assert!((a.exposure() - BASE_EXPOSURE).abs() < 1e-3);
        // A gantry's shadow for 0.2 s (three stops darker) opens it up by
        // well under a stop.
        for _ in 0..48 {
            a.update(&uniform(REFERENCE_KEY as f32 - 3.0), 1.0 / 240.0);
        }
        let opened = (a.exposure() / BASE_EXPOSURE).log2();
        assert!(opened > 0.0 && opened < 0.4, "{opened} stops");
        let (lo, hi) = a.range().unwrap();
        assert!(lo <= BASE_EXPOSURE + 1e-3 && (hi - dark).abs() < 1e-5);
        // No measurement (all weights zero): nothing changes.
        let before = a;
        a.update(&[[0.0, 0.0]; 4], 0.1);
        assert_eq!(a, before);
    }
}
