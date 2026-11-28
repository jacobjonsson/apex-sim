use crate::shadow::CASCADES;

pub(crate) const SPANS: usize = 8;

const MAX_TIMED_FRAMES: usize = 1 << 18;

#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct GpuTimes {
    pub frames: u64,
    pub frame_ms: f64,
    pub frame_p50_ms: f64,
    pub frame_p98_ms: f64,
    pub frame_p99_ms: f64,
    pub frame_max_ms: f64,
    pub shadow_ms: f64,
    pub cascade_ms: [f64; CASCADES],
    pub mirror_ms: f64,
    pub scene_ms: f64,
    pub effects_ms: f64,
    pub depth_ms: f64,
    pub ao_ms: f64,
    pub ssr_ms: f64,
    pub post_ms: f64,
    pub screenshot_frames: u64,
    pub screenshot_frame_ms: f64,
    pub screenshot_frame_max_ms: f64,
}

#[derive(Debug, Clone, Default)]
pub(crate) struct FrameStats {
    frames: u64,
    shadow_frames: u64,
    sums: [f64; SPANS + 1],
    cascade_sums: [f64; CASCADES],
    cascade_frames: u64,
    frame_ms: Vec<f32>,
    screenshot_frames: u64,
    screenshot_sum: f64,
    screenshot_max: f64,
}

impl FrameStats {
    pub(crate) fn new() -> Self {
        Self { frame_ms: Vec::with_capacity(MAX_TIMED_FRAMES), ..Self::default() }
    }

    pub(crate) fn add(&mut self, screenshot: bool, spans: [f64; SPANS], with_shadows: bool, cascades: Option<[f64; CASCADES]>) {
        let whole: f64 = spans.iter().sum();
        if screenshot {
            self.screenshot_frames += 1;
            self.screenshot_sum += whole;
            self.screenshot_max = self.screenshot_max.max(whole);
            return;
        }
        self.frames += 1;
        self.sums[0] += whole;
        if self.frame_ms.len() < MAX_TIMED_FRAMES {
            self.frame_ms.push((whole * 1e3) as f32);
        }
        if with_shadows {
            self.shadow_frames += 1;
            self.sums[1] += spans[0];
            if let Some(c) = cascades {
                self.cascade_frames += 1;
                for (sum, t) in self.cascade_sums.iter_mut().zip(c) {
                    *sum += t;
                }
            }
        }
        for (sum, span) in self.sums[2..].iter_mut().zip(&spans[1..]) {
            *sum += span;
        }
    }

    pub(crate) fn times(&self) -> Option<GpuTimes> {
        let means = self.means()?;
        let mut sorted = self.frame_ms.clone();
        sorted.sort_by(f32::total_cmp);
        Some(GpuTimes {
            frame_p50_ms: percentile(&sorted, 0.5),
            frame_p98_ms: percentile(&sorted, 0.98),
            frame_p99_ms: percentile(&sorted, 0.99),
            frame_max_ms: percentile(&sorted, 1.0),
            ..means
        })
    }

    pub(crate) fn means(&self) -> Option<GpuTimes> {
        if self.frames == 0 {
            return None;
        }
        let mean = |s: f64| s * 1e3 / self.frames as f64;
        let shots = self.screenshot_frames;
        Some(GpuTimes {
            frames: self.frames,
            frame_ms: mean(self.sums[0]),
            frame_p50_ms: 0.0,
            frame_p98_ms: 0.0,
            frame_p99_ms: 0.0,
            frame_max_ms: 0.0,
            shadow_ms: if self.shadow_frames > 0 { self.sums[1] * 1e3 / self.shadow_frames as f64 } else { 0.0 },
            cascade_ms: self.cascade_sums.map(|s| if self.cascade_frames > 0 { s * 1e3 / self.cascade_frames as f64 } else { 0.0 }),
            mirror_ms: mean(self.sums[2]),
            scene_ms: mean(self.sums[3]),
            effects_ms: mean(self.sums[4]),
            depth_ms: mean(self.sums[5]),
            ao_ms: mean(self.sums[6]),
            ssr_ms: mean(self.sums[7]),
            post_ms: mean(self.sums[8]),
            screenshot_frames: shots,
            screenshot_frame_ms: if shots > 0 { self.screenshot_sum * 1e3 / shots as f64 } else { 0.0 },
            screenshot_frame_max_ms: self.screenshot_max * 1e3,
        })
    }
}

pub const SCENE_GROUPS: [&str; 10] = ["cars", "crowns", "scenery", "track", "terrain", "far land", "hazes", "leaves", "ground", "sky"];

#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct SceneProfile {
    pub frames: u64,
    pub group_ms: [f64; SCENE_GROUPS.len()],
    pub group_pixels_m: [f64; SCENE_GROUPS.len()],
}

#[derive(Debug, Clone, Default)]
pub(crate) struct SceneStats {
    frames: u64,
    seconds: [f64; SCENE_GROUPS.len()],
    pixels: [f64; SCENE_GROUPS.len()],
}

impl SceneStats {
    pub(crate) fn add(&mut self, seconds: [f64; SCENE_GROUPS.len()], pixels: [u64; SCENE_GROUPS.len()]) {
        self.frames += 1;
        for k in 0..SCENE_GROUPS.len() {
            self.seconds[k] += seconds[k];
            self.pixels[k] += pixels[k] as f64;
        }
    }

    pub(crate) fn profile(&self) -> Option<SceneProfile> {
        if self.frames == 0 {
            return None;
        }
        let n = self.frames as f64;
        Some(SceneProfile {
            frames: self.frames,
            group_ms: self.seconds.map(|s| s * 1e3 / n),
            group_pixels_m: self.pixels.map(|p| p * 1e-6 / n),
        })
    }
}

pub(crate) fn percentile(sorted: &[f32], q: f64) -> f64 {
    sorted.get(((sorted.len().max(1) - 1) as f64 * q).round() as usize).map_or(0.0, |&v| f64::from(v))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn frame(ms: f64) -> [f64; SPANS] {
        let mut s = [0.0; SPANS];
        s[2] = ms * 1e-3;
        s
    }

    #[test]
    fn percentiles_take_the_nearest_rank() {
        let v: Vec<f32> = (1..=100).map(|i| i as f32).collect();
        assert_eq!(percentile(&v, 0.0), 1.0);
        assert_eq!(percentile(&v, 0.5), 51.0);
        assert_eq!(percentile(&v, 0.99), 99.0);
        assert_eq!(percentile(&v, 1.0), 100.0);
        assert_eq!(percentile(&[2.5], 0.99), 2.5);
        assert_eq!(percentile(&[], 0.99), 0.0);
    }

    #[test]
    fn screenshot_frames_stay_out_of_the_shown_frames_statistics() {
        let shot = |i: usize| i % 51 == 50;
        let mut stats = FrameStats::default();
        for i in 0..1020 {
            stats.add(shot(i), frame(if shot(i) { 3.0 } else { 1.5 }), true, None);
        }
        let t = stats.times().unwrap();
        assert_eq!((t.frames, t.screenshot_frames), (1000, 20));
        assert!((t.frame_p99_ms - 1.5).abs() < 1e-6 && (t.frame_max_ms - 1.5).abs() < 1e-6, "{t:?}");
        assert!((t.frame_ms - 1.5).abs() < 1e-9 && (t.scene_ms - 1.5).abs() < 1e-9, "{t:?}");
        assert!((t.screenshot_frame_ms - 3.0).abs() < 1e-9 && (t.screenshot_frame_max_ms - 3.0).abs() < 1e-9, "{t:?}");

        let mut all = FrameStats::default();
        for i in 0..1020 {
            all.add(false, frame(if shot(i) { 3.0 } else { 1.5 }), true, None);
        }
        let t = all.times().unwrap();
        assert!((t.frame_p99_ms - 3.0).abs() < 1e-6, "{t:?}");
        assert!((t.frame_p98_ms - 1.5).abs() < 1e-6, "20 slow frames of 1020 stay under p98: {t:?}");
        assert_eq!((t.frames, t.screenshot_frames, t.screenshot_frame_ms), (1020, 0, 0.0));
    }

    #[test]
    fn scene_groups_average_over_the_frames() {
        let mut stats = SceneStats::default();
        assert_eq!(stats.profile(), None);
        let mut s = [0.0; SCENE_GROUPS.len()];
        s[3] = 0.2e-3;
        let mut p = [0u64; SCENE_GROUPS.len()];
        p[3] = 3_000_000;
        stats.add(s, p);
        s[3] = 0.4e-3;
        p[3] = 1_000_000;
        stats.add(s, p);
        let t = stats.profile().unwrap();
        assert_eq!(t.frames, 2);
        assert!((t.group_ms[3] - 0.3).abs() < 1e-12 && (t.group_pixels_m[3] - 2.0).abs() < 1e-12, "{t:?}");
        assert_eq!(t.group_ms[0], 0.0);
    }

    #[test]
    fn spans_add_up_to_the_frame_and_shadows_average_over_their_frames() {
        let mut stats = FrameStats::default();
        assert_eq!(stats.times(), None);
        stats.add(true, frame(2.0), true, None);
        assert_eq!(stats.times(), None);
        stats.add(false, [0.1, 0.05, 0.6, 0.02, 0.04, 0.1, 0.0, 0.1].map(|ms| ms * 1e-3), true, Some([0.02e-3, 0.03e-3, 0.05e-3]));
        stats.add(false, [0.0, 0.05, 0.6, 0.02, 0.04, 0.1, 0.0, 0.1].map(|ms| ms * 1e-3), false, None);
        let t = stats.times().unwrap();
        assert_eq!(t.frames, 2);
        assert!((t.shadow_ms - 0.1).abs() < 1e-9 && (t.depth_ms - 0.04).abs() < 1e-9 && (t.ao_ms - 0.1).abs() < 1e-9, "{t:?}");
        assert!((t.cascade_ms[0] - 0.02).abs() < 1e-9 && (t.cascade_ms[2] - 0.05).abs() < 1e-9, "{t:?}");
        assert!((t.frame_ms - 0.96).abs() < 1e-9, "{t:?}");
        let parts = 0.5 * t.shadow_ms + t.mirror_ms + t.scene_ms + t.effects_ms + t.depth_ms + t.ao_ms + t.ssr_ms + t.post_ms;
        assert!((parts - t.frame_ms).abs() < 1e-9, "{t:?}");
    }
}
