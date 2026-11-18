//! The GPU's time per frame from the renderer's timestamps, and what a run
//! reports of it: each span's mean and the whole frame's percentiles over
//! the frames that were shown.
//!
//! A screenshot frame is counted apart (APE-132): it is drawn from its own
//! camera, copied out to the CPU (0.9 ms more in the post span on triple
//! screens) and never presented, so it is not a frame the rig shows. With
//! `drive preview --shots` its ~22 frames were 1.8 % of a 10 s run, the
//! slowest 1.8 %: the frame p99 read 2.12 ms against 1.52 ms for the frames
//! shown. The frames just after one need no such care: measured on
//! 5760x1080, the first five after a shot average 1.28-1.32 ms against
//! 1.30 ms for the rest, and leaving them out too moved the p99 by
//! 0.001 ms.

use crate::shadow::CASCADES;

/// The timed spans of a frame, in the order they run: shadows, mirrors,
/// scene, effects, depth, AO, reflections, post.
pub(crate) const SPANS: usize = 8;

/// Frames whose GPU time is kept for percentiles: 18 minutes at 240 Hz.
const MAX_TIMED_FRAMES: usize = 1 << 18;

/// Mean GPU time per frame since the renderer was made, from timestamps,
/// and how the whole frame's time is spread: over the frames shown, the
/// screenshot frames apart.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct GpuTimes {
    /// Frames shown (what the times below are over).
    pub frames: u64,
    /// Whole frame (all of the below) [ms].
    pub frame_ms: f64,
    /// The whole frame's median, 99th percentile and longest [ms].
    pub frame_p50_ms: f64,
    pub frame_p99_ms: f64,
    pub frame_max_ms: f64,
    /// The shadow pass alone (all cascades) [ms].
    pub shadow_ms: f64,
    /// Of which each cascade's, finest first [ms].
    pub cascade_ms: [f64; CASCADES],
    /// The mirrors' images [ms].
    pub mirror_ms: f64,
    /// The views: ground, boxes, meshes and sky, lit [ms].
    pub scene_ms: f64,
    /// The see-through effects over the views: fences, spoke blur,
    /// particles, rain [ms].
    pub effects_ms: f64,
    /// The scene's image made readable and its depth copied at half
    /// resolution, which the AO and the reflections read (0 with
    /// neither) [ms].
    pub depth_ms: f64,
    /// Ambient occlusion: its depth mips and the pass [ms].
    pub ao_ms: f64,
    /// Screen-space reflections (0 while dry) [ms].
    pub ssr_ms: f64,
    /// Composite (AO, tone mapping, resolve) and overlay [ms].
    pub post_ms: f64,
    /// Screenshot frames, left out of all the above: how many, their mean
    /// and longest [ms].
    pub screenshot_frames: u64,
    pub screenshot_frame_ms: f64,
    pub screenshot_frame_max_ms: f64,
}

/// Frame times summed as they come back.
#[derive(Debug, Clone, Default)]
pub(crate) struct FrameStats {
    frames: u64,
    shadow_frames: u64,
    /// Seconds summed: the whole frame, then each span.
    sums: [f64; SPANS + 1],
    /// Each shadow cascade's time summed [s], over `cascade_frames`.
    cascade_sums: [f64; CASCADES],
    cascade_frames: u64,
    /// Each shown frame's whole time [ms], for its percentiles (the first
    /// `MAX_TIMED_FRAMES`).
    frame_ms: Vec<f32>,
    screenshot_frames: u64,
    /// The screenshot frames' time summed and the longest [s].
    screenshot_sum: f64,
    screenshot_max: f64,
}

impl FrameStats {
    /// With room for every frame time it keeps (1 MB): none is allocated
    /// as frames come back (APE-326).
    pub(crate) fn new() -> Self {
        Self { frame_ms: Vec::with_capacity(MAX_TIMED_FRAMES), ..Self::default() }
    }

    /// One frame's spans [s]: a screenshot frame's or one shown. The
    /// shadow span counts only when the pass was drawn, and its split by
    /// cascade [s] when it was timed.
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

    /// None before a shown frame has come back.
    pub(crate) fn times(&self) -> Option<GpuTimes> {
        let means = self.means()?;
        let mut sorted = self.frame_ms.clone();
        sorted.sort_by(f32::total_cmp);
        Some(GpuTimes {
            frame_p50_ms: percentile(&sorted, 0.5),
            frame_p99_ms: percentile(&sorted, 0.99),
            frame_max_ms: percentile(&sorted, 1.0),
            ..means
        })
    }

    /// [`Self::times`] but for the percentiles (0).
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

/// The scene pass's draw groups in the order each view draws them, each
/// timed on its own (APE-135): the boxes and
/// cars; the tree crowns up close; the rest of the scenery (stands,
/// barriers, buildings, trunks, a spruce's far cones); the track's
/// surfaces; the terrain around it; the far land's fields; the hazy crowns
/// of broadleaves and pines from mid range out (APE-147, APE-151); the
/// leaf cards; the 80 km
/// ground quad under it all; the skid marks and the sky.
pub const SCENE_GROUPS: [&str; 10] = ["cars", "crowns", "scenery", "track", "terrain", "far land", "hazes", "leaves", "ground", "sky"];

/// Where the scene pass's time goes, per draw group (`SCENE_GROUPS`),
/// summed over the views, over the frames shown.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct SceneProfile {
    /// Frames shown (what the means are over).
    pub frames: u64,
    /// Each group's GPU time per frame (between timestamps around it) [ms].
    pub group_ms: [f64; SCENE_GROUPS.len()],
    /// Each group's pixel shader invocations per frame (a pixel shaded,
    /// once per pixel whatever the MSAA, every time a draw covers it and
    /// passes the early depth test) [millions]; 0 unless
    /// `RenderOptions::count_scene_pixels`.
    pub group_pixels_m: [f64; SCENE_GROUPS.len()],
}

/// Scene group times summed as they come back.
#[derive(Debug, Clone, Default)]
pub(crate) struct SceneStats {
    frames: u64,
    /// Seconds and invocations summed per group.
    seconds: [f64; SCENE_GROUPS.len()],
    pixels: [f64; SCENE_GROUPS.len()],
}

impl SceneStats {
    /// One shown frame's groups: [s] and pixel shader invocations, each
    /// summed over its views.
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

/// The `q` quantile of sorted values, by the nearest rank (0 when empty).
pub(crate) fn percentile(sorted: &[f32], q: f64) -> f64 {
    sorted.get(((sorted.len().max(1) - 1) as f64 * q).round() as usize).map_or(0.0, |&v| f64::from(v))
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A frame of `ms` in all, its time in the scene span.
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
        // 1000 frames of 1.5 ms and 20 screenshot frames of 3 ms among
        // them: counted in, they would be the slowest 2 % and the p99.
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

        // The same frames all shown: the slow ones are the p99.
        let mut all = FrameStats::default();
        for i in 0..1020 {
            all.add(false, frame(if shot(i) { 3.0 } else { 1.5 }), true, None);
        }
        let t = all.times().unwrap();
        assert!((t.frame_p99_ms - 3.0).abs() < 1e-6, "{t:?}");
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
        // Only a screenshot frame back: nothing shown to report.
        stats.add(true, frame(2.0), true, None);
        assert_eq!(stats.times(), None);
        stats.add(false, [0.1, 0.05, 0.6, 0.02, 0.04, 0.1, 0.0, 0.1].map(|ms| ms * 1e-3), true, Some([0.02e-3, 0.03e-3, 0.05e-3]));
        stats.add(false, [0.0, 0.05, 0.6, 0.02, 0.04, 0.1, 0.0, 0.1].map(|ms| ms * 1e-3), false, None);
        let t = stats.times().unwrap();
        assert_eq!(t.frames, 2);
        // The shadow pass's mean is over the frame that drew it.
        assert!((t.shadow_ms - 0.1).abs() < 1e-9 && (t.depth_ms - 0.04).abs() < 1e-9 && (t.ao_ms - 0.1).abs() < 1e-9, "{t:?}");
        // Its cascades' too.
        assert!((t.cascade_ms[0] - 0.02).abs() < 1e-9 && (t.cascade_ms[2] - 0.05).abs() < 1e-9, "{t:?}");
        assert!((t.frame_ms - 0.96).abs() < 1e-9, "{t:?}");
        let parts = 0.5 * t.shadow_ms + t.mirror_ms + t.scene_ms + t.effects_ms + t.depth_ms + t.ao_ms + t.ssr_ms + t.post_ms;
        assert!((parts - t.frame_ms).abs() < 1e-9, "{t:?}");
    }
}
