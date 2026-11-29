use crate::image::{Img, Rect};
use std::collections::HashMap;

#[derive(Debug, Clone, Copy)]
pub struct Rng(u64);

impl Rng {
    pub fn new(seed: u64) -> Rng {
        Rng(seed ^ 0x9E37_79B9_7F4A_7C15)
    }

    pub fn next(&mut self) -> u64 {
        self.0 = self.0.wrapping_add(0x9E37_79B9_7F4A_7C15);
        let mut z = self.0;
        z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
        z ^ (z >> 31)
    }

    pub fn below(&mut self, n: usize) -> usize {
        (self.next() % n.max(1) as u64) as usize
    }

    pub fn coin(&mut self) -> bool {
        self.next() & 1 == 1
    }

    pub fn shuffle<T>(&mut self, v: &mut [T]) {
        for i in (1..v.len()).rev() {
            v.swap(i, self.below(i + 1));
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Kind {
    Exposure,
    LostShadow,
    Tint,
    Shift,
    Fireflies,
    BlackBlocks,
    Banding,
    Tear,
    Jitter,
    Flicker,
    Ghost,
    Dither,
}

impl Kind {
    pub const FAILURES: [Kind; 8] = [Kind::Exposure, Kind::LostShadow, Kind::Tint, Kind::Shift, Kind::Fireflies, Kind::BlackBlocks, Kind::Banding, Kind::Tear];
    pub const CONTROLS: usize = 2;
    pub const TEMPORAL: [Kind; 3] = [Kind::Jitter, Kind::Flicker, Kind::Ghost];
    pub const SEQUENCE_CONTROLS: usize = 1;

    pub fn name(self) -> &'static str {
        match self {
            Kind::Exposure => "lighting.exposure",
            Kind::LostShadow => "lighting.lost_shadow",
            Kind::Tint => "materials.tint",
            Kind::Shift => "geometry.shift",
            Kind::Fireflies => "artifacts.fireflies",
            Kind::BlackBlocks => "artifacts.black_blocks",
            Kind::Banding => "artifacts.banding",
            Kind::Tear => "artifacts.tear",
            Kind::Jitter => "temporal.jitter",
            Kind::Flicker => "temporal.flicker",
            Kind::Ghost => "temporal.ghost",
            Kind::Dither => "control.dither",
        }
    }

    pub fn about(self) -> &'static str {
        match self {
            Kind::Exposure => "the whole picture 30 % darker",
            Kind::LostShadow => "shadowed pixels (the shadow buffer, not the sky) 1.7x brighter, as if the shadow map lost its casters",
            Kind::Tint => "one object's pixels (the object buffer) tinted magenta",
            Kind::Shift => "one object's region shifted sideways, leaving seams",
            Kind::Fireflies => "bright 2x2 specks scattered over the picture",
            Kind::BlackBlocks => "a few black blocks, as a NaN spread by a blur leaves",
            Kind::Banding => "the top 40 % of the picture quantized to steps of 24 of 255",
            Kind::Tear => "a band of rows shifted sideways",
            Kind::Jitter => "every frame after the first shifted by up to 2 pixels at random, as a camera or projection jitter leaves",
            Kind::Flicker => "one object's pixels (the object buffer) brightened on every other frame",
            Kind::Ghost => "each frame blended 45 % with the frame before it, a trail as a history without rejection leaves",
            Kind::Dither => "a control: 2 % of pixels moved by 1 of 255, invisible",
        }
    }

    pub fn category(self) -> Option<&'static str> {
        self.name().split_once('.').map(|(c, _)| c).filter(|c| *c != "control")
    }

    pub fn from_name(name: &str) -> Option<Kind> {
        Kind::FAILURES.into_iter().chain(Kind::TEMPORAL).chain([Kind::Dither]).find(|k| k.name() == name)
    }
}

#[derive(Debug, Clone, Copy, Default)]
pub struct Buffers<'a> {
    pub object: Option<&'a Img>,
    pub shadow: Option<&'a Img>,
}

fn scale(p: [u8; 3], f: f64) -> [u8; 3] {
    p.map(|v| (f64::from(v) * f).round().clamp(0.0, 255.0) as u8)
}

fn luma(p: [u8; 3]) -> f64 {
    0.2126 * f64::from(p[0]) + 0.7152 * f64::from(p[1]) + 0.0722 * f64::from(p[2])
}

pub fn object_mask(object: Option<&Img>, width: usize, height: usize) -> Vec<bool> {
    let total = width * height;
    let centre = || {
        let r = Rect { x: width / 3, y: height / 3, w: (width / 3).max(1), h: (height / 3).max(1) };
        (0..total).map(|i| (r.x..r.x + r.w).contains(&(i % width)) && (r.y..r.y + r.h).contains(&(i / width))).collect()
    };
    let Some(obj) = object.filter(|o| (o.width, o.height) == (width, height)) else { return centre() };
    let mut counts: HashMap<[u8; 3], usize> = HashMap::new();
    for &p in &obj.px {
        *counts.entry(p).or_default() += 1;
    }
    let mut pick: Vec<([u8; 3], usize)> = counts.into_iter().filter(|&(c, n)| c != [0, 0, 0] && n * 4 <= total && n * 200 >= total).collect();
    pick.sort_by(|a, b| b.1.cmp(&a.1).then(a.0.cmp(&b.0)));
    match pick.first() {
        Some(&(colour, _)) => obj.px.iter().map(|&p| p == colour).collect(),
        None => centre(),
    }
}

fn bbox(mask: &[bool], width: usize) -> Option<Rect> {
    let (mut x0, mut y0, mut x1, mut y1) = (usize::MAX, usize::MAX, 0, 0);
    for (i, _) in mask.iter().enumerate().filter(|(_, m)| **m) {
        let (x, y) = (i % width, i / width);
        (x0, y0, x1, y1) = (x0.min(x), y0.min(y), x1.max(x), y1.max(y));
    }
    (x0 != usize::MAX).then(|| Rect { x: x0, y: y0, w: x1 - x0 + 1, h: y1 - y0 + 1 })
}

pub fn perturb(base: &Img, kind: Kind, buffers: Buffers, rng: &mut Rng) -> Img {
    let (w, h) = (base.width, base.height);
    let mut out = base.clone();
    match kind {
        Kind::Exposure => out.px.iter_mut().for_each(|p| *p = scale(*p, 0.7)),
        Kind::LostShadow => {
            let sky = |i: usize| buffers.object.filter(|o| (o.width, o.height) == (w, h)).is_some_and(|o| o.px[i] == [0, 0, 0]);
            let shadowed: Vec<bool> = match buffers.shadow.filter(|s| (s.width, s.height) == (w, h)) {
                Some(s) => s.px.iter().enumerate().map(|(i, &p)| luma(p) < 100.0 && !sky(i)).collect(),
                None => vec![false; w * h],
            };
            let lit_share = shadowed.iter().filter(|s| **s).count() as f64 / (w * h).max(1) as f64;
            let shadowed = if lit_share >= 0.02 { shadowed } else { (0..w * h).map(|i| i / w >= h * 3 / 5).collect() };
            for (p, _) in out.px.iter_mut().zip(&shadowed).filter(|(_, s)| **s) {
                *p = scale(*p, 1.7);
            }
        }
        Kind::Tint => {
            let mask = object_mask(buffers.object, w, h);
            for (p, _) in out.px.iter_mut().zip(&mask).filter(|(_, m)| **m) {
                *p = [p[0].saturating_add(70), (f64::from(p[1]) * 0.55) as u8, p[2].saturating_add(50)];
            }
        }
        Kind::Shift => {
            let mask = object_mask(buffers.object, w, h);
            let r = bbox(&mask, w).unwrap_or(Rect { x: w / 3, y: h / 3, w: w / 3, h: h / 3 });
            let dx = (r.w / 10).max(8);
            for y in r.y..r.y + r.h {
                for x in r.x..(r.x + r.w).min(w) {
                    out.px[y * w + x] = base.px[y * w + x.saturating_sub(dx)];
                }
            }
        }
        Kind::Fireflies => {
            for _ in 0..(w * h / 1600).max(8) {
                let (x, y) = (rng.below(w.saturating_sub(1)), rng.below(h.saturating_sub(1)));
                let c = if rng.coin() { [255, 255, 255] } else { [255, 250, 120] };
                for (dx, dy) in [(0, 0), (1, 0), (0, 1), (1, 1)] {
                    out.set(x + dx, y + dy, c);
                }
            }
        }
        Kind::BlackBlocks => {
            for _ in 0..6 {
                let side = 8 + rng.below(9);
                let x = w / 6 + rng.below((w * 2 / 3).saturating_sub(side).max(1));
                let y = h / 6 + rng.below((h * 2 / 3).saturating_sub(side).max(1));
                out.fill(Rect { x, y, w: side.min(w - x), h: side.min(h - y) }, [0, 0, 0]);
            }
        }
        Kind::Banding => {
            for p in out.px.iter_mut().take(w * (h * 2 / 5)) {
                *p = p.map(|v| (v / 24) * 24 + 12);
            }
        }
        Kind::Tear => {
            let band = (h / 10).max(2);
            let y0 = h / 4 + rng.below((h / 2).max(1));
            let dx = (w / 40).max(6);
            for y in y0..(y0 + band).min(h) {
                for x in 0..w {
                    out.px[y * w + x] = base.px[y * w + (x + w - dx) % w];
                }
            }
        }
        Kind::Dither => {
            for _ in 0..(w * h / 50) {
                let i = rng.below(w * h);
                let k = rng.below(3);
                let v = &mut out.px[i][k];
                *v = if *v == 255 || (rng.coin() && *v > 0) { *v - 1 } else { *v + 1 };
            }
        }
        Kind::Jitter | Kind::Flicker | Kind::Ghost => {}
    }
    out
}

const GHOST_HISTORY: f64 = 0.45;
const FLICKER_GAIN: f64 = 1.45;
const FLICKER_LIFT: u8 = 18;
const JITTER_PX: usize = 2;

fn shifted(f: &Img, dx: isize, dy: isize) -> Img {
    let (w, h) = (f.width as isize, f.height as isize);
    let mut out = f.clone();
    for y in 0..h {
        for x in 0..w {
            let (sx, sy) = ((x - dx).clamp(0, w - 1), (y - dy).clamp(0, h - 1));
            out.px[(y * w + x) as usize] = f.px[(sy * w + sx) as usize];
        }
    }
    out
}

fn jitter_step(rng: &mut Rng) -> (isize, isize) {
    let span = 2 * JITTER_PX + 1;
    loop {
        let (dx, dy) = (rng.below(span) as isize - JITTER_PX as isize, rng.below(span) as isize - JITTER_PX as isize);
        if (dx, dy) != (0, 0) {
            return (dx, dy);
        }
    }
}

fn blend(now: &Img, history: &Img, keep: f64) -> Img {
    let px = now.px.iter().zip(&history.px).map(|(p, q)| [0, 1, 2].map(|k| (f64::from(p[k]) * (1.0 - keep) + f64::from(q[k]) * keep).round() as u8)).collect();
    Img { width: now.width, height: now.height, px }
}

pub fn perturb_sequence(frames: &[Img], kind: Kind, buffers: Buffers, rng: &mut Rng) -> Vec<Img> {
    match kind {
        Kind::Jitter => frames.iter().enumerate().map(|(k, f)| if k == 0 { f.clone() } else { let (dx, dy) = jitter_step(rng); shifted(f, dx, dy) }).collect(),
        Kind::Flicker => {
            let Some(first) = frames.first() else { return Vec::new() };
            let mask = object_mask(buffers.object, first.width, first.height);
            frames
                .iter()
                .enumerate()
                .map(|(k, f)| {
                    let mut out = f.clone();
                    if k % 2 == 1 {
                        for (p, _) in out.px.iter_mut().zip(&mask).filter(|(_, m)| **m) {
                            *p = scale(*p, FLICKER_GAIN).map(|v| v.saturating_add(FLICKER_LIFT));
                        }
                    }
                    out
                })
                .collect()
        }
        Kind::Ghost => {
            let mut out: Vec<Img> = Vec::with_capacity(frames.len());
            for f in frames {
                let next = match out.last() {
                    Some(history) => blend(f, history, GHOST_HISTORY),
                    None => f.clone(),
                };
                out.push(next);
            }
            out
        }
        _ => frames.iter().map(|f| perturb(f, kind, buffers, rng)).collect(),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::score::fixtures_metrics;

    fn scene(w: usize, h: usize) -> (Img, Img, Img) {
        let mut beauty = Img::new(w, h, [0, 0, 0]);
        let mut object = Img::new(w, h, [10, 10, 10]);
        let mut shadow = Img::new(w, h, [255, 255, 255]);
        for y in 0..h {
            for x in 0..w {
                let v = (40 + (x * 150 / w) + (y * 50 / h)) as u8;
                beauty.set(x, y, [v, v / 2 + 40, 200 - v / 2]);
                if (w / 2..w / 2 + w / 5).contains(&x) && (h / 2..h / 2 + h / 5).contains(&y) {
                    object.set(x, y, [200, 30, 30]);
                    beauty.set(x, y, [220, 60, 40]);
                }
                if y > h * 3 / 4 {
                    shadow.set(x, y, [20, 20, 20]);
                }
            }
        }
        (beauty, object, shadow)
    }

    #[test]
    fn every_failure_moves_the_picture_and_the_control_hardly_does() {
        let (beauty, object, shadow) = scene(160, 90);
        let buffers = Buffers { object: Some(&object), shadow: Some(&shadow) };
        for kind in Kind::FAILURES {
            let out = perturb(&beauty, kind, buffers, &mut Rng::new(7));
            let m = fixtures_metrics(&beauty, &out);
            assert!(m.changed > 0.002 && m.max >= 12, "{}: {m:?}", kind.name());
            assert!(kind.category().is_some());
        }
        let out = perturb(&beauty, Kind::Dither, buffers, &mut Rng::new(7));
        let m = fixtures_metrics(&beauty, &out);
        assert!(m.changed == 0.0 && m.max <= 2 && m.ssim > 0.999, "{m:?}");
        assert_eq!(Kind::Dither.category(), None);
    }

    #[test]
    fn every_temporal_fault_moves_later_frames_and_the_control_hardly_does() {
        let (beauty, object, _) = scene(160, 90);
        let frames: Vec<Img> = (0..6).map(|k| shifted(&beauty, 3 * k as isize, 0)).collect();
        let buffers = Buffers { object: Some(&object), shadow: None };
        for kind in Kind::TEMPORAL {
            assert_eq!(kind.category(), Some("temporal"), "{}", kind.name());
            let out = perturb_sequence(&frames, kind, buffers, &mut Rng::new(5));
            assert_eq!(out.len(), frames.len());
            assert_eq!(out[0], frames[0], "{}: the first frame stays as it was", kind.name());
            let worst = frames.iter().zip(&out).map(|(a, b)| fixtures_metrics(a, b)).fold((0.0f64, 0u8), |m, x| (m.0.max(x.changed), m.1.max(x.max)));
            assert!(worst.0 > 0.002 && worst.1 >= 12, "{}: {worst:?}", kind.name());
            assert_eq!(out, perturb_sequence(&frames, kind, buffers, &mut Rng::new(5)), "{} is seeded", kind.name());
        }
        let flicker = perturb_sequence(&frames, Kind::Flicker, buffers, &mut Rng::new(5));
        assert!(flicker[2] == frames[2] && flicker[1] != frames[1] && flicker[1].at(10, 10) == frames[1].at(10, 10), "only the object, only every other frame");
        let control = perturb_sequence(&frames, Kind::Dither, buffers, &mut Rng::new(5));
        assert!(frames.iter().zip(&control).all(|(a, b)| fixtures_metrics(a, b).changed == 0.0));
        assert_eq!(Kind::from_name("temporal.ghost"), Some(Kind::Ghost));
    }

    #[test]
    fn the_tint_lands_on_the_object_the_buffer_names() {
        let (beauty, object, _) = scene(160, 90);
        let out = perturb(&beauty, Kind::Tint, Buffers { object: Some(&object), shadow: None }, &mut Rng::new(1));
        assert_eq!(out.at(10, 10), beauty.at(10, 10));
        assert_ne!(out.at(90, 50), beauty.at(90, 50));
    }

    #[test]
    fn perturbations_are_seeded() {
        let (beauty, ..) = scene(120, 80);
        let a = perturb(&beauty, Kind::Fireflies, Buffers::default(), &mut Rng::new(3));
        let b = perturb(&beauty, Kind::Fireflies, Buffers::default(), &mut Rng::new(3));
        assert_eq!(a, b);
        assert_eq!(Kind::from_name("artifacts.tear"), Some(Kind::Tear));
    }
}
