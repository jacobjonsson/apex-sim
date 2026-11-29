use super::calibrate::{Buffers, Kind, Rng, perturb, perturb_sequence};
use super::contract::Contract;
use super::{Side, read_json, write_json};
use crate::fixtures::{self, Verdict};
use crate::image::{Img, Rect, diff, grid, heat_map};
use serde::{Deserialize, Serialize};
use std::fmt::Write as _;
use std::path::{Path, PathBuf};

pub const PACKET: &str = "packet";
pub const KEY: &str = "sealed/key.json";
const HEAT_THRESHOLD: u8 = 2;
const HEAT_FULL: u8 = 64;
const ZOOM_PAD: usize = 24;
const ZOOM_MAX_AREA: f64 = 0.4;
const STRIP_COLUMNS: usize = 4;
const FRAME_MAX_WIDTH: usize = 960;

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case", tag = "kind")]
pub enum Origin {
    Fixture { scene: String },
    Calibration { scene: String, perturbation: String },
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct Sealed {
    pub id: String,
    pub origin: Origin,
    pub base_side: Side,
    #[serde(default)]
    pub sequence: bool,
    #[serde(default)]
    pub deterministic_failures: Vec<String>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct SceneState {
    pub scene: String,
    #[serde(default)]
    pub sequence: bool,
    pub verdict: String,
    #[serde(default)]
    pub deterministic_failures: Vec<String>,
    #[serde(default)]
    pub image: Option<String>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct Key {
    pub base: String,
    pub now: String,
    pub noise: Option<String>,
    pub seed: u64,
    pub contract: String,
    pub scenes: Vec<SceneState>,
    pub items: Vec<Sealed>,
}

impl Key {
    pub fn load(out: &Path) -> Result<Key, String> {
        read_json(&out.join(KEY))
    }
}

#[derive(Debug, Clone)]
pub struct Options<'a> {
    pub base: &'a Path,
    pub now: &'a Path,
    pub out: &'a Path,
    pub noise: Option<&'a Path>,
    pub seed: u64,
    pub contract_path: &'a Path,
    pub calibrate: bool,
}

fn luma(p: [u8; 3]) -> f64 {
    0.2126 * f64::from(p[0]) + 0.7152 * f64::from(p[1]) + 0.0722 * f64::from(p[2])
}

fn luma_span(img: &Img) -> f64 {
    let (lo, hi) = img.px.iter().map(|&p| luma(p)).fold((f64::MAX, f64::MIN), |(lo, hi), l| (lo.min(l), hi.max(l)));
    if img.px.is_empty() { 0.0 } else { hi - lo }
}

fn black_share(img: &Img) -> f64 {
    img.px.iter().filter(|&&p| p == [0, 0, 0]).count() as f64 / img.px.len().max(1) as f64
}

pub fn deterministic_failures(base: &Img, now: &Img, rules: &super::contract::Deterministic) -> Vec<String> {
    let mut out = Vec::new();
    if (base.width, base.height) != (now.width, now.height) {
        out.push(format!("size changed: {}x{} -> {}x{}", base.width, base.height, now.width, now.height));
        return out;
    }
    let (sb, sn) = (luma_span(base), luma_span(now));
    if sn < rules.blank_luma_span && sb >= rules.blank_luma_span {
        out.push(format!("blank picture: luma spans {sn:.1} of 255 (base {sb:.1}, limit {})", rules.blank_luma_span));
    }
    let (bb, bn) = (black_share(base), black_share(now));
    if bn - bb > rules.black_pixel_growth {
        out.push(format!("pure black pixels {:.3} % -> {:.3} % (growth limit {:.3} %): NaNs or a missing draw", 100.0 * bb, 100.0 * bn, 100.0 * rules.black_pixel_growth));
    }
    out
}

fn fresh_id(rng: &mut Rng, taken: &[String]) -> String {
    loop {
        let id = format!("p{:06x}", rng.next() & 0xFF_FFFF);
        if !taken.contains(&id) {
            return id;
        }
    }
}

fn zoom_rect(r: Rect, width: usize, height: usize) -> Option<Rect> {
    if (r.w * r.h) as f64 > ZOOM_MAX_AREA * (width * height) as f64 {
        return None;
    }
    let x = r.x.saturating_sub(ZOOM_PAD);
    let y = r.y.saturating_sub(ZOOM_PAD);
    Some(Rect { x, y, w: (r.x + r.w + ZOOM_PAD).min(width) - x, h: (r.y + r.h + ZOOM_PAD).min(height) - y })
}

fn zoom_factor(r: Rect) -> f64 {
    (900.0 / r.w.max(r.h) as f64).clamp(1.0, 8.0)
}

fn write_pair(dir: &Path, a: &Img, b: &Img) -> Result<(), String> {
    a.save(&dir.join("a.png"))?;
    b.save(&dir.join("b.png"))?;
    let (d, stats) = diff(a, b, HEAT_THRESHOLD)?;
    heat_map(a, &d, HEAT_THRESHOLD, HEAT_FULL, stats.bbox).save(&dir.join("diff.png"))?;
    if let Some(pad) = stats.bbox.and_then(|r| zoom_rect(r, a.width, a.height)) {
        let (sheet, _) = grid(&[(a.crop(pad), "A".into()), (b.crop(pad), "B".into())], 2, zoom_factor(pad), 2000);
        sheet.save(&dir.join("zoom.png"))?;
    }
    Ok(())
}

fn union(a: Option<Rect>, b: Option<Rect>) -> Option<Rect> {
    match (a, b) {
        (Some(p), Some(q)) => {
            let (x, y) = (p.x.min(q.x), p.y.min(q.y));
            Some(Rect { x, y, w: (p.x + p.w).max(q.x + q.w) - x, h: (p.y + p.h).max(q.y + q.h) - y })
        }
        (p, q) => p.or(q),
    }
}

fn frame_file(side: &str, k: usize) -> String {
    format!("frames/{side}_{k:02}.png")
}

fn frame_to_step_through(f: &Img) -> Img {
    let shrink = f.width.div_ceil(FRAME_MAX_WIDTH).max(1);
    f.resize(f.width / shrink, f.height / shrink)
}

fn write_sequence(dir: &Path, a: &[Img], b: &[Img]) -> Result<(), String> {
    for (side, frames) in [("a", a), ("b", b)] {
        let label = side.to_uppercase();
        for (k, f) in frames.iter().enumerate() {
            frame_to_step_through(f).save(&dir.join(frame_file(side, k)))?;
        }
        let tiles: Vec<(Img, String)> = frames.iter().enumerate().map(|(k, f)| (f.clone(), format!("{label} frame {}", k + 1))).collect();
        grid(&tiles, STRIP_COLUMNS, 1.0, 2000).0.save(&dir.join(format!("{side}.png")))?;
        let mut steps = Vec::with_capacity(frames.len().saturating_sub(1));
        for (k, w) in frames.windows(2).enumerate() {
            let (d, _) = diff(&w[0], &w[1], HEAT_THRESHOLD)?;
            steps.push((heat_map(&w[1], &d, HEAT_THRESHOLD, HEAT_FULL, None), format!("{label} frame {} to {}", k + 1, k + 2)));
        }
        if !steps.is_empty() {
            grid(&steps, STRIP_COLUMNS, 1.0, 2000).0.save(&dir.join(format!("{side}_steps.png")))?;
        }
    }
    let mut changed: Option<Rect> = None;
    let mut heats = Vec::with_capacity(a.len());
    for (k, (x, y)) in a.iter().zip(b).enumerate() {
        let (d, stats) = diff(x, y, HEAT_THRESHOLD)?;
        changed = union(changed, stats.bbox);
        heats.push((heat_map(x, &d, HEAT_THRESHOLD, HEAT_FULL, stats.bbox), format!("frame {}", k + 1)));
    }
    grid(&heats, STRIP_COLUMNS, 1.0, 2000).0.save(&dir.join("diff.png"))?;
    let first = a.first().ok_or("an empty sequence")?;
    if let Some(pad) = changed.and_then(|r| zoom_rect(r, first.width, first.height)) {
        let tiles: Vec<(Img, String)> = [("A", a), ("B", b)].iter().flat_map(|(label, frames)| frames.iter().enumerate().map(move |(k, f)| (f.crop(pad), format!("{label} {}", k + 1)))).collect();
        grid(&tiles, a.len(), zoom_factor(pad), 2000).0.save(&dir.join("zoom.png"))?;
    }
    Ok(())
}

enum Shown {
    Still { base: Img, now: Img },
    Sequence { base: Vec<Img>, now: Vec<Img> },
}

struct Pending {
    origin: Origin,
    shown: Shown,
    deterministic_failures: Vec<String>,
}

fn load_buffer(dir: &Path, scene: &str, buffer: &str) -> Option<Img> {
    Img::load(&dir.join(scene).join(format!("{buffer}.png"))).ok()
}

fn load_frames(dir: &Path, scene: &str, names: &[&str]) -> Result<Vec<Img>, String> {
    names.iter().map(|n| Img::load(&dir.join(scene).join(format!("{n}.png")))).collect()
}

fn sequences(report: &fixtures::Report) -> Vec<(String, Vec<&fixtures::Compared>)> {
    let mut out: Vec<(String, Vec<&fixtures::Compared>)> = Vec::new();
    for c in report.compared.iter().filter(|c| fixtures::is_frame(&c.buffer)) {
        match out.iter_mut().find(|(s, _)| *s == c.scene) {
            Some((_, frames)) => frames.push(c),
            None => out.push((c.scene.clone(), vec![c])),
        }
    }
    for (_, frames) in &mut out {
        frames.sort_by(|a, b| a.buffer.cmp(&b.buffer));
    }
    out
}

fn missing_frames(report: &fixtures::Report, scene: &str) -> Vec<String> {
    let prefix = format!("{scene}/{}", fixtures::FRAME_PREFIX);
    report.unpaired.iter().filter(|u| u.starts_with(&prefix) && u.contains("base only")).cloned().collect()
}

fn sequence_failures(base: &[Img], now: &[Img], names: &[&str], rules: &super::contract::Deterministic) -> Vec<String> {
    base.iter().zip(now).zip(names).flat_map(|((b, n), name)| deterministic_failures(b, n, rules).into_iter().map(move |f| format!("{name}: {f}"))).collect()
}

pub fn prepare(o: &Options) -> Result<Key, String> {
    let contract = Contract::load(o.contract_path)?;
    for stale in [PACKET, "sealed", "grades", "compare"] {
        let p = o.out.join(stale);
        if p.exists() {
            std::fs::remove_dir_all(&p).map_err(|e| format!("{}: {e}", p.display()))?;
        }
    }
    let report = fixtures::compare(o.base, o.now, &o.out.join("compare"), o.noise, fixtures::DEFAULT_THRESHOLD)?;
    let mut scenes = Vec::new();
    let mut pending = Vec::new();
    for c in report.compared.iter().filter(|c| c.buffer == "beauty") {
        let mut state = SceneState { scene: c.scene.clone(), sequence: false, verdict: c.verdict.name().into(), deterministic_failures: Vec::new(), image: c.image.as_ref().map(|p| super::rel(p, o.out)) };
        if c.verdict == Verdict::Changed {
            let base = Img::load(&o.base.join(&c.scene).join("beauty.png"))?;
            let now = Img::load(&o.now.join(&c.scene).join("beauty.png"))?;
            state.deterministic_failures = deterministic_failures(&base, &now, &contract.deterministic);
            pending.push(Pending { origin: Origin::Fixture { scene: c.scene.clone() }, shown: Shown::Still { base, now }, deterministic_failures: state.deterministic_failures.clone() });
        }
        scenes.push(state);
    }
    for u in report.unpaired.iter().filter(|u| u.contains("base only")) {
        let scene = u.split(['/', ' ']).next().unwrap_or(u).to_string();
        if !scenes.iter().any(|s| s.scene == scene) {
            scenes.push(SceneState { scene, sequence: false, verdict: "missing".into(), deterministic_failures: vec![format!("the current run has no picture for it ({u})")], image: None });
        }
    }
    let runs = sequences(&report);
    for (scene, frames) in &runs {
        let verdict = frames.iter().map(|c| c.verdict).max().unwrap_or(Verdict::Identical);
        let missing = missing_frames(&report, scene);
        let image = frames.iter().find(|c| c.verdict == Verdict::Changed).and_then(|c| c.image.as_ref()).map(|p| super::rel(p, o.out));
        let mut state = SceneState { scene: scene.clone(), sequence: true, verdict: verdict.name().into(), deterministic_failures: Vec::new(), image };
        state.deterministic_failures.extend(missing.iter().map(|m| format!("the current run lacks a frame ({m})")));
        if verdict == Verdict::Changed {
            let names: Vec<&str> = frames.iter().map(|c| c.buffer.as_str()).collect();
            let (base, now) = (load_frames(o.base, scene, &names)?, load_frames(o.now, scene, &names)?);
            state.deterministic_failures.extend(sequence_failures(&base, &now, &names, &contract.deterministic));
            pending.push(Pending { origin: Origin::Fixture { scene: scene.clone() }, shown: Shown::Sequence { base, now }, deterministic_failures: state.deterministic_failures.clone() });
        }
        scenes.push(state);
    }
    let mut rng = Rng::new(o.seed);
    if o.calibrate {
        let pool: Vec<String> = report.compared.iter().filter(|c| c.buffer == "beauty").map(|c| c.scene.clone()).collect();
        if pool.is_empty() {
            return Err("no beauty pictures in the base run to calibrate on".into());
        }
        let kinds: Vec<Kind> = Kind::FAILURES.into_iter().chain(std::iter::repeat_n(Kind::Dither, Kind::CONTROLS)).collect();
        for kind in kinds {
            let scene = pool[rng.below(pool.len())].clone();
            let base = Img::load(&o.base.join(&scene).join("beauty.png"))?;
            let (object, shadow) = (load_buffer(o.base, &scene, "object"), load_buffer(o.base, &scene, "shadow"));
            let now = perturb(&base, kind, Buffers { object: object.as_ref(), shadow: shadow.as_ref() }, &mut rng);
            pending.push(Pending { origin: Origin::Calibration { scene, perturbation: kind.name().into() }, shown: Shown::Still { base, now }, deterministic_failures: Vec::new() });
        }
        let kinds: Vec<Kind> = if runs.is_empty() { Vec::new() } else { Kind::TEMPORAL.into_iter().chain(std::iter::repeat_n(Kind::Dither, Kind::SEQUENCE_CONTROLS)).collect() };
        for kind in kinds {
            let (scene, frames) = &runs[rng.below(runs.len())];
            let names: Vec<&str> = frames.iter().map(|c| c.buffer.as_str()).collect();
            let base = load_frames(o.base, scene, &names)?;
            let (object, shadow) = (load_buffer(o.base, scene, "object"), load_buffer(o.base, scene, "shadow"));
            let now = perturb_sequence(&base, kind, Buffers { object: object.as_ref(), shadow: shadow.as_ref() }, &mut rng);
            pending.push(Pending { origin: Origin::Calibration { scene: scene.clone(), perturbation: kind.name().into() }, shown: Shown::Sequence { base, now }, deterministic_failures: Vec::new() });
        }
    }
    rng.shuffle(&mut pending);
    let packet = o.out.join(PACKET);
    let mut items = Vec::new();
    let mut ids = Vec::new();
    for p in &pending {
        let id = fresh_id(&mut rng, &ids);
        let base_side = if rng.coin() { Side::A } else { Side::B };
        let dir = packet.join("items").join(&id);
        let sequence = match &p.shown {
            Shown::Still { base, now } => {
                let (a, b) = if base_side == Side::A { (base, now) } else { (now, base) };
                write_pair(&dir, a, b)?;
                false
            }
            Shown::Sequence { base, now } => {
                let (a, b) = if base_side == Side::A { (base, now) } else { (now, base) };
                write_sequence(&dir, a, b)?;
                true
            }
        };
        ids.push(id.clone());
        items.push(Sealed { id, origin: p.origin.clone(), base_side, sequence, deterministic_failures: p.deterministic_failures.clone() });
    }
    let key = Key {
        base: super::slash(o.base),
        now: super::slash(o.now),
        noise: o.noise.map(super::slash),
        seed: o.seed,
        contract: super::slash(o.contract_path),
        scenes,
        items,
    };
    write_json(&o.out.join(KEY), &key)?;
    let listing: Vec<serde_json::Value> = key
        .items
        .iter()
        .map(|item| {
            let id = &item.id;
            let dir = packet.join("items").join(id);
            let mut files: Vec<String> = ["a.png", "b.png", "a_steps.png", "b_steps.png", "diff.png", "zoom.png"].into_iter().filter(|f| dir.join(f).exists()).map(String::from).collect();
            if item.sequence {
                for side in ["a", "b"] {
                    files.extend((0..).map(|k| frame_file(side, k)).take_while(|f| dir.join(f).exists()));
                }
            }
            serde_json::json!({
                "id": id,
                "kind": if item.sequence { "sequence" } else { "pair" },
                "categories": contract.names(item.sequence),
                "files": files.iter().map(|f| format!("items/{id}/{f}")).collect::<Vec<_>>(),
            })
        })
        .collect();
    write_json(&packet.join("items.json"), &serde_json::json!({ "categories": contract.names(false), "sequence_categories": contract.names(true), "items": listing }))?;
    let (pairs, runs): (Vec<&Sealed>, Vec<&Sealed>) = key.items.iter().partition(|i| !i.sequence);
    let ids = |v: &[&Sealed]| v.iter().map(|i| i.id.clone()).collect::<Vec<_>>();
    std::fs::write(packet.join("README.md"), instructions(&contract, &ids(&pairs), &ids(&runs))).map_err(|e| e.to_string())?;
    Ok(key)
}

fn answer_template(contract: &Contract, sequence: bool) -> String {
    contract.asked(sequence).map(|c| format!("        \"{}\": {{ \"worse\": \"neither\", \"severity\": 0, \"confidence\": 0.9, \"note\": \"\" }}", c.name)).collect::<Vec<_>>().join(",\n")
}

pub fn instructions(contract: &Contract, ids: &[String], sequence_ids: &[String]) -> String {
    let mut s = String::from(
        "# Visual grading packet\n\n\
         You are an independent grader of rendered pictures from a racing simulator. Each item shows one \
         scene twice, A and B, rendered by two versions of the renderer, or made to differ on purpose. You \
         do not know which is the older one, and must not try to find out: judge only what you see. Read \
         only files in this directory.\n\n\
         There are two kinds of item. A **pair** is one picture each. A **sequence** is a few frames in a \
         row each, the camera moving at a fixed clock, and asks only what changes from frame to frame.\n\n\
         ## Pairs\n\n\
         For each pair, open `items/<id>/a.png` and `items/<id>/b.png`. `diff.png` is a heat map of where \
         they differ (over A, dimmed; coloured where any channel moved by more than 2 of 255, white at 64 \
         and above, the changed area outlined). `zoom.png`, when present, is the changed area of A and B \
         side by side, enlarged. Then, for every category below, decide which picture is worse:\n\n",
    );
    for c in contract.asked(false) {
        let _ = writeln!(s, "- **{}**: {}", c.name, c.question);
    }
    if !sequence_ids.is_empty() {
        let _ = writeln!(
            s,
            "\n## Sequences\n\n\
             For each sequence, `items/<id>/a.png` and `b.png` are A's and B's frames in order, left to right \
             and row by row (labelled); `frames/a_00.png`, `frames/a_01.png` .. and `frames/b_00.png` .. are \
             the same frames, larger (at most 960 px wide; `zoom.png` has the changed area at full size): step through them in order. `a_steps.png` and `b_steps.png` are \
             heat maps of what moved from each frame to the next within one side. The camera moves, so edges \
             move in both; look for what moves in one and not the other: a patch that brightens and darkens \
             in turn, edges that shake, a trail or a double image behind what moves, detail that crawls or \
             pops in. `diff.png` is A against B frame by frame, and `zoom.png`, when present, the changed \
             area of every frame of A (top row) and B (bottom row), enlarged. Judge only motion over time: \
             a fault you can see in a single frame belongs to the pairs. For every category below, decide \
             which sequence is worse:\n"
        );
        for c in contract.asked(true) {
            let _ = writeln!(s, "- **{}**: {}", c.name, c.question);
        }
    }
    let _ = writeln!(
        s,
        "\n## Answer\n\nFor each category give `worse` (\"a\", \"b\" or \"neither\"), `severity` (0 none, 1 minor: visible on a \
         close look, 2 clear: a person would notice in play, 3 severe: broken), `confidence` (0 to 1: how sure \
         you are of this call) and a short `note` saying what and where. A difference you cannot see is \
         \"neither\", severity 0. A change that is neither better nor worse (a different but equally correct \
         picture) is also \"neither\". Be sure before you call a defect, and say so with a low confidence when \
         you are not.\n\n\
         Answer with one JSON document and nothing else (write it to the file you were told to, if you were \
         told one). A pair answers the pair categories, a sequence the sequence categories:\n\n```json\n{{\n  \"grader\": \"<your name>\",\n  \"model\": \"<your model, if you know it>\",\n  \"items\": [\n    {{\n      \"id\": \"{}\",\n      \"categories\": {{\n{}\n      }}\n    }}{}\n  ]\n}}\n```\n\nGrade every item, every category it asks. The pairs ({}):\n",
        ids.first().map_or("p000000", String::as_str),
        answer_template(contract, false),
        sequence_ids.first().map_or(String::new(), |id| format!(",\n    {{\n      \"id\": \"{id}\",\n      \"categories\": {{\n{}\n      }}\n    }}", answer_template(contract, true))),
        ids.len()
    );
    for id in ids {
        let _ = writeln!(s, "- `{id}`");
    }
    if !sequence_ids.is_empty() {
        let _ = writeln!(s, "\nThe sequences ({}):\n", sequence_ids.len());
        for id in sequence_ids {
            let _ = writeln!(s, "- `{id}`");
        }
    }
    s
}

pub fn packet_dir(out: &Path) -> PathBuf {
    out.join(PACKET)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::score::contract::Deterministic;

    #[test]
    fn deterministic_failures_catch_blank_and_black_pictures() {
        let rules = Deterministic { blank_luma_span: 4.0, black_pixel_growth: 0.005 };
        let mut base = Img::new(40, 30, [90, 90, 90]);
        base.fill(Rect { x: 0, y: 0, w: 20, h: 30 }, [200, 180, 150]);
        assert!(deterministic_failures(&base, &base, &rules).is_empty());
        let blank = Img::new(40, 30, [12, 12, 12]);
        assert!(deterministic_failures(&base, &blank, &rules)[0].starts_with("blank picture"));
        let mut holes = base.clone();
        holes.fill(Rect { x: 5, y: 5, w: 4, h: 4 }, [0, 0, 0]);
        assert!(deterministic_failures(&base, &holes, &rules)[0].starts_with("pure black pixels"));
        assert!(deterministic_failures(&base, &Img::new(41, 30, [1, 1, 1]), &rules)[0].starts_with("size changed"));
    }

    #[test]
    fn a_sequence_packet_steps_through_frames_no_wider_than_960_px() {
        let sizes = |w: usize, h: usize| {
            let f = frame_to_step_through(&Img::new(w, h, [90, 90, 90]));
            (f.width, f.height)
        };
        assert_eq!(sizes(1280, 720), (640, 360));
        assert_eq!(sizes(1600, 900), (800, 450));
        assert_eq!(sizes(960, 540), (960, 540));
        assert_eq!(sizes(96, 64), (96, 64));
    }
}
