use super::calibrate::{Buffers, Kind, Rng, perturb};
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
    pub deterministic_failures: Vec<String>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct SceneState {
    pub scene: String,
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

fn write_pair(dir: &Path, a: &Img, b: &Img) -> Result<(), String> {
    a.save(&dir.join("a.png"))?;
    b.save(&dir.join("b.png"))?;
    let (d, stats) = diff(a, b, HEAT_THRESHOLD)?;
    heat_map(a, &d, HEAT_THRESHOLD, HEAT_FULL, stats.bbox).save(&dir.join("diff.png"))?;
    if let Some(r) = stats.bbox.filter(|r| (r.w * r.h) as f64 <= ZOOM_MAX_AREA * (a.width * a.height) as f64) {
        let x = r.x.saturating_sub(ZOOM_PAD);
        let y = r.y.saturating_sub(ZOOM_PAD);
        let pad = Rect { x, y, w: (r.x + r.w + ZOOM_PAD).min(a.width) - x, h: (r.y + r.h + ZOOM_PAD).min(a.height) - y };
        let zoom = (900.0 / pad.w.max(pad.h) as f64).clamp(1.0, 8.0);
        let (sheet, _) = grid(&[(a.crop(pad), "A".into()), (b.crop(pad), "B".into())], 2, zoom, 2000);
        sheet.save(&dir.join("zoom.png"))?;
    }
    Ok(())
}

struct Pending {
    origin: Origin,
    base: Img,
    now: Img,
    deterministic_failures: Vec<String>,
}

fn load_buffer(dir: &Path, scene: &str, buffer: &str) -> Option<Img> {
    Img::load(&dir.join(scene).join(format!("{buffer}.png"))).ok()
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
        let mut state = SceneState { scene: c.scene.clone(), verdict: c.verdict.name().into(), deterministic_failures: Vec::new(), image: c.image.as_ref().map(|p| super::rel(p, o.out)) };
        if c.verdict == Verdict::Changed {
            let base = Img::load(&o.base.join(&c.scene).join("beauty.png"))?;
            let now = Img::load(&o.now.join(&c.scene).join("beauty.png"))?;
            state.deterministic_failures = deterministic_failures(&base, &now, &contract.deterministic);
            pending.push(Pending { origin: Origin::Fixture { scene: c.scene.clone() }, base, now, deterministic_failures: state.deterministic_failures.clone() });
        }
        scenes.push(state);
    }
    for u in report.unpaired.iter().filter(|u| u.contains("base only")) {
        let scene = u.split(['/', ' ']).next().unwrap_or(u).to_string();
        if !scenes.iter().any(|s| s.scene == scene) {
            scenes.push(SceneState { scene, verdict: "missing".into(), deterministic_failures: vec![format!("the current run has no picture for it ({u})")], image: None });
        }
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
            pending.push(Pending { origin: Origin::Calibration { scene, perturbation: kind.name().into() }, base, now, deterministic_failures: Vec::new() });
        }
    }
    rng.shuffle(&mut pending);
    let packet = o.out.join(PACKET);
    let mut items = Vec::new();
    let mut ids = Vec::new();
    for p in &pending {
        let id = fresh_id(&mut rng, &ids);
        let base_side = if rng.coin() { Side::A } else { Side::B };
        let (a, b) = match base_side {
            Side::A => (&p.base, &p.now),
            Side::B => (&p.now, &p.base),
        };
        write_pair(&packet.join("items").join(&id), a, b)?;
        ids.push(id.clone());
        items.push(Sealed { id, origin: p.origin.clone(), base_side, deterministic_failures: p.deterministic_failures.clone() });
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
    let listing: Vec<serde_json::Value> = ids
        .iter()
        .map(|id| {
            let dir = packet.join("items").join(id);
            let files: Vec<&str> = ["a.png", "b.png", "diff.png", "zoom.png"].into_iter().filter(|f| dir.join(f).exists()).collect();
            serde_json::json!({ "id": id, "files": files.iter().map(|f| format!("items/{id}/{f}")).collect::<Vec<_>>() })
        })
        .collect();
    let categories: Vec<&str> = contract.for_stills().map(|c| c.name.as_str()).collect();
    write_json(&packet.join("items.json"), &serde_json::json!({ "categories": categories, "items": listing }))?;
    std::fs::write(packet.join("README.md"), instructions(&contract, &ids)).map_err(|e| e.to_string())?;
    Ok(key)
}

pub fn instructions(contract: &Contract, ids: &[String]) -> String {
    let mut s = String::from(
        "# Visual grading packet\n\n\
         You are an independent grader of rendered pictures from a racing simulator. Each item is a pair of \
         pictures of one scene, A and B, rendered by two versions of the renderer, or made to differ on \
         purpose. You do not know which is the older one, and must not try to find out: judge only what you \
         see. Read only files in this directory.\n\n\
         For each item, open `items/<id>/a.png` and `items/<id>/b.png`. `diff.png` is a heat map of where \
         they differ (over A, dimmed; coloured where any channel moved by more than 2 of 255, white at 64 \
         and above, the changed area outlined). `zoom.png`, when present, is the changed area of A and B \
         side by side, enlarged. Then, for every category below, decide which picture is worse:\n\n",
    );
    for c in contract.for_stills() {
        let _ = writeln!(s, "- **{}**: {}", c.name, c.question);
    }
    let _ = writeln!(
        s,
        "\nFor each category give `worse` (\"a\", \"b\" or \"neither\"), `severity` (0 none, 1 minor: visible on a \
         close look, 2 clear: a person would notice in play, 3 severe: broken), `confidence` (0 to 1: how sure \
         you are of this call) and a short `note` saying what and where. A difference you cannot see is \
         \"neither\", severity 0. A change that is neither better nor worse (a different but equally correct \
         picture) is also \"neither\". Be sure before you call a defect, and say so with a low confidence when \
         you are not.\n\n\
         Answer with one JSON document and nothing else (write it to the file you were told to, if you were \
         told one):\n\n```json\n{{\n  \"grader\": \"<your name>\",\n  \"model\": \"<your model, if you know it>\",\n  \"items\": [\n    {{\n      \"id\": \"{}\",\n      \"categories\": {{\n{}\n      }}\n    }}\n  ]\n}}\n```\n\nGrade every item, every category. The items ({}):\n",
        ids.first().map_or("p000000", String::as_str),
        contract.for_stills().map(|c| format!("        \"{}\": {{ \"worse\": \"neither\", \"severity\": 0, \"confidence\": 0.9, \"note\": \"\" }}", c.name)).collect::<Vec<_>>().join(",\n"),
        ids.len()
    );
    for id in ids {
        let _ = writeln!(s, "- `{id}`");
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
}
