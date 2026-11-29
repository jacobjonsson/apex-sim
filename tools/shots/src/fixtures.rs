use crate::image::{DiffStats, Img, diff, grid, heat_map};
use serde_json::{Value, json};
use std::fmt::Write as _;
use std::path::{Path, PathBuf};

pub const DEFAULT_THRESHOLD: u8 = 2;
const NOISE_SHARE_FLOOR: f64 = 0.0005;
const NOISE_MEAN_FLOOR: f64 = 0.02;
const NOISE_FACTOR: f64 = 2.0;
const SSIM_BLOCK: usize = 8;
const HEAT_FULL: u8 = 64;

pub const STAGES: [(&str, &str); 8] = [
    ("depth", "geometry: the scene's meshes, where they stand, or the camera (the depth pass)"),
    ("object", "the draw list: draws added, removed or reordered, or a draw's material constants"),
    ("normals", "surface normals: mesh normals or normal maps (the scene pass)"),
    ("albedo", "base colours: textures, vertex colours or a material's colour (the scene pass)"),
    ("material", "roughness, metallic or clearcoat (the scene pass)"),
    ("shadow", "sunlight reaching surfaces: the shadow map pass (cascades, casters) or the clouds' shadow"),
    ("occlusion", "ambient occlusion: the AO pass, or a material's own occlusion"),
    ("beauty", "lighting and post: sun and sky light, reflections (SSR), effects, exposure, tone mapping, grading (the composite)"),
];

#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub enum Verdict {
    Identical,
    WithinNoise,
    Changed,
}

impl Verdict {
    pub fn name(self) -> &'static str {
        match self {
            Verdict::Identical => "identical",
            Verdict::WithinNoise => "within noise",
            Verdict::Changed => "changed",
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Metrics {
    pub mean: f64,
    pub max: u8,
    pub changed: f64,
    pub psnr: f64,
    pub ssim: f64,
}

impl Metrics {
    pub const SAME: Metrics = Metrics { mean: 0.0, max: 0, changed: 0.0, psnr: f64::INFINITY, ssim: 1.0 };

    pub fn of(a: &Img, b: &Img, threshold: u8) -> Result<(Metrics, Vec<u8>, DiffStats), String> {
        let (d, stats) = diff(a, b, threshold)?;
        let mse = a.px.iter().zip(&b.px).map(|(p, q)| (0..3).map(|k| (f64::from(p[k]) - f64::from(q[k])).powi(2)).sum::<f64>()).sum::<f64>() / (3 * a.px.len().max(1)) as f64;
        let psnr = if mse > 0.0 { 10.0 * (255.0f64 * 255.0 / mse).log10() } else { f64::INFINITY };
        let m = Metrics { mean: stats.mean, max: stats.max, changed: stats.changed as f64 / stats.total.max(1) as f64, psnr, ssim: ssim(a, b) };
        Ok((m, d, stats))
    }

    pub fn within(&self, noise: &Metrics) -> bool {
        self.changed <= NOISE_FACTOR * noise.changed + NOISE_SHARE_FLOOR && self.mean <= NOISE_FACTOR * noise.mean + NOISE_MEAN_FLOOR
    }

    fn json(&self) -> Value {
        json!({ "mean": self.mean, "max": self.max, "changed_share": self.changed, "psnr_db": self.psnr.is_finite().then_some(self.psnr), "ssim": self.ssim })
    }
}

fn luma(p: [u8; 3]) -> f64 {
    0.2126 * f64::from(p[0]) + 0.7152 * f64::from(p[1]) + 0.0722 * f64::from(p[2])
}

pub fn ssim(a: &Img, b: &Img) -> f64 {
    let (c1, c2) = ((0.01f64 * 255.0).powi(2), (0.03f64 * 255.0).powi(2));
    let (mut sum, mut blocks) = (0.0, 0usize);
    for by in (0..a.height.saturating_sub(SSIM_BLOCK - 1)).step_by(SSIM_BLOCK) {
        for bx in (0..a.width.saturating_sub(SSIM_BLOCK - 1)).step_by(SSIM_BLOCK) {
            let (mut sa, mut sb, mut saa, mut sbb, mut sab) = (0.0, 0.0, 0.0, 0.0, 0.0);
            for y in by..by + SSIM_BLOCK {
                for x in bx..bx + SSIM_BLOCK {
                    let (u, v) = (luma(a.px[y * a.width + x]), luma(b.px[y * b.width + x]));
                    (sa, sb, saa, sbb, sab) = (sa + u, sb + v, saa + u * u, sbb + v * v, sab + u * v);
                }
            }
            let n = (SSIM_BLOCK * SSIM_BLOCK) as f64;
            let (ma, mb) = (sa / n, sb / n);
            let (va, vb, cov) = (saa / n - ma * ma, sbb / n - mb * mb, sab / n - ma * mb);
            sum += ((2.0 * ma * mb + c1) * (2.0 * cov + c2)) / ((ma * ma + mb * mb + c1) * (va + vb + c2));
            blocks += 1;
        }
    }
    if blocks == 0 { 1.0 } else { sum / blocks as f64 }
}

#[derive(Debug, Clone, PartialEq)]
pub struct Compared {
    pub scene: String,
    pub buffer: String,
    pub verdict: Verdict,
    pub metrics: Metrics,
    pub noise: Option<Metrics>,
    pub image: Option<PathBuf>,
    pub mask: Option<PathBuf>,
    pub bbox: Option<String>,
}

#[derive(Debug, Clone, PartialEq)]
pub struct SceneVerdict {
    pub scene: String,
    pub changed: Vec<String>,
    pub suspect: Option<(&'static str, &'static str)>,
}

pub const FRAME_PREFIX: &str = "frame_";
pub const FRAMES_ONLY: (&str, &str) = ("frames", "only the sequence's frames moved, not its stills: something with a history or a clock (SSR's history, the exposure's adaptation, animation, particles) or the camera's path");

pub fn is_frame(buffer: &str) -> bool {
    buffer.strip_prefix(FRAME_PREFIX).is_some_and(|n| !n.is_empty() && n.chars().all(|c| c.is_ascii_digit()))
}

pub fn suspect(changed: &[String]) -> Option<(&'static str, &'static str)> {
    STAGES.iter().copied().find(|(b, _)| changed.iter().any(|c| c == b)).or_else(|| changed.iter().any(|c| is_frame(c)).then_some(FRAMES_ONLY))
}

struct Manifest {
    dir: PathBuf,
    doc: Value,
}

impl Manifest {
    fn load(dir: &Path) -> Result<Manifest, String> {
        let path = dir.join("manifest.json");
        let text = std::fs::read_to_string(&path).map_err(|e| format!("{}: {e} (a drive fixtures output directory)", path.display()))?;
        Ok(Manifest { dir: dir.to_path_buf(), doc: serde_json::from_str(&text).map_err(|e| format!("{}: {e}", path.display()))? })
    }

    fn files(&self) -> Vec<FileEntry> {
        let mut out = Vec::new();
        for s in self.doc["scenes"].as_array().into_iter().flatten() {
            let scene = s["name"].as_str().unwrap_or_default().to_string();
            for f in s["files"].as_array().into_iter().flatten() {
                let get = |k: &str| f[k].as_str().unwrap_or_default().to_string();
                out.push((scene.clone(), get("buffer"), get("file"), get("sha256")));
            }
        }
        out
    }

    fn find(&self, scene: &str, buffer: &str) -> Option<(PathBuf, String)> {
        self.files().into_iter().find(|f| f.0 == scene && f.1 == buffer).map(|f| (self.dir.join(&f.0).join(&f.2), f.3))
    }

    fn adapter(&self) -> String {
        let a = &self.doc["adapter"];
        format!("{} (driver {})", a["name"].as_str().unwrap_or("?"), a["driver"].as_str().unwrap_or("?"))
    }
}

pub struct Report {
    pub compared: Vec<Compared>,
    pub scenes: Vec<SceneVerdict>,
    pub unpaired: Vec<String>,
    pub notes: Vec<String>,
}

impl Report {
    pub fn changed(&self) -> usize {
        self.compared.iter().filter(|c| c.verdict == Verdict::Changed).count()
    }
}

type FileEntry = (String, String, String, String);

fn lonely(these: &[FileEntry], others: &[FileEntry], side: &str) -> Vec<String> {
    let mut out = Vec::new();
    let mut scenes: Vec<&str> = these.iter().map(|f| f.0.as_str()).collect();
    scenes.dedup();
    for scene in scenes {
        let mine: Vec<&FileEntry> = these.iter().filter(|f| f.0 == scene).collect();
        let alone: Vec<&str> = mine.iter().filter(|x| !others.iter().any(|y| y.0 == x.0 && y.1 == x.1)).map(|x| x.1.as_str()).collect();
        if alone.is_empty() {
            continue;
        }
        if alone.len() == mine.len() && mine.len() > 1 {
            out.push(format!("{scene} ({side}, {} buffers)", alone.len()));
        } else {
            out.extend(alone.iter().map(|b| format!("{scene}/{b} ({side})")));
        }
    }
    out
}

pub fn compare(base: &Path, now: &Path, out: &Path, noise: Option<&Path>, threshold: u8) -> Result<Report, String> {
    let (b, n) = (Manifest::load(base)?, Manifest::load(now)?);
    let noise = noise.map(Manifest::load).transpose()?;
    let mut notes = Vec::new();
    if b.adapter() != n.adapter() {
        notes.push(format!("the two runs are on different GPUs or drivers: base {}, now {}; rounding differs between them", b.adapter(), n.adapter()));
    }
    match &noise {
        Some(m) if m.adapter() != b.adapter() => notes.push(format!("the noise run is on {}, the base on {}", m.adapter(), b.adapter())),
        None => notes.push("no noise run (--noise): every pixel that moves counts, past small floors".into()),
        _ => {}
    }
    let (bf, nf) = (b.files(), n.files());
    let mut unpaired = lonely(&bf, &nf, "base only");
    unpaired.extend(lonely(&nf, &bf, "now only"));
    let mut compared = Vec::new();
    for (scene, buffer, file, hash) in bf.iter().filter(|x| nf.iter().any(|y| y.0 == x.0 && y.1 == x.1)) {
        let (now_path, now_hash) = n.find(scene, buffer).expect("paired above");
        let base_path = b.dir.join(scene).join(file);
        if *hash == now_hash {
            compared.push(Compared { scene: scene.clone(), buffer: buffer.clone(), verdict: Verdict::Identical, metrics: Metrics::SAME, noise: None, image: None, mask: None, bbox: None });
            continue;
        }
        let (ia, ib) = (Img::load(&base_path)?, Img::load(&now_path)?);
        let (metrics, d, stats) = Metrics::of(&ia, &ib, threshold)?;
        let noise_metrics = match noise.as_ref().and_then(|m| m.find(scene, buffer)) {
            Some((_, h)) if h == *hash => Some(Metrics::SAME),
            Some((p, _)) => Some(Metrics::of(&ia, &Img::load(&p)?, threshold)?.0),
            None => None,
        };
        let floor = noise_metrics.unwrap_or(Metrics { mean: 0.0, max: 0, changed: 0.0, psnr: f64::INFINITY, ssim: 1.0 });
        let verdict = if metrics.within(&floor) { Verdict::WithinNoise } else { Verdict::Changed };
        let dir = out.join(scene);
        let image = dir.join(format!("{buffer}.png"));
        let heat = heat_map(&ia, &d, threshold, HEAT_FULL, stats.bbox);
        let (sheet, _) = grid(&[(ia.clone(), format!("base {scene}/{buffer}")), (ib.clone(), "now".into()), (heat, format!("heat (> {threshold} of 255)"))], 3, 1.0, 2000);
        sheet.save(&image)?;
        let mask = dir.join(format!("{buffer}_mask.png"));
        let mut m = Img::new(ia.width, ia.height, [0, 0, 0]);
        for (i, &v) in d.iter().enumerate() {
            if v > threshold {
                m.px[i] = [255, 255, 255];
            }
        }
        m.save(&mask)?;
        let bbox = stats.bbox.map(|r| format!("{},{},{},{}", r.x, r.y, r.w, r.h));
        compared.push(Compared { scene: scene.clone(), buffer: buffer.clone(), verdict, metrics, noise: noise_metrics, image: Some(image), mask: Some(mask), bbox });
    }
    let mut scenes: Vec<SceneVerdict> = Vec::new();
    for c in &compared {
        if !scenes.iter().any(|s| s.scene == c.scene) {
            let changed: Vec<String> = compared.iter().filter(|x| x.scene == c.scene && x.verdict == Verdict::Changed).map(|x| x.buffer.clone()).collect();
            scenes.push(SceneVerdict { scene: c.scene.clone(), suspect: suspect(&changed), changed });
        }
    }
    let report = Report { compared, scenes, unpaired, notes };
    std::fs::create_dir_all(out).map_err(|e| format!("{}: {e}", out.display()))?;
    std::fs::write(out.join("report.md"), markdown(&report, base, now, out)).map_err(|e| e.to_string())?;
    std::fs::write(out.join("report.json"), serde_json::to_string_pretty(&report_json(&report, out)).unwrap_or_default()).map_err(|e| e.to_string())?;
    Ok(report)
}

fn rel(p: &Path, out: &Path) -> String {
    p.strip_prefix(out).unwrap_or(p).display().to_string().replace('\\', "/")
}

fn markdown(r: &Report, base: &Path, now: &Path, out: &Path) -> String {
    let mut s = format!("# Visual fixtures: {} against {}\n\n", now.display(), base.display());
    let _ = writeln!(
        s,
        "{} images compared: {} identical, {} within the noise, {} changed.\n",
        r.compared.len(),
        r.compared.iter().filter(|c| c.verdict == Verdict::Identical).count(),
        r.compared.iter().filter(|c| c.verdict == Verdict::WithinNoise).count(),
        r.changed()
    );
    for n in &r.notes {
        let _ = writeln!(s, "- {n}");
    }
    for sc in r.scenes.iter().filter(|s| !s.changed.is_empty()) {
        let (stage, why) = sc.suspect.unwrap_or(("?", "?"));
        let _ = writeln!(s, "\n## {}\n\nChanged: {}. Suspected pass: **{stage}**: {why}.\n", sc.scene, sc.changed.join(", "));
        let _ = writeln!(s, "| buffer | changed px | noise | mean | max | PSNR | SSIM | bbox x,y,w,h | before / after / heat | mask |\n|---|---:|---:|---:|---:|---:|---:|---|---|---|");
        for c in r.compared.iter().filter(|c| c.scene == sc.scene && c.verdict != Verdict::Identical) {
            let m = &c.metrics;
            let _ = writeln!(
                s,
                "| {}{} | {:.3} % | {} | {:.3} | {} | {} | {:.4} | {} | `{}` | `{}` |",
                c.buffer,
                if c.verdict == Verdict::Changed { "" } else { " (noise)" },
                100.0 * m.changed,
                c.noise.map_or("-".into(), |n| format!("{:.3} %", 100.0 * n.changed)),
                m.mean,
                m.max,
                if m.psnr.is_finite() { format!("{:.1} dB", m.psnr) } else { "inf".into() },
                m.ssim,
                c.bbox.clone().unwrap_or_default(),
                c.image.as_ref().map_or(String::new(), |p| rel(p, out)),
                c.mask.as_ref().map_or(String::new(), |p| rel(p, out)),
            );
        }
    }
    if !r.unpaired.is_empty() {
        let _ = writeln!(s, "\nUnpaired: {}.", r.unpaired.join(", "));
    }
    s
}

fn report_json(r: &Report, out: &Path) -> Value {
    json!({
        "changed": r.changed(),
        "notes": r.notes,
        "unpaired": r.unpaired,
        "scenes": r.scenes.iter().map(|s| json!({ "scene": s.scene, "changed": s.changed, "suspect": s.suspect.map(|(b, why)| json!({ "buffer": b, "pass": why })) })).collect::<Vec<_>>(),
        "images": r.compared.iter().map(|c| json!({
            "scene": c.scene, "buffer": c.buffer, "verdict": c.verdict.name(), "metrics": c.metrics.json(),
            "noise": c.noise.map(|n| n.json()), "image": c.image.as_ref().map(|p| rel(p, out)), "mask": c.mask.as_ref().map(|p| rel(p, out)), "bbox": c.bbox,
        })).collect::<Vec<_>>(),
    })
}

pub fn print(r: &Report, out: &Path) {
    for n in &r.notes {
        println!("note: {n}");
    }
    for c in r.compared.iter().filter(|c| c.verdict != Verdict::Identical) {
        let m = &c.metrics;
        println!(
            "{}/{}: {} ({:.3} % of pixels past the threshold, mean {:.3}, max {}, PSNR {:.1} dB, SSIM {:.4}{})",
            c.scene,
            c.buffer,
            c.verdict.name(),
            100.0 * m.changed,
            m.mean,
            m.max,
            m.psnr,
            m.ssim,
            c.noise.map_or(String::new(), |n| format!("; noise {:.3} %", 100.0 * n.changed))
        );
    }
    for s in r.scenes.iter().filter(|s| !s.changed.is_empty()) {
        if let Some((b, why)) = s.suspect {
            println!("{}: changed {}; suspected pass: {b}: {why}", s.scene, s.changed.join(", "));
        }
    }
    if !r.unpaired.is_empty() {
        println!("unpaired: {}", r.unpaired.join(", "));
    }
    println!(
        "fixtures: {} images, {} identical, {} within noise, {} changed; {}",
        r.compared.len(),
        r.compared.iter().filter(|c| c.verdict == Verdict::Identical).count(),
        r.compared.iter().filter(|c| c.verdict == Verdict::WithinNoise).count(),
        r.changed(),
        out.join("report.md").display()
    );
}

#[cfg(test)]
mod tests {
    use super::*;

    fn noisy(w: usize, h: usize) -> Img {
        let mut img = Img::new(w, h, [0, 0, 0]);
        for (i, p) in img.px.iter_mut().enumerate() {
            let v = ((i * 7919) % 251) as u8;
            *p = [v, v / 2, 255 - v];
        }
        img
    }

    #[test]
    fn metrics_of_equal_and_different_images() {
        let a = noisy(64, 48);
        let (m, _, _) = Metrics::of(&a, &a, 2).unwrap();
        assert_eq!((m.mean, m.max, m.changed, m.psnr, m.ssim), (0.0, 0, 0.0, f64::INFINITY, 1.0));
        let mut b = a.clone();
        for p in b.px.iter_mut().take(64 * 8) {
            *p = [255, 255, 255];
        }
        let (m, _, stats) = Metrics::of(&a, &b, 2).unwrap();
        assert!((m.changed - 8.0 / 48.0).abs() < 0.02 && m.max > 100 && m.psnr < 30.0 && m.ssim < 0.9, "{m:?}");
        assert_eq!(stats.bbox.map(|r| (r.y, r.h)), Some((0, 8)));
    }

    #[test]
    fn the_noise_floor_excuses_what_a_rerun_moves() {
        let small = Metrics { mean: 0.01, max: 3, changed: 0.0002, psnr: 70.0, ssim: 0.9999 };
        assert!(small.within(&Metrics::SAME), "under the floors");
        let some = Metrics { mean: 0.3, max: 20, changed: 0.01, psnr: 50.0, ssim: 0.99 };
        assert!(!some.within(&Metrics::SAME));
        assert!(some.within(&Metrics { mean: 0.2, max: 20, changed: 0.008, psnr: 50.0, ssim: 0.99 }));
    }

    #[test]
    fn the_suspect_is_the_earliest_buffer_that_changed() {
        let v = |b: &[&str]| b.iter().map(|s| s.to_string()).collect::<Vec<_>>();
        assert_eq!(suspect(&v(&["beauty", "shadow"])).map(|s| s.0), Some("shadow"));
        assert_eq!(suspect(&v(&["beauty", "normals", "depth"])).map(|s| s.0), Some("depth"));
        assert_eq!(suspect(&v(&["beauty"])).map(|s| s.0), Some("beauty"));
        assert_eq!(suspect(&v(&[])), None);
        assert_eq!(suspect(&v(&["frame_03", "frame_04"])).map(|s| s.0), Some("frames"));
        assert_eq!(suspect(&v(&["frame_03", "shadow"])).map(|s| s.0), Some("shadow"));
        assert!(is_frame("frame_00") && !is_frame("frame_") && !is_frame("frames") && !is_frame("beauty"));
    }

    fn write_run(dir: &Path, scenes: &[(&str, &[(&str, &Img)])]) {
        let mut list = Vec::new();
        for (scene, files) in scenes {
            let mut fl = Vec::new();
            for (buffer, img) in files.iter() {
                let path = dir.join(scene).join(format!("{buffer}.png"));
                img.save(&path).unwrap();
                let bytes = std::fs::read(&path).unwrap();
                let hash = format!("{:016x}{}", bytes.len(), bytes.iter().fold(0u64, |h, &b| h.wrapping_mul(1099511628211) ^ u64::from(b)));
                fl.push(json!({ "buffer": buffer, "file": format!("{buffer}.png"), "sha256": hash }));
            }
            list.push(json!({ "name": scene, "files": fl }));
        }
        std::fs::write(dir.join("manifest.json"), serde_json::to_string(&json!({ "adapter": { "name": "test", "driver": "1.0" }, "scenes": list })).unwrap()).unwrap();
    }

    #[test]
    fn a_changed_shadow_is_reported_with_its_pictures_and_pass() {
        let root = std::env::temp_dir().join(format!("apex-shots-fixtures-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&root);
        let (base, now, out) = (root.join("base"), root.join("now"), root.join("out"));
        let a = noisy(64, 48);
        let mut dark = a.clone();
        for p in dark.px.iter_mut().skip(64 * 20).take(64 * 10) {
            *p = [p[0] / 3, p[1] / 3, p[2] / 3];
        }
        write_run(&base, &[("s", &[("beauty", &a), ("depth", &a), ("shadow", &a)])]);
        write_run(&now, &[("s", &[("beauty", &dark), ("depth", &a), ("shadow", &dark)]), ("t", &[("beauty", &a)])]);
        let r = compare(&base, &now, &out, None, DEFAULT_THRESHOLD).unwrap();
        assert_eq!(r.changed(), 2);
        assert_eq!(r.scenes[0].suspect.map(|s| s.0), Some("shadow"));
        assert!(r.compared.iter().any(|c| c.buffer == "depth" && c.verdict == Verdict::Identical));
        assert_eq!(r.unpaired, vec!["t/beauty (now only)".to_string()]);
        let shadow = r.compared.iter().find(|c| c.buffer == "shadow").unwrap();
        assert!(shadow.image.as_ref().unwrap().exists() && shadow.mask.as_ref().unwrap().exists());
        assert_eq!(shadow.bbox.as_deref(), Some("0,20,64,10"));
        assert!(std::fs::read_to_string(out.join("report.md")).unwrap().contains("Suspected pass: **shadow**"));
        let r = compare(&base, &now, &root.join("out2"), Some(&now), DEFAULT_THRESHOLD).unwrap();
        assert_eq!(r.changed(), 0, "a noise run that moves as much excuses it");
        let _ = std::fs::remove_dir_all(&root);
    }
}
