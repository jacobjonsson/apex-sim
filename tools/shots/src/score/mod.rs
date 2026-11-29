pub mod calibrate;
pub mod contract;
pub mod grades;
pub mod judge;
pub mod packet;

use contract::Contract;
use serde::{Deserialize, Serialize, de::DeserializeOwned};
use std::path::{Path, PathBuf};

pub const DEFAULT_SEED: u64 = 341;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Side {
    A,
    B,
}

pub fn slash(p: &Path) -> String {
    p.display().to_string().replace('\\', "/")
}

pub fn rel(p: &Path, root: &Path) -> String {
    slash(p.strip_prefix(root).unwrap_or(p))
}

pub fn read_json<T: DeserializeOwned>(path: &Path) -> Result<T, String> {
    let text = std::fs::read_to_string(path).map_err(|e| format!("{}: {e}", path.display()))?;
    serde_json::from_str(&text).map_err(|e| format!("{}: {e}", path.display()))
}

pub fn write_json<T: Serialize>(path: &Path, value: &T) -> Result<(), String> {
    if let Some(dir) = path.parent() {
        std::fs::create_dir_all(dir).map_err(|e| format!("{}: {e}", dir.display()))?;
    }
    let text = serde_json::to_string_pretty(value).map_err(|e| e.to_string())?;
    std::fs::write(path, text).map_err(|e| format!("{}: {e}", path.display()))
}

#[cfg(test)]
pub fn fixtures_metrics(a: &crate::image::Img, b: &crate::image::Img) -> crate::fixtures::Metrics {
    crate::fixtures::Metrics::of(a, b, crate::fixtures::DEFAULT_THRESHOLD).expect("same size").0
}

pub const USAGE: &str = "\
  shots score BASE NOW OUT [--noise DIR] [--grader NAME]... [--seed N]
              [--contract FILE] [--no-calibration]
      independent visual scoring of two `drive fixtures` runs (APE-341,
      docs/VISUAL_SCORING.md): the deterministic comparison first (shots
      fixtures; a blank picture, NaN-black pixels, a size change or a
      missing scene fail whatever any grader says), then each beauty
      picture and each sequence (frame_NN.png, asked the temporal
      category) that changed past the noise, mixed with calibration
      pairs of known failures and controls (temporal ones on the
      sequences), as blind A / B items in OUT/packet/ (README.md tells
      a grader what to do); the named
      command graders (data/visual/scoring.toml) grade it, then judge.
      Disagreement, low confidence, too few calibrated graders or a
      minor regression need review; exits 0 pass, 1 fail, 3 needs review
  shots score prepare BASE NOW OUT [--noise DIR] [--seed N] [--no-calibration]
      only the packet (and the sealed key in OUT/sealed/, which no grader
      may read); a grader (an agent, a person) writes OUT/grades/NAME.json
  shots score grade OUT --grader NAME [--grader NAME]...
      runs command graders on a prepared packet
  shots score judge OUT
      unblinds every OUT/grades/*.json, calibrates each grader and judges:
      OUT/result.json (verification-result schema; cargo xtask report
      OUT) and OUT/report.md";

#[derive(Debug, Default)]
struct ScoreArgs {
    paths: Vec<PathBuf>,
    noise: Option<PathBuf>,
    graders: Vec<String>,
    seed: Option<u64>,
    contract: Option<PathBuf>,
    no_calibration: bool,
}

fn parse(args: &[String]) -> Result<ScoreArgs, String> {
    let mut out = ScoreArgs::default();
    let mut it = args.iter();
    while let Some(a) = it.next() {
        let mut value = |what: &str| it.next().cloned().ok_or_else(|| format!("{a} needs {what}"));
        match a.as_str() {
            "--noise" => out.noise = Some(PathBuf::from(value("a directory")?)),
            "--grader" => out.graders.push(value("a grader's name")?),
            "--seed" => out.seed = Some(value("a number")?.parse().map_err(|_| "--seed wants a whole number".to_string())?),
            "--contract" => out.contract = Some(PathBuf::from(value("a contract file")?)),
            "--no-calibration" => out.no_calibration = true,
            s if s.starts_with("--") => return Err(format!("unknown option {s} (see --help)")),
            _ => out.paths.push(PathBuf::from(a)),
        }
    }
    Ok(out)
}

fn command_line(args: &[String]) -> String {
    format!("cargo run --release -p apex-shots -- score {}", apex_evidence::shell_join(args))
}

pub fn cli(args: &[String]) -> Result<u8, String> {
    let (verb, rest) = match args.first().map(String::as_str) {
        Some(v @ ("prepare" | "grade" | "judge")) => (v, &args[1..]),
        _ => ("all", args),
    };
    let a = parse(rest)?;
    let contract_path = a.contract.clone().unwrap_or_else(Contract::default_path);
    let contract = Contract::load(&contract_path)?;
    let want = |n: usize, what: &str| if a.paths.len() == n { Ok(()) } else { Err(format!("score {verb} wants {what} (see --help)")) };
    let prepare = |out: &Path| {
        let o = packet::Options {
            base: &a.paths[0],
            now: &a.paths[1],
            out,
            noise: a.noise.as_deref(),
            seed: a.seed.unwrap_or(DEFAULT_SEED),
            contract_path: &contract_path,
            calibrate: !a.no_calibration,
        };
        let key = packet::prepare(&o)?;
        let real = key.items.iter().filter(|i| matches!(i.origin, packet::Origin::Fixture { .. })).count();
        let sequences = key.items.iter().filter(|i| i.sequence).count();
        println!(
            "score: {} scenes and sequences, {real} changed past the noise, {} items to grade ({sequences} of them sequences) in {}",
            key.scenes.len(),
            key.items.len(),
            packet::packet_dir(out).join("README.md").display()
        );
        Ok::<_, String>(())
    };
    let grade = |out: &Path| {
        for name in &a.graders {
            let path = grades::run(contract.grader(name)?, &packet::packet_dir(out), out)?;
            println!("score: {name} graded, {}", path.display());
        }
        Ok::<_, String>(())
    };
    match verb {
        "prepare" => {
            want(3, "BASE NOW OUT")?;
            prepare(&a.paths[2])?;
            Ok(0)
        }
        "grade" => {
            want(1, "OUT --grader NAME")?;
            if a.graders.is_empty() {
                return Err("score grade needs --grader NAME".into());
            }
            grade(&a.paths[0])?;
            Ok(0)
        }
        "judge" => {
            want(1, "OUT")?;
            judge(&a.paths[0], &contract, command_line(args))
        }
        _ => {
            want(3, "BASE NOW OUT")?;
            let out = &a.paths[2];
            prepare(out)?;
            grade(out)?;
            judge(out, &contract, command_line(args))
        }
    }
}

pub fn judge(out: &Path, contract: &Contract, command: String) -> Result<u8, String> {
    let key = packet::Key::load(out)?;
    let graders: Vec<grades::GradeFile> = grades::load_all(out)?.into_iter().map(|(g, _)| g).collect();
    let judged = judge::judge(out, contract, &key, &graders, command);
    std::fs::write(out.join("result.json"), judged.report.to_json()).map_err(|e| e.to_string())?;
    std::fs::write(out.join("report.md"), &judged.markdown).map_err(|e| e.to_string())?;
    for c in &judged.report.checks {
        println!("{:<13} {:<40} {}", c.status.word(), c.id, c.summary);
    }
    println!("score: {} ({})", judged.report.status.word(), out.join("report.md").display());
    Ok(judged.report.status.exit_code())
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::image::{Img, Rect};
    use apex_evidence::Status;
    use grades::{Call, GradeFile, ItemGrade, Worse};
    use packet::{Key, Origin};
    use serde_json::json;
    use std::collections::BTreeMap;

    fn picture(w: usize, h: usize, seed: usize) -> Img {
        let mut img = Img::new(w, h, [0, 0, 0]);
        for (i, p) in img.px.iter_mut().enumerate() {
            let (x, y) = (i % w, i / w);
            let v = (30 + (x * 170 / w) + ((i * 7919 + seed) % 13)) as u8;
            *p = [v, (60 + y * 120 / h) as u8, 200 - v / 2];
        }
        img
    }

    fn write_run(dir: &Path, scenes: &[(&str, &Img)]) {
        let mut list = Vec::new();
        for (scene, img) in scenes {
            let path = dir.join(scene).join("beauty.png");
            img.save(&path).unwrap();
            let (hash, _) = apex_evidence::sha256::of_file(&path).unwrap();
            list.push(json!({ "name": scene, "files": [{ "buffer": "beauty", "file": "beauty.png", "sha256": hash }] }));
        }
        std::fs::write(dir.join("manifest.json"), serde_json::to_string(&json!({ "adapter": { "name": "test", "driver": "1" }, "scenes": list })).unwrap()).unwrap();
    }

    fn oracle(key: &Key, name: &str, contract: &Contract, fixture_regress: u8) -> GradeFile {
        let items = key
            .items
            .iter()
            .map(|item| {
                let now_side = if item.base_side == Side::A { Worse::B } else { Worse::A };
                let (cat, sev) = match &item.origin {
                    Origin::Calibration { perturbation, .. } => (calibrate::Kind::from_name(perturbation).and_then(calibrate::Kind::category), 2),
                    Origin::Fixture { .. } => (Some(if item.sequence { "temporal" } else { "lighting" }), fixture_regress),
                };
                let categories: BTreeMap<String, Call> = contract
                    .asked(item.sequence)
                    .map(|c| {
                        let hit = cat == Some(c.name.as_str()) && sev > 0;
                        (c.name.clone(), Call { worse: if hit { now_side } else { Worse::Neither }, severity: if hit { sev } else { 0 }, confidence: 0.9, note: String::new() })
                    })
                    .collect();
                ItemGrade { id: item.id.clone(), categories }
            })
            .collect();
        GradeFile { grader: name.into(), model: Some("oracle".into()), items }
    }

    #[test]
    fn blind_pairs_are_scored_and_a_deterministic_failure_outvotes_every_grader() {
        let root = std::env::temp_dir().join(format!("apex-shots-score-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&root);
        let (base, now, out) = (root.join("base"), root.join("now"), root.join("out"));
        let (s1, s2, s3) = (picture(96, 64, 1), picture(96, 64, 2), picture(96, 64, 3));
        let mut s2_now = s2.clone();
        s2_now.px.iter_mut().for_each(|p| *p = p.map(|v| v / 2 + 20));
        let mut s3_now = s3.clone();
        s3_now.fill(Rect { x: 10, y: 10, w: 30, h: 20 }, [0, 0, 0]);
        write_run(&base, &[("same", &s1), ("darker", &s2), ("holes", &s3)]);
        write_run(&now, &[("same", &s1), ("darker", &s2_now), ("holes", &s3_now)]);
        let contract_path = Contract::default_path();
        let contract = Contract::load(&contract_path).unwrap();
        let o = packet::Options { base: &base, now: &now, out: &out, noise: None, seed: 5, contract_path: &contract_path, calibrate: true };
        let key = packet::prepare(&o).unwrap();
        assert_eq!(key.items.len(), 2 + calibrate::Kind::FAILURES.len() + calibrate::Kind::CONTROLS);
        assert!(key.items.iter().any(|i| i.base_side == Side::A) && key.items.iter().any(|i| i.base_side == Side::B), "blind: both sides used");
        let readme = std::fs::read_to_string(out.join("packet/README.md")).unwrap();
        assert!(!readme.contains("darker") && !readme.contains("calibration.") && !readme.contains("base"), "the packet must not leak the key");
        for item in &key.items {
            assert!(out.join("packet/items").join(&item.id).join("a.png").exists());
        }
        let holes = key.scenes.iter().find(|s| s.scene == "holes").unwrap();
        assert!(holes.deterministic_failures[0].starts_with("pure black pixels"));

        for g in ["one", "two"] {
            write_json(&out.join("grades").join(format!("{g}.json")), &oracle(&key, g, &contract, 0)).unwrap();
        }
        let graders: Vec<GradeFile> = grades::load_all(&out).unwrap().into_iter().map(|(g, _)| g).collect();
        let r = judge::judge(&out, &contract, &key, &graders, "test".into()).report;
        let status = |id: &str| r.checks.iter().find(|c| c.id == id).unwrap_or_else(|| panic!("{id}")).status;
        assert_eq!(status("score.calibration.one"), Status::Pass);
        assert_eq!(status("score.scene.same"), Status::Pass);
        assert_eq!(status("score.scene.darker"), Status::Pass, "both graders call it no worse");
        assert_eq!(status("score.scene.holes"), Status::Fail, "no vote overrides a deterministic failure");
        assert!(r.checks.iter().find(|c| c.id == "score.scene.holes").unwrap().summary.contains("votes cannot override"));

        let split = [oracle(&key, "one", &contract, 0), oracle(&key, "two", &contract, 2)];
        let r = judge::judge(&out, &contract, &key, &split, "test".into()).report;
        assert_eq!(r.checks.iter().find(|c| c.id == "score.scene.darker").unwrap().status, Status::NeedsReview, "disagreement");

        let agree = [oracle(&key, "one", &contract, 3), oracle(&key, "two", &contract, 2)];
        let r = judge::judge(&out, &contract, &key, &agree, "test".into()).report;
        assert_eq!(r.checks.iter().find(|c| c.id == "score.scene.darker").unwrap().status, Status::Fail);

        let mut blind = oracle(&key, "blind", &contract, 0);
        blind.items.iter_mut().for_each(|i| i.categories.values_mut().for_each(|c| *c = Call { worse: Worse::Neither, severity: 0, confidence: 0.9, note: String::new() }));
        let r = judge::judge(&out, &contract, &key, &[oracle(&key, "one", &contract, 0), blind], "test".into()).report;
        assert_eq!(r.checks.iter().find(|c| c.id == "score.calibration.blind").unwrap().status, Status::NeedsReview, "a grader that sees nothing is not calibrated");
        assert_eq!(r.checks.iter().find(|c| c.id == "score.scene.darker").unwrap().status, Status::NeedsReview, "one calibrated grader is too few");

        std::fs::remove_dir_all(&root).ok();
    }

    fn moving(w: usize, h: usize, k: usize) -> Img {
        let mut img = Img::new(w, h, [0, 0, 0]);
        for (i, p) in img.px.iter_mut().enumerate() {
            let (x, y) = (i % w + 3 * k, i / w);
            let stripe = if (x / 6) % 2 == 0 { 40 } else { 0 };
            *p = [(60 + stripe + (x * 90 / w) % 90) as u8, (70 + y * 100 / h) as u8, (150 - stripe) as u8];
        }
        img
    }

    fn write_sequence_run(dir: &Path, scenes: &[(&str, &Img, &[Img])]) {
        let mut list = Vec::new();
        for (scene, still, frames) in scenes {
            let mut files = Vec::new();
            let named = std::iter::once(("beauty".to_string(), *still)).chain(frames.iter().enumerate().map(|(k, f)| (format!("frame_{k:02}"), f)));
            for (buffer, img) in named {
                let path = dir.join(scene).join(format!("{buffer}.png"));
                img.save(&path).unwrap();
                let (hash, _) = apex_evidence::sha256::of_file(&path).unwrap();
                files.push(json!({ "buffer": buffer, "file": format!("{buffer}.png"), "sha256": hash }));
            }
            list.push(json!({ "name": scene, "files": files }));
        }
        std::fs::write(dir.join("manifest.json"), serde_json::to_string(&json!({ "adapter": { "name": "test", "driver": "1" }, "scenes": list })).unwrap()).unwrap();
    }

    #[test]
    fn a_changed_sequence_is_graded_for_temporal_faults_and_calibrated_with_them() {
        let root = std::env::temp_dir().join(format!("apex-shots-score-seq-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&root);
        let (base, now, out) = (root.join("base"), root.join("now"), root.join("out"));
        let still = picture(96, 64, 4);
        let frames: Vec<Img> = (0..6).map(|k| moving(96, 64, k)).collect();
        let mut flicker = frames.clone();
        for f in flicker.iter_mut().skip(1).step_by(2) {
            f.fill(Rect { x: 30, y: 20, w: 20, h: 16 }, [250, 250, 250]);
        }
        let mut holes = frames.clone();
        holes[2].fill(Rect { x: 10, y: 10, w: 30, h: 20 }, [0, 0, 0]);
        write_sequence_run(&base, &[("pan", &still, &frames), ("nan", &still, &frames)]);
        write_sequence_run(&now, &[("pan", &still, &flicker), ("nan", &still, &holes)]);
        let contract_path = Contract::default_path();
        let contract = Contract::load(&contract_path).unwrap();
        let o = packet::Options { base: &base, now: &now, out: &out, noise: None, seed: 11, contract_path: &contract_path, calibrate: true };
        let key = packet::prepare(&o).unwrap();
        let sequences = key.items.iter().filter(|i| i.sequence).count();
        assert_eq!(sequences, 2 + calibrate::Kind::TEMPORAL.len() + calibrate::Kind::SEQUENCE_CONTROLS);
        assert_eq!(key.items.len(), sequences + calibrate::Kind::FAILURES.len() + calibrate::Kind::CONTROLS);
        for kind in calibrate::Kind::TEMPORAL {
            assert!(key.items.iter().any(|i| i.sequence && matches!(&i.origin, Origin::Calibration { perturbation, .. } if perturbation == kind.name())), "{}", kind.name());
        }
        let readme = std::fs::read_to_string(out.join("packet/README.md")).unwrap();
        assert!(readme.contains("**temporal**") && readme.contains("## Sequences"), "{readme}");
        assert!(!readme.contains("pan") && !readme.contains("calibration.") && !readme.contains("base"), "the packet must not leak the key");
        let item = key.items.iter().find(|i| i.sequence).unwrap();
        for f in ["a.png", "b.png", "a_steps.png", "b_steps.png", "diff.png", "frames/a_00.png", "frames/b_05.png"] {
            assert!(out.join("packet/items").join(&item.id).join(f).exists(), "{f}");
        }
        let listing: serde_json::Value = read_json(&out.join("packet/items.json")).unwrap();
        let entry = listing["items"].as_array().unwrap().iter().find(|e| e["id"] == item.id.as_str()).unwrap();
        assert_eq!((entry["kind"].as_str(), entry["categories"].clone()), (Some("sequence"), json!(["temporal"])));
        let nan = key.scenes.iter().find(|s| s.sequence && s.scene == "nan").unwrap();
        assert!(nan.deterministic_failures[0].starts_with("frame_02: pure black pixels"), "{:?}", nan.deterministic_failures);
        assert!(key.scenes.iter().any(|s| !s.sequence && s.scene == "pan" && s.verdict == "identical"));

        let status = |r: &apex_evidence::Report, id: &str| r.checks.iter().find(|c| c.id == id).unwrap_or_else(|| panic!("{id}")).status;
        let calm = [oracle(&key, "one", &contract, 0), oracle(&key, "two", &contract, 0)];
        let r = judge::judge(&out, &contract, &key, &calm, "test".into()).report;
        assert_eq!(status(&r, "score.calibration.one"), Status::Pass);
        assert_eq!(status(&r, "score.sequence.pan"), Status::Pass);
        assert_eq!(status(&r, "score.scene.pan"), Status::Pass);
        assert_eq!(status(&r, "score.sequence.nan"), Status::Fail, "no vote overrides a deterministic failure in one frame");
        let flickers = [oracle(&key, "one", &contract, 2), oracle(&key, "two", &contract, 3)];
        let r = judge::judge(&out, &contract, &key, &flickers, "test".into()).report;
        assert_eq!(status(&r, "score.sequence.pan"), Status::Fail, "both graders see the flicker");

        let mut stills_only = oracle(&key, "stills", &contract, 0);
        stills_only.items.iter_mut().filter(|g| key.items.iter().any(|i| i.id == g.id && i.sequence)).for_each(|g| g.categories.values_mut().for_each(|c| *c = Call { worse: Worse::Neither, severity: 0, confidence: 0.9, note: String::new() }));
        let r = judge::judge(&out, &contract, &key, &[oracle(&key, "one", &contract, 0), stills_only], "test".into()).report;
        assert_eq!(status(&r, "score.calibration.stills"), Status::NeedsReview, "a grader blind to motion misses the temporal faults");

        std::fs::remove_dir_all(&root).ok();
    }

    #[test]
    fn options_parse() {
        let a = parse(&["b".into(), "n".into(), "o".into(), "--grader".into(), "x".into(), "--grader".into(), "y".into(), "--seed".into(), "9".into()]).unwrap();
        assert_eq!((a.paths.len(), a.graders.len(), a.seed), (3, 2, Some(9)));
        assert!(parse(&["--seed".into(), "z".into()]).is_err());
    }
}
