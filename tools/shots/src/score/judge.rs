use super::Side;
use super::calibrate::Kind;
use super::contract::{Contract, Policy};
use super::grades::{GradeFile, ItemGrade};
use super::packet::{Key, Origin, Sealed};
use apex_evidence::{Artifact, Assertion, Check, Metric, Provenance, Report, Source, SourceKind, Status, Threshold};
use serde_json::{Value, json};
use std::fmt::Write as _;
use std::path::Path;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Role {
    Base,
    Now,
}

#[derive(Debug, Clone, PartialEq)]
pub struct CategoryVote {
    pub category: String,
    pub worse: Option<Role>,
    pub severity: u8,
    pub confidence: f64,
    pub note: String,
}

#[derive(Debug, Clone, PartialEq, Default)]
pub struct Vote {
    pub categories: Vec<CategoryVote>,
    pub regress: u8,
    pub improve: u8,
    pub unsure: Vec<String>,
}

impl Vote {
    pub fn now_worse_in(&self, category: &str) -> bool {
        self.categories.iter().any(|c| c.category == category && c.worse == Some(Role::Now))
    }

    fn line(&self) -> String {
        let calls: Vec<String> = self
            .categories
            .iter()
            .filter(|c| c.worse.is_some())
            .map(|c| format!("{} {} worse ({}, {:.2})", c.category, if c.worse == Some(Role::Now) { "now" } else { "base" }, c.severity, c.confidence))
            .collect();
        if calls.is_empty() { "no difference that matters".into() } else { calls.join("; ") }
    }
}

pub fn unblind(grade: &ItemGrade, base_side: Side, categories: &[&str], min_confidence: f64) -> Vote {
    let mut v = Vote::default();
    for &name in categories {
        let Some(call) = grade.categories.get(name).map(|c| c.normalized()) else {
            v.unsure.push(format!("{name} not graded"));
            continue;
        };
        let worse = call.worse.side().map(|s| if s == base_side { Role::Base } else { Role::Now });
        match worse {
            Some(Role::Now) => v.regress = v.regress.max(call.severity),
            Some(Role::Base) => v.improve = v.improve.max(call.severity),
            None => {}
        }
        if call.confidence < min_confidence {
            v.unsure.push(format!("{name} at confidence {:.2}", call.confidence));
        }
        v.categories.push(CategoryVote { category: name.into(), worse, severity: call.severity, confidence: call.confidence, note: call.note });
    }
    v
}

#[derive(Debug, Clone, PartialEq, Default)]
pub struct Calibration {
    pub grader: String,
    pub failures: usize,
    pub caught: usize,
    pub right_category: usize,
    pub reversed: usize,
    pub controls: usize,
    pub false_alarms: usize,
    pub missed: Vec<String>,
    pub calibrated: bool,
}

impl Calibration {
    pub fn caught_share(&self) -> Option<f64> {
        (self.failures > 0).then(|| self.caught as f64 / self.failures as f64)
    }

    pub fn false_alarm_share(&self) -> Option<f64> {
        (self.controls > 0).then(|| self.false_alarms as f64 / self.controls as f64)
    }
}

#[derive(Debug, Clone, PartialEq)]
pub struct Asked<'a> {
    pub stills: Vec<&'a str>,
    pub sequences: Vec<&'a str>,
}

impl<'a> Asked<'a> {
    pub fn of(contract: &'a Contract) -> Asked<'a> {
        Asked { stills: contract.names(false), sequences: contract.names(true) }
    }

    pub fn item(&self, sequence: bool) -> &[&'a str] {
        if sequence { &self.sequences } else { &self.stills }
    }
}

pub fn calibrate(grader: &GradeFile, items: &[Sealed], asked: &Asked, policy: &Policy) -> Calibration {
    let mut c = Calibration { grader: grader.grader.clone(), ..Calibration::default() };
    for item in items {
        let Origin::Calibration { perturbation, .. } = &item.origin else { continue };
        let kind = Kind::from_name(perturbation);
        let vote = grader.item(&item.id).map(|g| unblind(g, item.base_side, asked.item(item.sequence), 0.0));
        match kind.and_then(Kind::category) {
            Some(expected) => {
                c.failures += 1;
                match &vote {
                    Some(v) if v.regress >= 1 => {
                        c.caught += 1;
                        c.right_category += usize::from(v.now_worse_in(expected));
                    }
                    Some(v) => {
                        c.reversed += usize::from(v.improve >= 1);
                        c.missed.push(perturbation.clone());
                    }
                    None => c.missed.push(format!("{perturbation} (not graded)")),
                }
            }
            None => {
                c.controls += 1;
                if vote.is_none_or(|v| v.regress >= 1 || v.improve >= 1) {
                    c.false_alarms += 1;
                }
            }
        }
    }
    c.calibrated = c.failures > 0
        && c.caught_share().is_some_and(|s| s >= policy.calibration_min_caught)
        && c.false_alarm_share().is_none_or(|s| s <= policy.calibration_max_false_alarms);
    c
}

#[derive(Debug, Clone, PartialEq)]
pub struct Decision {
    pub status: Status,
    pub reasons: Vec<String>,
}

pub fn decide(votes: &[(String, Option<Vote>)], policy: &Policy) -> Decision {
    let mut reasons = Vec::new();
    let cast: Vec<(&str, &Vote)> = votes.iter().filter_map(|(g, v)| v.as_ref().map(|v| (g.as_str(), v))).collect();
    for (g, _) in votes.iter().filter(|(_, v)| v.is_none()) {
        reasons.push(format!("{g} did not grade it"));
    }
    if cast.len() < policy.min_graders {
        reasons.push(format!("{} calibrated grader(s) voted, {} needed", cast.len(), policy.min_graders));
    }
    for (g, v) in &cast {
        if !v.unsure.is_empty() {
            reasons.push(format!("{g} unsure: {}", v.unsure.join(", ")));
        }
    }
    if let (Some(lo), Some(hi)) = (cast.iter().map(|(_, v)| v.regress).min(), cast.iter().map(|(_, v)| v.regress).max()) {
        if (lo == 0) != (hi == 0) {
            reasons.push(format!("graders disagree whether it regressed (severities {lo} to {hi})"));
        } else if hi - lo >= policy.disagree_severity {
            reasons.push(format!("graders disagree how badly (severities {lo} to {hi})"));
        }
    }
    let mut opposed: Vec<String> = Vec::new();
    for (g, v) in &cast {
        for c in v.categories.iter().filter(|c| c.worse.is_some()) {
            let clash = cast.iter().filter(|(h, _)| h != g).any(|(_, w)| w.categories.iter().any(|d| d.category == c.category && d.worse.is_some() && d.worse != c.worse));
            if clash && !opposed.contains(&c.category) {
                opposed.push(c.category.clone());
            }
        }
    }
    if !opposed.is_empty() {
        reasons.push(format!("graders name opposite sides worse in {}", opposed.join(", ")));
    }
    if !reasons.is_empty() {
        return Decision { status: Status::NeedsReview, reasons };
    }
    let lo = cast.iter().map(|(_, v)| v.regress).min().unwrap_or(0);
    if lo >= policy.fail_severity {
        Decision { status: Status::Fail, reasons: vec![format!("every grader names the current picture worse, severity {lo} or more")] }
    } else if lo >= 1 {
        Decision { status: Status::NeedsReview, reasons: vec![format!("every grader names a minor regression (severity {lo}); a person decides")] }
    } else {
        Decision { status: Status::Pass, reasons: vec!["every grader finds the current picture no worse".into()] }
    }
}

fn policy_source(key: &str, revision: Option<String>) -> Source {
    Source::new(SourceKind::Policy, format!("{} policy.{key}", super::contract::DEFAULT_PATH)).at(revision)
}

pub struct Judged {
    pub report: Report,
    pub markdown: String,
}

pub fn judge(out: &Path, contract: &Contract, key: &Key, graders: &[GradeFile], command: String) -> Judged {
    let started_utc = apex_evidence::utc_now();
    let policy = &contract.policy;
    let asked = Asked::of(contract);
    let revision = apex_evidence::provenance::git(&["rev-parse", "HEAD"]);
    let calibrations: Vec<Calibration> = graders.iter().map(|g| calibrate(g, &key.items, &asked, policy)).collect();
    let counted: Vec<&GradeFile> = graders.iter().zip(&calibrations).filter(|(_, c)| c.calibrated).map(|(g, _)| g).collect();
    let mut checks = Vec::new();
    let mut md = format!("# Visual scoring: {} against {}\n\n", key.now, key.base);
    let _ = writeln!(md, "Seed {}, contract `{}`. Graders: {}.\n", key.seed, key.contract, if graders.is_empty() { "none yet".into() } else { graders.iter().map(|g| g.grader.as_str()).collect::<Vec<_>>().join(", ") });
    let _ = writeln!(md, "## Calibration\n\n| grader | model | known failures caught | right category | reversed | controls called defects | votes count |\n|---|---|---:|---:|---:|---:|---|");
    for (g, c) in graders.iter().zip(&calibrations) {
        let _ = writeln!(
            md,
            "| {} | {} | {} of {} | {} | {} | {} of {} | {} |",
            g.grader,
            g.model.as_deref().unwrap_or("-"),
            c.caught,
            c.failures,
            c.right_category,
            c.reversed,
            c.false_alarms,
            c.controls,
            if c.calibrated { "yes" } else { "no" }
        );
        let mut check = Check::new(format!("score.calibration.{}", g.grader));
        check.metrics.push(Metric { status: None, ..Metric::judged("caught", c.caught_share(), "share", Threshold::at_least(policy.calibration_min_caught, policy_source("calibration_min_caught", revision.clone()))) });
        check.metrics.push(Metric { status: None, ..Metric::judged("false_alarms", c.false_alarm_share(), "share", Threshold::at_most(policy.calibration_max_false_alarms, policy_source("calibration_max_false_alarms", revision.clone()))) });
        check.metrics.push(Metric::info("right_category", Some(c.right_category as f64), "items"));
        check.metrics.push(Metric::info("reversed", Some(c.reversed as f64), "items"));
        check.summary = format!(
            "{}: caught {} of {} known failures ({} in the right category), {} of {} controls called defects; {}",
            g.grader,
            c.caught,
            c.failures,
            c.right_category,
            c.false_alarms,
            c.controls,
            if c.calibrated { "calibrated, its votes count".into() } else { format!("not calibrated, its votes do not count (missed: {})", c.missed.join(", ")) }
        );
        if !c.calibrated && counted.len() < policy.min_graders {
            check.review.push("this grader failed calibration, leaving too few to judge".into());
        }
        check.evidence.push(Artifact::new("grades", format!("grades/{}.json", g.grader)));
        check.settle(false);
        checks.push(check);
    }
    let _ = writeln!(md, "\n| calibration item | scene | made by | {} |\n|---|---|---|{}", graders.iter().map(|g| g.grader.as_str()).collect::<Vec<_>>().join(" | "), "---|".repeat(graders.len()));
    for item in &key.items {
        let Origin::Calibration { scene, perturbation } = &item.origin else { continue };
        let about = Kind::from_name(perturbation).map_or("?", Kind::about);
        let calls: Vec<String> = graders
            .iter()
            .map(|g| match g.item(&item.id).map(|i| unblind(i, item.base_side, asked.item(item.sequence), 0.0)) {
                None => "not graded".into(),
                Some(v) if v.regress == 0 && v.improve == 0 => "no defect".into(),
                Some(v) => v.line(),
            })
            .collect();
        let _ = writeln!(md, "| `{}` {perturbation} | {scene} | {about} | {} |", item.id, calls.join(" | "));
    }
    let _ = writeln!(md, "\n## Scenes\n\n| scene | pixels | deterministic | graders | status |\n|---|---|---|---|---|");
    let mut details_md = String::new();
    for scene in &key.scenes {
        let (family, what) = if scene.sequence { ("sequence", "sequence") } else { ("scene", "beauty") };
        let mut check = Check::new(format!("score.{family}.{}", scene.scene));
        check.inputs = json!({ "scene": scene.scene, "sequence": scene.sequence, "pixels": scene.verdict });
        if let Some(img) = &scene.image {
            check.evidence.push(Artifact::new("shot", img));
        }
        for f in &scene.deterministic_failures {
            check.assertions.push(Assertion { name: "deterministic".into(), pass: false, detail: f.clone() });
        }
        let item = key.items.iter().find(|i| i.sequence == scene.sequence && matches!(&i.origin, Origin::Fixture { scene: s } if *s == scene.scene));
        let mut grader_line = "-".to_string();
        match item {
            None => {
                check.summary = match scene.verdict.as_str() {
                    "missing" => format!("no current picture: {}", scene.deterministic_failures.join("; ")),
                    v if !scene.deterministic_failures.is_empty() => format!("{what} {v}: {}", scene.deterministic_failures.join("; ")),
                    v => format!("{what} {v}: nothing to grade"),
                };
                check.settle(!scene.deterministic_failures.is_empty());
            }
            Some(item) => {
                let categories = asked.item(item.sequence);
                let votes: Vec<(String, Option<Vote>)> = counted.iter().map(|g| (g.grader.clone(), g.item(&item.id).map(|i| unblind(i, item.base_side, categories, policy.min_confidence)))).collect();
                let uncounted: Vec<(String, Vote)> = graders.iter().filter(|g| !counted.iter().any(|c| c.grader == g.grader)).filter_map(|g| g.item(&item.id).map(|i| (g.grader.clone(), unblind(i, item.base_side, categories, policy.min_confidence)))).collect();
                let decision = decide(&votes, policy);
                check.details = json!({
                    "item": item.id,
                    "base_side": item.base_side,
                    "votes": votes.iter().map(|(g, v)| json!({ "grader": g, "vote": v.as_ref().map(vote_json) })).collect::<Vec<_>>(),
                    "uncounted": uncounted.iter().map(|(g, v)| json!({ "grader": g, "vote": vote_json(v) })).collect::<Vec<_>>(),
                    "graders_decided": decision.status,
                    "reasons": decision.reasons,
                });
                grader_line = format!("{}: {}", decision.status.word().to_lowercase(), decision.reasons.join("; "));
                let _ = writeln!(details_md, "\n### {}{} (item `{}`, base was {})\n", scene.scene, if scene.sequence { ", sequence" } else { "" }, item.id, if item.base_side == Side::A { "A" } else { "B" });
                for (g, v) in &votes {
                    let _ = writeln!(details_md, "- {g}: {}", v.as_ref().map_or("not graded".into(), Vote::line));
                    for c in v.iter().flat_map(|v| &v.categories).filter(|c| !c.note.is_empty()) {
                        let _ = writeln!(details_md, "  - {}: {}", c.category, c.note);
                    }
                }
                for (g, v) in &uncounted {
                    let _ = writeln!(details_md, "- {g} (not calibrated, not counted): {}", v.line());
                }
                if scene.deterministic_failures.is_empty() {
                    check.summary = format!("{what} changed; graders: {grader_line}");
                    match decision.status {
                        Status::Fail => check.failure = Some(decision.reasons.join("; ")),
                        Status::NeedsReview => check.review = decision.reasons.clone(),
                        Status::Pass => {}
                    }
                    check.settle(decision.status == Status::Fail);
                } else {
                    check.summary = format!("deterministic failure: {}; graders said {} (votes cannot override it)", scene.deterministic_failures.join("; "), decision.status.word().to_lowercase());
                    check.failure = Some(scene.deterministic_failures.join("; "));
                    check.settle(true);
                }
            }
        }
        let _ = writeln!(md, "| {}{} | {} | {} | {} | {} |", scene.scene, if scene.sequence { " (sequence)" } else { "" }, scene.verdict, if scene.deterministic_failures.is_empty() { "ok".into() } else { scene.deterministic_failures.join("; ") }, grader_line, check.status.word());
        check.rerun = Some(format!("cargo run --release -p apex-shots -- score judge {}", super::slash(out)));
        checks.push(check);
    }
    md.push_str(&details_md);
    let config = json!({ "base": key.base, "now": key.now, "noise": key.noise, "seed": key.seed, "contract": key.contract, "graders": graders.iter().map(|g| &g.grader).collect::<Vec<_>>(), "counted": counted.iter().map(|g| &g.grader).collect::<Vec<_>>() });
    let report = Report::new("shots score", command, started_utc, 0.0, config, Provenance::collect("main"), checks);
    let _ = writeln!(md, "\n**{}**: {} checks, {} pass, {} fail, {} need review.", report.status.word(), report.checks.len(), report.count(Status::Pass), report.count(Status::Fail), report.count(Status::NeedsReview));
    Judged { report, markdown: md }
}

fn vote_json(v: &Vote) -> Value {
    json!({
        "regress": v.regress, "improve": v.improve, "unsure": v.unsure,
        "categories": v.categories.iter().map(|c| json!({ "category": c.category, "worse": c.worse.map(|r| if r == Role::Now { "now" } else { "base" }), "severity": c.severity, "confidence": c.confidence, "note": c.note })).collect::<Vec<_>>(),
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::score::grades::{Call, Worse};
    use std::collections::BTreeMap;

    const CATS: [&str; 4] = ["geometry", "materials", "lighting", "artifacts"];

    fn policy() -> Policy {
        Policy { calibration_min_caught: 0.8, calibration_max_false_alarms: 0.0, min_graders: 2, min_confidence: 0.6, fail_severity: 2, disagree_severity: 2 }
    }

    fn grade(id: &str, calls: &[(&str, Worse, u8, f64)]) -> ItemGrade {
        let mut categories: BTreeMap<String, Call> = CATS.iter().map(|c| (c.to_string(), Call { worse: Worse::Neither, severity: 0, confidence: 0.9, note: String::new() })).collect();
        for &(c, worse, severity, confidence) in calls {
            categories.insert(c.into(), Call { worse, severity, confidence, note: String::new() });
        }
        ItemGrade { id: id.into(), categories }
    }

    fn vote(calls: &[(&str, Worse, u8, f64)]) -> Vote {
        unblind(&grade("x", calls), Side::A, &CATS, 0.6)
    }

    fn named(v: &[Vote]) -> Vec<(String, Option<Vote>)> {
        v.iter().enumerate().map(|(i, v)| (format!("g{i}"), Some(v.clone()))).collect()
    }

    #[test]
    fn unblinding_maps_a_and_b_to_base_and_now() {
        let g = grade("x", &[("lighting", Worse::B, 2, 0.9)]);
        assert_eq!(unblind(&g, Side::A, &CATS, 0.6).regress, 2);
        let flipped = unblind(&g, Side::B, &CATS, 0.6);
        assert_eq!((flipped.regress, flipped.improve), (0, 2));
    }

    #[test]
    fn agreement_passes_or_fails_and_anything_else_needs_review() {
        let p = policy();
        let clean = vote(&[]);
        let bad = vote(&[("lighting", Worse::B, 2, 0.9)]);
        let minor = vote(&[("lighting", Worse::B, 1, 0.9)]);
        assert_eq!(decide(&named(&[clean.clone(), clean.clone()]), &p).status, Status::Pass);
        assert_eq!(decide(&named(&[bad.clone(), bad.clone()]), &p).status, Status::Fail);
        assert_eq!(decide(&named(&[minor.clone(), minor.clone()]), &p).status, Status::NeedsReview, "minor regressions go to a person");
        let d = decide(&named(&[clean.clone(), bad.clone()]), &p);
        assert_eq!(d.status, Status::NeedsReview);
        assert!(d.reasons[0].contains("disagree whether"), "{d:?}");
        let severe = vote(&[("lighting", Worse::B, 3, 0.9)]);
        assert_eq!(decide(&named(&[minor, severe]), &p).status, Status::NeedsReview, "how badly differs by 2");
        let opposite = vote(&[("lighting", Worse::A, 2, 0.9), ("artifacts", Worse::B, 2, 0.9)]);
        assert!(decide(&named(&[bad.clone(), opposite]), &p).reasons.iter().any(|r| r.contains("opposite sides worse in lighting")));
    }

    #[test]
    fn low_confidence_too_few_or_missing_graders_need_review() {
        let p = policy();
        let unsure = vote(&[("lighting", Worse::B, 2, 0.4)]);
        let bad = vote(&[("lighting", Worse::B, 2, 0.9)]);
        let d = decide(&named(&[bad.clone(), unsure]), &p);
        assert_eq!(d.status, Status::NeedsReview);
        assert!(d.reasons.iter().any(|r| r.contains("unsure: lighting at confidence 0.40")), "{d:?}");
        assert_eq!(decide(&named(std::slice::from_ref(&bad)), &p).status, Status::NeedsReview, "one grader cannot agree with itself");
        let mut votes = named(&[bad.clone(), bad]);
        votes.push(("g9".into(), None));
        assert!(decide(&votes, &p).reasons.iter().any(|r| r == "g9 did not grade it"));
    }

    fn sealed(id: &str, perturbation: &str, base_side: Side) -> Sealed {
        Sealed { id: id.into(), origin: Origin::Calibration { scene: "s".into(), perturbation: perturbation.into() }, base_side, sequence: perturbation.starts_with("temporal."), deterministic_failures: Vec::new() }
    }

    fn asked() -> Asked<'static> {
        Asked { stills: CATS.to_vec(), sequences: vec!["temporal"] }
    }

    #[test]
    fn a_sequence_is_asked_only_the_temporal_category() {
        let items = vec![sealed("t1", "temporal.flicker", Side::A), sealed("t2", "temporal.ghost", Side::B), sealed("f1", "lighting.exposure", Side::A)];
        let sees_motion = GradeFile {
            grader: "motion".into(),
            model: None,
            items: vec![grade("t1", &[("temporal", Worse::B, 2, 0.9)]), grade("t2", &[("temporal", Worse::A, 2, 0.9)]), grade("f1", &[("lighting", Worse::B, 2, 0.9)])],
        };
        let c = calibrate(&sees_motion, &items, &asked(), &policy());
        assert_eq!((c.caught, c.failures, c.right_category), (3, 3, 3));
        let stills_only = GradeFile {
            grader: "stills".into(),
            model: None,
            items: vec![grade("t1", &[("lighting", Worse::B, 2, 0.9)]), grade("t2", &[("artifacts", Worse::A, 2, 0.9)]), grade("f1", &[("lighting", Worse::B, 2, 0.9)])],
        };
        let c = calibrate(&stills_only, &items, &asked(), &policy());
        assert_eq!(c.caught, 1, "a still's category on a sequence is not asked, so it catches nothing");
        assert!(!c.calibrated);
    }

    #[test]
    fn calibration_counts_catches_categories_and_false_alarms() {
        let items = vec![sealed("f1", "lighting.exposure", Side::A), sealed("f2", "artifacts.tear", Side::B), sealed("c1", "control.dither", Side::A)];
        let sharp = GradeFile {
            grader: "sharp".into(),
            model: None,
            items: vec![grade("f1", &[("lighting", Worse::B, 2, 0.9)]), grade("f2", &[("geometry", Worse::A, 1, 0.8)]), grade("c1", &[])],
        };
        let c = calibrate(&sharp, &items, &asked(), &policy());
        assert_eq!((c.caught, c.failures, c.right_category, c.false_alarms, c.controls), (2, 2, 1, 0, 1));
        assert!(c.calibrated);
        let jumpy = GradeFile { grader: "jumpy".into(), model: None, items: vec![grade("f1", &[("lighting", Worse::A, 2, 0.9)]), grade("f2", &[("artifacts", Worse::A, 2, 0.9)]), grade("c1", &[("artifacts", Worse::A, 1, 0.5)])] };
        let c = calibrate(&jumpy, &items, &asked(), &policy());
        assert_eq!((c.caught, c.reversed, c.false_alarms), (1, 1, 1));
        assert!(!c.calibrated);
    }
}
