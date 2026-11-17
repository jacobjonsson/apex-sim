//! `drive scenario`: named headless scenarios with per-car event traces,
//! run in parallel (`crate::scenario`). No window, no GPU, no devices.
//!
//!   drive scenario list                  the scenarios, checks, parameters
//!   drive scenario NAME[,NAME..] | all   run them (in code, and the quick
//!                                        specs in data/scenarios/*.toml)
//!   drive scenario long                  the long-run suite (APE-335:
//!                                        the specs with suite = "long")
//!   drive scenario --file SPEC.toml      run a spec from anywhere
//!       --seeds N      seeds 1..=N (default 1)
//!       --seed K       seed K alone
//!       --jobs N       worker threads (default: every core)
//!       --trace PATH   traces under PATH/<name>/<seed>.trace (default
//!                      out/scenario); one run: PATH may be a file
//!       --inject K@N   break car 0 before step N (nan, spin, sink, skew):
//!                      the invariants check must catch it (APE-334)
//!       --set K=V      a parameter (repeatable; `list` shows the keys;
//!                      a spec takes any number in its file by its path)

use crate::scenario::{self, runner};
use std::path::PathBuf;
use super::AnyResult;
use super::cli::parsed;

/// What `drive scenario` was asked for.
#[derive(Debug, Clone)]
pub(crate) enum Action {
    List,
    Run(runner::Batch),
}

/// `drive scenario ...` (the arguments after `scenario`).
pub(crate) fn parse(args: &[String]) -> Result<Action, String> {
    let mut names: Option<&str> = None;
    let mut seeds: Vec<u64> = vec![1];
    let mut jobs = std::thread::available_parallelism().map_or(4, |n| n.get());
    let mut trace = None;
    let mut set = Vec::new();
    let mut files: Vec<PathBuf> = Vec::new();
    let mut inject = None;
    let data = scenario::default_data();
    let mut it = args.iter();
    while let Some(a) = it.next() {
        let mut value = |what: &str| it.next().map(String::as_str).filter(|v| !v.starts_with("--")).ok_or(format!("{a} needs {what}"));
        match a.as_str() {
            "--seeds" => {
                let n: u64 = parsed(a, value("a number of seeds")?, "a number of seeds, 1 or more")?;
                if n == 0 {
                    return Err("--seeds 0: expected 1 or more".into());
                }
                seeds = (1..=n).collect();
            }
            "--seed" => seeds = vec![parsed(a, value("a seed")?, "a seed, 1 or more").and_then(|k: u64| if k == 0 { Err("--seed 0: seeds start at 1".to_string()) } else { Ok(k) })?],
            "--jobs" => jobs = parsed::<usize>(a, value("a number of threads")?, "a number of threads")?.max(1),
            "--trace" => trace = Some(PathBuf::from(value("a file or directory")?)),
            "--file" => files.push(PathBuf::from(value("a spec file (.toml)")?)),
            "--inject" => inject = Some(apex_vehicle::invariants::Inject::parse(value("KIND@STEP")?)?),
            "--set" => {
                let kv = value("KEY=VALUE")?;
                let (k, v) = kv.split_once('=').ok_or(format!("--set {kv:?}: expected KEY=VALUE"))?;
                let v: f64 = parsed("--set", v, &format!("a number for {k}"))?;
                if !v.is_finite() {
                    return Err(format!("--set {kv}: not a finite number"));
                }
                set.push((k.trim().to_string(), v));
            }
            other if other.starts_with('-') => return Err(format!("unknown option {other:?} for drive scenario")),
            other if names.is_none() => names = Some(other),
            other => return Err(format!("unexpected argument {other:?}: give scenarios as one list, NAME,NAME")),
        }
    }
    if names == Some("list") {
        return Ok(Action::List);
    }
    let mut scenarios = match names {
        None if !files.is_empty() => Vec::new(),
        None => return Err("drive scenario needs `list`, a scenario's name (or several, NAME,NAME), `all` or --file SPEC".into()),
        Some("all") => scenario::all_in(&data)?,
        Some("long") => scenario::long_in(&data)?,
        Some(names) => names.split(',').map(|n| scenario::find_in(&data, n.trim())).collect::<Result<Vec<_>, _>>()?,
    };
    for f in &files {
        let shown = apex_evidence::slash(f);
        let s = scenario::spec::scenario(scenario::spec::load(f, &shown)?);
        if scenarios.iter().any(|x| x.name == s.name) {
            return Err(format!("--file {shown}: a scenario {:?} is already in the run", s.name));
        }
        scenarios.push(s);
    }
    runner::check_set(&scenarios, &set)?;
    Ok(Action::Run(runner::Batch { scenarios, seeds, jobs, set, trace, data, files, inject }))
}

/// Run what was asked: Err when a run failed its checks.
pub(crate) fn command(action: &Action) -> AnyResult<()> {
    match action {
        Action::List => {
            print!("{}", runner::list_text(&scenario::default_data()));
            Ok(())
        }
        Action::Run(batch) => match runner::run_batch(batch)? {
            true => Ok(()),
            false => Err("a scenario failed its checks (FAIL lines above)".into()),
        },
    }
}
