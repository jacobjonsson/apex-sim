use crate::scenario::{self, campaign, runner};
use std::path::PathBuf;
use super::AnyResult;
use super::cli::parsed;

#[derive(Debug, Clone)]
pub(crate) enum Action {
    List,
    Run(Box<runner::Batch>),
}

pub(crate) fn parse(args: &[String]) -> Result<Action, String> {
    let mut names: Option<&str> = None;
    let mut seeds: Vec<u64> = vec![1];
    let mut jobs = std::thread::available_parallelism().map_or(4, |n| n.get());
    let mut trace = None;
    let mut set = Vec::new();
    let mut files: Vec<PathBuf> = Vec::new();
    let mut inject = None;
    let mut car = None;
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
            "--car" => car = Some(car_file(&data, value("a car file (cars/NAME.toml)")?)?),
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
    Ok(Action::Run(Box::new(runner::Batch { scenarios, seeds, jobs, set, trace, data, files, inject, car })))
}

fn car_file(data: &std::path::Path, file: &str) -> Result<String, String> {
    let file = file.replace('\\', "/");
    match data.join(&file).is_file() {
        true => Ok(file),
        false => Err(format!("--car {file}: no such car file in {} (give it from there, cars/NAME.toml)", data.display())),
    }
}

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

#[derive(Debug, Clone)]
pub(crate) enum CampaignAction {
    List,
    Run(Vec<campaign::Campaign>, campaign::Options),
    Compare(PathBuf, PathBuf),
}

pub(crate) fn parse_campaign(args: &[String]) -> Result<CampaignAction, String> {
    let data = scenario::default_data();
    if args.first().map(String::as_str) == Some("compare") {
        return match &args[1..] {
            [a, b] => Ok(CampaignAction::Compare(PathBuf::from(a), PathBuf::from(b))),
            _ => Err("drive campaign compare needs BASE and NOW: two campaign directories or runs.jsonl files".into()),
        };
    }
    let mut names: Option<&str> = None;
    let mut o = campaign::Options { seeds: None, jobs: std::thread::available_parallelism().map_or(4, |n| n.get()), out: campaign::default_out(), data: data.clone(), car: None };
    let mut it = args.iter();
    while let Some(a) = it.next() {
        let mut value = |what: &str| it.next().map(String::as_str).filter(|v| !v.starts_with("--")).ok_or(format!("{a} needs {what}"));
        match a.as_str() {
            "--seeds" => {
                let n: u64 = parsed(a, value("a number of seeds")?, "a number of seeds, 1 or more")?;
                if n == 0 {
                    return Err("--seeds 0: expected 1 or more".into());
                }
                o.seeds = Some(n);
            }
            "--jobs" => o.jobs = parsed::<usize>(a, value("a number of threads")?, "a number of threads")?.max(1),
            "--out" => o.out = PathBuf::from(value("a directory")?),
            "--car" => o.car = Some(car_file(&data, value("a car file (cars/NAME.toml)")?)?),
            other if other.starts_with('-') => return Err(format!("unknown option {other:?} for drive campaign")),
            other if names.is_none() => names = Some(other),
            other => return Err(format!("unexpected argument {other:?}: give campaigns as one list, NAME,NAME")),
        }
    }
    let campaigns = match names {
        None => return Err("drive campaign needs `list`, a campaign's name (or several, NAME,NAME), `all` or `compare BASE NOW`".into()),
        Some("list") => return Ok(CampaignAction::List),
        Some("all") => campaign::all(&data)?.into_iter().map(|c| c.1).collect(),
        Some(names) => names.split(',').map(|n| campaign::find(&data, n.trim()).map(|c| c.1)).collect::<Result<Vec<_>, _>>()?,
    };
    Ok(CampaignAction::Run(campaigns, o))
}

pub(crate) fn campaign_command(action: &CampaignAction) -> AnyResult<()> {
    match action {
        CampaignAction::List => {
            print!("{}", campaign::list_text(&scenario::default_data()));
            Ok(())
        }
        CampaignAction::Run(campaigns, o) => {
            for c in campaigns {
                let outcome = campaign::run_campaign(c, o)?;
                println!("\n{}", outcome.report);
                println!("{}: report.md, runs.jsonl, runs.csv, a trace per run in runs/", apex_evidence::slash(&outcome.dir));
                let errors = outcome.runs.iter().filter(|b| b.result == "error").count();
                if errors > 0 {
                    return Err(format!("campaign {}: {errors} runs did not run (ERROR in the table above)", c.name).into());
                }
            }
            Ok(())
        }
        CampaignAction::Compare(base, now) => {
            let (table, changed) = campaign::compare(&campaign::read_runs(base)?, &campaign::read_runs(now)?);
            print!("{table}");
            println!("{changed} cells moved");
            Ok(())
        }
    }
}
