use apex_core::trajectory::{self, Divergence, Trajectory};
use serde_json::{Value, json};
use std::fs;
use std::path::{Path, PathBuf};
use std::process::ExitCode;

pub(crate) const USAGE: &str = "usage: cargo xtask trajectory BASE.traj NOW.traj [--out FILE.md] [--rows N]

Compares two trajectories that `drive replay FILE --headless --trajectory
OUT` wrote, step by step: position, attitude, velocities, tire loads,
forces and slips, suspension, steering torque and the powertrain. Prints
the first step any channel differs at all (bit for bit), the first step
one differs beyond its tolerance, every channel's delta at both, and per
channel its first difference, first step beyond tolerance and largest
delta. Exit 0 identical, 1 different, 2 unreadable.";

pub(crate) const RUN_LIMIT: usize = 16;

pub(crate) fn main(args: &[String]) -> ExitCode {
    if args.iter().any(|a| a == "--help" || a == "-h") {
        println!("{USAGE}");
        return ExitCode::SUCCESS;
    }
    let mut files = Vec::new();
    let (mut out, mut rows) = (None, 24);
    let mut it = args.iter();
    while let Some(a) = it.next() {
        match a.as_str() {
            "--out" => out = it.next().map(PathBuf::from),
            "--rows" => rows = it.next().and_then(|n| n.parse().ok()).unwrap_or(rows),
            other => files.push(PathBuf::from(other)),
        }
    }
    let [base, now] = &files[..] else {
        eprintln!("xtask trajectory: give two trajectory files\n\n{USAGE}");
        return ExitCode::from(2);
    };
    let d = match compare_files(base, now) {
        Ok(d) => d,
        Err(e) => {
            eprintln!("xtask trajectory: {e}");
            return ExitCode::from(2);
        }
    };
    let md = format!("## Trajectory: {} -> {}\n\n{}", base.display(), now.display(), d.markdown(rows));
    println!("{md}");
    if let Some(p) = out
        && let Err(e) = fs::write(&p, &md)
    {
        eprintln!("xtask trajectory: {}: {e}", p.display());
        return ExitCode::from(2);
    }
    if d.identical() { ExitCode::SUCCESS } else { ExitCode::FAILURE }
}

pub(crate) fn compare_files(base: &Path, now: &Path) -> Result<Divergence, String> {
    trajectory::compare(&Trajectory::read(base)?, &Trajectory::read(now)?)
}

pub(crate) fn flagged(d: &Divergence) -> usize {
    d.channels.iter().filter(|c| c.first_beyond.is_some()).count() + usize::from(d.rows.0 != d.rows.1)
}

const VERDICTS: [&str; 4] = ["ends bit-identical", "replay DIVERGED", "stopped after", "the file has no end marker"];

pub(crate) fn replay_verdict(log: &str) -> String {
    let text = fs::read_to_string(log).unwrap_or_default();
    text.lines()
        .rev()
        .find_map(|l| VERDICTS.iter().find_map(|v| l.find(v)).map(|at| l[at..].trim().to_string()))
        .unwrap_or_else(|| "no verdict printed".into())
}

pub(crate) fn json(d: &Divergence) -> Value {
    let moment = |m: Option<&trajectory::Moment>| {
        m.map(|m| {
            json!({
                "step": m.step + 1,
                "time_s": m.time,
                "groups": m.groups(),
                "channels": m.deltas.iter().map(|x| json!({
                    "name": x.name, "unit": x.unit, "group": x.group,
                    "base": finite(x.base), "now": finite(x.now), "delta": finite(x.delta()),
                    "tolerance": x.tolerance, "beyond": x.beyond(),
                })).collect::<Vec<_>>(),
            })
        })
    };
    json!({
        "headline": d.headline(),
        "identical": d.identical(),
        "dt_s": d.dt,
        "steps": { "base": d.rows.0, "now": d.rows.1 },
        "channels_only_base": d.base_only,
        "channels_only_now": d.now_only,
        "tolerances": trajectory::TOLERANCES,
        "first_difference": moment(d.first_difference.as_ref()),
        "first_beyond": moment(d.first_beyond.as_ref()),
        "channels": d.channels.iter().map(|c| json!({
            "name": c.name, "unit": c.unit, "group": c.group, "tolerance": c.tolerance,
            "first_difference_step": c.first_difference.map(|s| s + 1),
            "first_beyond_step": c.first_beyond.map(|s| s + 1),
            "max_abs_delta": finite(c.max_delta), "max_at_step": c.max_at + 1,
        })).collect::<Vec<_>>(),
    })
}

fn finite(x: f64) -> Value {
    if x.is_finite() { json!(x) } else { json!(x.to_string()) }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_replay_verdict_is_read_from_its_log() {
        let dir = std::env::temp_dir().join(format!("apex-xtask-verdict-{}", std::process::id()));
        fs::create_dir_all(&dir).unwrap();
        let log = dir.join("now-replay.log");
        fs::write(&log, "replay x\n126 s played\ndrive: replay DIVERGED: state digest 1 after 2 steps\n").unwrap();
        assert_eq!(replay_verdict(&log.to_string_lossy()), "replay DIVERGED: state digest 1 after 2 steps");
        fs::write(&log, "nothing\n").unwrap();
        assert_eq!(replay_verdict(&log.to_string_lossy()), "no verdict printed");
        let _ = fs::remove_dir_all(&dir);
    }
}
