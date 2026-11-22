use serde::{Deserialize, Serialize};
use std::process::Command;

#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct Provenance {
    pub commit: Option<String>,
    pub branch: Option<String>,
    pub dirty: bool,
    #[serde(default)]
    pub changed: Vec<String>,
    #[serde(default)]
    pub reference_ref: Option<String>,
    #[serde(default)]
    pub reference_commit: Option<String>,
    pub machine: Machine,
    #[serde(default)]
    pub rustc: Option<String>,
}

#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct Machine {
    pub os: String,
    pub arch: String,
    pub cpu: String,
    pub threads: usize,
    #[serde(default)]
    pub gpu: Option<String>,
}

impl Machine {
    pub fn this() -> Self {
        Self { os: std::env::consts::OS.into(), arch: std::env::consts::ARCH.into(), cpu: cpu_name(), threads: std::thread::available_parallelism().map_or(0, usize::from), gpu: None }
    }

    pub fn line(&self) -> String {
        format!("{} / {} ({} threads){}", self.os, self.cpu, self.threads, self.gpu.as_deref().map_or(String::new(), |g| format!(", {g}")))
    }
}

pub fn git(args: &[&str]) -> Option<String> {
    let o = Command::new("git").args(args).output().ok().filter(|o| o.status.success())?;
    Some(String::from_utf8_lossy(&o.stdout).trim_end().to_string())
}

pub fn reference_commit(reference: &str) -> Option<(String, String)> {
    [reference.to_string(), format!("origin/{reference}")].into_iter().find_map(|r| git(&["merge-base", "HEAD", &r]).filter(|c| !c.is_empty()).map(|c| (r, c)))
}

impl Provenance {
    pub fn collect(reference: &str) -> Self {
        let changed: Vec<String> = git(&["status", "--porcelain", "--untracked-files=all"]).map_or_else(Vec::new, |s| s.lines().filter(|l| l.len() > 3).map(|l| l[3..].to_string()).collect());
        let (reference_ref, reference_commit) = reference_commit(reference).map_or((None, None), |(r, c)| (Some(r), Some(c)));
        Self {
            commit: git(&["rev-parse", "HEAD"]),
            branch: git(&["rev-parse", "--abbrev-ref", "HEAD"]),
            dirty: !changed.is_empty(),
            changed,
            reference_ref,
            reference_commit,
            machine: Machine::this(),
            rustc: Command::new(std::env::var("RUSTC").unwrap_or_else(|_| "rustc".into())).arg("--version").output().ok().map(|o| String::from_utf8_lossy(&o.stdout).trim().to_string()).filter(|s| !s.is_empty()),
        }
    }

    pub fn short_commit(&self) -> String {
        self.commit.as_deref().map_or("nogit".into(), |c| c[..c.len().min(7)].to_string())
    }
}

pub fn cpu_name() -> String {
    let reg = Command::new("reg").args(["query", r"HKLM\HARDWARE\DESCRIPTION\System\CentralProcessor\0", "/v", "ProcessorNameString"]).output();
    let from_reg = reg.ok().and_then(|o| {
        let text = String::from_utf8_lossy(&o.stdout).to_string();
        text.lines().find_map(|l| l.split_once("REG_SZ").map(|(_, v)| v.trim().to_string()))
    });
    from_reg.filter(|s| !s.is_empty()).or_else(|| std::env::var("PROCESSOR_IDENTIFIER").ok()).unwrap_or_else(|| "unknown CPU".into())
}
