use apex_core::latency::{Measured, Summary as Latency};
use apex_platform::ffb::FfbStats;
use crate::quality::{Check, Quality};
use serde::Serialize;
use std::collections::BTreeMap;
use std::fs;
use std::path::Path;
use super::super::AnyResult;
use super::super::bench::{BENCH_PATH, BENCH_SCENE_PATH};
use super::super::preview::{PREVIEW_GPU_PATH, PREVIEW_LATENCY_PATH};
use super::super::render_loop::RenderReport;
use super::super::step_meter::{AllocSummary, FrameAllocations, PhaseSummary, StepMeter};
use super::super::venue::Venue;
use super::Context;

#[derive(Debug, Clone, Copy, Default, Serialize)]
pub(crate) struct BusyTime {
    pub(crate) loops: u64,
    pub(crate) p50: f64,
    pub(crate) p99: f64,
    pub(crate) max: f64,
}

#[derive(Debug, Clone, Default)]
pub(crate) struct PhysicsCost {
    pub(crate) busy: Option<BusyTime>,
    pub(crate) phases: Option<PhaseSummary>,
    pub(crate) allocations: Option<AllocSummary>,
}

impl PhysicsCost {
    pub(crate) fn of(busy: Option<BusyTime>, meter: &StepMeter) -> Self {
        Self { busy, phases: meter.phases(), allocations: meter.allocations() }
    }
}

#[derive(Debug, Clone, Serialize)]
pub(crate) struct Chain {
    count: u64,
    mean: f64,
    p50: f64,
    p99: f64,
    max: f64,
    target_p50: Option<f64>,
    target_p99: Option<f64>,
    verdict: &'static str,
}

impl Chain {
    fn of(m: &Measured) -> Self {
        let ms = |d: std::time::Duration| d.as_secs_f64() * 1e3;
        let s: &Latency = &m.summary;
        let verdict = match m.target.map(|t| t.check(s)) {
            Some(Some(true)) => "PASS",
            Some(Some(false)) => "FAIL",
            Some(None) => "n/a",
            None => "-",
        };
        Self {
            count: s.count,
            mean: ms(s.mean),
            p50: ms(s.p50),
            p99: ms(s.p99),
            max: ms(s.max),
            target_p50: m.target.map(|t| ms(t.p50)),
            target_p99: m.target.map(|t| ms(t.p99)),
            verdict,
        }
    }
}

#[derive(Debug, Clone, Copy, Serialize)]
pub(crate) struct FfbCounters {
    ticks: u64,
    writes: u64,
    write_max_ms: f64,
    late_ticks: u64,
    stale_ticks: u64,
    errors: u64,
}

#[derive(Debug, Clone, Default, Serialize)]
pub(crate) struct RunTiming {
    ffb: Option<FfbCounters>,
    latency_ms: BTreeMap<String, Chain>,
    physics_busy_us: Option<BusyTime>,
    physics_phases_us: Option<PhaseSummary>,
    physics_allocations: Option<AllocSummary>,
}

impl RunTiming {
    pub(crate) fn new(ffb: &FfbStats, chains: &[Measured], cost: PhysicsCost) -> Self {
        Self {
            ffb: Some(FfbCounters {
                ticks: ffb.ticks,
                writes: ffb.writes,
                write_max_ms: ffb.write_time_max.as_secs_f64() * 1e3,
                late_ticks: ffb.late_ticks,
                stale_ticks: ffb.stale_ticks,
                errors: ffb.errors,
            }),
            latency_ms: chains.iter().map(|m| (key(m.name), Chain::of(m))).collect(),
            physics_busy_us: cost.busy,
            physics_phases_us: cost.phases,
            physics_allocations: cost.allocations,
        }
    }
}

fn key(name: &str) -> String {
    name.replace("->", "to").split_whitespace().collect::<Vec<_>>().join("_").to_lowercase()
}

#[derive(Debug, Serialize)]
struct Gpu {
    frames: u64,
    frame_mean: f64,
    frame_p50: f64,
    frame_p98: f64,
    frame_p99: f64,
    frame_max: f64,
    passes: BTreeMap<&'static str, f64>,
}

#[derive(Debug, Serialize)]
struct BudgetCheck {
    name: &'static str,
    statistic: &'static str,
    measured: f64,
    budget: f64,
    pass: bool,
}

#[derive(Debug, Serialize)]
struct Run {
    #[serde(skip_serializing_if = "Option::is_none")]
    sky: Option<String>,
    quality: &'static str,
    size: [u32; 2],
    adapter: Option<String>,
    sun_elevation_deg: f64,
    fps: f64,
    frames: u64,
    gpu_ms: Option<Gpu>,
    budget_pass: Option<bool>,
    budget_ms: Vec<BudgetCheck>,
    cpu_render_p50_ms: f64,
    cpu_render_p99_ms: f64,
    cpu_render_gpu_wait_p99_ms: f64,
    cpu_render_present_p99_ms: f64,
    cpu_render_work_p50_ms: f64,
    cpu_render_work_p99_ms: f64,
    cpu_render_on_cpu_p99_ms: f64,
    cpu_render_off_cpu_p99_ms: f64,
    cpu_probe_ms: Option<f64>,
    other_processes_cpu: Option<f64>,
    draws: f64,
    shadow_draws: f64,
    triangles_m: f64,
    upload_kb: f64,
    audio_underruns: Option<u64>,
    audio_blocks: Option<u64>,
    render_allocations: Option<FrameAllocations>,
    #[serde(flatten)]
    timing: RunTiming,
}

impl Run {
    fn of(sky: Option<&str>, r: &RenderReport, checks: &[Check]) -> Self {
        Self {
            sky: sky.map(str::to_string),
            quality: r.quality,
            size: [r.size.0, r.size.1],

            adapter: r.adapter.clone(),
            sun_elevation_deg: r.sun_elevation_deg,
            fps: r.fps,
            frames: r.frames,
            gpu_ms: r.gpu.map(|g| Gpu {
                frames: g.frames,
                frame_mean: g.frame_ms,
                frame_p50: g.frame_p50_ms,
                frame_p98: g.frame_p98_ms,
                frame_p99: g.frame_p99_ms,
                frame_max: g.frame_max_ms,
                passes: BTreeMap::from([
                    ("shadows", g.shadow_ms),
                    ("mirrors", g.mirror_ms),
                    ("scene", g.scene_ms),
                    ("effects", g.effects_ms),
                    ("depth", g.depth_ms),
                    ("ao", g.ao_ms),
                    ("ssr", g.ssr_ms),
                    ("post", g.post_ms),
                ]),
            }),
            budget_pass: (!checks.is_empty()).then(|| checks.iter().all(Check::pass)),
            budget_ms: checks.iter().map(|c| BudgetCheck { name: c.name, statistic: c.statistic, measured: c.measured, budget: c.limit, pass: c.pass() }).collect(),
            cpu_render_p50_ms: r.cpu_ms.0,
            cpu_render_p99_ms: r.cpu_ms.1,
            cpu_render_gpu_wait_p99_ms: r.cpu_split.gpu_wait_p99,
            cpu_render_present_p99_ms: r.cpu_split.present_p99,
            cpu_render_work_p50_ms: r.cpu_split.work_p50,
            cpu_render_work_p99_ms: r.cpu_split.work_p99,
            cpu_render_on_cpu_p99_ms: r.cpu_split.on_cpu_p99,
            cpu_render_off_cpu_p99_ms: r.cpu_split.off_cpu_p99,
            cpu_probe_ms: r.cpu_split.probe_ms,
            other_processes_cpu: r.other_processes_cpu,
            draws: r.draws.draws,
            shadow_draws: r.draws.shadow_draws,
            triangles_m: r.draws.triangles / 1e6,
            upload_kb: r.draws.upload_bytes / 1024.0,
            audio_underruns: r.audio.map(|a| a.underruns),
            audio_blocks: r.audio.map(|a| a.blocks),
            render_allocations: r.allocations.clone(),
            timing: r.timing.clone(),
        }
    }
}

impl Context {
    fn shots(&self, dir: Option<&Path>) -> Vec<String> {
        let Some(entries) = dir.and_then(|d| fs::read_dir(d).ok()) else { return Vec::new() };
        let mut shots: Vec<String> = entries
            .flatten()
            .filter(|e| e.path().extension().is_some_and(|x| x == "png"))
            .filter(|e| e.metadata().and_then(|m| m.modified()).is_ok_and(|t| t >= self.started_at))
            .map(|e| e.path().display().to_string().replace('\\', "/"))
            .collect();
        shots.sort();
        shots
    }

    pub(crate) fn preview(&self, venue: &Venue, shots: Option<&Path>, record: &Path, result: &AnyResult<(RenderReport, Vec<Check>)>, verdict: &AnyResult<()>) -> AnyResult<()> {
        let failure = verdict.as_ref().err().map(ToString::to_string);
        let body = match result {
            Ok((report, checks)) => serde_json::json!({ "preview": Run::of(None, report, checks), "shots": self.shots(shots) }),
            Err(_) => serde_json::json!({}),
        };
        let files = [("latency", Path::new(PREVIEW_LATENCY_PATH)), ("gpu_budget", Path::new(PREVIEW_GPU_PATH)), ("replay", record)];
        self.write("preview", Some(venue), failure, body, &files)
    }

    pub(crate) fn bench(&self, venue: &Venue, runs: &[(&str, Quality, RenderReport, Vec<Check>)], verdict: &AnyResult<()>) -> AnyResult<()> {
        let failure = verdict.as_ref().err().map(ToString::to_string);
        let runs: Vec<Run> = runs.iter().map(|(sky, _, r, c)| Run::of(Some(sky), r, c)).collect();
        let files = [("table", Path::new(BENCH_PATH)), ("scene_by_group", Path::new(BENCH_SCENE_PATH))];
        self.write("bench", Some(venue), failure, serde_json::json!({ "runs": runs }), &files)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn chain_names_become_keys() {
        assert_eq!(key("set_torque -> write"), "set_torque_to_write");
        assert_eq!(key("input -> force write"), "input_to_force_write");
        assert_eq!(key("present -> vblank"), "present_to_vblank");
    }
}
