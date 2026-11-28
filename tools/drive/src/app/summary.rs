use apex_core::latency::{Measured, Summary as Latency};
use apex_platform::ffb::FfbStats;
use apex_track::{Lap, LapTimer, TrackLibrary};
use crate::laps;
use crate::quality::{Check, Quality};
use serde::Serialize;
use std::collections::BTreeMap;
use std::fs;
use std::path::{Path, PathBuf};
use std::time::{Instant, SystemTime};
use super::AnyResult;
use super::bench::{BENCH_PATH, BENCH_SCENE_PATH};
use super::preview::{PREVIEW_GPU_PATH, PREVIEW_LATENCY_PATH};
use super::render_loop::RenderReport;
use super::steer_stats::SteeringLap;
use super::step_meter::{AllocSummary, FrameAllocations, PhaseSummary, StepMeter};
use super::targets::CarTargets;
use super::venue::Venue;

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

#[derive(Debug, Serialize)]
struct LapRow {
    lap: usize,
    time_s: f64,
    sectors_s: Vec<f64>,
    valid: bool,
    validity: String,
    steering: Option<SteeringLap>,
    thermal: Option<ThermalLap>,
}

#[derive(Debug, Clone, Copy, Serialize)]
pub(crate) struct ThermalLap {
    pub(crate) tire_surface_c: [f64; 2],
    pub(crate) tire_carcass_c: [f64; 2],
    pub(crate) tire_pressure_kpa: [f64; 2],
    pub(crate) thermal_grip: [f64; 2],
    pub(crate) lowest_thermal_grip: [f64; 2],
    pub(crate) disc_mean_c: Option<[f64; 2]>,
    pub(crate) disc_hottest_c: Option<[f64; 2]>,
}

#[derive(Debug, Serialize)]
pub(crate) struct LapSession {
    laps: Vec<LapRow>,
    valid: usize,
    best_s: Option<f64>,
    ideal_s: Option<f64>,
    simulated_s: f64,
    real_time_factor: f64,
    furthest_from_centreline_m: f64,
    furthest_from_line_m: f64,
    outermost_tire_m: f64,
    physics_phases_us: Option<PhaseSummary>,
    physics_allocations: Option<AllocSummary>,
    robot_pace_g: Option<f64>,
}

impl LapSession {
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn of(timer: &LapTimer, steering: &[SteeringLap], thermal: &[ThermalLap], simulated_s: f64, wall: Instant, centreline: f64, line: f64, outermost: f64) -> Self {
        let row = |(k, l): (usize, &Lap)| LapRow {
            lap: k + 1,
            time_s: l.time,
            sectors_s: l.sectors.to_vec(),
            valid: l.valid(),
            validity: laps::validity_text(l),
            steering: steering.get(k).copied(),
            thermal: thermal.get(k).copied(),
        };
        let wall_s = wall.elapsed().as_secs_f64();
        Self {
            laps: timer.laps.iter().enumerate().map(row).collect(),
            valid: timer.laps.iter().filter(|l| l.valid()).count(),
            best_s: timer.best(),
            ideal_s: timer.ideal(),
            simulated_s,
            real_time_factor: if wall_s > 0.0 { simulated_s / wall_s } else { 0.0 },
            furthest_from_centreline_m: centreline,
            furthest_from_line_m: line,
            outermost_tire_m: if outermost.is_finite() { outermost } else { 0.0 },
            physics_phases_us: None,
            physics_allocations: None,
            robot_pace_g: None,
        }
    }

    pub(crate) fn with_pace(self, pace_g: Option<f64>) -> Self {
        Self { robot_pace_g: pace_g, ..self }
    }

    pub(crate) fn with_cost(self, meter: &StepMeter) -> Self {
        Self { physics_phases_us: meter.phases(), physics_allocations: meter.allocations(), ..self }
    }
}

#[derive(Debug, Serialize)]
struct LapCheck {
    name: &'static str,
    pass: bool,
    detail: String,
}

#[derive(Debug)]
pub(crate) struct Context {
    pub(crate) path: PathBuf,
    pub(crate) command: Vec<String>,
    pub(crate) started: Instant,
    pub(crate) started_at: SystemTime,
}

impl Context {
    pub(crate) fn new(path: &Path, command: &[String]) -> Self {
        Self { path: path.to_path_buf(), command: command.to_vec(), started: Instant::now(), started_at: SystemTime::now() }
    }

    fn write(&self, mode: &'static str, venue: Option<&Venue>, failure: Option<String>, body: serde_json::Value, files: &[(&str, &Path)]) -> AnyResult<()> {
        let mut doc = serde_json::json!({
            "mode": mode,
            "pass": failure.is_none(),
            "failure": failure,
            "wall_s": self.started.elapsed().as_secs_f64(),
            "command": self.command,
            "track": venue.and_then(|v| v.track_id.clone()),
            "car": venue.map(|v| v.car_file.clone()),
            "files": files.iter().filter(|(_, p)| p.exists()).map(|(k, p)| ((*k).to_string(), serde_json::Value::from(p.display().to_string()))).collect::<serde_json::Map<_, _>>(),
        });
        if let (Some(d), serde_json::Value::Object(b)) = (doc.as_object_mut(), body) {
            d.extend(b);
        }
        if let Some(dir) = self.path.parent().filter(|d| !d.as_os_str().is_empty()) {
            fs::create_dir_all(dir)?;
        }
        fs::write(&self.path, serde_json::to_string_pretty(&doc)? + "\n")?;
        println!("summary: {}", self.path.display());
        Ok(())
    }

    pub(crate) fn failed_unless_written(&self, mode: &'static str, error: &str) -> AnyResult<()> {
        let written = fs::metadata(&self.path).and_then(|m| m.modified()).is_ok_and(|t| t >= self.started_at);
        if written { Ok(()) } else { self.write(mode, None, Some(error.to_string()), serde_json::json!({}), &[]) }
    }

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

    pub(crate) fn lap(&self, venue: &Venue, laps_asked: usize, as_tested: bool, sessions: &[LapSession], record: &Path, result: &AnyResult<()>) -> AnyResult<()> {
        let mut checks = Vec::new();
        let mut failure = result.as_ref().err().map(ToString::to_string);
        let window = venue.track_id.as_deref().and_then(|id| TrackLibrary::load(Path::new("data")).ok()?.get(id)?.robot_lap);
        if let Some(s) = sessions.last() {
            let n = s.laps.len();
            checks.push(LapCheck { name: "laps_driven", pass: n >= laps_asked, detail: format!("{n} of {laps_asked}") });
            let invalid: Vec<String> = s.laps.iter().filter(|l| !l.valid).map(|l| format!("lap {} {}", l.lap, l.validity)).collect();
            checks.push(LapCheck { name: "laps_valid", pass: invalid.is_empty(), detail: if invalid.is_empty() { format!("{}/{n} valid", s.valid) } else { invalid.join("; ") } });
            if let (true, Some([fastest, slowest]), Some(lap)) = (as_tested, window, s.laps.get(1)) {
                let inside = (fastest..=slowest).contains(&lap.time_s);
                checks.push(LapCheck { name: "robot_lap_window", pass: inside, detail: format!("lap 2 {:.3} s, window {fastest:.3} .. {slowest:.3} s", lap.time_s) });
            }
        }
        if failure.is_none() {
            let failed: Vec<String> = checks.iter().filter(|c| !c.pass).map(|c| format!("{}: {}", c.name, c.detail)).collect();
            if !failed.is_empty() {
                failure = Some(failed.join("; "));
            }
        }
        let band = venue.track_id.as_deref().and_then(|id| Some(CarTargets::for_car(Path::new("data"), &venue.car_file).ok()??.lap_band(id)?.lap_s));
        let body = serde_json::json!({ "laps_asked": laps_asked, "robot_lap_window_s": window, "lap_band_s": band, "checks": checks, "sessions": sessions });
        self.write("lap", Some(venue), failure, body, &[("replay", record)])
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
