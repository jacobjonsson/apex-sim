use apex_track::{Lap, LapTimer};
use crate::laps;
use serde::Serialize;
use std::fs;
use std::path::{Path, PathBuf};
use std::time::{Instant, SystemTime};
use super::AnyResult;
use super::steer_stats::SteeringLap;
use super::step_meter::{AllocSummary, PhaseSummary, StepMeter};
use super::targets::CarTargets;
use super::venue::Venue;

#[cfg(windows)]
mod render_run;
#[cfg(windows)]
pub(crate) use render_run::{BusyTime, PhysicsCost, RunTiming};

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

    pub(crate) fn lap(&self, venue: &Venue, laps_asked: usize, as_tested: bool, sessions: &[LapSession], record: &Path, result: &AnyResult<()>) -> AnyResult<()> {
        let mut checks = Vec::new();
        let mut failure = result.as_ref().err().map(ToString::to_string);
        let targets = CarTargets::for_car(Path::new("data"), &venue.car_file).ok().flatten();
        let window = venue.track_id.as_deref().and_then(|id| targets.as_ref()?.robot_lap(id));
        if let Some(s) = sessions.last() {
            let n = s.laps.len();
            checks.push(LapCheck { name: "laps_driven", pass: n >= laps_asked, detail: format!("{n} of {laps_asked}") });
            let invalid: Vec<String> = s.laps.iter().filter(|l| !l.valid).map(|l| format!("lap {} {}", l.lap, l.validity)).collect();
            checks.push(LapCheck { name: "laps_valid", pass: invalid.is_empty(), detail: if invalid.is_empty() { format!("{}/{n} valid", s.valid) } else { invalid.join("; ") } });
            if let (true, Some([fastest, slowest]), Some(lap)) = (as_tested, window, s.laps.get(1)) {
                let inside = (fastest..=slowest).contains(&lap.time_s);
                checks.push(LapCheck { name: "robot_lap_window", pass: inside, detail: format!("lap 2 {:.3} s, window {fastest:.3} .. {slowest:.3} s ({})", lap.time_s, targets.as_ref().map_or("", |t| t.file.as_str())) });
            }
        }
        if failure.is_none() {
            let failed: Vec<String> = checks.iter().filter(|c| !c.pass).map(|c| format!("{}: {}", c.name, c.detail)).collect();
            if !failed.is_empty() {
                failure = Some(failed.join("; "));
            }
        }
        let band = venue.track_id.as_deref().and_then(|id| Some(targets.as_ref()?.lap_band(id)?.lap_s));
        let body = serde_json::json!({ "laps_asked": laps_asked, "robot_lap_window_s": window, "lap_band_s": band, "checks": checks, "sessions": sessions });
        self.write("lap", Some(venue), failure, body, &[("replay", record)])
    }
}
