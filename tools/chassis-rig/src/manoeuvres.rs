use crate::{judged_metric, metric};
use apex_core::rig_summary::RigTarget;
use crate::plot::{Band, Chart, Series};
use apex_core::telemetry::{Channel, Recorder};
use apex_vehicle::manoeuvre::{self, BandFile, Check, Sample, Suite};
use apex_vehicle::CarDefinition;
use std::error::Error;
use std::fmt::Write as _;
use std::fs::{self, File};
use std::io::BufWriter;
use std::path::Path;
use std::time::Instant;

pub fn run(car_file: &str, out_dir: &Path) -> Result<(), Box<dyn Error>> {
    let data = Path::new("data");
    let def = CarDefinition::load(data, car_file)?;
    let start = Instant::now();
    let suite = manoeuvre::run(&def);
    let seconds = start.elapsed().as_secs_f64();
    let bands = match BandFile::load(data, car_file)? {
        Some(file) => manoeuvre::all_bands(&suite, &file, &apex_vehicle::validation::car_targets(data, car_file)?.unwrap_or_default())?,
        None => suite.tires.as_ref().map(manoeuvre::tire_bands).unwrap_or_default(),
    };
    let checks = manoeuvre::check(&suite, &bands)?;
    fs::create_dir_all(out_dir)?;
    write_traces(&suite, out_dir)?;
    let plots = write_plots(&suite, &checks, out_dir)?;
    let table = table(&checks);
    print!("manoeuvres: {car_file}, at {:.0} km/h (step and sweep {:.1} deg at the wheel, {} g steady), measured in {seconds:.1} s\n\n{table}", manoeuvre::TEST_SPEED * 3.6, suite.step_steering_wheel_deg, manoeuvre::STEP_LATERAL_G);
    fs::write(out_dir.join("report.md"), report(car_file, &suite, &checks, &plots))?;
    println!("\nwrote report.md, {} plots and the traces to {}", plots.len(), out_dir.display());
    for c in &checks {
        let name = format!("manoeuvres.{}", c.value.key);
        match &c.band {
            Some(b) => judged_metric(name, c.value.unit, c.value.value, RigTarget { min: b.range[0], max: b.range[1], basis: b.basis.clone(), source: b.source.clone() }),
            None => metric(name, c.value.unit, c.value.value),
        }
    }
    let failed = checks.iter().filter(|c| !c.passes()).count();
    if failed > 0 {
        return Err(format!("{failed} of {} banded manoeuvre metrics out of band", checks.iter().filter(|c| c.band.is_some()).count()).into());
    }
    Ok(())
}

fn verdict(c: &Check) -> &'static str {
    match (&c.band, c.passes()) {
        (None, _) => "-",
        (Some(_), true) => "PASS",
        (Some(_), false) => "FAIL",
    }
}

fn band_text(c: &Check) -> String {
    c.band.as_ref().map_or("-".into(), |b| format!("{} .. {} [{}]", number(b.range[0]), number(b.range[1]), b.basis))
}

fn number(v: f64) -> String {
    if v.is_nan() {
        "nan".into()
    } else if v.abs() >= 100.0 {
        format!("{v:.0}")
    } else if v.abs() >= 10.0 {
        format!("{v:.1}")
    } else {
        format!("{v:.3}")
    }
}

fn table(checks: &[Check]) -> String {
    let mut s = String::new();
    for c in checks {
        let _ = writeln!(s, "  {:<4}  {:<44} {:>9} {:<6} {}", verdict(c), c.value.key, number(c.value.value), c.value.unit, band_text(c));
    }
    s
}

fn report(car_file: &str, suite: &Suite, checks: &[Check], plots: &[(String, String)]) -> String {
    let mut s = format!(
        "# Manoeuvre suite: {car_file}\n\n`cargo run --release -p apex-chassis-rig -- manoeuvres` (APE-337; set-up in docs/MANOEUVRES.md). \
         Test speed {:.0} km/h; step and sweep {:.2} deg at the steering wheel ({} g steady); threshold braking pedal {:.2}.\n\n\
         | | Metric | Value | Unit | Band [basis] | Source |\n|---|---|---|---|---|---|\n",
        manoeuvre::TEST_SPEED * 3.6,
        suite.step_steering_wheel_deg,
        manoeuvre::STEP_LATERAL_G,
        suite.braking_pedal
    );
    for c in checks {
        let source = c.band.as_ref().map_or(String::new(), |b| b.source.replace('|', "/"));
        let _ = writeln!(s, "| {} | {} (`{}`) | {} | {} | {} | {} |", verdict(c), c.value.name, c.value.key, number(c.value.value), c.value.unit, band_text(c), source);
    }
    s += "\n";
    for (file, title) in plots {
        let _ = writeln!(s, "## {title}\n\n![{title}]({file})\n");
    }
    s
}

fn band_of(checks: &[Check], key: &str) -> Option<(f64, f64)> {
    checks.iter().find(|c| c.value.key == key).and_then(|c| c.band.as_ref()).map(|b| (b.range[0], b.range[1]))
}

fn write_plots(suite: &Suite, checks: &[Check], out_dir: &Path) -> Result<Vec<(String, String)>, Box<dyn Error>> {
    let mut plots = Vec::new();
    let mut save = |file: &str, chart: Chart| -> Result<(), Box<dyn Error>> {
        fs::write(out_dir.join(file), chart.svg())?;
        plots.push((file.to_string(), chart.title.clone()));
        Ok(())
    };
    let pick = |trace: &[Sample], f: &dyn Fn(&Sample) -> (f64, f64)| -> Vec<(f64, f64)> { trace.iter().step_by(10).map(f).collect() };

    let rising = rising_part(&suite.steady);
    let mut steer = Chart::new("Steady-state cornering: steering against lateral acceleration", "lateral acceleration [g]", "angle [deg]")
        .with(Series::line("wheel / 10", pick(rising, &|s| (s.ay_g, s.steering_wheel_deg / 10.0))))
        .with(Series::line("road wheel", pick(rising, &|s| (s.ay_g, s.road_wheel_deg))))
        .with(Series::line("sideslip", pick(rising, &|s| (s.ay_g, s.sideslip_deg))))
        .with(Series::line("roll", pick(rising, &|s| (s.ay_g, s.roll_deg))));
    if let Some((lo, hi)) = band_of(checks, "steady.max_lateral") {
        steer = steer.x_band(Band::new("max ay band", lo, hi));
    }
    save("steady_state.svg", steer)?;

    save(
        "load_transfer.svg",
        Chart::new("Lateral load transfer per axle, (Fz outer - Fz inner) / 2", "lateral acceleration [g]", "load transfer [N]")
            .with(Series::line("front", pick(rising, &|s| (s.ay_g, 0.5 * (s.fz[1] - s.fz[0])))))
            .with(Series::line("rear", pick(rising, &|s| (s.ay_g, 0.5 * (s.fz[3] - s.fz[2]))))),
    )?;

    let sw = suite.step_steering_wheel_deg;
    let r_end = suite.step.last().map_or(1.0, |s| s.yaw_rate_deg);
    let ay_end = suite.step.last().map_or(1.0, |s| s.ay_g);
    let mut step = Chart::new("Step steer at 80 km/h, normalised to the steady state", "time [s]", "share of steady state [-]")
        .with(Series::line("steering wheel", pick(&suite.step, &|s| (s.t, s.steering_wheel_deg / sw))))
        .with(Series::line("yaw rate", suite.step.iter().step_by(2).map(|s| (s.t, s.yaw_rate_deg / r_end)).collect()))
        .with(Series::line("lateral acceleration", suite.step.iter().step_by(2).map(|s| (s.t, s.ay_g / ay_end)).collect()));
    if let Some((lo, hi)) = band_of(checks, "step.yaw_overshoot") {
        step = step.y_band(Band::new("yaw overshoot band", 1.0 + lo / 100.0, 1.0 + hi / 100.0));
    }
    save("step_steer.svg", step)?;

    let low = suite.sweep.first().copied().unwrap_or_default();
    let mut gain = Chart::new("Frequency response: gain normalised to 0.2 Hz", "steering frequency [Hz]", "gain / gain at 0.2 Hz [-]")
        .log_x()
        .with(Series::dots("yaw rate", suite.sweep.iter().map(|f| (f.hz, f.yaw_gain / low.yaw_gain)).collect()))
        .with(Series::dots("lateral acceleration", suite.sweep.iter().map(|f| (f.hz, f.ay_gain / low.ay_gain)).collect()));
    if let Some((lo, hi)) = band_of(checks, "sweep.yaw_gain_peak_ratio") {
        gain = gain.y_band(Band::new("yaw peak band", lo, hi));
    }
    save("sweep_gain.svg", gain)?;
    let mut phase = Chart::new("Frequency response: phase lag behind the steering wheel", "steering frequency [Hz]", "phase lag [deg]")
        .log_x()
        .with(Series::dots("yaw rate", suite.sweep.iter().map(|f| (f.hz, -f.yaw_phase_deg)).collect()))
        .with(Series::dots("lateral acceleration", suite.sweep.iter().map(|f| (f.hz, -f.ay_phase_deg)).collect()));
    if let Some((lo, hi)) = band_of(checks, "sweep.lateral_phase_1hz") {
        phase = phase.y_band(Band::new("ay lag band at 1 Hz", lo, hi)).x_band(Band::new("1 Hz", 0.97, 1.03));
    }
    save("sweep_phase.svg", phase)?;

    let b0 = suite.braking.first().copied().unwrap_or_default();
    save(
        "braking.svg",
        Chart::new(format!("Braking from 100 km/h at constant pedal {:.2}", suite.braking_pedal), "speed [km/h]", "deceleration [g], pitch [deg], load [kN]")
            .with(Series::line("deceleration", pick(&suite.braking, &|s| (s.speed * 3.6, -s.ax_g))))
            .with(Series::line("nose down", pick(&suite.braking, &|s| (s.speed * 3.6, b0.pitch_deg - s.pitch_deg))))
            .with(Series::line("front axle load", pick(&suite.braking, &|s| (s.speed * 3.6, (s.fz[0] + s.fz[1]) / 1e3)))),
    )?;
    save(
        "acceleration.svg",
        Chart::new(format!("Full-throttle acceleration from rest, upshift at {:.0} rpm", suite.upshift_rpm), "time [s]", "speed [km/h / 100], accel [g], load [kN]")
            .with(Series::line("speed / 100", pick(&suite.acceleration, &|s| (s.t, s.speed * 3.6 / 100.0))))
            .with(Series::line("acceleration", pick(&suite.acceleration, &|s| (s.t, s.ax_g))))
            .with(Series::line("rear axle load", pick(&suite.acceleration, &|s| (s.t, (s.fz[2] + s.fz[3]) / 1e3)))),
    )?;

    if let Some(t) = &suite.tires {
        let mut lat = Chart::new(format!("Tire lateral force at the target loads (front {:.0} N, rear {:.0} N; static {:.0} / {:.0} N)", t.lateral_loads[0], t.lateral_loads[1], t.static_loads[0], t.static_loads[1]), "slip angle [deg]", "Fy / Fz [-]")
            .with(Series::line("front", t.lateral.iter().map(|p| (p.slip, p.mu_front)).collect()))
            .with(Series::line("rear", t.lateral.iter().map(|p| (p.slip, p.mu_rear)).collect()));
        for (name, g) in [("front", &t.targets_mu_y[0]), ("rear", &t.targets_mu_y[1])] {
            if let Some(g) = g {
                lat = lat.y_band(Band::new(format!("{name} peak target"), g.value - g.tolerance, g.value + g.tolerance));
            }
        }
        save("tire_lateral.svg", lat)?;
        let mut long = Chart::new(format!("Tire longitudinal force at the target loads (front {:.0} N, rear {:.0} N)", t.longitudinal_loads[0], t.longitudinal_loads[1]), "slip ratio [%]", "Fx / Fz [-]")
            .with(Series::line("front", t.longitudinal.iter().map(|p| (p.slip, p.mu_front)).collect()))
            .with(Series::line("rear", t.longitudinal.iter().map(|p| (p.slip, p.mu_rear)).collect()));
        for (name, g) in [("front", &t.targets_mu_x[0]), ("rear", &t.targets_mu_x[1])] {
            if let Some(g) = g {
                long = long.y_band(Band::new(format!("{name} peak target"), g.value - g.tolerance, g.value + g.tolerance));
            }
        }
        save("tire_longitudinal.svg", long)?;
    }
    Ok(plots)
}

fn rising_part(steady: &[Sample]) -> &[Sample] {
    let peak = steady.iter().enumerate().fold(0, |b, (i, s)| if s.ay_g > steady[b].ay_g { i } else { b });
    &steady[..=peak.min(steady.len().saturating_sub(1))]
}

fn sample_channels() -> Vec<Channel> {
    let mut ch = vec![
        Channel::new("time", "s"),
        Channel::new("speed", "m/s"),
        Channel::new("steering_wheel", "deg"),
        Channel::new("road_wheel", "deg"),
        Channel::new("yaw_rate", "deg/s"),
        Channel::new("lat_accel", "g"),
        Channel::new("long_accel", "g"),
        Channel::new("sideslip", "deg"),
        Channel::new("roll", "deg"),
        Channel::new("pitch", "deg"),
    ];
    ch.extend(["fl", "fr", "rl", "rr"].map(|c| Channel::new(format!("fz_{c}"), "N")));
    ch
}

fn write_samples(trace: &[Sample], path: &Path) -> Result<(), Box<dyn Error>> {
    let mut rec = Recorder::new(sample_channels());
    for s in trace {
        let mut row = vec![s.t, s.speed, s.steering_wheel_deg, s.road_wheel_deg, s.yaw_rate_deg, s.ay_g, s.ax_g, s.sideslip_deg, s.roll_deg, s.pitch_deg];
        row.extend(s.fz);
        rec.record(&row);
    }
    rec.write_csv(BufWriter::new(File::create(path)?))?;
    Ok(())
}

fn write_traces(suite: &Suite, out_dir: &Path) -> Result<(), Box<dyn Error>> {
    for (name, trace) in [("steady_state", &suite.steady), ("step_steer", &suite.step), ("braking", &suite.braking), ("acceleration", &suite.acceleration)] {
        write_samples(trace, &out_dir.join(format!("{name}.csv")))?;
    }
    let mut rec = Recorder::new(vec![
        Channel::new("frequency", "Hz"),
        Channel::new("yaw_gain", "1/s"),
        Channel::new("yaw_phase", "deg"),
        Channel::new("lat_gain", "g/deg"),
        Channel::new("lat_phase", "deg"),
    ]);
    for f in &suite.sweep {
        rec.record(&[f.hz, f.yaw_gain, f.yaw_phase_deg, f.ay_gain, f.ay_phase_deg]);
    }
    rec.write_csv(BufWriter::new(File::create(out_dir.join("sweep.csv"))?))?;
    if let Some(t) = &suite.tires {
        for (name, unit, curve) in [("tire_lateral", "deg", &t.lateral), ("tire_longitudinal", "%", &t.longitudinal)] {
            let mut rec = Recorder::new(vec![Channel::new("slip", unit), Channel::new("mu_front", "-"), Channel::new("mu_rear", "-")]);
            for p in curve {
                rec.record(&[p.slip, p.mu_front, p.mu_rear]);
            }
            rec.write_csv(BufWriter::new(File::create(out_dir.join(format!("{name}.csv")))?))?;
        }
    }
    Ok(())
}
