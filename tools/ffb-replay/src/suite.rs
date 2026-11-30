use crate::signal::{self, Analysis, BANDS, Check, Finding, Limits};
use crate::virtual_wheel::{self, Drive, Fault, FaultKind, Rig, Trace};
use crate::{AnyResult, metric};
use apex_core::telemetry::{Channel, Recorder};
use apex_vehicle::CarDefinition;
use std::fs::{self, File};
use std::io::{BufWriter, Write};
use std::path::Path;

const WINDOW_MARGIN: f64 = signal::WINDOW as f64 * 1e-3;

#[derive(Debug, Clone, PartialEq)]
pub struct Verdict {
    pub analysis: Analysis,
    pub missed: Vec<Fault>,
    pub unexplained: Vec<usize>,
    pub digests: [u64; 2],
}

impl Verdict {
    pub fn passed(&self) -> bool {
        self.missed.is_empty() && self.unexplained.is_empty()
    }
}

pub fn expected_check(fault: &Fault) -> Check {
    match fault.kind {
        FaultKind::Spike => Check::Discontinuity,
        FaultKind::Nan => Check::NonFinite,
        FaultKind::Gap if fault.size > 50.0 => Check::Stale,
        FaultKind::Gap | FaultKind::Late => Check::Timing,
        FaultKind::Oscillation => Check::Oscillation,
        FaultKind::Clip => Check::Clipping,
        FaultKind::Drift => Check::Irreproducible,
    }
}

fn explains(fault: &Fault, finding: &Finding) -> bool {
    let (from, to) = fault.span();
    finding.overlaps(from - WINDOW_MARGIN, to + WINDOW_MARGIN)
}

pub fn judge(traces: &[Trace; 2], faults: &[Fault], limits: &Limits) -> Verdict {
    let mut analysis = signal::analyse(&traces[0], limits);
    analysis.findings.extend(signal::reproducibility(&traces[0], &traces[1], limits.merge));
    let missed = faults
        .iter()
        .filter(|f| {
            let (from, to) = f.span();
            !analysis.findings.iter().any(|x| x.check == expected_check(f) && x.overlaps(from, to + WINDOW_MARGIN))
        })
        .copied()
        .collect();
    let unexplained = analysis
        .findings
        .iter()
        .enumerate()
        .filter(|(_, x)| x.check == Check::UnsafeOutput || !faults.iter().any(|f| explains(f, x)))
        .map(|(i, _)| i)
        .collect();
    Verdict { analysis, missed, unexplained, digests: [signal::digest(&traces[0]), signal::digest(&traces[1])] }
}

pub fn run(def: &CarDefinition, rig: &Rig, drive: Drive, faults: &[Fault], limits: &Limits, out_dir: &Path) -> AnyResult<Verdict> {
    let traces = [virtual_wheel::run(def, rig, drive, faults, 0), virtual_wheel::run(def, rig, drive, faults, 1)];
    let v = judge(&traces, faults, limits);
    print(&traces[0], rig, faults, &v);
    for (name, unit, value) in &v.analysis.metrics {
        metric(format!("signal.{name}"), unit, *value);
    }
    metric("signal.findings", "count", v.analysis.findings.len() as f64);
    metric("signal.reproducible", "bool", f64::from(u8::from(v.digests[0] == v.digests[1])));
    fs::create_dir_all(out_dir)?;
    write_trace(&traces[0], &out_dir.join("trace.csv"))?;
    write_spectrum(&v.analysis, &out_dir.join("spectrum.csv"))?;
    println!("\n  per tick: {}\n  spectrum: {}", out_dir.join("trace.csv").display(), out_dir.join("spectrum.csv").display());
    Ok(v)
}

fn print(trace: &Trace, rig: &Rig, faults: &[Fault], v: &Verdict) {
    let a = &v.analysis;
    println!(
        "virtual wheel: {:.1} s at {:.0} Hz, the FFB thread's own policy (cap {}, gain {} over {} N m, {:.0} deg rotation); no device is opened",
        trace.len() as f64 * trace.period,
        1.0 / trace.period,
        rig.policy.max_output,
        rig.scale.gain,
        rig.scale.base_max_torque,
        2.0 * rig.scale.half_rotation.to_degrees()
    );
    for f in faults {
        println!("  injected {}@{:.3} s, size {}", f.kind.name(), f.at, f.size);
    }
    println!();
    for (name, unit, value) in &a.metrics {
        println!("  {name:<32} {value:>10.4} {unit}");
    }
    println!("  {:<32} {:016x} {:016x}", "digest (run 1, run 2)", v.digests[0], v.digests[1]);
    println!("\n  spectrum of the output, rms by band:");
    for (from, to) in BANDS {
        println!("    {from:>5.0}-{to:<5.0} Hz {:>9.5}", a.spectrum.band_rms(from, to));
    }
    println!("\n  findings ({}):", a.findings.len());
    for (i, f) in a.findings.iter().enumerate() {
        let hz = if f.event.hz.is_finite() { format!(" at {:.1} Hz", f.event.hz) } else { String::new() };
        let unexplained = if v.unexplained.contains(&i) { "  <- not injected" } else { "" };
        println!(
            "    {:<20} {:>8.3}-{:<8.3} s  peak {:>9.4} {}{hz}{unexplained}",
            f.check.name(),
            f.event.start,
            f.event.end,
            f.event.value,
            f.unit
        );
    }
    for f in &v.missed {
        println!("    MISSED: {}@{:.3} s should show as {}", f.kind.name(), f.at, expected_check(f).name());
    }
}

fn write_trace(trace: &Trace, path: &Path) -> AnyResult<()> {
    let names = [
        ("time", "s"),
        ("command", "-"),
        ("command_age", "ms"),
        ("output", "-"),
        ("physics", "-"),
        ("soft_lock", "-"),
        ("column", "-"),
        ("wheel", "-"),
        ("stale", "-"),
        ("written", "-"),
    ];
    let mut rec = Recorder::with_capacity(names.iter().map(|(n, u)| Channel::new(*n, *u)).collect(), trace.len());
    for i in 0..trace.len() {
        rec.record(&[
            trace.time[i],
            trace.command[i],
            trace.target_age[i] * 1e3,
            trace.output[i],
            trace.physics[i],
            trace.soft_lock[i],
            trace.column[i],
            trace.position[i],
            f64::from(u8::from(trace.stale[i])),
            f64::from(u8::from(trace.written[i])),
        ]);
    }
    rec.write_csv(BufWriter::new(File::create(path)?))?;
    Ok(())
}

fn write_spectrum(a: &Analysis, path: &Path) -> AnyResult<()> {
    let mut w = BufWriter::new(File::create(path)?);
    writeln!(w, "frequency [Hz],amplitude [-]")?;
    for (f, amp) in a.spectrum.hz.iter().zip(&a.spectrum.amplitude) {
        writeln!(w, "{f},{amp}")?;
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use apex_core::fmath::PortableMath;
    use apex_platform::ffb_policy::RimScale;

    fn rig(def: &CarDefinition) -> Rig {
        let scale = RimScale { gain: 0.5, base_max_torque: 12.0, half_rotation: 450f64.to_radians() };
        Rig::for_car(def, scale, 1.0, 100.0 / 3.6)
    }

    fn def() -> CarDefinition {
        let data = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../data");
        CarDefinition::load(&data, crate::DEFAULT_CAR).expect("car data")
    }

    fn twice(def: &CarDefinition, faults: &[Fault]) -> [Trace; 2] {
        let r = rig(def);
        [0, 1].map(|run| virtual_wheel::run(def, &r, Drive::Script, faults, run))
    }

    #[test]
    fn the_clean_drive_passes_and_every_injected_fault_is_found_at_its_time() {
        let d = def();
        let limits = Limits::default();
        let clean = twice(&d, &[]);
        let v = judge(&clean, &[], &limits);
        assert!(v.passed(), "{:#?}", v.analysis.findings);
        assert_eq!(v.digests[0], v.digests[1]);
        assert!(clean[0].output.iter().all(|x| x.abs() <= 1.0) && clean[0].output.iter().any(|x| x.abs() > 0.3));

        let spike = Fault::parse("spike@1.5").unwrap();
        let missed = judge(&clean, &[spike], &limits).missed;
        assert_eq!(missed, vec![spike], "a fault that is not in the trace is reported missed");

        let faults: Vec<Fault> = ["spike@1.5", "nan@2.2", "gap@3.0", "late@4.2", "osc@5.5:40", "clip@7.5", "drift@9.0", "gap@8.6:20"]
            .map(|f| Fault::parse(f).unwrap())
            .to_vec();
        let v = judge(&twice(&d, &faults), &faults, &limits);
        assert!(v.passed(), "missed {:?}, unexplained {:#?}", v.missed, v.unexplained);
        assert_ne!(v.digests[0], v.digests[1]);
        let osc = v.analysis.findings.iter().find(|f| f.check == Check::Oscillation).unwrap();
        assert!((osc.event.hz - 40.0).abs() < 2.0, "{osc:?}");
        assert!(v.analysis.findings.iter().all(|f| f.check != Check::UnsafeOutput));
    }

    #[test]
    fn a_car_scaled_up_to_the_most_its_file_may_ask_still_stays_under_the_cap() {
        let mut d = def();
        let most = apex_vehicle::params::FFB_CAR_SCALE[1];
        d.params.steering.ffb_reference_torque = apex_vehicle::params::FFB_REFERENCE_TORQUE_NM / most;
        assert_eq!(d.params.steering.ffb_scale(), most);
        let cap = 0.6;
        let scale = RimScale { gain: 1.5 * d.params.steering.ffb_scale(), base_max_torque: 12.0, half_rotation: 450f64.to_radians() };
        let r = Rig::for_car(&d, scale, cap, 100.0 / 3.6);
        let traces = [0, 1].map(|run| virtual_wheel::run(&d, &r, Drive::Script, &[], run));
        assert!(traces[0].output.iter().all(|x| x.is_finite() && x.abs() <= cap + 1e-12));
        assert!(traces[0].output.iter().any(|x| x.abs() > 0.99 * cap), "driven into the cap");
        let v = judge(&traces, &[], &Limits::default());
        assert!(v.analysis.findings.iter().all(|f| f.check != Check::UnsafeOutput), "{:#?}", v.analysis.findings);
    }

    #[test]
    fn an_output_past_the_cap_is_never_excused() {
        let d = def();
        let mut traces = twice(&d, &[]);
        for t in &mut traces {
            t.output[3000] = 1.2;
        }
        let spike = Fault::parse("spike@3.0").unwrap();
        let v = judge(&traces, &[spike], &Limits::default());
        assert!(v.unexplained.iter().any(|&i| v.analysis.findings[i].check == Check::UnsafeOutput), "{:#?}", v.analysis.findings);
        assert!(!v.passed());
    }

    #[test]
    fn a_logged_session_drives_the_virtual_wheel() {
        let inputs = crate::Inputs {
            time: (0..=150).map(|i| f64::from(i) * 0.01).collect(),
            steering_deg: (0..=150).map(|i| 20.0 * (f64::from(i) * 0.01 * std::f64::consts::TAU).psin()).collect(),
            throttle: vec![0.3; 151],
            brake: vec![0.0; 151],
            logged: None,
        };
        let d = def();
        let t = virtual_wheel::run(&d, &rig(&d), Drive::Session(&inputs), &[], 0);
        assert_eq!(t.len(), 1500);
        let quarter = t.time.iter().position(|&x| x >= 0.25).unwrap();
        assert!((t.position[quarter] + 20f64.to_radians() / 450f64.to_radians()).abs() < 1e-3, "{}", t.position[quarter]);
        assert!(t.column[quarter + 1].abs() < t.column[1].abs() + 1e-3);
    }
}
