use apex_core::fmath::PortableMath;
use crate::virtual_wheel::Trace;
use std::f64::consts::TAU;

pub const WINDOW: usize = 512;
const HOP: usize = WINDOW / 4;
const HANN_NOISE_BINS: f64 = 1.5;
const NEIGHBOURS: (usize, usize) = (3, 12);

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Limits {
    pub late_factor: f64,
    pub command_age: f64,
    pub step: f64,
    pub clip_min: f64,
    pub oscillation_hz: f64,
    pub oscillation_amplitude: f64,
    pub oscillation_tonality: f64,
    pub merge: f64,
}

impl Default for Limits {
    fn default() -> Self {
        Self {
            late_factor: 1.5,
            command_age: 0.005,
            step: 0.03,
            clip_min: 0.01,
            oscillation_hz: 8.0,
            oscillation_amplitude: 0.01,
            oscillation_tonality: 4.0,
            merge: 0.05,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Check {
    UnsafeOutput,
    NonFinite,
    Timing,
    Stale,
    Discontinuity,
    Clipping,
    Oscillation,
    Irreproducible,
}

impl Check {
    pub fn name(self) -> &'static str {
        match self {
            Self::UnsafeOutput => "unsafe output",
            Self::NonFinite => "non-finite command",
            Self::Timing => "timing",
            Self::Stale => "stale command",
            Self::Discontinuity => "discontinuity",
            Self::Clipping => "clipping",
            Self::Oscillation => "oscillation",
            Self::Irreproducible => "irreproducible",
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Event {
    pub start: f64,
    pub end: f64,
    pub value: f64,
    pub hz: f64,
}

impl Event {
    fn at(start: f64, end: f64, value: f64) -> Self {
        Self { start, end, value, hz: f64::NAN }
    }
}

#[derive(Debug, Clone, PartialEq)]
pub struct Finding {
    pub check: Check,
    pub event: Event,
    pub unit: &'static str,
}

impl Finding {
    pub fn overlaps(&self, from: f64, to: f64) -> bool {
        self.event.start <= to && self.event.end >= from
    }
}

#[derive(Debug, Clone, Default, PartialEq)]
pub struct Spectrum {
    pub hz: Vec<f64>,
    pub amplitude: Vec<f64>,
}

impl Spectrum {
    pub fn band_rms(&self, from: f64, to: f64) -> f64 {
        let power: f64 = self.hz.iter().zip(&self.amplitude).filter(|(f, _)| **f >= from && **f < to).map(|(_, a)| 0.5 * a * a).sum();
        (power / HANN_NOISE_BINS).sqrt()
    }
}

#[derive(Debug, Clone, Default, PartialEq)]
pub struct Analysis {
    pub findings: Vec<Finding>,
    pub metrics: Vec<(String, &'static str, f64)>,
    pub spectrum: Spectrum,
}

impl Analysis {
    fn metric(&mut self, name: &str, unit: &'static str, value: f64) {
        self.metrics.push((name.to_string(), unit, value));
    }

    fn find(&mut self, check: Check, unit: &'static str, events: Vec<Event>, merge: f64) {
        self.findings.extend(merged(events, merge).into_iter().map(|event| Finding { check, event, unit }));
    }
}

pub fn merged(mut events: Vec<Event>, gap: f64) -> Vec<Event> {
    events.sort_by(|a, b| a.start.total_cmp(&b.start));
    let mut out: Vec<Event> = Vec::new();
    for e in events {
        match out.last_mut() {
            Some(last) if e.start <= last.end + gap => {
                last.end = last.end.max(e.end);
                if e.value.abs() > last.value.abs() {
                    (last.value, last.hz) = (e.value, e.hz);
                }
            }
            _ => out.push(e),
        }
    }
    out
}

pub fn analyse(trace: &Trace, limits: &Limits) -> Analysis {
    let mut a = Analysis::default();
    if trace.len() < 2 {
        return a;
    }
    let t = &trace.time;
    let step_ends = |i: usize| (t[i - 1], t[i]);

    let unsafe_ticks: Vec<Event> = (0..trace.len())
        .filter(|&i| !trace.output[i].is_finite() || trace.output[i].abs() > trace.max_output + 1e-12)
        .map(|i| Event::at(t[i], t[i], trace.output[i]))
        .collect();
    a.find(Check::UnsafeOutput, "-", unsafe_ticks, limits.merge);
    a.metric("output.max_abs", "-", trace.output.iter().fold(0.0, |m, x| if x.is_finite() { m.max(x.abs()) } else { f64::INFINITY }));

    let non_finite: Vec<Event> = (0..trace.len()).filter(|&i| !trace.command[i].is_finite()).map(|i| Event::at(t[i], t[i], 1.0)).collect();
    a.metric("command.non_finite", "ticks", non_finite.len() as f64);
    a.find(Check::NonFinite, "ticks", non_finite, limits.merge);

    let intervals: Vec<f64> = t.windows(2).map(|w| w[1] - w[0]).collect();
    let late_after = limits.late_factor * trace.period;
    let mut timing: Vec<Event> = (1..trace.len())
        .filter(|&i| intervals[i - 1] > late_after)
        .map(|i| {
            let (from, to) = step_ends(i);
            Event::at(from, to, intervals[i - 1] * 1e3)
        })
        .collect();
    let fresh_age = |i: usize| if trace.stale[i] { 0.0 } else { trace.target_age[i] };
    timing.extend((0..trace.len()).filter(|&i| fresh_age(i) > limits.command_age).map(|i| Event::at(t[i], t[i], trace.target_age[i] * 1e3)));
    a.metric("timing.max_interval", "ms", intervals.iter().fold(0.0f64, |m, &x| m.max(x)) * 1e3);
    a.metric("timing.late_ticks", "ticks", intervals.iter().filter(|&&x| x > late_after).count() as f64);
    a.metric("timing.max_command_age", "ms", (0..trace.len()).map(fresh_age).fold(0.0, f64::max) * 1e3);
    a.find(Check::Timing, "ms", timing, limits.merge);

    let stale: Vec<Event> = (0..trace.len()).filter(|&i| trace.stale[i]).map(|i| Event::at(t[i], t[i], trace.target_age[i] * 1e3)).collect();
    a.metric("stale.ticks", "ticks", stale.len() as f64);
    a.find(Check::Stale, "ms", stale, limits.merge);

    let steps: Vec<f64> = trace.output.windows(2).map(|w| w[1] - w[0]).collect();
    let jumps: Vec<Event> = (1..trace.len())
        .filter(|&i| steps[i - 1].abs() > limits.step || !steps[i - 1].is_finite())
        .map(|i| {
            let (from, to) = step_ends(i);
            Event::at(from, to, steps[i - 1])
        })
        .collect();
    a.metric("step.max", "-", steps.iter().fold(0.0f64, |m, x| m.max(x.abs())));
    a.find(Check::Discontinuity, "-", jumps, limits.merge);

    let clipped: Vec<Event> = (0..trace.len()).filter(|&i| trace.command[i].abs() > 1.0).map(|i| Event::at(t[i], t[i], trace.command[i])).collect();
    a.metric("clip.share", "%", 100.0 * clipped.len() as f64 / trace.len() as f64);
    let clip_windows = merged(clipped, 1.5 * trace.period).into_iter().filter(|e| e.end - e.start + trace.period >= limits.clip_min).collect();
    a.find(Check::Clipping, "-", clip_windows, limits.merge);

    a.metric("writes.share", "%", 100.0 * trace.written.iter().filter(|w| **w).count() as f64 / trace.len() as f64);

    let (peaks, spectrum) = oscillation(trace, limits);
    let strongest = peaks.iter().fold(Event::at(0.0, 0.0, 0.0), |m, e| if e.value > m.value { *e } else { m });
    a.metric("oscillation.max_amplitude", "-", strongest.value);
    a.metric("oscillation.max_hz", "Hz", if strongest.value > 0.0 { strongest.hz } else { 0.0 });
    for (from, to) in BANDS {
        a.metric(&format!("spectrum.rms_{from:.0}_{to:.0}hz"), "-", spectrum.band_rms(from, to));
    }
    let wobbles = peaks.into_iter().filter(|e| e.value > limits.oscillation_amplitude).collect();
    a.find(Check::Oscillation, "-", wobbles, limits.merge);
    a.spectrum = spectrum;
    a
}

pub const BANDS: [(f64, f64); 5] = [(0.0, 2.0), (2.0, 8.0), (8.0, 30.0), (30.0, 100.0), (100.0, 500.0)];

fn oscillation(trace: &Trace, limits: &Limits) -> (Vec<Event>, Spectrum) {
    let n = WINDOW;
    let hann: Vec<f64> = (0..n).map(|i| 0.5 - 0.5 * (TAU * i as f64 / n as f64).pcos()).collect();
    let gain: f64 = hann.iter().sum();
    let bin_hz = 1.0 / (n as f64 * trace.period);
    let mut events = Vec::new();
    let mut power = vec![0.0; n / 2];
    let mut windows = 0usize;
    let mut start = 0;
    let (mut re, mut im) = (vec![0.0; n], vec![0.0; n]);
    while start + n <= trace.len() {
        let span = &trace.output[start..start + n];
        if span.iter().all(|x| x.is_finite()) {
            detrend_into(span, &hann, &mut re);
            im.fill(0.0);
            fft(&mut re, &mut im);
            let amplitude = |k: usize| 2.0 * re[k].phypot(im[k]) / gain;
            for (k, p) in power.iter_mut().enumerate() {
                *p += amplitude(k).powi(2);
            }
            windows += 1;
            let first = (limits.oscillation_hz / bin_hz).ceil() as usize;
            let tonal = |k: usize| {
                let around: Vec<f64> = (k.saturating_sub(NEIGHBOURS.1)..=(k + NEIGHBOURS.1).min(n / 2 - 1))
                    .filter(|&j| j >= 1 && j.abs_diff(k) >= NEIGHBOURS.0)
                    .map(amplitude)
                    .collect();
                let floor = around.iter().sum::<f64>() / around.len().max(1) as f64;
                amplitude(k) > limits.oscillation_tonality * floor
            };
            if let Some(k) = (first.max(1)..n / 2).filter(|&k| tonal(k)).max_by(|&a, &b| amplitude(a).total_cmp(&amplitude(b))) {
                events.push(Event { start: trace.time[start], end: trace.time[start + n - 1], value: amplitude(k), hz: k as f64 * bin_hz });
            }
        }
        start += HOP;
    }
    let spectrum = Spectrum {
        hz: (0..n / 2).map(|k| k as f64 * bin_hz).collect(),
        amplitude: power.iter().map(|p| (p / windows.max(1) as f64).sqrt()).collect(),
    };
    (events, spectrum)
}

fn detrend_into(span: &[f64], window: &[f64], out: &mut [f64]) {
    let n = span.len() as f64;
    let mean_x = (n - 1.0) / 2.0;
    let mean_y = span.iter().sum::<f64>() / n;
    let (mut sxy, mut sxx) = (0.0, 0.0);
    for (i, y) in span.iter().enumerate() {
        let dx = i as f64 - mean_x;
        sxy += dx * (y - mean_y);
        sxx += dx * dx;
    }
    let slope = if sxx > 0.0 { sxy / sxx } else { 0.0 };
    for (i, ((o, y), w)) in out.iter_mut().zip(span).zip(window).enumerate() {
        *o = (y - mean_y - slope * (i as f64 - mean_x)) * w;
    }
}

fn fft(re: &mut [f64], im: &mut [f64]) {
    let n = re.len();
    let mut j = 0;
    for i in 1..n {
        let mut bit = n >> 1;
        while j & bit != 0 {
            j ^= bit;
            bit >>= 1;
        }
        j |= bit;
        if i < j {
            re.swap(i, j);
            im.swap(i, j);
        }
    }
    let mut len = 2;
    while len <= n {
        let (ws, wc) = (-TAU / len as f64).psin_cos();
        for chunk in (0..n).step_by(len) {
            let (mut cr, mut ci) = (1.0, 0.0);
            for k in 0..len / 2 {
                let (a, b) = (chunk + k, chunk + k + len / 2);
                let (tr, ti) = (re[b] * cr - im[b] * ci, re[b] * ci + im[b] * cr);
                (re[b], im[b]) = (re[a] - tr, im[a] - ti);
                re[a] += tr;
                im[a] += ti;
                (cr, ci) = (cr * wc - ci * ws, cr * ws + ci * wc);
            }
        }
        len <<= 1;
    }
}

pub fn reproducibility(a: &Trace, b: &Trace, merge: f64) -> Vec<Finding> {
    let n = a.len().min(b.len());
    let mut differ: Vec<Event> = (0..n)
        .filter(|&i| a.output[i].to_bits() != b.output[i].to_bits() || a.time[i].to_bits() != b.time[i].to_bits())
        .map(|i| Event::at(a.time[i], a.time[i], b.output[i] - a.output[i]))
        .collect();
    if a.len() != b.len() {
        let t = a.time.get(n).or(b.time.get(n)).copied().unwrap_or(0.0);
        differ.push(Event::at(t, t, (b.len() as f64) - (a.len() as f64)));
    }
    merged(differ, merge).into_iter().map(|event| Finding { check: Check::Irreproducible, event, unit: "-" }).collect()
}

pub fn digest(trace: &Trace) -> u64 {
    let mut d = apex_core::digest::Fnv64::new();
    for (t, o) in trace.time.iter().zip(&trace.output) {
        d.bytes(&t.to_bits().to_le_bytes());
        d.bytes(&o.to_bits().to_le_bytes());
    }
    d.finish()
}

#[cfg(test)]
mod tests {
    use super::*;

    fn trace(output: Vec<f64>) -> Trace {
        let n = output.len();
        Trace {
            period: 1e-3,
            max_output: 1.0,
            time: (0..n).map(|i| i as f64 * 1e-3).collect(),
            command: output.clone(),
            target_age: vec![0.5e-3; n],
            physics: output.clone(),
            soft_lock: vec![0.0; n],
            column: vec![0.0; n],
            position: vec![0.0; n],
            stale: vec![false; n],
            written: vec![true; n],
            output,
        }
    }

    #[test]
    fn the_fft_finds_a_sine_at_its_bin() {
        let hz = 40.0 * 1000.0 / WINDOW as f64;
        let t = trace((0..4000).map(|i| 0.2 + 0.05 * (TAU * hz * i as f64 * 1e-3).psin()).collect());
        let (events, spectrum) = oscillation(&t, &Limits::default());
        assert!(events.iter().all(|e| (e.hz - hz).abs() < 1e-9 && (e.value - 0.05).abs() < 1e-3), "{:?}", events[0]);
        assert!((spectrum.band_rms(70.0, 90.0) - 0.05 / 2f64.sqrt()).abs() < 1e-3);
        assert!(spectrum.band_rms(0.0, 70.0) < 1e-3, "the offset is detrended");
    }

    #[test]
    fn events_merge_across_short_gaps_only() {
        let e = |s: f64, v: f64| Event::at(s, s, v);
        let m = merged(vec![e(0.30, 1.0), e(0.0, 2.0), e(0.02, -3.0)], 0.05);
        assert_eq!(m.len(), 2);
        assert_eq!((m[0].start, m[0].end, m[0].value), (0.0, 0.02, -3.0));
    }

    #[test]
    fn a_clean_ramp_has_no_findings_and_its_faults_are_found() {
        let clean = trace((0..3000).map(|i| (i as f64 * 1e-3 * 0.3).psin() * 0.5).collect());
        assert_eq!(analyse(&clean, &Limits::default()).findings, vec![]);

        let mut bad = clean.clone();
        bad.output[1000] += 0.2;
        bad.command[2000] = f64::NAN;
        bad.output[2500] = 1.5;
        let found = analyse(&bad, &Limits::default()).findings;
        let checks: Vec<Check> = found.iter().map(|f| f.check).collect();
        for c in [Check::Discontinuity, Check::NonFinite, Check::UnsafeOutput] {
            assert!(checks.contains(&c), "{c:?} in {checks:?}");
        }
        assert!(found.iter().any(|f| f.check == Check::NonFinite && f.overlaps(1.999, 2.001)));
    }

    #[test]
    fn identical_runs_reproduce_and_one_bit_does_not() {
        let a = trace((0..100).map(|i| i as f64 * 1e-3).collect());
        let mut b = a.clone();
        assert!(reproducibility(&a, &b, 0.05).is_empty());
        assert_eq!(digest(&a), digest(&b));
        b.output[40] = f64::from_bits(b.output[40].to_bits() + 1);
        let r = reproducibility(&a, &b, 0.05);
        assert_eq!((r.len(), r[0].event.start), (1, 0.04));
        assert_ne!(digest(&a), digest(&b));
    }
}
