use std::sync::OnceLock;
use std::sync::atomic::{AtomicU64, Ordering};
use std::time::{Duration, Instant};

pub const NO_STAMP: u64 = 0;

fn epoch() -> Instant {
    static EPOCH: OnceLock<Instant> = OnceLock::new();
    *EPOCH.get_or_init(Instant::now)
}

pub fn stamp(t: Instant) -> u64 {
    let ns = t.saturating_duration_since(epoch()).as_nanos();
    u64::try_from(ns).unwrap_or(u64::MAX - 1) + 1
}

pub fn now() -> u64 {
    stamp(Instant::now())
}

pub fn between(from: u64, to: u64) -> Option<Duration> {
    (from != NO_STAMP && to != NO_STAMP && to >= from).then(|| Duration::from_nanos(to - from))
}

pub fn oldest(a: u64, b: u64) -> u64 {
    match (a, b) {
        (NO_STAMP, x) | (x, NO_STAMP) => x,
        (a, b) => a.min(b),
    }
}

const BUCKET_NS: u64 = 10_000;
const BUCKETS: usize = 10_000;

pub struct Histogram {
    buckets: Box<[AtomicU64]>,
    count: AtomicU64,
    sum_ns: AtomicU64,
    max_ns: AtomicU64,
}

impl std::fmt::Debug for Histogram {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("Histogram").field("summary", &self.summary()).finish()
    }
}

impl Default for Histogram {
    fn default() -> Self {
        Self::new()
    }
}

impl Histogram {
    pub fn new() -> Self {
        Self {
            buckets: (0..BUCKETS).map(|_| AtomicU64::new(0)).collect(),
            count: AtomicU64::new(0),
            sum_ns: AtomicU64::new(0),
            max_ns: AtomicU64::new(0),
        }
    }

    pub fn record(&self, d: Duration) {
        let ns = u64::try_from(d.as_nanos()).unwrap_or(u64::MAX);
        let i = usize::try_from(ns / BUCKET_NS).unwrap_or(usize::MAX).min(BUCKETS - 1);
        self.buckets[i].fetch_add(1, Ordering::Relaxed);
        self.count.fetch_add(1, Ordering::Relaxed);
        self.sum_ns.fetch_add(ns, Ordering::Relaxed);
        self.max_ns.fetch_max(ns, Ordering::Relaxed);
    }

    pub fn record_between(&self, from: u64, to: u64) {
        if let Some(d) = between(from, to) {
            self.record(d);
        }
    }

    pub fn count(&self) -> u64 {
        self.count.load(Ordering::Relaxed)
    }

    pub fn quantile(&self, q: f64) -> Option<Duration> {
        let n = self.count();
        if n == 0 {
            return None;
        }
        let rank = ((q.clamp(0.0, 1.0) * n as f64).ceil() as u64).max(1);
        let max = self.max_ns.load(Ordering::Relaxed);
        let mut seen = 0;
        for (i, b) in self.buckets.iter().enumerate() {
            seen += b.load(Ordering::Relaxed);
            if seen >= rank {
                let edge = if i == BUCKETS - 1 { max } else { (i as u64 + 1) * BUCKET_NS };
                return Some(Duration::from_nanos(edge.min(max)));
            }
        }
        Some(Duration::from_nanos(max))
    }

    pub fn summary(&self) -> Summary {
        let count = self.count();
        let mean = Duration::from_nanos(self.sum_ns.load(Ordering::Relaxed).checked_div(count).unwrap_or(0));
        Summary {
            count,
            mean,
            p50: self.quantile(0.5).unwrap_or_default(),
            p99: self.quantile(0.99).unwrap_or_default(),
            max: Duration::from_nanos(self.max_ns.load(Ordering::Relaxed)),
        }
    }
}

#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct Summary {
    pub count: u64,
    pub mean: Duration,
    pub p50: Duration,
    pub p99: Duration,
    pub max: Duration,
}

impl std::fmt::Display for Summary {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        if self.count == 0 {
            return f.write_str("no samples");
        }
        let ms = |d: Duration| d.as_secs_f64() * 1e3;
        write!(
            f,
            "p50 {:6.2} ms  p99 {:6.2} ms  mean {:6.2} ms  max {:6.2} ms  (n {})",
            ms(self.p50),
            ms(self.p99),
            ms(self.mean),
            ms(self.max),
            self.count
        )
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Target {
    pub name: &'static str,
    pub p50: Duration,
    pub p99: Duration,
}

impl Target {
    pub fn check(&self, s: &Summary) -> Option<bool> {
        (s.count > 0).then_some(s.p50 <= self.p50 && s.p99 <= self.p99)
    }

    pub fn per_refresh(name: &'static str, fixed: Duration, p50_frames: f64, p99_frames: f64, refresh: Duration) -> Self {
        Self { name, p50: fixed + refresh.mul_f64(p50_frames), p99: fixed + refresh.mul_f64(p99_frames) }
    }

    pub fn report(&self, s: &Summary) -> String {
        let verdict = match self.check(s) {
            Some(true) => "PASS",
            Some(false) => "FAIL",
            None => "n/a ",
        };
        format!(
            "{verdict} {:<22} {s}   [target p50 <= {:.1} ms, p99 <= {:.1} ms]",
            self.name,
            self.p50.as_secs_f64() * 1e3,
            self.p99.as_secs_f64() * 1e3
        )
    }
}

const MS: Duration = Duration::from_millis(1);

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Measured {
    pub name: &'static str,
    pub summary: Summary,
    pub target: Option<Target>,
}

impl Measured {
    pub fn targeted(target: Target, summary: Summary) -> Self {
        Self { name: target.name, summary, target: Some(target) }
    }

    pub fn untargeted(name: &'static str, summary: Summary) -> Self {
        Self { name, summary, target: None }
    }
}

pub const SUMMARY_CSV_HEADER: &str = "metric,count,mean_ms,p50_ms,p99_ms,max_ms,target_p50_ms,target_p99_ms,verdict";

pub fn write_summary_csv(w: &mut impl std::io::Write, rows: &[Measured]) -> std::io::Result<()> {
    let ms = |d: Duration| format!("{:.3}", d.as_secs_f64() * 1e3);
    writeln!(w, "{SUMMARY_CSV_HEADER}")?;
    for m in rows {
        let s = &m.summary;
        let (t50, t99, verdict) = match &m.target {
            Some(t) => (
                ms(t.p50),
                ms(t.p99),
                match t.check(s) {
                    Some(true) => "PASS",
                    Some(false) => "FAIL",
                    None => "n/a",
                },
            ),
            None => (String::new(), String::new(), "-"),
        };
        let name = m.name.replace([',', '\n', '\r'], " ");
        writeln!(w, "{name},{},{},{},{},{},{t50},{t99},{verdict}", s.count, ms(s.mean), ms(s.p50), ms(s.p99), ms(s.max))?;
    }
    Ok(())
}

pub const INPUT_TO_FORCE: Target = Target { name: "input -> force write", p50: MS.saturating_mul(3), p99: MS.saturating_mul(5) };

pub const SET_TO_FORCE: Target = Target { name: "set_torque -> write", p50: MS.saturating_mul(2), p99: MS.saturating_mul(3) };

pub const INPUT_TO_PRESENT: Target = Target { name: "input -> present", p50: MS.saturating_mul(3), p99: MS.saturating_mul(6) };

pub fn input_to_vblank(refresh: Duration) -> Target {
    Target::per_refresh("input -> vblank", MS.saturating_mul(3), 1.0, 2.0, refresh)
}

#[derive(Debug, Clone, Copy, PartialEq)]
struct Pending {
    present_id: u32,
    input: u64,
    presented: u64,
}

#[derive(Debug, Default)]
pub struct PresentLog {
    pending: std::collections::VecDeque<Pending>,
    last_matched: Option<u32>,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Displayed {
    pub input_to_present: Option<Duration>,
    pub present_to_vblank: Option<Duration>,
    pub input_to_vblank: Option<Duration>,
}

impl PresentLog {
    const CAPACITY: usize = 64;

    pub fn presented(&mut self, present_id: u32, input: u64, presented: u64) {
        if self.pending.len() == Self::CAPACITY {
            self.pending.pop_front();
        }
        self.pending.push_back(Pending { present_id, input, presented });
    }

    pub fn displayed(&mut self, present_count: u32, vblank: u64) -> Option<Displayed> {
        if self.last_matched == Some(present_count) {
            return None;
        }
        let behind = |id: u32| (present_count.wrapping_sub(id) as i32) > 0;
        while self.pending.front().is_some_and(|p| behind(p.present_id)) {
            self.pending.pop_front();
        }
        let p = self.pending.front().filter(|p| p.present_id == present_count).copied()?;
        self.pending.pop_front();
        self.last_matched = Some(present_count);
        Some(Displayed {
            input_to_present: between(p.input, p.presented),
            present_to_vblank: between(p.presented, vblank),
            input_to_vblank: between(p.input, vblank),
        })
    }
}

#[derive(Debug, Default, Clone, Copy)]
pub struct RefreshEstimate {
    first: Option<(u32, u64)>,
    last: Option<(u32, u64)>,
}

impl RefreshEstimate {
    pub fn update(&mut self, refresh_count: u32, vblank: u64) {
        let regressed = self.last.is_some_and(|(c, t)| (refresh_count.wrapping_sub(c) as i32) < 0 || vblank < t);
        if self.first.is_none() || regressed {
            self.first = Some((refresh_count, vblank));
        }
        self.last = Some((refresh_count, vblank));
    }

    pub fn period(&self) -> Option<Duration> {
        let ((c0, t0), (c1, t1)) = (self.first?, self.last?);
        let n = c1.wrapping_sub(c0);
        (n > 0 && t1 > t0).then(|| Duration::from_nanos((t1 - t0) / u64::from(n)))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const US: Duration = Duration::from_micros(1);

    #[test]
    fn stamps_are_ordered_and_never_zero() {
        let a = now();
        let b = now();
        assert!(a != NO_STAMP && b >= a);
        assert_eq!(between(a, a), Some(Duration::ZERO));
        assert_eq!(between(b + 1, b), None);
        assert_eq!(between(NO_STAMP, b), None);
        let t = Instant::now();
        assert_eq!(between(stamp(t), stamp(t + 3 * MS)), Some(3 * MS));
        assert_eq!(oldest(5, NO_STAMP), 5);
        assert_eq!(oldest(NO_STAMP, 7), 7);
        assert_eq!(oldest(9, 7), 7);
    }

    #[test]
    fn histogram_quantiles_within_one_bucket() {
        let h = Histogram::new();
        assert_eq!(h.quantile(0.5), None);
        for i in 1..=1000 {
            h.record(i * US);
        }
        let s = h.summary();
        assert_eq!(s.count, 1000);
        assert!(s.p50 >= 500 * US && s.p50 <= 510 * US, "{s}");
        assert!(s.p99 >= 990 * US && s.p99 <= 1000 * US, "{s}");
        assert_eq!(s.max, 1000 * US);
        assert!((s.mean.as_secs_f64() - 500.5e-6).abs() < 1e-9);
        h.record(Duration::from_secs(1));
        assert_eq!(h.summary().max, Duration::from_secs(1));
        assert_eq!(h.quantile(1.0), Some(Duration::from_secs(1)));
    }

    #[test]
    fn histogram_records_from_many_threads() {
        let h = std::sync::Arc::new(Histogram::new());
        let threads: Vec<_> = (0..4)
            .map(|_| {
                let h = std::sync::Arc::clone(&h);
                std::thread::spawn(move || (0..1000).for_each(|_| h.record(2 * MS)))
            })
            .collect();
        threads.into_iter().for_each(|t| t.join().unwrap());
        assert_eq!(h.count(), 4000);
        assert_eq!(h.summary().p50, 2 * MS);
    }

    #[test]
    fn targets_judge_p50_and_p99() {
        let t = Target { name: "x", p50: 2 * MS, p99: 4 * MS };
        let ok = Summary { count: 10, p50: 2 * MS, p99: 4 * MS, ..Default::default() };
        assert_eq!(t.check(&ok), Some(true));
        assert_eq!(t.check(&Summary { p99: 5 * MS, ..ok }), Some(false));
        assert_eq!(t.check(&Summary { p50: 3 * MS, ..ok }), Some(false));
        assert_eq!(t.check(&Summary::default()), None);
        assert!(t.report(&ok).starts_with("PASS"));
        let v = input_to_vblank(Duration::from_nanos(16_666_667));
        assert!((v.p50.as_secs_f64() - 0.019_667).abs() < 1e-6);
        assert!((v.p99.as_secs_f64() - 0.036_333).abs() < 1e-6);
    }

    #[test]
    fn present_log_matches_frames_to_vblanks() {
        let mut log = PresentLog::default();
        let ms = 1_000_000;
        for (id, t) in [(1u32, 10u64), (2, 20), (3, 30)] {
            log.presented(id, t * ms, (t + 2) * ms);
        }
        let d = log.displayed(1, 16 * ms).unwrap();
        assert_eq!(d.input_to_present, Some(2 * MS));
        assert_eq!(d.present_to_vblank, Some(4 * MS));
        assert_eq!(d.input_to_vblank, Some(6 * MS));
        assert_eq!(log.displayed(1, 16 * ms), None);
        let d = log.displayed(3, 40 * ms).unwrap();
        assert_eq!(d.input_to_vblank, Some(10 * MS));
        assert_eq!(log.displayed(9, 90 * ms), None);
    }

    #[test]
    fn present_log_survives_count_wraparound() {
        let mut log = PresentLog::default();
        log.presented(u32::MAX, 1, 2);
        log.presented(0, 3, 4);
        assert_eq!(log.displayed(0, 10).unwrap().input_to_vblank, Some(Duration::from_nanos(7)));
    }

    #[test]
    fn refresh_period_from_vblanks() {
        let mut r = RefreshEstimate::default();
        assert_eq!(r.period(), None);
        r.update(100, 1_000_000);
        assert_eq!(r.period(), None);
        r.update(104, 1_000_000 + 16_668_000);
        assert_eq!(r.period(), Some(Duration::from_nanos(4_167_000)));
        r.update(5, 30_000_000);
        assert_eq!(r.period(), None);
        r.update(7, 30_000_000 + 33_333_334);
        assert_eq!(r.period(), Some(Duration::from_nanos(16_666_667)));
    }

    #[test]
    fn summary_csv_has_one_row_per_chain() {
        let s = Summary { count: 14031, mean: 2_240 * US, p50: 2_080 * US, p99: 3_290 * US, max: 3_740 * US };
        let rows = [
            Measured::targeted(INPUT_TO_FORCE, s),
            Measured::targeted(SET_TO_FORCE, s),
            Measured::targeted(INPUT_TO_PRESENT, Summary::default()),
            Measured::untargeted("present -> vblank, odd", s),
        ];
        let mut out = Vec::new();
        write_summary_csv(&mut out, &rows).unwrap();
        let text = String::from_utf8(out).unwrap();
        let lines: Vec<&str> = text.lines().collect();
        assert_eq!(lines[0], SUMMARY_CSV_HEADER);
        assert_eq!(lines[1], "input -> force write,14031,2.240,2.080,3.290,3.740,3.000,5.000,PASS");
        assert!(lines[2].ends_with(",2.000,3.000,FAIL"), "{}", lines[2]);
        assert_eq!(lines[3], "input -> present,0,0.000,0.000,0.000,0.000,3.000,6.000,n/a");
        assert_eq!(lines[4], "present -> vblank  odd,14031,2.240,2.080,3.290,3.740,,,-");
        let width = SUMMARY_CSV_HEADER.split(',').count();
        assert!(lines.iter().all(|l| l.split(',').count() == width));
    }
}
