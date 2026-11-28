use crate::fmath::PortableMath;
use std::fmt::Write as _;
use std::io::{self, Write};

const MAGIC: &str = "APEXTRAJ 1";
const DATA: &str = "data";

#[derive(Debug, Clone, PartialEq)]
pub struct TrajectoryChannel {
    pub name: String,
    pub unit: String,
    pub group: String,
}

impl TrajectoryChannel {
    pub fn new(name: impl Into<String>, unit: impl Into<String>, group: impl Into<String>) -> Self {
        Self { name: name.into(), unit: unit.into(), group: group.into() }
    }

    pub fn tolerance(&self) -> f64 {
        tolerance(&self.unit)
    }
}

pub fn tolerance(unit: &str) -> f64 {
    match unit {
        "m" | "m/s" => 1e-3,
        "mm" => 0.01,
        "deg" => 0.01,
        "deg/s" => 0.05,
        "rad/s" => 0.01,
        "N" => 1.0,
        "N m" => 0.01,
        "rpm" => 1.0,
        _ => 1e-4,
    }
}

pub const TOLERANCES: &str = "m, m/s 1e-3; mm 0.01; deg 0.01; deg/s 0.05; rad/s 0.01; N 1; N m 0.01; rpm 1; others 1e-4";

#[derive(Debug)]
pub struct TrajectoryWriter<W: Write> {
    w: W,
    width: usize,
    rows: u64,
}

impl<W: Write> TrajectoryWriter<W> {
    pub fn new(mut w: W, dt: f64, source: &str, channels: &[TrajectoryChannel]) -> io::Result<Self> {
        assert!(!channels.is_empty(), "a trajectory needs at least one channel");
        let mut head = format!("{MAGIC}\ndt {dt:?}\nsource {}\n", one_line(source));
        for c in channels {
            let _ = writeln!(head, "channel {}\t{}\t{}", one_line(&c.name), one_line(&c.unit), one_line(&c.group));
        }
        head.push_str(DATA);
        head.push('\n');
        w.write_all(head.as_bytes())?;
        Ok(Self { w, width: channels.len(), rows: 0 })
    }

    pub fn width(&self) -> usize {
        self.width
    }

    pub fn rows(&self) -> u64 {
        self.rows
    }

    pub fn push(&mut self, row: &[f64]) -> io::Result<()> {
        assert_eq!(row.len(), self.width, "trajectory row width mismatch");
        for v in row {
            self.w.write_all(&v.to_le_bytes())?;
        }
        self.rows += 1;
        Ok(())
    }

    pub fn finish(mut self) -> io::Result<W> {
        self.w.flush()?;
        Ok(self.w)
    }
}

fn one_line(s: &str) -> String {
    s.replace(['\n', '\r', '\t'], " ")
}

#[derive(Debug, Clone, PartialEq)]
pub struct Trajectory {
    pub dt: f64,
    pub source: String,
    pub channels: Vec<TrajectoryChannel>,
    data: Vec<f64>,
}

impl Trajectory {
    pub fn new(dt: f64, source: impl Into<String>, channels: Vec<TrajectoryChannel>) -> Self {
        Self { dt, source: source.into(), channels, data: Vec::new() }
    }

    pub fn push(&mut self, row: &[f64]) {
        assert_eq!(row.len(), self.channels.len(), "trajectory row width mismatch");
        self.data.extend_from_slice(row);
    }

    pub fn parse(bytes: &[u8]) -> Result<Self, String> {
        let mut at = 0;
        let mut line = || -> Result<&str, String> {
            let rest = &bytes[at..];
            let end = rest.iter().position(|&b| b == b'\n').ok_or("the header ends early")?;
            at += end + 1;
            std::str::from_utf8(&rest[..end]).map_err(|_| "the header is not UTF-8".to_string())
        };
        if line()? != MAGIC {
            return Err(format!("not a trajectory (expected {MAGIC:?} first)"));
        }
        let dt = line()?.strip_prefix("dt ").and_then(|v| v.parse::<f64>().ok()).filter(|d| *d > 0.0).ok_or("no dt line")?;
        let source = line()?.strip_prefix("source ").ok_or("no source line")?.to_string();
        let mut channels = Vec::new();
        loop {
            let l = line()?;
            if l == DATA {
                break;
            }
            let fields: Vec<&str> = l.strip_prefix("channel ").ok_or(format!("unexpected header line {l:?}"))?.split('\t').collect();
            let [name, unit, group] = fields[..] else { return Err(format!("channel line {l:?}: expected NAME, UNIT and GROUP")) };
            channels.push(TrajectoryChannel::new(name, unit, group));
        }
        if channels.is_empty() {
            return Err("no channels".into());
        }
        let body = &bytes[at..];
        let row_bytes = 8 * channels.len();
        let whole = body.len() / row_bytes * row_bytes;
        let data = body[..whole].as_chunks::<8>().0.iter().map(|b| f64::from_le_bytes(*b)).collect();
        Ok(Self { dt, source, channels, data })
    }

    pub fn read(path: &std::path::Path) -> Result<Self, String> {
        let bytes = std::fs::read(path).map_err(|e| format!("{}: {e}", path.display()))?;
        Self::parse(&bytes).map_err(|e| format!("{}: {e}", path.display()))
    }

    pub fn rows(&self) -> usize {
        self.data.len() / self.channels.len()
    }

    pub fn row(&self, i: usize) -> &[f64] {
        let w = self.channels.len();
        &self.data[i * w..(i + 1) * w]
    }

    pub fn channel_index(&self, name: &str) -> Option<usize> {
        self.channels.iter().position(|c| c.name == name)
    }

    pub fn time(&self, row: usize) -> f64 {
        (row + 1) as f64 * self.dt
    }
}

#[derive(Debug, Clone, PartialEq)]
pub struct Delta {
    pub name: String,
    pub unit: String,
    pub group: String,
    pub base: f64,
    pub now: f64,
    pub tolerance: f64,
}

impl Delta {
    pub fn delta(&self) -> f64 {
        if self.base.is_nan() != self.now.is_nan() { f64::INFINITY } else { self.now - self.base }
    }

    pub fn ratio(&self) -> f64 {
        self.delta().abs() / self.tolerance
    }

    pub fn beyond(&self) -> bool {
        self.ratio() > 1.0
    }
}

#[derive(Debug, Clone, PartialEq)]
pub struct Moment {
    pub step: usize,
    pub time: f64,
    pub deltas: Vec<Delta>,
}

impl Moment {
    pub fn groups(&self) -> Vec<&str> {
        let mut g: Vec<&str> = Vec::new();
        for d in &self.deltas {
            if !g.contains(&d.group.as_str()) {
                g.push(&d.group);
            }
        }
        g
    }
}

#[derive(Debug, Clone, PartialEq)]
pub struct ChannelDiff {
    pub name: String,
    pub unit: String,
    pub group: String,
    pub tolerance: f64,
    pub first_difference: Option<usize>,
    pub first_beyond: Option<usize>,
    pub max_delta: f64,
    pub max_at: usize,
}

#[derive(Debug, Clone, PartialEq)]
pub struct Divergence {
    pub dt: f64,
    pub rows: (usize, usize),
    pub channels: Vec<ChannelDiff>,
    pub base_only: Vec<String>,
    pub now_only: Vec<String>,
    pub first_difference: Option<Moment>,
    pub first_beyond: Option<Moment>,
}

fn same(a: f64, b: f64) -> bool {
    a.to_bits() == b.to_bits() || (a.is_nan() && b.is_nan())
}

pub fn compare(base: &Trajectory, now: &Trajectory) -> Result<Divergence, String> {
    if base.dt.to_bits() != now.dt.to_bits() {
        return Err(format!("the steps differ: base dt {} s, now {} s; nothing to align", base.dt, now.dt));
    }
    let pairs: Vec<(usize, usize)> = base.channels.iter().enumerate().filter_map(|(i, c)| now.channel_index(&c.name).map(|j| (i, j))).collect();
    if pairs.is_empty() {
        return Err("no channel in common".into());
    }
    let base_only = base.channels.iter().filter(|c| now.channel_index(&c.name).is_none()).map(|c| c.name.clone()).collect();
    let now_only = now.channels.iter().filter(|c| base.channel_index(&c.name).is_none()).map(|c| c.name.clone()).collect();
    let mut channels: Vec<ChannelDiff> = pairs
        .iter()
        .map(|&(_, j)| {
            let c = &now.channels[j];
            ChannelDiff { name: c.name.clone(), unit: c.unit.clone(), group: c.group.clone(), tolerance: c.tolerance(), first_difference: None, first_beyond: None, max_delta: 0.0, max_at: 0 }
        })
        .collect();
    let common = base.rows().min(now.rows());
    for r in 0..common {
        let (b, n) = (base.row(r), now.row(r));
        for (d, &(i, j)) in channels.iter_mut().zip(&pairs) {
            if same(b[i], n[j]) {
                continue;
            }
            d.first_difference.get_or_insert(r);
            let delta = if b[i].is_nan() != n[j].is_nan() { f64::INFINITY } else { (n[j] - b[i]).abs() };
            if delta > d.tolerance {
                d.first_beyond.get_or_insert(r);
            }
            if delta > d.max_delta {
                d.max_delta = delta;
                d.max_at = r;
            }
        }
    }
    let moment = |step: Option<usize>| {
        step.map(|step| {
            let (b, n) = (base.row(step), now.row(step));
            let mut deltas: Vec<Delta> = pairs
                .iter()
                .zip(&channels)
                .filter(|&(&(i, j), _)| !same(b[i], n[j]))
                .map(|(&(i, j), c)| Delta { name: c.name.clone(), unit: c.unit.clone(), group: c.group.clone(), base: b[i], now: n[j], tolerance: c.tolerance })
                .collect();
            deltas.sort_by(|a, b| b.ratio().total_cmp(&a.ratio()));
            Moment { step, time: now.time(step), deltas }
        })
    };
    let first_difference = moment(channels.iter().filter_map(|c| c.first_difference).min());
    let first_beyond = moment(channels.iter().filter_map(|c| c.first_beyond).min());
    Ok(Divergence { dt: now.dt, rows: (base.rows(), now.rows()), channels, base_only, now_only, first_difference, first_beyond })
}

pub fn fmt_num(x: f64) -> String {
    if x == 0.0 {
        return "0".into();
    }
    if !x.is_finite() {
        return format!("{x}");
    }
    let a = x.abs();
    if !(1e-3..1e5).contains(&a) {
        return format!("{x:.3e}");
    }
    let digits = (4 - a.plog10().floor() as i32).clamp(0, 6) as usize;
    format!("{x:.digits$}")
}

impl Divergence {
    pub fn identical(&self) -> bool {
        self.first_difference.is_none() && self.rows.0 == self.rows.1
    }

    pub fn ranked(&self) -> Vec<&ChannelDiff> {
        let mut v: Vec<&ChannelDiff> = self.channels.iter().filter(|c| c.first_difference.is_some()).collect();
        v.sort_by_key(|c| (c.first_beyond.unwrap_or(usize::MAX), c.first_difference.unwrap_or(usize::MAX)));
        v
    }

    pub fn step_text(&self, step: usize) -> String {
        format!("step {} ({:.3} s)", step + 1, (step + 1) as f64 * self.dt)
    }

    pub fn headline(&self) -> String {
        let lengths = if self.rows.0 == self.rows.1 {
            format!("{} steps each", self.rows.0)
        } else {
            format!("base {} steps, now {}", self.rows.0, self.rows.1)
        };
        match (&self.first_difference, &self.first_beyond) {
            (None, _) if self.rows.0 == self.rows.1 => format!("identical: every channel bit for bit over {lengths}"),
            (None, _) => format!("identical while both ran, but the lengths differ ({lengths})"),
            (Some(f), None) => format!(
                "first difference at {} in {}, nothing beyond its tolerance ({lengths})",
                self.step_text(f.step),
                f.deltas.first().map_or("?", |d| d.name.as_str())
            ),
            (Some(f), Some(b)) => format!(
                "first difference at {} ({}), first beyond tolerance at {} ({}); {lengths}",
                self.step_text(f.step),
                f.groups().join(", "),
                self.step_text(b.step),
                b.deltas.iter().filter(|d| d.beyond()).map(|d| d.name.as_str()).take(4).collect::<Vec<_>>().join(", ")
            ),
        }
    }

    pub fn moment_table(&self, m: &Moment, limit: usize) -> String {
        let mut s = String::from("| group | channel | unit | base | now | delta | tolerance | x tol |\n|---|---|---|---:|---:|---:|---:|---:|\n");
        for d in m.deltas.iter().take(limit) {
            let _ = writeln!(
                s,
                "| {} | {} | {} | {} | {} | {} | {} | {}{} |",
                d.group,
                d.name,
                d.unit,
                fmt_num(d.base),
                fmt_num(d.now),
                fmt_num(d.delta()),
                fmt_num(d.tolerance),
                fmt_num(d.ratio()),
                if d.beyond() { " **beyond**" } else { "" }
            );
        }
        if m.deltas.len() > limit {
            let _ = writeln!(s, "\n{} more channel(s) differ at this step.", m.deltas.len() - limit);
        }
        s
    }

    pub fn channel_table(&self, limit: usize) -> String {
        let ranked = self.ranked();
        if ranked.is_empty() {
            return String::new();
        }
        let at = |r: Option<usize>| r.map_or("-".to_string(), |r| format!("{:.3} s", (r + 1) as f64 * self.dt));
        let mut s = String::from("| group | channel | unit | tolerance | first difference | first beyond | max abs delta | at |\n|---|---|---|---:|---:|---:|---:|---:|\n");
        for c in ranked.iter().take(limit) {
            let _ = writeln!(
                s,
                "| {} | {} | {} | {} | {} | {} | {} | {:.3} s |",
                c.group,
                c.name,
                c.unit,
                fmt_num(c.tolerance),
                at(c.first_difference),
                at(c.first_beyond),
                fmt_num(c.max_delta),
                (c.max_at + 1) as f64 * self.dt
            );
        }
        if ranked.len() > limit {
            let _ = writeln!(s, "\n{} more channel(s) differ.", ranked.len() - limit);
        }
        s
    }

    pub fn markdown(&self, limit: usize) -> String {
        let mut s = format!("{}.\n", self.headline());
        if !self.base_only.is_empty() || !self.now_only.is_empty() {
            let _ = writeln!(s, "Channels only in the base: {}; only now: {}.", list(&self.base_only), list(&self.now_only));
        }
        if let Some(f) = &self.first_difference {
            let _ = writeln!(s, "\nFirst difference, {} (every channel that differs there):\n\n{}", self.step_text(f.step), self.moment_table(f, limit));
        }
        if let Some(b) = self.first_beyond.as_ref().filter(|b| Some(b.step) != self.first_difference.as_ref().map(|f| f.step)) {
            let _ = writeln!(s, "\nFirst beyond tolerance, {}:\n\n{}", self.step_text(b.step), self.moment_table(b, limit));
        }
        let table = self.channel_table(limit);
        if !table.is_empty() {
            let _ = writeln!(s, "\nPer channel, earliest beyond tolerance first (tolerances by unit: {TOLERANCES}):\n\n{table}");
        }
        s
    }
}

fn list(v: &[String]) -> String {
    if v.is_empty() { "none".into() } else { v.join(", ") }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn channels() -> Vec<TrajectoryChannel> {
        vec![TrajectoryChannel::new("steer", "deg", "input"), TrajectoryChannel::new("x", "m", "position"), TrajectoryChannel::new("fz_fl", "N", "tire")]
    }

    fn ramp(rows: usize, nudge: Option<(usize, f64)>) -> Trajectory {
        let mut t = Trajectory::new(0.001, "test", channels());
        let mut x = 0.0;
        for r in 0..rows {
            if nudge.is_some_and(|(at, _)| at == r) {
                x += nudge.unwrap().1;
            }
            x += 0.01;
            t.push(&[1.0, x, 2000.0 + 3.0 * x]);
        }
        t
    }

    #[test]
    fn a_written_trajectory_reads_back_bit_for_bit() {
        let mut w = TrajectoryWriter::new(Vec::new(), 0.001, "a\nb", &channels()).unwrap();
        let rows = [[0.1, -0.0, f64::NAN], [f64::MIN_POSITIVE, 1e300, -3.5]];
        for r in &rows {
            w.push(r).unwrap();
        }
        let mut bytes = w.finish().unwrap();
        bytes.extend([1, 2, 3]);
        let t = Trajectory::parse(&bytes).unwrap();
        assert_eq!((t.dt, t.source.as_str(), t.channels.clone(), t.rows()), (0.001, "a b", channels(), 2));
        for (k, r) in rows.iter().enumerate() {
            assert!(t.row(k).iter().zip(r).all(|(a, b)| a.to_bits() == b.to_bits()));
        }
        assert!(Trajectory::parse(b"nope\n").is_err());
    }

    #[test]
    fn identical_runs_have_no_divergence() {
        let d = compare(&ramp(100, None), &ramp(100, None)).unwrap();
        assert!(d.identical());
        assert!(d.headline().starts_with("identical"));
    }

    #[test]
    fn the_first_difference_is_the_step_it_happened_and_beyond_tolerance_follows() {
        let d = compare(&ramp(1000, None), &ramp(1000, Some((400, 2e-4)))).unwrap();
        let f = d.first_difference.as_ref().unwrap();
        assert_eq!(f.step, 400);
        assert_eq!(f.deltas.iter().map(|d| d.name.as_str()).collect::<Vec<_>>(), ["x", "fz_fl"]);
        assert!(f.deltas.iter().all(|d| !d.beyond()));
        assert!(d.first_beyond.is_none());
        let d = compare(&ramp(1000, None), &ramp(1000, Some((400, 0.5)))).unwrap();
        let b = d.first_beyond.as_ref().unwrap();
        assert_eq!(b.step, 400);
        assert_eq!(b.deltas.iter().map(|d| d.name.as_str()).collect::<Vec<_>>(), ["x", "fz_fl"]);
        assert!((b.deltas[0].delta() - 0.5).abs() < 1e-9 && (b.deltas[1].delta() - 1.5).abs() < 1e-9 && b.deltas.iter().all(Delta::beyond));
        assert_eq!(d.channels.iter().find(|c| c.name == "steer").unwrap().first_difference, None);
        assert!(d.markdown(10).contains("step 401 (0.401 s)"));
    }

    #[test]
    fn lengths_names_and_nans_are_reported() {
        let mut now = Trajectory::new(0.001, "now", vec![TrajectoryChannel::new("x", "m", "position"), TrajectoryChannel::new("new", "-", "tire")]);
        now.push(&[0.01, 0.0]);
        now.push(&[f64::NAN, 0.0]);
        let d = compare(&ramp(3, None), &now).unwrap();
        assert_eq!((d.rows, d.base_only.clone(), d.now_only.clone()), ((3, 2), vec!["steer".to_string(), "fz_fl".into()], vec!["new".to_string()]));
        let b = d.first_beyond.unwrap();
        assert_eq!((b.step, b.deltas[0].delta()), (1, f64::INFINITY));
        let mut other = Trajectory::new(0.002, "x", channels());
        other.push(&[0.0; 3]);
        assert!(compare(&ramp(1, None), &other).is_err());
    }
}
