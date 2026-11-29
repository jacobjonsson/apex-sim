use crate::api::{Entry, Server};
use crate::cli::Args;
use crate::geometry::{self, Built};
use crate::util::{civil_from_days, write_atomic};
use crate::workspace::{Build, TrackInfo, Workspace};
use apex_core::math::Vec3;
use apex_core::trajectory::Trajectory;
use apex_track::{SECTORS, Track};
use apex_track_import::grid::Grid;
use serde_json::{Value, json};
use std::path::{Path, PathBuf};

pub const NEAR: f64 = 60.0;
pub const OFF_STRETCH: f64 = 0.5;
const MAP_POINTS: usize = 6000;
const GPX_EPOCH_DAYS: i64 = 20_454;

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Fix {
    pub t: f64,
    pub lat: f64,
    pub lon: f64,
    pub ele: Option<f64>,
    pub speed: Option<f64>,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Format {
    Gpx,
    Csv,
}

impl Format {
    fn of(name: &str, text: &str) -> Self {
        let head = text.trim_start();
        if name.to_ascii_lowercase().ends_with(".gpx") || head.starts_with("<?xml") || head.starts_with("<gpx") { Self::Gpx } else { Self::Csv }
    }

    pub fn name(self) -> &'static str {
        match self {
            Self::Gpx => "GPX",
            Self::Csv => "CSV",
        }
    }
}

pub fn parse(name: &str, text: &str) -> Result<(Format, Vec<Fix>), String> {
    let format = Format::of(name, text);
    let mut fixes = match format {
        Format::Gpx => gpx(text)?,
        Format::Csv => csv(text)?,
    };
    fixes.retain(|f| f.t.is_finite() && f.lat.is_finite() && f.lon.is_finite() && f.lat.abs() <= 90.0 && f.lon.abs() <= 180.0);
    fixes.sort_by(|a, b| a.t.total_cmp(&b.t));
    fixes.dedup_by(|b, a| b.t <= a.t);
    if fixes.len() < 2 {
        return Err(format!("{name}: {} usable fixes (time, lat, lon); a lap needs many", fixes.len()));
    }
    let t0 = fixes[0].t;
    for f in &mut fixes {
        f.t -= t0;
    }
    Ok((format, fixes))
}

fn attr(tag: &str, name: &str) -> Option<f64> {
    let mut from = 0;
    while let Some(k) = tag[from..].find(name) {
        let at = from + k;
        from = at + name.len();
        if tag[..at].chars().last().is_some_and(|c| !c.is_whitespace()) {
            continue;
        }
        let Some(rest) = tag[from..].trim_start().strip_prefix('=') else { continue };
        let rest = rest.trim_start();
        let quote = rest.chars().next()?;
        if quote != '"' && quote != '\'' {
            continue;
        }
        let value = &rest[1..];
        return value[..value.find(quote)?].trim().parse().ok();
    }
    None
}

fn element<'a>(body: &'a str, local: &str) -> Option<&'a str> {
    let mut i = 0;
    while let Some(k) = body[i..].find('<') {
        let start = i + k + 1;
        let end = start + body[start..].find('>')?;
        let name = body[start..end].split_whitespace().next().unwrap_or("");
        i = end + 1;
        if name.rsplit(':').next() == Some(local) {
            let close = body[i..].find('<')?;
            return Some(body[i..i + close].trim());
        }
    }
    None
}

fn gpx(text: &str) -> Result<Vec<Fix>, String> {
    let mut out = Vec::new();
    let mut rest = text;
    while let Some(k) = rest.find("<trkpt") {
        rest = &rest[k + "<trkpt".len()..];
        let open = rest.find('>').ok_or("GPX: a <trkpt> tag does not close")?;
        let tag = &rest[..open];
        let body = if tag.ends_with('/') { "" } else { &rest[open + 1..rest.find("</trkpt>").unwrap_or(rest.len()).max(open + 1)] };
        let (Some(lat), Some(lon)) = (attr(tag, "lat"), attr(tag, "lon")) else {
            return Err("GPX: a <trkpt> without lat and lon".into());
        };
        let Some(t) = element(body, "time").and_then(iso_seconds) else { continue };
        let num = |name: &str| element(body, name).and_then(|v| v.parse::<f64>().ok()).filter(|v| v.is_finite());
        out.push(Fix { t, lat, lon, ele: num("ele"), speed: num("speed") });
    }
    if out.is_empty() { Err("GPX: no track points with a time (<trkpt lat=.. lon=..><time>..</time>)".into()) } else { Ok(out) }
}

fn csv(text: &str) -> Result<Vec<Fix>, String> {
    let mut lines = text.lines().map(str::trim).filter(|l| !l.is_empty());
    let header = lines.next().ok_or("CSV: the file is empty")?;
    let sep = [';', '\t'].into_iter().find(|c| header.contains(*c)).unwrap_or(',');
    let names: Vec<String> = header.split(sep).map(|h| h.trim().trim_matches('"').to_ascii_lowercase()).collect();
    let col = |keys: &[&str]| names.iter().position(|n| keys.contains(&n.as_str()));
    let need = |keys: &[&str], what: &str| col(keys).ok_or(format!("CSV: no {what} column (one of {}) in the header {header:?}", keys.join(", ")));
    let time = need(&["time", "t", "timestamp", "seconds", "time_s", "utc"], "time")?;
    let lat = need(&["lat", "latitude"], "latitude")?;
    let lon = need(&["lon", "lng", "long", "longitude"], "longitude")?;
    let ele = col(&["ele", "elevation", "alt", "altitude", "height", "height_m", "altitude_m"]);
    let speed = col(&["speed", "speed_ms", "speed_m_s", "speed_mps"]);
    let kmh = col(&["speed_kmh", "speed_kph", "kmh", "kph"]);
    let mut out = Vec::new();
    for (k, line) in lines.enumerate() {
        let f: Vec<&str> = line.split(sep).map(|v| v.trim().trim_matches('"')).collect();
        let num = |i: Option<usize>| i.and_then(|i| f.get(i)).and_then(|v| v.parse::<f64>().ok()).filter(|v| v.is_finite());
        let t = f.get(time).and_then(|v| v.parse::<f64>().ok().or_else(|| iso_seconds(v)));
        let (Some(t), Some(la), Some(lo)) = (t, num(Some(lat)), num(Some(lon))) else {
            return Err(format!("CSV line {}: needs a time, lat and lon: {line:?}", k + 2));
        };
        out.push(Fix { t, lat: la, lon: lo, ele: num(ele), speed: num(speed).or_else(|| num(kmh).map(|v| v / 3.6)) });
    }
    Ok(out)
}

fn days_from_civil(y: i64, m: i64, d: i64) -> i64 {
    let y = if m <= 2 { y - 1 } else { y };
    let era = y.div_euclid(400);
    let yoe = y - era * 400;
    let doy = (153 * ((m + 9) % 12) + 2) / 5 + d - 1;
    era * 146_097 + yoe * 365 + yoe / 4 - yoe / 100 + doy - 719_468
}

pub fn iso_seconds(v: &str) -> Option<f64> {
    let (date, time) = v.trim().split_once(['T', ' '])?;
    let mut d = date.split('-');
    let (y, m, day): (i64, i64, i64) = (d.next()?.parse().ok()?, d.next()?.parse().ok()?, d.next()?.parse().ok()?);
    let (clock, zone) = time.find(['Z', 'z', '+', '-']).map_or((time, ""), |k| (&time[..k], &time[k..]));
    let mut c = clock.split(':');
    let (h, mi): (f64, f64) = (c.next()?.parse().ok()?, c.next()?.parse().ok()?);
    let s: f64 = match c.next() {
        Some(x) => x.parse().ok()?,
        None => 0.0,
    };
    let shift = match zone {
        "" | "Z" | "z" => 0.0,
        z => {
            let digits: String = z[1..].chars().filter(char::is_ascii_digit).collect();
            let hh: f64 = digits.get(..2)?.parse().ok()?;
            let mm: f64 = digits.get(2..4).map_or(Some(0.0), |x| x.parse().ok())?;
            (if z.starts_with('-') { -1.0 } else { 1.0 }) * (hh * 3600.0 + mm * 60.0)
        }
    };
    Some(days_from_civil(y, m, day) as f64 * 86_400.0 + h * 3600.0 + mi * 60.0 + s - shift)
}

fn iso_millis(secs: f64) -> String {
    let ms = (secs * 1000.0).round() as i64;
    let (days, rem) = (ms.div_euclid(86_400_000), ms.rem_euclid(86_400_000));
    let (y, m, d) = civil_from_days(days);
    format!("{y:04}-{m:02}-{d:02}T{:02}:{:02}:{:02}.{:03}Z", rem / 3_600_000, rem / 60_000 % 60, rem / 1000 % 60, rem % 1000)
}

#[derive(Debug, Clone, Copy)]
pub struct Course<'a> {
    pub track: &'a Track,
    pub origin: [f64; 3],
    pub grid: Grid,
}

impl<'a> Course<'a> {
    pub fn of(b: &'a Built) -> Result<Self, String> {
        let f = b.frame.ok_or("the build has no frame on the national grid, so a recorded lap cannot be placed on it")?;
        let grid = geometry::grid_of(f.epsg).ok_or(format!("EPSG:{}: no projection for it", f.epsg))?;
        Ok(Self { track: &b.track, origin: f.origin, grid })
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Point {
    pub t: f64,
    pub x: f64,
    pub y: f64,
    pub s: f64,
    pub u: f64,
    pub offset: f64,
    pub beyond: f64,
    pub near: bool,
    pub ele: Option<f64>,
    pub ground: f64,
    pub speed: f64,
}

fn wrap(d: f64, len: f64) -> f64 {
    (d + 0.5 * len).rem_euclid(len) - 0.5 * len
}

pub fn locate(c: &Course, fixes: &[Fix]) -> Vec<Point> {
    let (st, len) = (c.track.stations(), c.track.length());
    let mut hint = None;
    let mut last: Option<(f64, f64)> = None;
    let mut pts: Vec<Point> = fixes
        .iter()
        .map(|f| {
            let (e, n) = c.grid.to_grid(f.lat, f.lon);
            let (x, y) = (e - c.origin[0], n - c.origin[1]);
            let loc = c.track.locate(Vec3::new(x, y, 0.0), hint);
            let near = loc.offset.abs() < NEAR;
            hint = near.then_some(loc.index);
            let u = match last {
                Some((s0, u0)) if near => u0 + wrap(loc.s - s0, len),
                Some((_, u0)) => u0,
                None => loc.s,
            };
            if near {
                last = Some((loc.s, u));
            }
            let half = geometry::place_at(st, len, loc.s, 0.0).half;
            let ground = apex_track::scenery::ground_height(c.track, x, y) + c.origin[2];
            Point { t: f.t, x, y, s: loc.s, u, offset: loc.offset, beyond: loc.offset.abs() - half, near, ele: f.ele, ground, speed: f.speed.unwrap_or(f64::NAN) }
        })
        .collect();
    fill_speeds(&mut pts);
    pts
}

fn fill_speeds(pts: &mut [Point]) {
    let n = pts.len();
    for i in 0..n {
        if pts[i].speed.is_finite() {
            continue;
        }
        let (a, b) = (&pts[i.saturating_sub(1)], &pts[(i + 1).min(n - 1)]);
        let dt = b.t - a.t;
        pts[i].speed = if dt > 0.0 { (b.x - a.x).hypot(b.y - a.y) / dt } else { 0.0 };
    }
}

#[derive(Debug, Clone, PartialEq)]
pub struct LapTime {
    pub lap: usize,
    pub start: f64,
    pub time: f64,
    pub sectors: [Option<f64>; SECTORS],
    pub first: usize,
    pub last: usize,
    pub top_speed: f64,
}

#[derive(Debug, Clone, Copy)]
struct Crossing {
    lap: i64,
    line: usize,
    t: f64,
    after: usize,
}

fn crossings(pts: &[Point], len: f64, starts: [f64; SECTORS]) -> Vec<Crossing> {
    let mut out = Vec::new();
    for (i, w) in pts.windows(2).enumerate() {
        let (a, b) = (&w[0], &w[1]);
        if !(a.near && b.near) || b.u <= a.u {
            continue;
        }
        for lap in (a.u / len).floor() as i64 - 1..=(b.u / len).floor() as i64 {
            for (line, &s0) in starts.iter().enumerate() {
                let v = lap as f64 * len + s0;
                if v > a.u && v <= b.u {
                    out.push(Crossing { lap, line, t: a.t + (v - a.u) / (b.u - a.u) * (b.t - a.t), after: i + 1 });
                }
            }
        }
    }
    out.sort_by(|p, q| p.t.total_cmp(&q.t));
    out
}

pub fn laps(pts: &[Point], len: f64, starts: [f64; SECTORS]) -> Vec<LapTime> {
    let all = crossings(pts, len, starts);
    let lines: Vec<&Crossing> = all.iter().filter(|c| c.line == 0).collect();
    let mut out: Vec<LapTime> = Vec::new();
    for w in lines.windows(2) {
        let (a, b) = (w[0], w[1]);
        if b.lap != a.lap + 1 {
            continue;
        }
        let mark = |line: usize| all.iter().find(|c| c.lap == a.lap && c.line == line && c.t >= a.t && c.t <= b.t).map(|c| c.t);
        let marks: Vec<Option<f64>> = (0..=SECTORS).map(|k| if k == 0 { Some(a.t) } else if k == SECTORS { Some(b.t) } else { mark(k) }).collect();
        let sectors = std::array::from_fn(|k| marks[k].zip(marks[k + 1]).map(|(p, q)| q - p));
        let top_speed = pts[a.after..b.after].iter().map(|p| p.speed).filter(|v| v.is_finite()).fold(0.0, f64::max);
        out.push(LapTime { lap: out.len() + 1, start: a.t, time: b.t - a.t, sectors, first: a.after, last: b.after, top_speed });
    }
    out
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Stretch {
    pub from: f64,
    pub to: f64,
    pub worst: f64,
    pub at: usize,
}

pub fn off_stretches(pts: &[Point]) -> Vec<Stretch> {
    let mut out: Vec<Stretch> = Vec::new();
    let mut open: Option<Stretch> = None;
    for (i, p) in pts.iter().enumerate() {
        if p.near && p.beyond > OFF_STRETCH {
            let s = open.get_or_insert(Stretch { from: p.s, to: p.s, worst: p.beyond, at: i });
            s.to = p.s;
            if p.beyond > s.worst {
                s.worst = p.beyond;
                s.at = i;
            }
        } else if let Some(s) = open.take() {
            out.push(s);
        }
    }
    out.extend(open);
    out
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Heights {
    pub n: usize,
    pub datum: f64,
    pub rms: f64,
    pub worst: f64,
    pub at: usize,
}

pub fn heights(pts: &[Point]) -> Option<Heights> {
    let d: Vec<(usize, f64)> = pts.iter().enumerate().filter(|(_, p)| p.near).filter_map(|(i, p)| p.ele.map(|e| (i, e - p.ground))).collect();
    if d.is_empty() {
        return None;
    }
    let n = d.len();
    let datum = d.iter().map(|v| v.1).sum::<f64>() / n as f64;
    let rms = (d.iter().map(|v| (v.1 - datum).powi(2)).sum::<f64>() / n as f64).sqrt();
    let (at, worst) = d.iter().map(|&(i, v)| (i, v - datum)).fold((0, 0.0f64), |b, c| if c.1.abs() > b.1.abs() { c } else { b });
    Some(Heights { n, datum, rms, worst, at })
}

#[derive(Debug, Clone, PartialEq, serde::Serialize)]
pub struct RobotLap {
    pub file: String,
    pub lap: u64,
    pub time: f64,
    pub sectors: Vec<f64>,
    pub valid: bool,
}

pub fn robot_lap(ws: &Workspace, id: &str, build: Build) -> Option<RobotLap> {
    let path = ws.editor_dir(id).join(format!("lap-{}-summary.json", build.name()));
    let v: Value = serde_json::from_str(&std::fs::read_to_string(&path).ok()?).ok()?;
    let laps: Vec<&Value> = v["sessions"].as_array()?.iter().filter_map(|s| s["laps"].as_array()).flatten().collect();
    let time = |l: &&Value| l["time_s"].as_f64().unwrap_or(f64::INFINITY);
    let best = laps.iter().filter(|l| l["valid"] == json!(true)).min_by(|a, b| time(a).total_cmp(&time(b))).or_else(|| laps.iter().min_by(|a, b| time(a).total_cmp(&time(b))))?;
    Some(RobotLap {
        file: ws.rel(&path),
        lap: best["lap"].as_u64().unwrap_or(0),
        time: best["time_s"].as_f64()?,
        sectors: best["sectors_s"].as_array().map(|a| a.iter().filter_map(Value::as_f64).collect()).unwrap_or_default(),
        valid: best["valid"] == json!(true),
    })
}

fn r2(v: f64) -> f64 {
    (v * 100.0).round() / 100.0
}

fn r3(v: f64) -> f64 {
    (v * 1000.0).round() / 1000.0
}

fn per_station(track: &Track, pts: &[Point], value: impl Fn(&Point) -> Option<f64>) -> Option<Vec<f64>> {
    let st = track.stations();
    let n = st.len();
    let len = track.length();
    let (mut sum, mut count) = (vec![0.0; n], vec![0u32; n]);
    for p in pts.iter().filter(|p| p.near) {
        if let Some(v) = value(p).filter(|v| v.is_finite()) {
            let i = st.partition_point(|q| q.s <= p.s).saturating_sub(1).min(n - 1);
            sum[i] += v;
            count[i] += 1;
        }
    }
    let have: Vec<usize> = (0..n).filter(|&i| count[i] > 0).collect();
    if have.is_empty() {
        return None;
    }
    let mut out: Vec<f64> = (0..n).map(|i| if count[i] > 0 { sum[i] / f64::from(count[i]) } else { f64::NAN }).collect();
    for (k, &a) in have.iter().enumerate() {
        let b = have[(k + 1) % have.len()];
        let span = (st[b].s - st[a].s).rem_euclid(len);
        let mut i = (a + 1) % n;
        while i != b {
            let f = if span > 0.0 { (st[i].s - st[a].s).rem_euclid(len) / span } else { 0.0 };
            out[i] = out[a] + f * (out[b] - out[a]);
            i = (i + 1) % n;
        }
    }
    Some(out)
}

pub fn check(ws: &Workspace, t: &TrackInfo, b: &Built, name: &str, text: &str) -> Result<Value, String> {
    let course = Course::of(b)?;
    let (format, fixes) = parse(name, text)?;
    let pts = locate(&course, &fixes);
    let len = b.track.length();
    let laps = laps(&pts, len, b.track.sector_starts());
    let best = laps.iter().min_by(|a, b| a.time.total_cmp(&b.time));
    let span = match (laps.first(), laps.last()) {
        (Some(a), Some(z)) => a.first..z.last,
        _ => 0..pts.len(),
    };
    let judged = &pts[span.clone()];
    let near: Vec<&Point> = judged.iter().filter(|p| p.near).collect();
    let share = |limit: f64| if near.is_empty() { 0.0 } else { near.iter().filter(|p| p.beyond > limit).count() as f64 / near.len() as f64 };
    let grid = |p: &Point| [r2(p.x + course.origin[0]), r2(p.y + course.origin[1])];
    let side = |p: &Point| if p.offset >= 0.0 { "left" } else { "right" };
    let worst = near.iter().max_by(|a, b| a.beyond.total_cmp(&b.beyond));
    let stretches: Vec<Value> = off_stretches(judged)
        .iter()
        .map(|s| {
            let p = &judged[s.at];
            json!({ "from": r2(s.from), "to": r2(s.to), "worst": r2(s.worst), "s": r2(p.s), "side": side(p), "at": grid(p) })
        })
        .collect();
    let height = heights(judged).map(|h| {
        let p = &judged[h.at];
        json!({ "fixes": h.n, "datum": r3(h.datum), "rms": r3(h.rms), "worst": r3(h.worst), "s": r2(p.s), "at": grid(p) })
    });
    let profile_pts = best.map_or(judged, |l| &pts[l.first..l.last]);
    let datum = heights(profile_pts).map_or(0.0, |h| h.datum);
    let frame_z = per_station(&b.track, profile_pts, |p| p.ele.map(|e| e - datum - course.origin[2]));
    let speed = per_station(&b.track, profile_pts, |p| Some(p.speed * 3.6));
    let step = pts.len().div_ceil(MAP_POINTS).max(1);
    let shown: Vec<&Point> = pts.iter().step_by(step).collect();
    let lap_json: Vec<Value> = laps
        .iter()
        .map(|l| json!({ "lap": l.lap, "start": r3(l.start), "time": r3(l.time), "sectors": l.sectors.map(|s| s.map(r3)), "top_kmh": r2(l.top_speed * 3.6), "best": best.is_some_and(|b| b.lap == l.lap) }))
        .collect();
    let robot = robot_lap(ws, &t.id, b.build);
    let duration = fixes.last().map_or(0.0, |f| f.t);
    Ok(json!({
        "name": name,
        "format": format.name(),
        "track": t.id,
        "build": b.build.name(),
        "length": r2(len),
        "fixes": fixes.len(),
        "duration": r3(duration),
        "rate_hz": r2((fixes.len() - 1) as f64 / duration.max(1e-9)),
        "near": pts.iter().filter(|p| p.near).count(),
        "laps": lap_json,
        "best": best.map(|l| l.lap),
        "robot": robot,
        "off": {
            "judged": near.len(),
            "past_edge": r3(share(0.0)),
            "past_1m": r3(share(1.0)),
            "worst": worst.map(|p| json!({ "beyond": r2(p.beyond), "s": r2(p.s), "side": side(p), "at": grid(p) })),
            "stretches": stretches,
        },
        "height": height,
        "points": {
            "x": shown.iter().map(|p| r2(p.x)).collect::<Vec<_>>(),
            "y": shown.iter().map(|p| r2(p.y)).collect::<Vec<_>>(),
            "s": shown.iter().map(|p| r2(p.s)).collect::<Vec<_>>(),
            "kmh": shown.iter().map(|p| r2(p.speed * 3.6)).collect::<Vec<_>>(),
            "beyond": shown.iter().map(|p| r2(p.beyond)).collect::<Vec<_>>(),
            "near": shown.iter().map(|p| p.near).collect::<Vec<_>>(),
        },
        "stations": {
            "lap": best.map(|l| l.lap),
            "z": frame_z.map(|v| v.into_iter().map(r3).collect::<Vec<_>>()),
            "kmh": speed.map(|v| v.into_iter().map(r2).collect::<Vec<_>>()),
        },
    }))
}

pub fn gpx_from_trajectory(c: &Course, traj: &Trajectory, rate: f64, name: &str) -> Result<String, String> {
    let ch = |n: &str| traj.channel_index(n).ok_or(format!("the trajectory has no {n} channel"));
    let [x, y, z, vx, vy, vz] = [ch("x")?, ch("y")?, ch("z")?, ch("vx")?, ch("vy")?, ch("vz")?];
    if !(0.1..=100.0).contains(&rate) {
        return Err("--rate: 0.1 .. 100 Hz".into());
    }
    let every = ((1.0 / rate) / traj.dt).round().max(1.0) as usize;
    let mut out = format!(
        "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n<gpx version=\"1.1\" creator=\"apex-sim track-editor trace-check\" xmlns=\"http://www.topografix.com/GPX/1/1\">\n<trk><name>{name}</name><trkseg>\n"
    );
    let last = traj.rows().saturating_sub(1);
    for row in (0..traj.rows()).step_by(every).chain((!last.is_multiple_of(every)).then_some(last)) {
        let r = traj.row(row);
        let (lat, lon) = c.grid.to_wgs84(r[x] + c.origin[0], r[y] + c.origin[1]);
        let speed = (r[vx] * r[vx] + r[vy] * r[vy] + r[vz] * r[vz]).sqrt();
        out.push_str(&format!(
            "<trkpt lat=\"{lat:.9}\" lon=\"{lon:.9}\"><ele>{:.3}</ele><time>{}</time><speed>{speed:.3}</speed></trkpt>\n",
            r[z] + c.origin[2],
            iso_millis(GPX_EPOCH_DAYS as f64 * 86_400.0 + traj.time(row))
        ));
    }
    out.push_str("</trkseg></trk>\n</gpx>\n");
    Ok(out)
}

pub fn kept_dir(ws: &Workspace, id: &str) -> PathBuf {
    ws.data.join("tracks").join("reference").join(id)
}

pub fn out_dir(ws: &Workspace, id: &str) -> PathBuf {
    ws.editor_dir(id).join("reference")
}

pub fn valid_name(name: &str) -> Result<(), String> {
    let lower = name.to_ascii_lowercase();
    let ok = !name.is_empty() && name.len() <= 120 && name.chars().all(|c| c.is_ascii_alphanumeric() || "._-".contains(c)) && !name.starts_with('.') && (lower.ends_with(".gpx") || lower.ends_with(".csv"));
    if ok { Ok(()) } else { Err(format!("{name:?}: a recorded lap's name is letters, digits, '.', '_' or '-', ending .gpx or .csv")) }
}

pub fn list(ws: &Workspace, id: &str) -> Vec<Value> {
    let mut out = Vec::new();
    for (place, dir) in [("kept", kept_dir(ws, id)), ("out", out_dir(ws, id))] {
        let Ok(rd) = std::fs::read_dir(&dir) else { continue };
        let mut names: Vec<(String, u64)> = rd
            .filter_map(Result::ok)
            .filter_map(|e| Some((e.file_name().into_string().ok()?, e.metadata().ok()?.len())))
            .filter(|(n, _)| valid_name(n).is_ok())
            .collect();
        names.sort();
        out.extend(names.into_iter().map(|(name, size)| json!({ "name": name, "where": place, "path": ws.rel(&dir.join(&name)), "size": size })));
    }
    out
}

pub fn find(ws: &Workspace, id: &str, name: &str) -> Option<PathBuf> {
    valid_name(name).ok()?;
    [out_dir(ws, id), kept_dir(ws, id)].into_iter().map(|d| d.join(name)).find(|p| p.is_file())
}

pub fn save(ws: &Workspace, id: &str, name: &str, text: &str) -> Result<PathBuf, String> {
    valid_name(name)?;
    parse(name, text)?;
    let path = out_dir(ws, id).join(name);
    write_atomic(&path, text.as_bytes())?;
    Ok(path)
}

fn clock(secs: f64) -> String {
    let m = (secs / 60.0).floor();
    format!("{m:.0}:{:06.3}", secs - 60.0 * m)
}

fn opt(v: &Value) -> String {
    v.as_f64().map_or("--".into(), |v| format!("{v:.3}"))
}

pub fn print(v: &Value) {
    outln!(
        "{} {} build: {} ({}), {} fixes over {:.1} s ({:.1} Hz), {} within {NEAR:.0} m of the centreline",
        v["track"].as_str().unwrap_or("?"),
        v["build"].as_str().unwrap_or("?"),
        v["name"].as_str().unwrap_or("?"),
        v["format"].as_str().unwrap_or("?"),
        v["fixes"],
        v["duration"].as_f64().unwrap_or(0.0),
        v["rate_hz"].as_f64().unwrap_or(0.0),
        v["near"]
    );
    let laps = v["laps"].as_array().cloned().unwrap_or_default();
    if laps.is_empty() {
        outln!("  no complete lap (start line to start line); the off and height numbers use every fix near the track");
    }
    for l in &laps {
        let sectors: Vec<String> = l["sectors"].as_array().into_iter().flatten().map(opt).collect();
        outln!(
            "  lap {}: {}  sectors {}  top {:.0} km/h{}",
            l["lap"],
            clock(l["time"].as_f64().unwrap_or(0.0)),
            sectors.join(" / "),
            l["top_kmh"].as_f64().unwrap_or(0.0),
            if l["best"] == json!(true) { "  (best)" } else { "" }
        );
    }
    let best = laps.iter().find(|l| l["best"] == json!(true));
    match (&v["robot"], best) {
        (Value::Null, _) => outln!("  robot: no lap on this build yet (track-editor lap {} --build {})", v["track"].as_str().unwrap_or("TRACK"), v["build"].as_str().unwrap_or("current")),
        (r, best) => {
            let rs: Vec<f64> = r["sectors"].as_array().into_iter().flatten().filter_map(Value::as_f64).collect();
            outln!(
                "  robot: lap {} {} {}  sectors {}  ({})",
                r["lap"],
                clock(r["time"].as_f64().unwrap_or(0.0)),
                if r["valid"] == json!(true) { "valid" } else { "invalid" },
                rs.iter().map(|s| format!("{s:.3}")).collect::<Vec<_>>().join(" / "),
                r["file"].as_str().unwrap_or("")
            );
            if let Some(l) = best {
                let ls: Vec<Option<f64>> = l["sectors"].as_array().into_iter().flatten().map(Value::as_f64).collect();
                let d: Vec<String> = ls.iter().zip(&rs).map(|(a, b)| a.map_or("--".into(), |a| format!("{:+.3}", a - b))).collect();
                outln!("  recorded best - robot: {:+.3} s; sectors {}", l["time"].as_f64().unwrap_or(0.0) - r["time"].as_f64().unwrap_or(0.0), d.join(" / "));
            }
        }
    }
    let off = &v["off"];
    outln!(
        "  off the asphalt: {:.1} % of {} fixes past an edge, {:.1} % more than 1 m past",
        100.0 * off["past_edge"].as_f64().unwrap_or(0.0),
        off["judged"],
        100.0 * off["past_1m"].as_f64().unwrap_or(0.0)
    );
    if let Some(w) = off["worst"].as_object() {
        let at = &w["at"];
        let b = w["beyond"].as_f64().unwrap_or(0.0);
        outln!(
            "    furthest: {:.2} m {} the {} edge at s {:.1} (grid E {} N {})",
            b.abs(),
            if b > 0.0 { "past" } else { "inside" },
            w["side"].as_str().unwrap_or("?"),
            w["s"].as_f64().unwrap_or(0.0),
            at[0],
            at[1]
        );
    }
    for s in off["stretches"].as_array().into_iter().flatten() {
        outln!(
            "    s {:.0} .. {:.0}: up to {:.2} m past the {} edge at s {:.1} (E {} N {})",
            s["from"].as_f64().unwrap_or(0.0),
            s["to"].as_f64().unwrap_or(0.0),
            s["worst"].as_f64().unwrap_or(0.0),
            s["side"].as_str().unwrap_or("?"),
            s["s"].as_f64().unwrap_or(0.0),
            s["at"][0],
            s["at"][1]
        );
    }
    match v["height"].as_object() {
        None => outln!("  height: the file has none"),
        Some(h) => outln!(
            "  height: recorded minus built surface {:+.2} m on average (the recording's datum and antenna); after it rms {:.2} m, worst {:+.2} m at s {:.1} ({} fixes)",
            h["datum"].as_f64().unwrap_or(0.0),
            h["rms"].as_f64().unwrap_or(0.0),
            h["worst"].as_f64().unwrap_or(0.0),
            h["s"].as_f64().unwrap_or(0.0),
            h["fixes"]
        ),
    }
}

pub fn cli(server: &Server, e: &Entry, a: &Args) -> Result<(), String> {
    a.only(&["--build", "--json", "--save", "--write-gpx", "--rate"])?;
    let build = Build::parse(a.get("--build"))?;
    let b = Built::load(&server.ws, &e.info, build)?;
    let file = a.positional.get(1).ok_or("trace-check needs a file: trace-check TRACK FILE (GPX or CSV), or TRACK TRAJECTORY --write-gpx OUT.gpx")?;
    if let Some(out) = a.get("--write-gpx") {
        let traj = Trajectory::read(Path::new(file))?;
        let name = Path::new(out).file_stem().map_or("robot".into(), |s| s.to_string_lossy().into_owned());
        let text = gpx_from_trajectory(&Course::of(&b)?, &traj, a.num("--rate")?.unwrap_or(10.0), &name)?;
        write_atomic(Path::new(out), text.as_bytes())?;
        outln!("wrote {out}: {} fixes from {file}", text.matches("<trkpt").count());
        return Ok(());
    }
    let path = match find(&server.ws, &e.info.id, file) {
        Some(p) if !Path::new(file).is_file() => p,
        _ => PathBuf::from(file),
    };
    let text = std::fs::read_to_string(&path).map_err(|err| format!("{}: {err}", path.display()))?;
    let name = path.file_name().map_or(file.clone(), |n| n.to_string_lossy().into_owned());
    if a.has("--save") {
        let saved = save(&server.ws, &e.info.id, &name, &text)?;
        outln!("saved {} (the editor's Laps tab lists it)", server.ws.rel(&saved));
    }
    let v = check(&server.ws, &e.info, &b, &name, &text)?;
    if a.has("--json") {
        outln!("{v}");
    } else {
        print(&v);
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn iso_times() {
        assert_eq!(iso_seconds("1970-01-01T00:00:00Z"), Some(0.0));
        assert_eq!(iso_seconds("2000-03-01T00:00:01.5Z"), Some(951_868_801.5));
        assert_eq!(iso_seconds("2000-03-01T01:00:01.5+01:00"), Some(951_868_801.5));
        assert_eq!(iso_seconds("2000-02-29 23:00:00-0100"), Some(951_868_800.0));
        assert_eq!(iso_seconds("noon"), None);
        let t = GPX_EPOCH_DAYS as f64 * 86_400.0 + 12.345;
        assert_eq!(iso_millis(t), "2026-01-01T00:00:12.345Z");
        assert_eq!(iso_seconds(&iso_millis(t)), Some(t));
    }

    #[test]
    fn gpx_points() {
        let text = r#"<?xml version="1.0"?><gpx><trk><trkseg>
            <trkpt lat="52.38" lon='4.54'><ele>3.5</ele><time>2026-01-01T00:00:01Z</time><extensions><gpxtpx:speed>20</gpxtpx:speed></extensions></trkpt>
            <trkpt lon="4.541" lat="52.381"><time>2026-01-01T00:00:00Z</time></trkpt>
            <trkpt lat="52.0" lon="4.0"/>
            </trkseg></trk></gpx>"#;
        let (f, fixes) = parse("a.gpx", text).unwrap();
        assert_eq!(f, Format::Gpx);
        assert_eq!(fixes.len(), 2);
        assert_eq!((fixes[0].t, fixes[0].lat, fixes[0].lon, fixes[0].ele, fixes[0].speed), (0.0, 52.381, 4.541, None, None));
        assert_eq!((fixes[1].t, fixes[1].ele, fixes[1].speed), (1.0, Some(3.5), Some(20.0)));
        assert!(parse("b.gpx", "<gpx></gpx>").is_err());
    }

    #[test]
    fn csv_columns() {
        let text = "Time;Latitude;Longitude;Altitude;Speed_kmh\n0.0;52.1;4.5;2;36\n0.1;52.2;4.6;;72\n";
        let (f, fixes) = parse("lap.csv", text).unwrap();
        assert_eq!(f, Format::Csv);
        assert_eq!(fixes[0].speed, Some(10.0));
        assert_eq!(fixes[1].ele, None);
        assert!((fixes[1].t - 0.1).abs() < 1e-12);
        assert!(parse("x.csv", "t,lat\n0,1\n").unwrap_err().contains("longitude"));
        assert!(parse("x.csv", "t,lat,lon\n0,1\nx,2,3\n").unwrap_err().contains("line 2"));
    }

    fn pt(t: f64, u: f64, len: f64) -> Point {
        Point { t, x: 0.0, y: 0.0, s: u.rem_euclid(len), u, offset: 0.0, beyond: -1.0, near: true, ele: None, ground: 0.0, speed: 10.0 }
    }

    #[test]
    fn laps_and_sectors_from_crossings() {
        let len = 1000.0;
        let pts: Vec<Point> = (0..=260).map(|k| pt(f64::from(k), 900.0 + 10.0 * f64::from(k), len)).collect();
        let l = laps(&pts, len, [0.0, 300.0, 700.0]);
        assert_eq!(l.len(), 2, "{l:?}");
        assert!((l[0].time - 100.0).abs() < 1e-9 && (l[0].start - 10.0).abs() < 1e-9);
        let s = l[1].sectors.map(Option::unwrap);
        assert!((s[0] - 30.0).abs() < 1e-9 && (s[1] - 40.0).abs() < 1e-9 && (s[2] - 30.0).abs() < 1e-9, "{s:?}");
        let mut gap = pts.clone();
        for p in &mut gap[150..160] {
            p.near = false;
        }
        assert_eq!(laps(&gap, len, [0.0, 300.0, 700.0]).len(), 2);
        let mut lost = pts;
        for p in &mut lost[105..112] {
            p.near = false;
        }
        assert_eq!(laps(&lost, len, [0.0, 300.0, 700.0]).len(), 0);
    }

    #[test]
    fn stretches_and_heights() {
        let mut pts: Vec<Point> = (0..20).map(|k| pt(f64::from(k), 10.0 * f64::from(k), 1000.0)).collect();
        for (k, p) in pts.iter_mut().enumerate() {
            p.beyond = match k {
                3..=5 => 0.8 + k as f64 * 0.1,
                12 => 2.0,
                _ => -0.5,
            };
            p.ele = Some(40.0 + if k == 7 { 1.0 } else { 0.0 });
        }
        let s = off_stretches(&pts);
        assert_eq!(s.len(), 2);
        assert_eq!((s[0].from, s[0].to, s[0].at), (30.0, 50.0, 5));
        assert_eq!((s[1].from, s[1].worst), (120.0, 2.0));
        let h = heights(&pts).unwrap();
        assert!((h.datum - 40.05).abs() < 1e-9 && h.at == 7 && (h.worst - 0.95).abs() < 1e-9, "{h:?}");
    }

    #[test]
    fn names() {
        assert!(valid_name("lap_1.gpx").is_ok() && valid_name("A-b.CSV").is_ok());
        for bad in ["../x.gpx", "x.txt", ".gpx", "a b.gpx", ""] {
            assert!(valid_name(bad).is_err(), "{bad}");
        }
    }

    #[test]
    fn a_lap_round_zandvoort_from_its_own_centreline() {
        let root = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../..");
        let ws = Workspace::at(&root);
        let Some(t) = ws.tracks().into_iter().find(|t| t.id == "zandvoort") else { return };
        let b = Built::load(&ws, &t, Build::Current).unwrap();
        let c = Course::of(&b).unwrap();
        let (st, len) = (b.track.stations(), b.track.length());
        let v = 40.0;
        let mut text = String::from("time,lat,lon,ele\n");
        let mut k = 0;
        loop {
            let t_s = f64::from(k) * 0.1;
            let u = 300.0 + v * t_s;
            if u > 300.0 + 3.2 * len {
                break;
            }
            let p = geometry::place_at(st, len, u, 0.0);
            let (lat, lon) = c.grid.to_wgs84(p.x + c.origin[0], p.y + c.origin[1]);
            let ground = apex_track::scenery::ground_height(c.track, p.x, p.y) + c.origin[2];
            text.push_str(&format!("{t_s:.1},{lat:.9},{lon:.9},{:.3}\n", ground + 0.4));
            k += 1;
        }
        let r = check(&ws, &t, &b, "synthetic.csv", &text).unwrap();
        assert_eq!(r["laps"].as_array().unwrap().len(), 2, "{}", r["laps"]);
        let lap = r["laps"][0]["time"].as_f64().unwrap();
        assert!((lap - len / v).abs() < 0.05, "{lap} against {}", len / v);
        let sectors: f64 = r["laps"][1]["sectors"].as_array().unwrap().iter().map(|s| s.as_f64().unwrap()).sum();
        assert!((sectors - len / v).abs() < 0.05);
        assert_eq!(r["off"]["past_edge"], 0.0);
        assert!(r["off"]["stretches"].as_array().unwrap().is_empty());
        assert!((r["height"]["datum"].as_f64().unwrap() - 0.4).abs() < 0.01, "{}", r["height"]);
        assert!(r["height"]["rms"].as_f64().unwrap() < 0.01);
        assert_eq!(r["stations"]["z"].as_array().unwrap().len(), st.len());
        assert!((r["laps"][0]["top_kmh"].as_f64().unwrap() - 144.0).abs() < 2.0);
    }
}
