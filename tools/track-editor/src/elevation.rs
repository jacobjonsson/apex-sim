//! Height and bank along the lap for agents (APE-424): `profile` (a build's
//! height, bank and grade every few metres against another build's at the
//! same grid points), the elevation edits in `edits`, and each one's
//! before -> after in `preview`.
//!
//! Heights are in the terrain source's own vertical datum (the track
//! frame's z plus its origin's height), as an elevation edit's `set`
//! takes them, so two builds compare though their frames' z = 0 differ.

use crate::api::{Entry, Server};
use crate::cli::Args;
use crate::geometry::{self, Built};
use crate::workspace::Build;
use apex_track_import::edits::{ElevationEdit, ElevationMode, ElevationWhat, Edits};

/// A build's profile at one place.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Sample {
    /// Lap distance on the build [m].
    pub s: f64,
    /// Grid easting, northing [m].
    pub grid: [f64; 2],
    /// Height in the terrain's datum [m], bank [deg], grade over 4 m [%].
    pub z: f64,
    pub bank: f64,
    pub grade: f64,
}

/// Height (frame) and bank [rad] at `s`, straight between stations.
fn surface(b: &Built, s: f64) -> (f64, f64) {
    let st = b.track.stations();
    let len = b.track.length();
    let n = st.len();
    let s = s.rem_euclid(len);
    let i = st.partition_point(|q| q.s <= s).saturating_sub(1).min(n - 1);
    let (a, c) = (&st[i], &st[(i + 1) % n]);
    let gap = (c.s - a.s).rem_euclid(len);
    let f = if gap > 1e-9 { ((s - a.s).rem_euclid(len) / gap).clamp(0.0, 1.0) } else { 0.0 };
    (a.centre.z + f * (c.centre.z - a.centre.z), a.bank + f * (c.bank - a.bank))
}

/// The frame origin's height in the terrain's datum [m] (0 without a frame).
fn datum(b: &Built) -> f64 {
    b.frame.map_or(0.0, |f| f.origin[2])
}

/// The profile at lap distance `s` of a build.
pub fn at_s(b: &Built, s: f64) -> Sample {
    let p = geometry::place_at(b.track.stations(), b.track.length(), s, 0.0);
    let (z, bank) = surface(b, p.s);
    let grade = 100.0 * (surface(b, p.s + 2.0).0 - surface(b, p.s - 2.0).0) / 4.0;
    let o = b.origin();
    Sample { s: p.s, grid: [o[0] + p.x, o[1] + p.y], z: z + datum(b), bank: bank.to_degrees(), grade }
}

/// The profile where a grid point is on a build's lap (its nearest station's
/// cross-section).
pub fn at_grid(b: &Built, g: [f64; 2]) -> Sample {
    let o = b.origin();
    let p = geometry::locate(b.track.stations(), b.track.length(), g[0] - o[0], g[1] - o[1]);
    at_s(b, p.s)
}

/// Mean, RMS and the largest (by size, with its index) of some differences.
pub fn stats(d: &[f64]) -> (f64, f64, f64, usize) {
    if d.is_empty() {
        return (0.0, 0.0, 0.0, 0);
    }
    let n = d.len() as f64;
    let mean = d.iter().sum::<f64>() / n;
    let rms = (d.iter().map(|v| v * v).sum::<f64>() / n).sqrt();
    let (k, max) = d.iter().enumerate().fold((0, 0.0f64), |(bk, bv), (k, &v)| if v.abs() > bv.abs() { (k, v) } else { (bk, bv) });
    (mean, rms, max, k)
}

/// `profile TRACK [--from S --to S] [--every M] [--build current|preview]
/// [--against preview|current|TRACK]`.
pub fn profile_cmd(server: &Server, e: &Entry, a: &Args) -> Result<(), String> {
    a.only(&["--from", "--to", "--every", "--build", "--against"])?;
    let build = Build::parse(a.get("--build"))?;
    let main = Built::load(&server.ws, &e.info, build)?;
    let len = main.track.length();
    let every = a.num("--every")?.unwrap_or(10.0);
    if !(0.5..=1000.0).contains(&every) {
        return Err("--every: 0.5 .. 1000 m".into());
    }
    let (from, to) = match (a.num("--from")?, a.num("--to")?) {
        (Some(f), Some(t)) => (f.rem_euclid(len), t.rem_euclid(len)),
        (None, None) => (0.0, len),
        _ => return Err("profile: --from and --to together".into()),
    };
    let span = if (to - from).abs() < 1e-9 || (from == 0.0 && to == len) { len } else { (to - from).rem_euclid(len) };
    // What to compare with: the other build of this track by default (the
    // preview when there is one), or another track on the same grid.
    let mut other_name = String::new();
    let other = match a.get("--against") {
        Some("none") => None,
        Some(w @ ("current" | "preview")) => {
            other_name = format!("{} {w}", e.info.id);
            Some(Built::load(&server.ws, &e.info, Build::parse(Some(w))?)?)
        }
        Some(id) => {
            let oe = server.entry(id).map_err(|_| format!("--against {id:?}: no such track"))?;
            if oe.info.epsg != e.info.epsg {
                return Err(format!("--against {id}: on another grid (EPSG {:?} against {:?})", oe.info.epsg, e.info.epsg));
            }
            other_name = format!("{id} current");
            Some(Built::load(&server.ws, &oe.info, Build::Current)?)
        }
        None => {
            let w = if build == Build::Current { Build::Preview } else { Build::Current };
            other_name = format!("{} {}", e.info.id, w.name());
            Built::load(&server.ws, &e.info, w).ok()
        }
    };
    if main.frame.is_none() || other.as_ref().is_some_and(|o| o.frame.is_none()) {
        outln!("(a build without a frame on the grid: heights are the frame's, not the datum's)");
    }
    outln!(
        "{} {} build, s {from:.0} .. {to:.0} every {every} m; heights in the terrain's datum [m], bank [deg, left up +], grade over 4 m [%]{}",
        e.info.id,
        main.build.name(),
        other.as_ref().map_or(String::new(), |_| format!("; against {other_name} at the same grid points (d = this - that)"))
    );
    if other.is_some() {
        outln!("{:>8} {:>11} {:>11} {:>9} {:>9} {:>7} {:>7} {:>7} {:>6} {:>6} {:>6}", "s", "E", "N", "z", "z that", "dz", "bank", "that", "dbank", "grade", "that");
    } else {
        outln!("{:>8} {:>11} {:>11} {:>9} {:>7} {:>6}", "s", "E", "N", "z", "bank", "grade");
    }
    let (mut dz, mut db) = (Vec::new(), Vec::new());
    let mut where_ = Vec::new();
    let steps = (span / every).floor() as usize;
    for k in 0..=steps {
        let s = (from + k as f64 * every).rem_euclid(len);
        let p = at_s(&main, s);
        match &other {
            Some(o) => {
                let q = at_grid(o, p.grid);
                outln!(
                    "{:>8.1} {:>11.2} {:>11.2} {:>9.3} {:>9.3} {:>+7.3} {:>7.2} {:>7.2} {:>+6.2} {:>6.2} {:>6.2}",
                    p.s,
                    p.grid[0],
                    p.grid[1],
                    p.z,
                    q.z,
                    p.z - q.z,
                    p.bank,
                    q.bank,
                    p.bank - q.bank,
                    p.grade,
                    q.grade
                );
                dz.push(p.z - q.z);
                db.push(p.bank - q.bank);
                where_.push(p.s);
            }
            None => outln!("{:>8.1} {:>11.2} {:>11.2} {:>9.3} {:>7.2} {:>6.2}", p.s, p.grid[0], p.grid[1], p.z, p.bank, p.grade),
        }
    }
    if other.is_some() {
        let (zm, zr, zx, zk) = stats(&dz);
        let (bm, br, bx, bk) = stats(&db);
        let centred: Vec<f64> = dz.iter().map(|v| v - zm).collect();
        let (_, cr, cx, ck) = stats(&centred);
        outln!("{} samples: dz mean {zm:+.3} m, RMS {zr:.3} m, largest {zx:+.3} m at s {:.0}", dz.len(), where_.get(zk).copied().unwrap_or(0.0));
        outln!("  with the mean taken out (another datum): RMS {cr:.3} m, largest {cx:+.3} m at s {:.0}", where_.get(ck).copied().unwrap_or(0.0));
        outln!("  dbank mean {bm:+.2} deg, RMS {br:.2} deg, largest {bx:+.2} deg at s {:.0}", where_.get(bk).copied().unwrap_or(0.0));
    }
    Ok(())
}

/// One elevation edit's line for `edits`: kind, where on the build's lap,
/// its values.
pub fn edit_line(x: &ElevationEdit, main: Option<&Built>) -> String {
    let what = if x.what == ElevationWhat::Height { "height" } else { "bank" };
    let mode = if x.mode == ElevationMode::Set { "set" } else { "shift" };
    let unit = if x.what == ElevationWhat::Height { "m" } else { "deg" };
    let s_of = |p: &[f64; 3]| main.map(|b| at_grid(b, [p[0], p[1]]).s);
    let values: Vec<String> = x
        .points
        .iter()
        .map(|p| match s_of(p) {
            Some(s) => format!("s {s:.0}: {}{:.2}", if x.mode == ElevationMode::Shift && p[2] >= 0.0 { "+" } else { "" }, p[2]),
            None => format!("{:.2}", p[2]),
        })
        .collect();
    format!(
        "{:<6} {:<22} {:<5} {} points, blend {:.0} m{}: {} {unit}{}{}{}",
        x.id,
        format!("elevation {what} {mode}"),
        "-",
        x.points.len(),
        x.blend,
        x.verge.map_or(String::new(), |v| format!(", verge {v:.0} m")),
        values.join(", "),
        x.source.as_ref().map_or(String::new(), |s| format!("  [source: {s}]")),
        if x.enabled { "" } else { "  (disabled)" },
        x.note.as_ref().map_or(String::new(), |n| format!("  # {n}"))
    )
}

/// Each enabled elevation edit before -> after: height and bank at its
/// points on the current and the preview build, and the largest change of
/// each over its stretch and blend (on the current build's lap, every
/// metre, at the same grid points on the preview).
pub fn preview_lines(edits: &Edits, current: &Built, preview: &Built) -> Vec<String> {
    let mut out = Vec::new();
    let len = current.track.length();
    for x in edits.elevations.iter().filter(|x| x.enabled) {
        let (what, unit) = if x.what == ElevationWhat::Height { ("height", "m") } else { ("bank", "deg") };
        out.push(format!("  {} {what} {} (blend {:.0} m):", x.id, if x.mode == ElevationMode::Set { "set" } else { "shift" }, x.blend));
        for p in &x.points {
            let (b, a) = (at_grid(current, [p[0], p[1]]), at_grid(preview, [p[0], p[1]]));
            let want = match (x.mode, x.what) {
                (ElevationMode::Set, _) => format!("set {:.2} {unit}", p[2]),
                (ElevationMode::Shift, ElevationWhat::Height) => format!("shift {:+.2} m: wants {:.3}", p[2], b.z + p[2]),
                (ElevationMode::Shift, ElevationWhat::Bank) => format!("shift {:+.2} deg: wants {:.2}", p[2], b.bank + p[2]),
            };
            out.push(format!("    s {:>7.1}: z {:.3} -> {:.3} m ({:+.3}), bank {:+.2} -> {:+.2} deg; {want}", b.s, b.z, a.z, a.z - b.z, b.bank, a.bank));
        }
        // Over the stretch and its blend, the current build's s.
        let ss: Vec<f64> = x.points.iter().map(|p| at_grid(current, [p[0], p[1]]).s).collect();
        let (first, last) = (ss[0], ss[ss.len() - 1]);
        let span = (last - first).rem_euclid(len) + 2.0 * x.blend + 20.0;
        let (mut dz, mut db, mut at) = (Vec::new(), Vec::new(), Vec::new());
        for k in 0..=span.floor() as usize {
            let s = (first - x.blend - 10.0 + k as f64).rem_euclid(len);
            let b = at_s(current, s);
            let a = at_grid(preview, b.grid);
            dz.push(a.z - b.z);
            db.push(a.bank - b.bank);
            at.push(s);
        }
        let (_, _, zx, zk) = stats(&dz);
        let (_, _, bx, bk) = stats(&db);
        let ends = format!("{:.3} m and {:+.2} deg at the stretch's ends (blend + 10 m)", dz[0].abs().max(dz[dz.len() - 1].abs()), db[0].abs().max(db[db.len() - 1].abs()));
        out.push(format!("    largest change s {:.0} .. {:.0}: z {zx:+.3} m (s {:.0}), bank {bx:+.2} deg (s {:.0}); {ends}", at[0], at[at.len() - 1], at[zk], at[bk]));
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn stats_of_differences() {
        let (mean, rms, max, k) = stats(&[1.0, -3.0, 2.0]);
        assert!((mean - 0.0).abs() < 1e-12 && (rms - (14.0f64 / 3.0).sqrt()).abs() < 1e-12 && max == -3.0 && k == 1);
        assert_eq!(stats(&[]), (0.0, 0.0, 0.0, 0));
    }
}
