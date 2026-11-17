//! Track surface detail for the renderer, from the track and the car:
//!
//! - **The rubbered-in line** ([`rubber_map`]): a track map of where a
//!   season of cars has laid rubber, along the robot's racing line. Most
//!   under the wheel tracks, spread a little by lines that differ from car
//!   to car, and more where the tires work hard (braking zones and
//!   corners) than on the straights.
//! - **The ground map** ([`ground_map`]): the terrain's normals at its own
//!   resolution (finer than the 4 m mesh the renderer draws it with), how
//!   exposed each point is (crest or hollow) and how much of the sky it
//!   sees, from the measured heightmap.
//! - **Skid marks** ([`SkidMarks`]): rubber left by tires sliding hard on
//!   asphalt, lines, kerbs and paved run-off, from the friction energy their contact
//!   patches leave per metre, as decals laid along each tire's path.

use crate::scene::WheelState;
use apex_core::math::Vec3;
use apex_render::{Decal, GroundMap, TrackMap};
use apex_track::scenery::GroundCover;
use apex_track::{RacingLine, SpeedProfile, Track};

/// Track map texel along the lap [m] (coarser on laps too long for a
/// texture at this).
const RUBBER_TEXEL_ALONG: f64 = 0.5;
/// Track map texel across the track [m].
const RUBBER_TEXEL_ACROSS: f64 = 0.05;
/// Largest texture side the renderer takes.
const MAX_MAP_SIZE: usize = 16_384;
/// Spread of rubber about each wheel track [m] (standard deviation).
const WHEEL_TRACK_SPREAD: f64 = 0.3;
/// Spread of the cars' lines about the robot's [m].
const LINE_SPREAD: f64 = 0.8;
/// Rubber builds up over this stretch [m] (half width of the smoothing
/// along the lap): where cars brake it is laid over tens of metres.
const RUBBER_SMOOTHING: f64 = 8.0;

/// The rubbered-in line along `line` (whose `speeds` the robot plans) for
/// a car with wheel tracks `half_track` either side of its centre that
/// corners and brakes at up to `grip` [m/s^2].
pub fn rubber_map(track: &Track, line: &RacingLine, speeds: &SpeedProfile, grip: f64, half_track: f64) -> TrackMap {
    let st = track.stations();
    let n = st.len();
    let length = track.length();
    let half_width = track.track_map_half_width();
    let columns = ((length / RUBBER_TEXEL_ALONG).ceil() as usize).clamp(8, MAX_MAP_SIZE);
    let rows = ((2.0 * half_width / RUBBER_TEXEL_ACROSS).ceil() as usize).clamp(8, MAX_MAP_SIZE);
    // How hard the tires work at each station: lateral and longitudinal
    // acceleration over the grip.
    let work: Vec<f64> = (0..n)
        .map(|i| {
            let v = speeds.speed[i];
            let lateral = v * v * line.curvature[i];
            (lateral.hypot(speeds.accel[i]) / grip.max(1e-3)).min(1.0)
        })
        .collect();
    // Per column: the line's offset and how much rubber it lays (stations
    // are evenly spaced, about a metre apart).
    let station_at = |s: f64| {
        let x = s / length * n as f64;
        let i = x.floor() as usize % n;
        (i, (i + 1) % n, x - x.floor())
    };
    let raw: Vec<(f64, f64)> = (0..columns)
        .map(|c| {
            let (i, j, t) = station_at((c as f64 + 0.5) * length / columns as f64);
            let offset = line.offsets[i] + (line.offsets[j] - line.offsets[i]) * t;
            let w = work[i] + (work[j] - work[i]) * t;
            (offset, 0.35 + 0.65 * smoothstep(0.3, 1.0, w))
        })
        .collect();
    let window = ((RUBBER_SMOOTHING / (length / columns as f64)).round() as isize).max(0);
    let amount: Vec<f64> = (0..columns as isize)
        .map(|c| {
            let k = (-window..=window).map(|d| raw[(c + d).rem_euclid(columns as isize) as usize].1);
            k.sum::<f64>() / (2 * window + 1) as f64
        })
        .collect();
    let mut rubber = vec![0u8; columns * rows];
    for (c, (&(offset, _), &a)) in raw.iter().zip(&amount).enumerate() {
        for r in 2..rows - 2 {
            let y = -half_width + (r as f64 + 0.5) * 2.0 * half_width / rows as f64;
            let gauss = |centre: f64, sigma: f64| (-0.5 * ((y - centre) / sigma).powi(2)).exp();
            let wheels = gauss(offset - half_track, WHEEL_TRACK_SPREAD) + gauss(offset + half_track, WHEEL_TRACK_SPREAD);
            let v = a * (0.5 * wheels + 0.55 * gauss(offset, LINE_SPREAD));
            rubber[r * columns + c] = (v.clamp(0.0, 1.0) * 255.0).round() as u8;
        }
    }
    TrackMap { length, half_width, columns, rows, rubber }
}

/// Sky visibility is scanned this far round each point [m].
const HORIZON_RANGE: f64 = 40.0;
/// Exposure compares a point with the ground this far round it [m].
const EXPOSURE_RADIUS: f64 = 12.0;
/// Height above its surroundings at which a point counts as fully
/// exposed (or below them, fully sheltered) [m].
const EXPOSURE_SCALE: f64 = 0.8;

/// The ground map of the track's terrain, one texel per grid node (None
/// for flat ground).
pub fn ground_map(track: &Track, cover: Option<&GroundCover>) -> Option<GroundMap> {
    let terrain = track.terrain();
    let (cols, rows, origin, cell) = terrain.grid();
    if cols < 4 || rows < 4 || cell <= 0.0 {
        return None;
    }
    let z = |x: isize, y: isize| terrain.node_height(x.clamp(0, cols as isize - 1) as usize, y.clamp(0, rows as isize - 1) as usize);
    let unorm = |v: f64| (v.clamp(0.0, 1.0) * 255.0).round() as u8;
    // Scan distances: geometric from one cell to the range.
    let mut steps = Vec::new();
    let mut d = cell;
    while d <= HORIZON_RANGE {
        steps.push(d);
        d *= 1.4;
    }
    let dirs: Vec<(f64, f64)> = (0..8).map(|k| (f64::from(k) * std::f64::consts::TAU / 8.0).sin_cos()).map(|(s, c)| (c, s)).collect();
    let ring: Vec<(f64, f64)> = (0..12).map(|k| (f64::from(k) * std::f64::consts::TAU / 12.0).sin_cos()).map(|(s, c)| (c, s)).collect();
    let texel = |ix: usize, iy: usize| {
        let (xi, yi) = (ix as isize, iy as isize);
        // At a node the bicubic surface's slope is the central difference.
        let gx = (z(xi + 1, yi) - z(xi - 1, yi)) / (2.0 * cell);
        let gy = (z(xi, yi + 1) - z(xi, yi - 1)) / (2.0 * cell);
        let n = Vec3::new(-gx, -gy, 1.0).try_normalize().unwrap_or(Vec3::Z);
        let h = z(xi, yi);
        let at = |dx: f64, dy: f64| z(xi + (dx / cell).round() as isize, yi + (dy / cell).round() as isize);
        // Exposure: height over the mean of a ring round it.
        let mean = ring.iter().map(|&(c, s)| at(c * EXPOSURE_RADIUS, s * EXPOSURE_RADIUS)).sum::<f64>() / ring.len() as f64;
        let exposure = 0.5 + 0.5 * ((h - mean) / EXPOSURE_SCALE).tanh();
        // Sky visibility: cos^2 of the horizon's elevation, averaged over
        // directions (cosine-weighted sky light).
        let sky = dirs
            .iter()
            .map(|&(c, s)| {
                let rise = steps.iter().map(|&d| (at(c * d, s * d) - h) / d).fold(0.0, f64::max);
                1.0 / (1.0 + rise * rise)
            })
            .sum::<f64>()
            / dirs.len() as f64;
        [unorm(0.5 + 0.5 * n.x), unorm(0.5 + 0.5 * n.y), unorm(exposure), unorm(sky)]
    };
    // Rows in parallel.
    let threads = std::thread::available_parallelism().map_or(4, |n| n.get()).min(16);
    let band = rows.div_ceil(threads);
    let texels: Vec<[u8; 4]> = std::thread::scope(|scope| {
        let jobs: Vec<_> = (0..rows)
            .step_by(band)
            .map(|y0| {
                let texel = &texel;
                scope.spawn(move || (y0..(y0 + band).min(rows)).flat_map(|iy| (0..cols).map(move |ix| texel(ix, iy))).collect::<Vec<_>>())
            })
            .collect();
        jobs.into_iter().flat_map(|j| j.join().expect("ground map thread panicked")).collect()
    });
    // What covers the ground at each node (APE-359), if measured.
    let cover = cover.map_or_else(Vec::new, |c| {
        (0..rows).flat_map(|iy| (0..cols).map(move |ix| (ix, iy))).map(|(ix, iy)| c.at(origin.0 + ix as f64 * cell, origin.1 + iy as f64 * cell).map(|v| (v.clamp(0.0, 1.0) * 255.0).round() as u8)).collect()
    });
    // Texel (ix, iy) is centred on node (ix, iy).
    Some(GroundMap { origin: [origin.0 - 0.5 * cell, origin.1 - 0.5 * cell], cell, columns: cols, rows, texels, cover })
}

/// The maps the renderer lays on a track: the ground map (None for flat
/// ground) and the rubbered-in line along the racing robot's line for
/// `def`'s car. Slow on long tracks (the racing line): build it off the
/// render thread.
pub fn track_maps(track: &Track, def: &apex_vehicle::CarDefinition, cover: Option<&GroundCover>) -> (Option<GroundMap>, TrackMap) {
    let ground = ground_map(track, cover);
    let p = &def.params;
    let plan = crate::autopilot::Plan::racing(track, def);
    let half_track = 0.25 * (p.geometry.track_front + p.geometry.track_rear);
    (ground, rubber_map(track, &plan.line, &plan.profile, plan.grip.lateral, half_track))
}

/// Friction energy per metre at which a sliding tire starts to mark the
/// surface [J/m = N]: the robot at its limit leaves ~100 (3 kW at 30 m/s),
/// a locked wheel its whole friction force (~1.8 kN).
const MARK_START: f64 = 400.0;
/// ... and at which its mark is fully dark [J/m].
const MARK_FULL: f64 = 1_500.0;
/// Darkest a mark gets.
const MARK_OPACITY: f64 = 0.95;
/// A mark is laid in pieces at least this long [m].
const MARK_SEGMENT: f64 = 0.25;
/// A tire that moves further than this between frames has been reset or
/// replayed elsewhere: its mark ends there [m].
const MARK_JUMP: f64 = 3.0;
/// Marks sit this far above the rendered surface [m].
const MARK_LIFT: f64 = 0.004;

/// Where a tire's mark has reached.
#[derive(Debug, Clone, Copy)]
struct MarkEnd {
    centre: Vec3,
    /// The edges across the end (left, right), once the mark has a
    /// direction.
    edges: Option<(Vec3, Vec3)>,
    opacity: f64,
    distance: f64,
}

/// Skid marks being laid, one per tire.
#[derive(Debug, Clone)]
pub struct SkidMarks {
    /// Half each tire's tread width [m]: FL, FR, RL, RR.
    half_width: [f64; 4],
    ends: [Option<MarkEnd>; 4],
}

impl SkidMarks {
    pub fn new(tread_width: [f64; 4]) -> Self {
        Self { half_width: tread_width.map(|w| 0.5 * if w > 0.0 { w } else { 0.16 }), ends: [None; 4] }
    }

    /// Lay the marks on from where the tires are now: each tire sliding
    /// hard enough on a hard surface extends its mark (in pieces of
    /// [`MARK_SEGMENT`] or more), fading in as it starts and out as it
    /// stops. New pieces go to `out`.
    pub fn update(&mut self, track: &Track, wheels: &[WheelState; 4], out: &mut Vec<Decal>) {
        for (i, w) in wheels.iter().enumerate() {
            let hard = track.render_surface(w.contact + Vec3::new(0.0, 0.0, 0.3)).filter(|&(_, m)| m.takes_marks());
            let opacity = match hard {
                Some(_) => MARK_OPACITY * smoothstep(MARK_START, MARK_FULL, w.skid),
                None => 0.0,
            };
            let p = Vec3::new(w.contact.x, w.contact.y, 0.0);
            let Some(end) = self.ends[i] else {
                if opacity > 0.0 {
                    self.ends[i] = Some(MarkEnd { centre: p, edges: None, opacity: 0.0, distance: 0.0 });
                }
                continue;
            };
            let step = Vec3::new(p.x - end.centre.x, p.y - end.centre.y, 0.0);
            let d = step.length();
            if d > MARK_JUMP {
                self.ends[i] = None;
                continue;
            }
            if d < MARK_SEGMENT {
                continue;
            }
            let dir = step * (1.0 / d);
            let across = Vec3::new(-dir.y, dir.x, 0.0) * self.half_width[i];
            let on_surface = |q: Vec3| {
                let z = track.render_surface(q + Vec3::new(0.0, 0.0, w.contact.z - q.z + 0.3)).map_or(w.contact.z, |(z, _)| z);
                Vec3::new(q.x, q.y, z + MARK_LIFT)
            };
            let (start_left, start_right) = end.edges.unwrap_or_else(|| (on_surface(end.centre + across), on_surface(end.centre - across)));
            let (left, right) = (on_surface(p + across), on_surface(p - across));
            let distance = end.distance + d;
            if end.opacity > 0.0 || opacity > 0.0 {
                out.push(Decal {
                    corners: [start_left, start_right, right, left],
                    opacity: [end.opacity as f32, opacity as f32],
                    distance: [end.distance as f32, distance as f32],
                });
            }
            self.ends[i] = (opacity > 0.0).then_some(MarkEnd { centre: p, edges: Some((left, right)), opacity, distance });
        }
    }
}

fn smoothstep(e0: f64, e1: f64, x: f64) -> f64 {
    let t = ((x - e0) / (e1 - e0)).clamp(0.0, 1.0);
    t * t * (3.0 - 2.0 * t)
}

#[cfg(test)]
mod tests {
    use super::*;
    use apex_track::RacingLine;
    use std::path::PathBuf;

    fn data() -> PathBuf {
        PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../data")
    }

    fn zandvoort() -> Track {
        Track::load(&data(), "tracks/zandvoort.toml").unwrap()
    }

    fn rubber(map: &TrackMap, s: f64, offset: f64) -> f64 {
        let c = ((s / map.length * map.columns as f64) as usize).min(map.columns - 1);
        let r = (((offset + map.half_width) / (2.0 * map.half_width) * map.rows as f64) as usize).min(map.rows - 1);
        f64::from(map.rubber[r * map.columns + c]) / 255.0
    }

    /// Rubber lies under the wheel tracks either side of the line, less
    /// between them and none at the far edge; more in the braking zones
    /// and corners than on the straights.
    #[test]
    fn rubber_follows_the_racing_line() {
        let track = zandvoort();
        let line = RacingLine::minimum_curvature(&track, 1.2);
        let grip = apex_track::GripLimits::uniform(11.0, 11.0, 6.0, 60.0, 0.0);
        let speeds = line.speed_profile(&grip, |v| 300.0 / v.max(5.0), |v| 0.0004 * v * v);
        let map = rubber_map(&track, &line, &speeds, 11.0, 0.68);
        assert_eq!(map.rubber.len(), map.columns * map.rows);
        assert!((map.length - track.length()).abs() < 1e-9);
        let st = track.stations();
        let (mut on, mut off, mut work) = (0.0, 0.0, Vec::new());
        for (i, s) in st.iter().enumerate().step_by(10) {
            let o = line.offsets[i];
            let wheel = rubber(&map, s.s, o + 0.68).max(rubber(&map, s.s, o - 0.68));
            let edge = if o > 0.0 { -s.half_width + 0.3 } else { s.half_width - 0.3 };
            on += wheel;
            off += rubber(&map, s.s, edge);
            work.push((speeds.speed[i].powi(2) * line.curvature[i].abs() + speeds.accel[i].abs(), wheel));
        }
        let k = st.len().div_ceil(10) as f64;
        let (on, off) = (on / k, off / k);
        assert!(on > 0.45 && off < 0.12, "wheel tracks {on:.2}, far edge {off:.2}");
        // Hardest-worked tenth against the easiest tenth.
        work.sort_by(|a, b| a.0.total_cmp(&b.0));
        let tenth = work.len() / 10;
        let mean = |w: &[(f64, f64)]| w.iter().map(|x| x.1).sum::<f64>() / w.len() as f64;
        let (easy, hard) = (mean(&work[..tenth]), mean(&work[work.len() - tenth..]));
        assert!(hard > easy + 0.1, "hard {hard:.2} vs easy {easy:.2}");
        // Nothing in the outermost rows (the map wraps across, too).
        for c in 0..map.columns {
            assert_eq!(map.rubber[c], 0);
            assert_eq!(map.rubber[(map.rows - 1) * map.columns + c], 0);
        }
    }

    /// The ground's cover (APE-359) rides in the ground map, a texel a
    /// node, as the scenery file measures it: the mown verge lawn, the
    /// dunes beyond it sand and marram grass.
    #[test]
    fn ground_map_carries_the_cover() {
        let track = Track::load(&data(), "tracks/zandvoort.toml").unwrap();
        let file = apex_track::Scenery::load_file(&data(), "tracks/zandvoort.toml").unwrap();
        let cover = apex_track::Scenery::load_ground(&data(), "tracks/zandvoort.toml", &file).unwrap().expect("Zandvoort's cover");
        let map = ground_map(&track, Some(&cover)).expect("measured terrain");
        assert_eq!(map.cover.len(), map.texels.len());
        let (cols, _, origin, cell) = track.terrain().grid();
        for (k, t) in map.cover.iter().enumerate().step_by(97) {
            let c = cover.at(origin.0 + (k % cols) as f64 * cell, origin.1 + (k / cols) as f64 * cell);
            assert!(t.iter().zip(c).all(|(&a, b)| (f32::from(a) / 255.0 - b).abs() < 0.003));
        }
        // Beside the start line, on the mown verge: lawn.
        let st = track.stations()[0];
        let verge = st.centre + st.left * (st.half_width + 2.0);
        assert_eq!(cover.at(verge.x, verge.y), [0.0; 4]);
        let sand = map.cover.iter().filter(|t| t[0] > 128).count() as f64 / map.cover.len() as f64;
        let marram = map.cover.iter().filter(|t| t[1] > 128).count() as f64 / map.cover.len() as f64;
        assert!(sand > 0.02 && marram > 0.3, "sand {sand:.2}, marram {marram:.2}");
    }

    #[test]
    fn ground_map_follows_the_measured_terrain() {
        let track = Track::load(&data(), "tracks/zandvoort.toml").unwrap();
        let map = ground_map(&track, None).expect("measured terrain");
        let (cols, rows, origin, cell) = track.terrain().grid();
        assert_eq!((map.columns, map.rows), (cols, rows));
        assert_eq!(map.texels.len(), cols * rows);
        let decode = |t: [u8; 4]| (f64::from(t[0]) / 127.5 - 1.0, f64::from(t[1]) / 127.5 - 1.0);
        let (mut steep, mut worst) = (0, 0.0f64);
        for iy in (2..rows - 2).step_by(9) {
            for ix in (2..cols - 2).step_by(9) {
                let t = map.texels[iy * cols + ix];
                let n = track.terrain().normal(origin.0 + ix as f64 * cell, origin.1 + iy as f64 * cell);
                let (x, y) = decode(t);
                worst = worst.max((x - n.x).abs()).max((y - n.y).abs());
                if n.z < 0.95 {
                    steep += 1;
                }
            }
        }
        assert!(worst < 0.01, "normal off by {worst}");
        assert!(steep > 10, "Zandvoort has dunes: {steep}");
        // The border (zero height, next to gently rising ground): about
        // level, sees all the sky.
        let edge = map.texels[0];
        assert!((i32::from(edge[2]) - 128).abs() <= 16 && edge[3] >= 250, "{edge:?}");
        // Somewhere is a hollow that sees less sky, and a crest.
        assert!(map.texels.iter().any(|t| t[3] < 200), "no sheltered ground");
        assert!(map.texels.iter().any(|t| t[2] > 200) && map.texels.iter().any(|t| t[2] < 60));
        // Texel centres on the nodes.
        assert!((map.origin[0] - (origin.0 - 0.5 * cell)).abs() < 1e-9);
    }

    #[test]
    fn flat_ground_has_no_map() {
        let track = Track::from_toml_str(
            "name = \"flat\"\nwidth = 10.0\nterrain = false\npoints = [[0.0, 0.0, 0.0], [200.0, 0.0, 0.0], [200.0, 150.0, 0.0], [0.0, 150.0, 0.0]]\n",
        )
        .unwrap();
        assert!(ground_map(&track, None).is_none());
    }

    fn wheel(contact: Vec3, skid: f64) -> WheelState {
        WheelState { contact, skid, ..WheelState::default() }
    }

    /// A tire sliding along the asphalt lays a mark behind it in pieces,
    /// on the surface, fading in and out; a rolling one lays none.
    #[test]
    fn sliding_tires_lay_marks_on_the_surface() {
        let track = zandvoort();
        let mut marks = SkidMarks::new([0.17; 4]);
        let st = track.stations();
        let mut out = Vec::new();
        let mut frame = |k: usize, power: f64, out: &mut Vec<Decal>| {
            let s = &st[k % st.len()];
            let p = s.centre + s.left * 1.0;
            let contact = Vec3::new(p.x, p.y, track.render_surface(p + Vec3::new(0.0, 0.0, 1.0)).unwrap().0);
            let rolling = wheel(contact + s.left * 2.0, 50.0);
            marks.update(&track, &[wheel(contact, power), rolling, rolling, rolling], out);
        };
        // Rolling: nothing.
        for k in 0..40 {
            frame(k, 100.0, &mut out);
        }
        assert!(out.is_empty());
        // Sliding hard for 30 stations (~30 m), then rolling again.
        for k in 40..70 {
            frame(k, 2_000.0, &mut out);
        }
        for k in 70..80 {
            frame(k, 100.0, &mut out);
        }
        assert!(out.len() >= 25 && out.len() <= 35, "{} pieces", out.len());
        assert_eq!(out[0].opacity[0], 0.0, "fades in");
        assert_eq!(out.last().unwrap().opacity[1], 0.0, "fades out");
        assert!(out[5].opacity[0] > 0.9);
        for d in &out {
            for c in d.corners {
                let (z, m) = track.render_surface(c + Vec3::new(0.0, 0.0, 1.0)).unwrap();
                assert!((c.z - z - MARK_LIFT).abs() < 1e-6, "{} vs {z}", c.z);
                assert!(m.takes_marks(), "{m:?}");
            }
            // As wide as the tread, and pieces join end to start.
            assert!(((d.corners[0] - d.corners[1]).length() - 0.17).abs() < 0.01);
        }
        for w in out.windows(2) {
            assert_eq!(w[0].corners[3], w[1].corners[0]);
            assert_eq!(w[0].corners[2], w[1].corners[1]);
            assert!((w[0].distance[1] - w[1].distance[0]).abs() < 1e-6);
        }
        // A jump (a reset) ends the mark rather than streaking across.
        out.clear();
        frame(100, 2_000.0, &mut out);
        frame(101, 2_000.0, &mut out);
        frame(400, 2_000.0, &mut out);
        assert!(out.iter().all(|d| (d.corners[0] - d.corners[2]).length() < MARK_JUMP + 1.0));
    }

    #[test]
    fn no_marks_on_grass() {
        let track = zandvoort();
        let mut marks = SkidMarks::new([0.17; 4]);
        let s = &track.stations()[100];
        let mut out = Vec::new();
        for k in 0..20 {
            let p = s.centre + s.left * (s.half_width + 6.0) + s.tangent * (0.5 * f64::from(k));
            marks.update(&track, &[wheel(p, 2_000.0); 4], &mut out);
        }
        assert!(out.is_empty());
    }
}
