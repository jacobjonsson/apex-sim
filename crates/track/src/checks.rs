use apex_core::fmath::PortableMath;
use crate::scenery::BarrierKind;
use crate::validate::{Band, Severity};
use crate::{Material, RacingLine, Track};
use apex_core::math::Vec3;
use apex_core::surface::Surface;

pub const GRID_SLOTS: usize = 60;
pub const GRID_SLOT_HALF_WIDTH: f64 = 1.0;
pub const GRID_SLOT_ROOM: f64 = 4.0;
pub const PIT_BOX_FACING: f64 = 0.95;
pub const PIT_BOX_HALF: [f64; 2] = [2.0, 1.0];
pub const PIT_BOX_HEIGHT: f64 = 0.3;
pub const START_LINE_INSET: f64 = 0.1;
pub const OVERLAP_ROOM: f64 = 1.0;
pub const CENTRE_HEIGHT: f64 = 0.02;
pub const TERRAIN_STEP: Band = Band { warn: 0.05, fail: 0.15 };
pub const LINE_STRETCH: f64 = 2.0;
pub const LINE_RISE: f64 = 0.5;
pub const LINE_TURN: f64 = 0.35;
pub const LINE_RADIUS: f64 = 8.0;
pub const LINE_INSET: f64 = 1.2;
const PROBE_ABOVE: f64 = 0.3;
const GROUP_GAP: f64 = 5.0;
const OVERLAP_GROUP_GAP: f64 = 12.0;
const BARRIER_REACH: f64 = 60.0;
const BARRIER_GROUP_GAP: f64 = 12.0;

#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum Check {
    StartLine,
    GridSlot,
    PitBox,
    SelfOverlap,
    CentreOffAsphalt,
    CentreHeight,
    TerrainStep,
    BarrierOnTrack,
    LineOffTrack,
    LineJump,
    LineKink,
    LineThroughBarrier,
}

pub const CHECKS: [Check; 12] = [
    Check::StartLine,
    Check::GridSlot,
    Check::PitBox,
    Check::SelfOverlap,
    Check::CentreOffAsphalt,
    Check::CentreHeight,
    Check::TerrainStep,
    Check::BarrierOnTrack,
    Check::LineOffTrack,
    Check::LineJump,
    Check::LineKink,
    Check::LineThroughBarrier,
];

impl Check {
    pub fn family(self) -> &'static str {
        match self {
            Check::StartLine | Check::GridSlot | Check::PitBox => "placement",
            Check::SelfOverlap | Check::CentreOffAsphalt | Check::CentreHeight => "boundary",
            Check::TerrainStep => "terrain",
            Check::BarrierOnTrack => "barrier",
            Check::LineOffTrack | Check::LineJump | Check::LineKink | Check::LineThroughBarrier => "line",
        }
    }

    pub fn name(self) -> &'static str {
        match self {
            Check::StartLine => "start_line",
            Check::GridSlot => "grid_slot",
            Check::PitBox => "pit_box",
            Check::SelfOverlap => "self_overlap",
            Check::CentreOffAsphalt => "centre_off_asphalt",
            Check::CentreHeight => "centre_height",
            Check::TerrainStep => "terrain_step",
            Check::BarrierOnTrack => "barrier_on_track",
            Check::LineOffTrack => "line_off_track",
            Check::LineJump => "line_jump",
            Check::LineKink => "line_kink",
            Check::LineThroughBarrier => "line_through_barrier",
        }
    }

    pub fn id(self) -> String {
        format!("{}.{}", self.family(), self.name())
    }

    pub fn what(self) -> &'static str {
        match self {
            Check::StartLine => "the start line and the car's start position lie on the asphalt",
            Check::GridSlot => "every grid slot on the asphalt, none overlapping another",
            Check::PitBox => "the pit box on the lane's asphalt, level with it, facing down it, off the lap and past the line",
            Check::SelfOverlap => "separate parts of the lap never closer than 1 m between their kerbs",
            Check::CentreOffAsphalt => "asphalt or paint under the centreline all round",
            Check::CentreHeight => "the surface the tires feel at the centreline matches the centreline's height",
            Check::TerrainStep => "the track mesh's outer edge meets the terrain without a step",
            Check::BarrierOnTrack => "no barrier standing on the lap's asphalt, paint or kerbs",
            Check::LineOffTrack => "the robot's racing line on asphalt, paint or kerbs all round",
            Check::LineJump => "the racing line is one connected loop: no step much longer than its neighbours, no jump in height",
            Check::LineKink => "the racing line turns smoothly: no sharp heading change between steps, no radius a car cannot drive",
            Check::LineThroughBarrier => "the racing line never crosses a solid barrier",
        }
    }

    pub fn unit(self) -> &'static str {
        match self {
            Check::StartLine | Check::CentreOffAsphalt | Check::LineOffTrack => "m",
            Check::GridSlot => "m apart",
            Check::PitBox => "m",
            Check::SelfOverlap => "m apart",
            Check::CentreHeight | Check::TerrainStep => "m",
            Check::BarrierOnTrack => "m",
            Check::LineJump => "x spacing",
            Check::LineKink => "rad",
            Check::LineThroughBarrier => "m",
        }
    }

    pub fn source(self) -> &'static str {
        match self {
            Check::StartLine | Check::GridSlot | Check::PitBox | Check::SelfOverlap | Check::CentreOffAsphalt | Check::CentreHeight => "crates/track/src/checks.rs (the library test's rules)",
            _ => "crates/track/src/checks.rs",
        }
    }

    pub fn parse(s: &str) -> Option<Check> {
        CHECKS.into_iter().find(|c| c.name() == s || c.id() == s)
    }
}

pub fn side_name(side: usize) -> &'static str {
    if side == 0 { "right" } else { "left" }
}

#[derive(Debug, Clone, PartialEq)]
pub struct Problem {
    pub check: Check,
    pub severity: Severity,
    pub s: f64,
    pub s_to: f64,
    pub side: Option<usize>,
    pub at: Vec3,
    pub value: f64,
    pub limit: f64,
    pub message: String,
}

impl Problem {
    pub fn describe(&self) -> String {
        let side = self.side.map_or(String::new(), |k| format!(" {}", side_name(k)));
        format!(
            "[{}] {} s {:.1}..{:.1}{side} at ({:.1}, {:.1}): {}",
            self.severity.name(),
            self.check.id(),
            self.s,
            self.s_to,
            self.at.x,
            self.at.y,
            self.message
        )
    }
}

#[derive(Debug, Clone, PartialEq)]
pub struct Outcome {
    pub check: Check,
    pub problems: Vec<Problem>,
    pub covered: Vec<bool>,
    pub note: Option<String>,
}

impl Outcome {
    fn new(check: Check, n: usize) -> Self {
        Self { check, problems: Vec::new(), covered: vec![false; n], note: None }
    }

    fn everywhere(check: Check, n: usize) -> Self {
        Self { check, problems: Vec::new(), covered: vec![true; n], note: None }
    }

    pub fn worst(&self) -> Option<Severity> {
        self.problems.iter().map(|p| p.severity).max()
    }

    pub fn coverage(&self) -> f64 {
        if self.covered.is_empty() {
            return 0.0;
        }
        self.covered.iter().filter(|c| **c).count() as f64 / self.covered.len() as f64
    }
}

#[derive(Debug, Clone, Copy)]
pub struct Wall<'a> {
    pub kind: BarrierKind,
    pub solid: bool,
    pub points: &'a [[f64; 2]],
}

#[derive(Debug, Clone, Copy)]
struct Hit {
    s: f64,
    side: Option<usize>,
    at: Vec3,
    value: f64,
    severity: Severity,
}

fn group(check: Check, hits: Vec<Hit>, gap: f64, limit: f64, message: impl Fn(usize, &Hit) -> String) -> Vec<Problem> {
    let mut out = Vec::new();
    for side in [None, Some(0), Some(1)] {
        let mut mine: Vec<Hit> = hits.iter().copied().filter(|h| h.side == side).collect();
        mine.sort_by(|a, b| a.s.total_cmp(&b.s));
        let mut k = 0;
        while k < mine.len() {
            let mut j = k;
            while j + 1 < mine.len() && mine[j + 1].s - mine[j].s <= gap {
                j += 1;
            }
            let run = &mine[k..=j];
            let worst = run.iter().copied().max_by(|a, b| a.severity.cmp(&b.severity).then(a.value.abs().total_cmp(&b.value.abs()))).expect("a run");
            out.push(Problem { check, severity: worst.severity, s: run[0].s, s_to: run[run.len() - 1].s, side, at: worst.at, value: worst.value, limit, message: message(run.len(), &worst) });
            k = j + 1;
        }
    }
    out.sort_by(|a, b| a.s.total_cmp(&b.s));
    out
}

fn on_paint(track: &Track, p: Vec3) -> bool {
    let c = track.contact(p);
    c.properties == Material::Asphalt.properties() || c.properties == Material::Line.properties()
}

fn drivable(m: Material) -> bool {
    matches!(m, Material::Asphalt | Material::Line | Material::Kerb)
}

fn mark_near(covered: &mut [bool], track: &Track, s: f64, reach: f64) {
    let n = covered.len();
    let step = track.length() / n as f64;
    let k = (reach / step).ceil() as isize;
    let i = track.station_index(s) as isize;
    for d in -k..=k {
        covered[(i + d).rem_euclid(n as isize) as usize] = true;
    }
}

pub fn start_line(track: &Track) -> Outcome {
    let n = track.stations().len();
    let mut o = Outcome::new(Check::StartLine, n);
    let st = track.stations()[0];
    let reach = (st.half_width - START_LINE_INSET).max(0.0);
    for (side, sign) in [(0, -1.0), (1, 1.0)] {
        let p = st.centre + st.left * (sign * reach) + Vec3::Z * PROBE_ABOVE;
        if !on_paint(track, p) {
            o.problems.push(Problem {
                check: Check::StartLine,
                severity: Severity::Fail,
                s: st.s,
                s_to: st.s,
                side: Some(side),
                at: p,
                value: reach,
                limit: st.half_width,
                message: format!("the start line {reach:.2} m {} of the centreline is off the asphalt", side_name(side)),
            });
        }
    }
    let (x, y, _) = track.start_position();
    let at = track.locate(Vec3::new(x, y, 0.0), None);
    let z = track.stations()[at.index].centre.z;
    if !on_paint(track, Vec3::new(x, y, z + PROBE_ABOVE)) {
        o.problems.push(Problem { check: Check::StartLine, severity: Severity::Fail, s: at.s, s_to: at.s, side: None, at: Vec3::new(x, y, z), value: 0.0, limit: 0.0, message: "the car's start position is off the asphalt".into() });
    }
    mark_near(&mut o.covered, track, 0.0, 1.0);
    mark_near(&mut o.covered, track, at.s, 1.0);
    o
}

pub fn grid_slots(track: &Track) -> Outcome {
    let n = track.stations().len();
    let mut o = Outcome::new(Check::GridSlot, n);
    let slots: Vec<_> = (0..GRID_SLOTS).map(|k| track.grid_slot(k)).collect();
    let mut hits = Vec::new();
    for (k, &(x, y, yaw)) in slots.iter().enumerate() {
        let centre = Vec3::new(x, y, 0.0);
        let at = track.locate(centre, None);
        let z = track.stations()[at.index].centre.z;
        mark_near(&mut o.covered, track, at.s, GRID_SLOT_ROOM);
        let side = Vec3::new(-yaw.psin(), yaw.pcos(), 0.0) * GRID_SLOT_HALF_WIDTH;
        for (name, p) in [("left", centre + side), ("right", centre - side)] {
            if !on_paint(track, Vec3::new(p.x, p.y, z + PROBE_ABOVE)) {
                hits.push((k, Problem { check: Check::GridSlot, severity: Severity::Fail, s: at.s, s_to: at.s, side: None, at: Vec3::new(p.x, p.y, z), value: GRID_SLOT_HALF_WIDTH, limit: 0.0, message: format!("grid slot {k}: its {name} side is off the asphalt") }));
            }
        }
        for (j, &(x2, y2, _)) in slots[..k].iter().enumerate() {
            let d = (x - x2).phypot(y - y2);
            if d <= GRID_SLOT_ROOM {
                hits.push((k, Problem { check: Check::GridSlot, severity: Severity::Fail, s: at.s, s_to: at.s, side: None, at: Vec3::new(x, y, z), value: d, limit: GRID_SLOT_ROOM, message: format!("grid slots {j} and {k} overlap: {d:.2} m apart (more than {GRID_SLOT_ROOM} m wanted)") }));
            }
        }
    }
    o.problems = hits.into_iter().map(|h| h.1).collect();
    o
}

pub fn pit_box(track: &Track) -> Outcome {
    let n = track.stations().len();
    let mut o = Outcome::new(Check::PitBox, n);
    let fail = |at: Vec3, s: f64, value: f64, limit: f64, message: String| Problem { check: Check::PitBox, severity: Severity::Fail, s, s_to: s, side: None, at, value, limit, message };
    match (track.pit_lane(), track.pit_start()) {
        (None, None) => o.note = Some("no pit lane".into()),
        (Some(pit), Some((x, y, yaw))) => {
            let (along, side) = (Vec3::new(yaw.pcos(), yaw.psin(), 0.0), Vec3::new(-yaw.psin(), yaw.pcos(), 0.0));
            let near = pit.stations().iter().min_by(|a, b| (a.centre.x - x).phypot(a.centre.y - y).total_cmp(&(b.centre.x - x).phypot(b.centre.y - y))).expect("a lane");
            let s = track.locate(Vec3::new(x, y, 0.0), None).s;
            let spot = Vec3::new(x, y, near.centre.z);
            mark_near(&mut o.covered, track, s, 5.0);
            let facing = along.dot(near.tangent);
            if facing <= PIT_BOX_FACING {
                o.problems.push(fail(spot, s, facing, PIT_BOX_FACING, format!("the pit box faces off down the lane (cosine {facing:.3} to the lane)")));
            }
            let [ha, hs] = PIT_BOX_HALF;
            for (a, b) in [(ha, hs), (ha, -hs), (-ha, hs), (-ha, -hs)] {
                let p = Vec3::new(x, y, 0.0) + along * a + side * b;
                let c = track.contact(Vec3::new(p.x, p.y, near.centre.z + 0.5));
                let corner = Vec3::new(p.x, p.y, near.centre.z);
                if c.properties != Material::Asphalt.properties() {
                    o.problems.push(fail(corner, s, 0.0, 0.0, format!("pit box corner ({a:+.0}, {b:+.0}) m is off the lane's asphalt")));
                }
                let dz = c.point.z - near.centre.z;
                if dz.abs() >= PIT_BOX_HEIGHT {
                    o.problems.push(fail(corner, s, dz, PIT_BOX_HEIGHT, format!("pit box corner at {:.2} m, the lane at {:.2} m", c.point.z, near.centre.z)));
                }
                let at = track.locate(p, None);
                let strip = track.kerb_strip(at.index);
                let lap = track.edge_offset_at(at.index) + strip[0].max(strip[1]);
                if at.offset.abs() <= lap {
                    o.problems.push(fail(corner, s, at.offset.abs(), lap, format!("pit box corner on the lap: {:.2} m from the centreline, the lap's edge and kerb reach {lap:.2} m", at.offset.abs())));
                }
            }
            let st = pit.stations();
            let lap_s = |p: &crate::PitStation| track.stations()[p.lap_index].s;
            let passes = st.windows(2).any(|w| lap_s(&w[0]) - lap_s(&w[1]) > 0.5 * track.length());
            if passes && s >= 0.5 * track.length() {
                o.problems.push(fail(spot, s, s, 0.5 * track.length(), format!("the pit box at s = {s:.0} m stands before the line")));
            }
        }
        (lane, start) => {
            let st = track.stations()[0];
            o.problems.push(fail(st.centre, 0.0, 0.0, 0.0, format!("pit lane {} but pit start {}", if lane.is_some() { "found" } else { "missing" }, if start.is_some() { "found" } else { "missing" })));
        }
    }
    o
}

pub fn self_overlap(track: &Track) -> Outcome {
    let n = track.stations().len();
    let mut o = Outcome::everywhere(Check::SelfOverlap, n);
    let stations = track.stations();
    let (_, wide) = track.edge_offset_range();
    let reach = |s: f64| {
        let i = track.station_index(s);
        let strip = track.kerb_strip(i);
        stations[i].half_width + strip[0].max(strip[1])
    };
    let hits: Vec<(Hit, f64)> = track
        .close_approaches(2.0 * (wide + track.widest_kerb_strip()) + OVERLAP_ROOM)
        .into_iter()
        .filter(|&(s1, s2, d)| d < reach(s1) + reach(s2) + OVERLAP_ROOM)
        .map(|(s1, s2, d)| {
            let (a, b) = (stations[track.station_index(s1)].centre, stations[track.station_index(s2)].centre);
            (Hit { s: s1, side: None, at: (a + b) * 0.5, value: d, severity: Severity::Fail }, s2)
        })
        .collect();
    let others: Vec<(f64, f64)> = hits.iter().map(|(h, s2)| (h.s, *s2)).collect();
    o.problems = group(Check::SelfOverlap, hits.into_iter().map(|h| h.0).collect(), OVERLAP_GROUP_GAP, OVERLAP_ROOM, |count, h| {
        let s2 = others.iter().find(|(s1, _)| *s1 == h.s).map_or(0.0, |p| p.1);
        format!("the lap here comes within {:.1} m of s {s2:.0}: their asphalt and kerbs overlap ({count} close approaches)", h.value)
    });
    o
}

pub fn centreline(track: &Track) -> [Outcome; 2] {
    let n = track.stations().len();
    let (mut off, mut height) = (Outcome::everywhere(Check::CentreOffAsphalt, n), Outcome::everywhere(Check::CentreHeight, n));
    let (mut off_hits, mut height_hits) = (Vec::new(), Vec::new());
    for st in track.stations() {
        let c = track.contact(st.centre + Vec3::Z * PROBE_ABOVE);
        if !on_paint(track, st.centre + Vec3::Z * PROBE_ABOVE) {
            off_hits.push(Hit { s: st.s, side: None, at: st.centre, value: 0.0, severity: Severity::Fail });
        }
        let z = st.centre.z + st.profile_height(0.0);
        let dz = c.point.z - z;
        if dz.abs() >= CENTRE_HEIGHT {
            height_hits.push(Hit { s: st.s, side: None, at: st.centre, value: dz, severity: Severity::Fail });
        }
    }
    off.problems = group(Check::CentreOffAsphalt, off_hits, GROUP_GAP, 0.0, |count, _| format!("no asphalt or paint under the centreline at {count} stations"));
    height.problems = group(Check::CentreHeight, height_hits, GROUP_GAP, CENTRE_HEIGHT, |count, h| format!("the surface the tires feel is {:+.3} m off the centreline's height ({count} stations)", h.value));
    [off, height]
}

pub fn terrain_steps(track: &Track) -> Outcome {
    let n = track.stations().len();
    let mut o = Outcome::new(Check::TerrainStep, n);
    let mut hits = Vec::new();
    for v in track.verge_edge_steps() {
        o.covered[v.index] = true;
        if let Some(severity) = TERRAIN_STEP.judge(v.step) {
            hits.push(Hit { s: track.stations()[v.index].s, side: Some(v.side), at: v.at, value: v.step, severity });
        }
    }
    o.problems = group(Check::TerrainStep, hits, GROUP_GAP, TERRAIN_STEP.warn, |count, h| format!("the track mesh's outer edge stands {:.3} m off the terrain ({count} stations)", h.value));
    o
}

fn barrier_on_track(track: &Track, kind: BarrierKind, p: Vec3) -> Option<f64> {
    let at = track.locate(p, None);
    let z = track.stations()[at.index].centre.z;
    let probe = Vec3::new(p.x, p.y, z + PROBE_ABOVE);
    let edge = track.edge_offset_at(at.index);
    let lap = edge + track.kerb_strip(at.index)[usize::from(at.offset >= 0.0)];
    let on = match kind {
        BarrierKind::PitWall => at.offset.abs() < edge,
        _ => at.offset.abs() < lap && drivable(track.material_at(probe)),
    };
    on.then_some(at.offset)
}

pub fn barriers(track: &Track, walls: &[Wall]) -> Outcome {
    let n = track.stations().len();
    let mut o = Outcome::new(Check::BarrierOnTrack, n);
    for w in walls {
        let mut hits = Vec::new();
        let mids = w.points.windows(2).map(|q| [(q[0][0] + q[1][0]) * 0.5, (q[0][1] + q[1][1]) * 0.5]);
        for q in w.points.iter().copied().chain(mids) {
            let p = Vec3::new(q[0], q[1], 0.0);
            let at = track.locate(p, None);
            if at.offset.abs() > BARRIER_REACH {
                continue;
            }
            o.covered[at.index] = true;
            if let Some(offset) = barrier_on_track(track, w.kind, p) {
                let z = track.stations()[at.index].centre.z;
                hits.push(Hit { s: at.s, side: Some(usize::from(offset >= 0.0)), at: Vec3::new(p.x, p.y, z), value: offset, severity: Severity::Fail });
            }
        }
        let what = if w.solid { "solid" } else { "not solid" };
        o.problems.extend(group(Check::BarrierOnTrack, hits, BARRIER_GROUP_GAP, 0.0, |count, h| {
            format!("a {} ({what}) stands on the lap's asphalt, paint or kerbs {:.1} m from the centreline ({count} points)", w.kind.name(), h.value.abs())
        }));
    }
    o.problems.sort_by(|a, b| a.s.total_cmp(&b.s));
    o
}

pub fn racing_line(track: &Track, inset: f64) -> RacingLine {
    RacingLine::minimum_curvature(track, inset)
}

fn crossing(a: [f64; 2], b: [f64; 2], c: [f64; 2], d: [f64; 2]) -> Option<f64> {
    let r = [b[0] - a[0], b[1] - a[1]];
    let s = [d[0] - c[0], d[1] - c[1]];
    let denom = r[0] * s[1] - r[1] * s[0];
    if denom.abs() < 1e-12 {
        return None;
    }
    let q = [c[0] - a[0], c[1] - a[1]];
    let t = (q[0] * s[1] - q[1] * s[0]) / denom;
    let u = (q[0] * r[1] - q[1] * r[0]) / denom;
    ((0.0..=1.0).contains(&t) && (0.0..=1.0).contains(&u)).then_some(t)
}

pub fn line_checks(track: &Track, line: &RacingLine, walls: &[Wall]) -> [Outcome; 4] {
    let st = track.stations();
    let n = st.len();
    let pts = &line.points;
    let mut spacing: Vec<f64> = (0..n).map(|i| line.segment(i)).collect();
    spacing.sort_by(f64::total_cmp);
    let median = spacing[n / 2].max(1e-6);
    let (mut off, mut jump, mut kink, mut cross) = (Vec::new(), Vec::new(), Vec::new(), Vec::new());
    let flat = |v: Vec3| [v.x, v.y];
    let heading = |i: usize| {
        let (a, b) = (pts[i % n], pts[(i + 1) % n]);
        (b.y - a.y).patan2(b.x - a.x)
    };
    for i in 0..n {
        let p = pts[i];
        if !drivable(track.material_at(p + Vec3::Z * PROBE_ABOVE)) {
            off.push(Hit { s: st[i].s, side: None, at: p, value: line.offsets[i], severity: Severity::Fail });
        }
        let ratio = line.segment(i) / median;
        let rise = (pts[(i + 1) % n].z - p.z).abs();
        if ratio > LINE_STRETCH {
            jump.push(Hit { s: st[i].s, side: None, at: p, value: ratio, severity: Severity::Fail });
        } else if rise > LINE_RISE {
            jump.push(Hit { s: st[i].s, side: None, at: p, value: rise, severity: Severity::Fail });
        }
        let turn = {
            let d = heading(i + 1) - heading(i);
            (d + std::f64::consts::PI).rem_euclid(std::f64::consts::TAU) - std::f64::consts::PI
        };
        if turn.abs() > LINE_TURN {
            kink.push(Hit { s: st[i].s, side: None, at: pts[(i + 1) % n], value: turn, severity: Severity::Fail });
        } else if line.curvature[i].abs() * LINE_RADIUS > 1.0 {
            kink.push(Hit { s: st[i].s, side: None, at: p, value: turn, severity: Severity::Warn });
        }
    }
    let boxes: Vec<[f64; 4]> = walls.iter().map(|w| w.points.iter().fold([f64::MAX, f64::MAX, f64::MIN, f64::MIN], |b, q| [b[0].min(q[0]), b[1].min(q[1]), b[2].max(q[0]), b[3].max(q[1])])).collect();
    for i in 0..n {
        let (a, b) = (flat(pts[i]), flat(pts[(i + 1) % n]));
        let lo = [a[0].min(b[0]), a[1].min(b[1])];
        let hi = [a[0].max(b[0]), a[1].max(b[1])];
        for (w, bx) in walls.iter().zip(&boxes).filter(|(w, _)| w.solid) {
            if bx[0] > hi[0] || bx[2] < lo[0] || bx[1] > hi[1] || bx[3] < lo[1] {
                continue;
            }
            if let Some(t) = w.points.windows(2).find_map(|q| crossing(a, b, q[0], q[1])) {
                let at = pts[i] + (pts[(i + 1) % n] - pts[i]) * t;
                cross.push(Hit { s: st[i].s, side: None, at, value: line.offsets[i], severity: Severity::Fail });
                break;
            }
        }
    }
    let mut outcomes = [Check::LineOffTrack, Check::LineJump, Check::LineKink, Check::LineThroughBarrier].map(|c| Outcome::everywhere(c, n));
    outcomes[0].problems = group(Check::LineOffTrack, off, GROUP_GAP, 0.0, |count, h| format!("the racing line leaves the asphalt, paint and kerbs {:+.1} m from the centreline ({count} stations)", h.value));
    outcomes[1].problems = group(Check::LineJump, jump, GROUP_GAP, LINE_STRETCH, |count, h| {
        if h.value > LINE_STRETCH { format!("the racing line jumps: a step {:.1} times its usual length ({count} steps)", h.value) } else { format!("the racing line jumps {:.2} m in height in one step ({count} steps)", h.value) }
    });
    outcomes[2].problems = group(Check::LineKink, kink, GROUP_GAP, LINE_TURN, |count, h| {
        if h.severity == Severity::Fail { format!("the racing line turns {:.2} rad in one step ({count} steps)", h.value.abs()) } else { format!("the racing line's radius drops under {LINE_RADIUS} m ({count} stations)") }
    });
    outcomes[3].problems = group(Check::LineThroughBarrier, cross, GROUP_GAP, 0.0, |count, h| format!("the racing line crosses a solid barrier {:+.1} m from the centreline ({count} steps)", h.value));
    outcomes
}

pub fn placement(track: &Track) -> [Outcome; 3] {
    [start_line(track), grid_slots(track), pit_box(track)]
}

pub fn boundary(track: &Track) -> [Outcome; 3] {
    let [off, height] = centreline(track);
    [self_overlap(track), off, height]
}

#[cfg(test)]
mod tests {
    use super::*;

    const SQUARE: &str = "name = \"square\"\nwidth = 10.0\npoints = [[0, 0, 0], [100, 0, 0], [200, 0, 0.2], [260, 60, 0], [200, 120, 0], [100, 120, 0], [0, 120, 0], [-60, 60, 0]]\n";

    fn square() -> Track {
        Track::from_toml_str(SQUARE).expect("square")
    }

    #[test]
    fn a_sound_track_has_no_placement_or_boundary_problems() {
        let t = square();
        for o in placement(&t).iter().chain(boundary(&t).iter()) {
            assert!(o.problems.is_empty(), "{}: {:?}", o.check.id(), o.problems.iter().map(Problem::describe).collect::<Vec<_>>());
        }
        let [_, slots, pit] = placement(&t);
        assert!(slots.coverage() > 0.0);
        assert_eq!(pit.note.as_deref(), Some("no pit lane"));
        assert!((boundary(&t)[0].coverage() - 1.0).abs() < 1e-12);
    }

    #[test]
    fn the_racing_line_of_a_sound_track_is_connected_and_clear() {
        let t = square();
        let line = racing_line(&t, LINE_INSET);
        for o in line_checks(&t, &line, &[]) {
            assert!(o.worst() != Some(Severity::Fail), "{}: {:?}", o.check.id(), o.problems.iter().map(Problem::describe).collect::<Vec<_>>());
        }
    }

    #[test]
    fn a_barrier_across_the_lap_is_found_where_it_stands() {
        let t = square();
        let st = t.stations()[t.station_index(50.0)];
        let across = [st.centre + st.left * 20.0, st.centre - st.left * 20.0].map(|p| [p.x, p.y]);
        let walls = [Wall { kind: BarrierKind::Wall, solid: true, points: &across }];
        let on = barriers(&t, &walls);
        assert_eq!(on.problems.len(), 1, "{:?}", on.problems);
        assert!((on.problems[0].s - 50.0).abs() < 2.0, "{:?}", on.problems[0]);
        let line = racing_line(&t, LINE_INSET);
        let [.., cross] = line_checks(&t, &line, &walls);
        assert_eq!(cross.problems.len(), 1);
        assert!((cross.problems[0].s - 50.0).abs() < 2.0, "{:?}", cross.problems[0]);
        let aside = [st.centre + st.left * 15.0, st.centre + st.left * 15.0 + st.tangent * 10.0].map(|p| [p.x, p.y]);
        assert!(barriers(&t, &[Wall { kind: BarrierKind::Wall, solid: true, points: &aside }]).problems.is_empty());
    }

    #[test]
    fn a_broken_racing_line_is_found_at_its_break() {
        let t = square();
        let mut offsets = racing_line(&t, LINE_INSET).offsets;
        let i = t.station_index(150.0);
        offsets[i] += 12.0;
        let line = RacingLine::from_offsets(&t, offsets);
        let [off, jump, kink, _] = line_checks(&t, &line, &[]);
        for o in [&off, &kink] {
            assert_eq!(o.worst(), Some(Severity::Fail), "{}", o.check.id());
            assert!(o.problems.iter().any(|p| (p.s - 150.0).abs() < 3.0), "{}: {:?}", o.check.id(), o.problems);
        }
        assert_eq!(jump.worst(), Some(Severity::Fail));
    }

    #[test]
    fn hits_close_together_join_into_one_problem() {
        let h = |s: f64, v: f64| Hit { s, side: Some(1), at: Vec3::ZERO, value: v, severity: if v > 1.0 { Severity::Fail } else { Severity::Warn } };
        let p = group(Check::TerrainStep, vec![h(10.0, 0.5), h(12.0, 2.0), h(14.0, 0.6), h(40.0, 0.7)], 5.0, 0.0, |n, w| format!("{n} {}", w.value));
        assert_eq!(p.len(), 2);
        assert_eq!((p[0].s, p[0].s_to, p[0].severity, p[0].value), (10.0, 14.0, Severity::Fail, 2.0));
        assert_eq!(p[0].message, "3 2");
        assert_eq!((p[1].s, p[1].severity), (40.0, Severity::Warn));
    }

    #[test]
    fn every_check_has_a_unique_id_that_parses_back() {
        for c in CHECKS {
            assert_eq!(Check::parse(&c.id()), Some(c));
            assert_eq!(Check::parse(c.name()), Some(c));
            assert_eq!(CHECKS.iter().filter(|d| d.name() == c.name()).count(), 1);
        }
    }
}
