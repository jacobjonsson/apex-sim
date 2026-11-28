use apex_core::fmath::PortableMath;
use crate::{Material, RENDER_TERRAIN_CELL, RenderVertex, Station, Track};
use apex_core::math::Vec3;
use std::collections::HashMap;
use std::fmt::Write as _;

const PIT_WALL_COVER: f64 = 0.75;

#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum Severity {
    Info,
    Warn,
    Fail,
}

impl Severity {
    pub fn name(self) -> &'static str {
        match self {
            Severity::Info => "info",
            Severity::Warn => "warn",
            Severity::Fail => "fail",
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum Kind {
    NonManifoldEdge,
    FlippedNeighbour,
    Island,
    Crack,
    InvertedNormal,
    FacesDown,
    Overlap,
    Sliver,
    Degenerate,
    WidthJump,
    BankJump,
    GradeJump,
    SurfaceMismatch,
    NoCollision,
}

pub const KINDS: [Kind; 14] = [
    Kind::NonManifoldEdge,
    Kind::FlippedNeighbour,
    Kind::Island,
    Kind::Crack,
    Kind::InvertedNormal,
    Kind::FacesDown,
    Kind::Overlap,
    Kind::Sliver,
    Kind::Degenerate,
    Kind::WidthJump,
    Kind::BankJump,
    Kind::GradeJump,
    Kind::SurfaceMismatch,
    Kind::NoCollision,
];

impl Kind {
    pub fn name(self) -> &'static str {
        match self {
            Kind::NonManifoldEdge => "nonmanifold_edge",
            Kind::FlippedNeighbour => "flipped_neighbour",
            Kind::Island => "island",
            Kind::Crack => "crack",
            Kind::InvertedNormal => "inverted_normal",
            Kind::FacesDown => "faces_down",
            Kind::Overlap => "overlap",
            Kind::Sliver => "sliver",
            Kind::Degenerate => "degenerate",
            Kind::WidthJump => "width_jump",
            Kind::BankJump => "bank_jump",
            Kind::GradeJump => "grade_jump",
            Kind::SurfaceMismatch => "surface_mismatch",
            Kind::NoCollision => "no_collision",
        }
    }

    pub fn what(self) -> &'static str {
        match self {
            Kind::NonManifoldEdge => "an edge shared by more than two triangles",
            Kind::FlippedNeighbour => "two triangles on one edge wind opposite ways",
            Kind::Island => "a small piece of mesh joined to nothing",
            Kind::Crack => "an open edge running along another open edge: a gap in the surface",
            Kind::InvertedNormal => "a triangle winds clockwise from its normal (culled: a hole)",
            Kind::FacesDown => "a triangle faces down",
            Kind::Overlap => "two unconnected triangles cover the same ground at nearly the same height (a fold)",
            Kind::Sliver => "a nearly vertical triangle (a step in the surface)",
            Kind::Degenerate => "a triangle with no area",
            Kind::WidthJump => "the asphalt's width changes fast",
            Kind::BankJump => "the bank changes fast",
            Kind::GradeJump => "the grade changes fast (an elevation kink)",
            Kind::SurfaceMismatch => "the rendered surface and the surface the tires feel differ in height",
            Kind::NoCollision => "a rendered track surface with no collision surface under it",
        }
    }

    pub fn unit(self) -> &'static str {
        match self {
            Kind::NonManifoldEdge | Kind::FlippedNeighbour => "triangles",
            Kind::Island => "triangles",
            Kind::Crack | Kind::SurfaceMismatch | Kind::NoCollision => "m",
            Kind::InvertedNormal | Kind::FacesDown | Kind::Sliver => "normal z",
            Kind::Overlap => "m apart",
            Kind::Degenerate => "m2",
            Kind::WidthJump => "m/m",
            Kind::BankJump => "deg/m",
            Kind::GradeJump => "1/m",
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Collision {
    Height(f64),
    Missing,
    Skip,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Band {
    pub warn: f64,
    pub fail: f64,
}

impl Band {
    pub fn judge(self, value: f64) -> Option<Severity> {
        if value >= self.fail {
            Some(Severity::Fail)
        } else if value >= self.warn {
            Some(Severity::Warn)
        } else {
            None
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Limits {
    pub weld: f64,
    pub degenerate_area: f64,
    pub sliver_normal_z: f64,
    pub island_triangles: usize,
    pub crack_gap: f64,
    pub crack_fail: f64,
    pub overlap_height: f64,
    pub overlap_area: f64,
    pub width_rate: Band,
    pub bank_rate: Band,
    pub grade_change: Band,
    pub track_mismatch: Band,
    pub terrain_mismatch: Band,
    pub cluster: f64,
    pub terrain_cluster: f64,
}

impl Default for Limits {
    fn default() -> Self {
        Limits {
            weld: 1e-3,
            degenerate_area: 1e-6,
            sliver_normal_z: 0.17,
            island_triangles: 64,
            crack_gap: 0.05,
            crack_fail: 0.02,
            overlap_height: 0.01,
            overlap_area: 1e-3,
            width_rate: Band { warn: 0.2, fail: 0.5 },
            bank_rate: Band { warn: 0.5, fail: 1.5 },
            grade_change: Band { warn: 0.01, fail: 0.03 },
            track_mismatch: Band { warn: 0.05, fail: 0.15 },
            terrain_mismatch: Band { warn: 0.25, fail: 0.50 },
            cluster: 5.0,
            terrain_cluster: 25.0,
        }
    }
}

#[derive(Debug, Clone, PartialEq)]
pub struct Finding {
    pub kind: Kind,
    pub severity: Severity,
    pub mesh: &'static str,
    pub at: Vec3,
    pub s: Option<f64>,
    pub value: f64,
    pub limit: f64,
    pub count: usize,
}

impl Finding {
    pub fn describe(&self) -> String {
        let s = self.s.map_or(String::new(), |s| format!(" s {s:.0} m"));
        let many = if self.count > 1 { format!(", {} like it within reach", self.count) } else { String::new() };
        format!(
            "[{}] {} {}{s} at ({:.1}, {:.1}, {:.2}): {} {:.4} {} (limit {:.4}){many}",
            self.severity.name(),
            self.mesh,
            self.kind.name(),
            self.at.x,
            self.at.y,
            self.at.z,
            self.kind.what(),
            self.value,
            self.kind.unit(),
            self.limit,
        )
    }
}

#[derive(Debug, Clone, Default, PartialEq)]
pub struct Checked {
    pub track_triangles: usize,
    pub terrain_triangles: usize,
    pub track_pieces: usize,
    pub stations: usize,
    pub surface_samples: usize,
}

#[derive(Debug, Clone, Default, PartialEq)]
pub struct Report {
    pub findings: Vec<Finding>,
    pub checked: Checked,
}

impl Report {
    pub fn worst(&self) -> Option<Severity> {
        self.findings.iter().map(|f| f.severity).max()
    }

    pub fn count(&self, severity: Severity) -> usize {
        self.findings.iter().filter(|f| f.severity == severity).count()
    }

    pub fn of(&self, kind: Kind) -> impl Iterator<Item = &Finding> {
        self.findings.iter().filter(move |f| f.kind == kind)
    }

    pub fn summary(&self) -> String {
        let c = &self.checked;
        format!(
            "geometry: {} fail, {} warn, {} info over {} track and {} terrain triangles ({} track pieces), {} stations, {} surface samples",
            self.count(Severity::Fail),
            self.count(Severity::Warn),
            self.count(Severity::Info),
            c.track_triangles,
            c.terrain_triangles,
            c.track_pieces,
            c.stations,
            c.surface_samples
        )
    }

    pub fn text(&self) -> String {
        let mut t = format!("{}\n", self.summary());
        for f in &self.findings {
            let _ = writeln!(t, "  {}", f.describe());
        }
        t
    }
}

#[derive(Debug, Clone, Copy)]
struct Raw {
    kind: Kind,
    severity: Severity,
    at: Vec3,
    s: Option<f64>,
    value: f64,
    limit: f64,
}

fn welded(vertices: &[RenderVertex], weld: f64) -> Vec<u32> {
    let mut ids: HashMap<(i64, i64, i64), u32> = HashMap::new();
    let key = |p: Vec3| ((p.x / weld).round() as i64, (p.y / weld).round() as i64, (p.z / weld).round() as i64);
    vertices
        .iter()
        .map(|v| {
            let next = ids.len() as u32;
            *ids.entry(key(v.position)).or_insert(next)
        })
        .collect()
}

struct Mesh<'a> {
    vertices: &'a [RenderVertex],
    triangles: Vec<[u32; 3]>,
    weld: Vec<u32>,
}

impl Mesh<'_> {
    fn corners(&self, t: usize) -> [Vec3; 3] {
        self.triangles[t].map(|k| self.vertices[k as usize].position)
    }

    fn welded(&self, t: usize) -> [u32; 3] {
        self.triangles[t].map(|k| self.weld[k as usize])
    }

    fn s(&self, t: usize) -> Option<f64> {
        let v = &self.vertices[self.triangles[t][0] as usize];
        (v.s != 0.0).then_some(v.s)
    }

    fn centroid(&self, t: usize) -> Vec3 {
        let [a, b, c] = self.corners(t);
        (a + b + c) * (1.0 / 3.0)
    }
}

pub fn mesh(name: &'static str, vertices: &[RenderVertex], indices: &[u32], limits: &Limits, covered: impl Fn(Vec3) -> bool) -> Vec<Finding> {
    let m = Mesh { vertices, triangles: indices.as_chunks::<3>().0.to_vec(), weld: welded(vertices, limits.weld) };
    let mut raw = Vec::new();
    triangle_checks(&m, limits, &mut raw);
    let edges = edge_uses(&m);
    edge_checks(&m, &edges, &mut raw);
    islands(&m, &edges, limits, &mut raw);
    cracks(&m, &edges, limits, &covered, &mut raw);
    overlaps(&m, limits, &mut raw);
    cluster(name, raw, limits.cluster)
}

pub fn pieces(vertices: &[RenderVertex], indices: &[u32], weld: f64) -> usize {
    let m = Mesh { vertices, triangles: indices.as_chunks::<3>().0.to_vec(), weld: welded(vertices, weld) };
    let edges = edge_uses(&m);
    components(&m, &edges).into_iter().filter(|c| !c.is_empty()).count()
}

fn triangle_checks(m: &Mesh, limits: &Limits, out: &mut Vec<Raw>) {
    for t in 0..m.triangles.len() {
        let [a, b, c] = m.corners(t);
        let cross = (b - a).cross(c - a);
        let area = 0.5 * cross.length();
        let at = m.centroid(t);
        let s = m.s(t);
        if area < limits.degenerate_area {
            if distinct(m.welded(t)) {
                out.push(Raw { kind: Kind::Degenerate, severity: Severity::Info, at, s, value: area, limit: limits.degenerate_area });
            }
            continue;
        }
        let n = cross * (1.0 / cross.length());
        let stored = m.vertices[m.triangles[t][0] as usize].normal;
        if stored.z <= 0.0 {
            out.push(Raw { kind: Kind::FacesDown, severity: Severity::Fail, at, s, value: stored.z.min(n.z), limit: 0.0 });
        } else if n.dot(stored) <= 0.0 {
            out.push(Raw { kind: Kind::InvertedNormal, severity: Severity::Fail, at, s, value: n.z, limit: 0.0 });
        } else if n.z.abs() < limits.sliver_normal_z {
            out.push(Raw { kind: Kind::Sliver, severity: Severity::Warn, at, s, value: n.z, limit: limits.sliver_normal_z });
        }
    }
}

type Edge = (u32, u32);

struct Uses {
    triangles: Vec<u32>,
    forward: u32,
}

fn distinct(w: [u32; 3]) -> bool {
    w[0] != w[1] && w[1] != w[2] && w[0] != w[2]
}

fn edge_uses(m: &Mesh) -> HashMap<Edge, Uses> {
    let mut edges: HashMap<Edge, Uses> = HashMap::new();
    for t in 0..m.triangles.len() {
        let w = m.welded(t);
        if !distinct(w) {
            continue;
        }
        for k in 0..3 {
            let (a, b) = (w[k], w[(k + 1) % 3]);
            let e = edges.entry((a.min(b), a.max(b))).or_insert(Uses { triangles: Vec::new(), forward: 0 });
            e.triangles.push(t as u32);
            e.forward += u32::from(a < b);
        }
    }
    edges
}

fn sorted_edges(edges: &HashMap<Edge, Uses>) -> Vec<(&Edge, &Uses)> {
    let mut v: Vec<_> = edges.iter().collect();
    v.sort_by_key(|(e, _)| **e);
    v
}

fn edge_checks(m: &Mesh, edges: &HashMap<Edge, Uses>, out: &mut Vec<Raw>) {
    for (_, u) in sorted_edges(edges) {
        let t = u.triangles[0] as usize;
        if u.triangles.len() > 2 {
            out.push(Raw { kind: Kind::NonManifoldEdge, severity: Severity::Fail, at: m.centroid(t), s: m.s(t), value: u.triangles.len() as f64, limit: 2.0 });
        } else if u.triangles.len() == 2 && u.forward != 1 {
            out.push(Raw { kind: Kind::FlippedNeighbour, severity: Severity::Fail, at: m.centroid(t), s: m.s(t), value: 2.0, limit: 0.0 });
        }
    }
}

fn components(m: &Mesh, edges: &HashMap<Edge, Uses>) -> Vec<Vec<usize>> {
    let mut parent: Vec<usize> = (0..m.triangles.len()).collect();
    fn root(parent: &mut [usize], mut i: usize) -> usize {
        while parent[i] != i {
            parent[i] = parent[parent[i]];
            i = parent[i];
        }
        i
    }
    for (_, u) in sorted_edges(edges) {
        for pair in u.triangles.windows(2) {
            let (a, b) = (root(&mut parent, pair[0] as usize), root(&mut parent, pair[1] as usize));
            if a != b {
                parent[a.max(b)] = a.min(b);
            }
        }
    }
    let mut groups: Vec<Vec<usize>> = vec![Vec::new(); m.triangles.len()];
    for t in (0..m.triangles.len()).filter(|&t| distinct(m.welded(t))) {
        let r = root(&mut parent, t);
        groups[r].push(t);
    }
    groups
}

fn islands(m: &Mesh, edges: &HashMap<Edge, Uses>, limits: &Limits, out: &mut Vec<Raw>) {
    let groups = components(m, edges);
    let pieces = groups.iter().filter(|g| !g.is_empty()).count();
    if pieces < 2 {
        return;
    }
    for g in groups.iter().filter(|g| !g.is_empty() && g.len() < limits.island_triangles) {
        let at = g.iter().map(|&t| m.centroid(t)).fold(Vec3::ZERO, |a, b| a + b) * (1.0 / g.len() as f64);
        out.push(Raw { kind: Kind::Island, severity: Severity::Warn, at, s: m.s(g[0]), value: g.len() as f64, limit: limits.island_triangles as f64 });
    }
}

fn plan_distance_to_segment(p: Vec3, a: Vec3, b: Vec3) -> (f64, f64) {
    let (dx, dy) = (b.x - a.x, b.y - a.y);
    let len2 = dx * dx + dy * dy;
    let u = if len2 > 0.0 { (((p.x - a.x) * dx + (p.y - a.y) * dy) / len2).clamp(0.0, 1.0) } else { 0.0 };
    let (qx, qy, qz) = (a.x + u * dx, a.y + u * dy, a.z + u * (b.z - a.z));
    ((p.x - qx).phypot(p.y - qy), p.z - qz)
}

fn nearest_in_plan(p: Vec3, a: Vec3, b: Vec3) -> (f64, f64) {
    let (dx, dy) = (b.x - a.x, b.y - a.y);
    let len2 = dx * dx + dy * dy;
    let u = if len2 > 0.0 { (((p.x - a.x) * dx + (p.y - a.y) * dy) / len2).clamp(0.0, 1.0) } else { 0.0 };
    (a.x + u * dx, a.y + u * dy)
}

struct Footprints {
    cell: f64,
    bins: HashMap<(i64, i64), Vec<u32>>,
}

impl Footprints {
    fn new(m: &Mesh, cell: f64) -> Self {
        let mut bins: HashMap<(i64, i64), Vec<u32>> = HashMap::new();
        for t in 0..m.triangles.len() {
            let p = m.corners(t);
            let lo = ((p.iter().map(|q| q.x).fold(f64::MAX, f64::min) / cell).floor() as i64, (p.iter().map(|q| q.y).fold(f64::MAX, f64::min) / cell).floor() as i64);
            let hi = ((p.iter().map(|q| q.x).fold(f64::MIN, f64::max) / cell).floor() as i64, (p.iter().map(|q| q.y).fold(f64::MIN, f64::max) / cell).floor() as i64);
            for x in lo.0..=hi.0 {
                for y in lo.1..=hi.1 {
                    bins.entry((x, y)).or_default().push(t as u32);
                }
            }
        }
        Self { cell, bins }
    }

    fn drawn_at(&self, m: &Mesh, x: f64, y: f64) -> bool {
        let key = ((x / self.cell).floor() as i64, (y / self.cell).floor() as i64);
        self.bins.get(&key).is_some_and(|list| {
            list.iter().any(|&t| {
                let [a, b, c] = m.corners(t as usize);
                let det = (b.y - c.y) * (a.x - c.x) + (c.x - b.x) * (a.y - c.y);
                if det.abs() < 1e-12 {
                    return false;
                }
                let w0 = ((b.y - c.y) * (x - c.x) + (c.x - b.x) * (y - c.y)) / det;
                let w1 = ((c.y - a.y) * (x - c.x) + (a.x - c.x) * (y - c.y)) / det;
                w0 >= -1e-9 && w1 >= -1e-9 && 1.0 - w0 - w1 >= -1e-9
            })
        })
    }
}

fn cracks(m: &Mesh, edges: &HashMap<Edge, Uses>, limits: &Limits, covered: &impl Fn(Vec3) -> bool, out: &mut Vec<Raw>) {
    let open: Vec<(Edge, usize)> = sorted_edges(edges).into_iter().filter(|(_, u)| u.triangles.len() == 1).map(|(e, u)| (*e, u.triangles[0] as usize)).collect();
    if open.is_empty() {
        return;
    }
    let mut position: HashMap<u32, Vec3> = HashMap::new();
    for (k, v) in m.vertices.iter().enumerate() {
        position.entry(m.weld[k]).or_insert(v.position);
    }
    let cell = limits.crack_gap.max(0.25);
    let key = |x: f64, y: f64| ((x / cell).floor() as i64, (y / cell).floor() as i64);
    let mut grid: HashMap<(i64, i64), Vec<usize>> = HashMap::new();
    for (i, (e, _)) in open.iter().enumerate() {
        let (a, b) = (position[&e.0], position[&e.1]);
        let (lo, hi) = (key(a.x.min(b.x) - limits.crack_gap, a.y.min(b.y) - limits.crack_gap), key(a.x.max(b.x) + limits.crack_gap, a.y.max(b.y) + limits.crack_gap));
        for x in lo.0..=hi.0 {
            for y in lo.1..=hi.1 {
                grid.entry((x, y)).or_default().push(i);
            }
        }
    }
    let mut along: HashMap<u32, Vec<u32>> = HashMap::new();
    for (e, _) in &open {
        along.entry(e.0).or_default().push(e.1);
        along.entry(e.1).or_default().push(e.0);
    }
    let drawn = Footprints::new(m, 1.0);
    let mut vertices: Vec<(u32, usize)> = open.iter().flat_map(|(e, t)| [(e.0, *t), (e.1, *t)]).collect();
    vertices.sort_unstable();
    vertices.dedup_by_key(|(v, _)| *v);
    for (v, t) in vertices {
        let p = position[&v];
        let Some(near) = grid.get(&key(p.x, p.y)) else { continue };
        let mut best: Option<f64> = None;
        for &i in near {
            let (e, _) = open[i];
            if e.0 == v || e.1 == v || along[&v].iter().any(|&w| w == e.0 || w == e.1) {
                continue;
            }
            let (plan, dz) = plan_distance_to_segment(p, position[&e.0], position[&e.1]);
            let (qx, qy) = nearest_in_plan(p, position[&e.0], position[&e.1]);
            if plan < limits.crack_gap && (plan <= limits.weld || !drawn.drawn_at(m, 0.5 * (p.x + qx), 0.5 * (p.y + qy))) {
                let gap = plan.phypot(dz);
                if gap > limits.weld && best.is_none_or(|b| gap > b) {
                    best = Some(gap);
                }
            }
        }
        if let Some(gap) = best {
            let severity = if covered(p) {
                Severity::Info
            } else if gap >= limits.crack_fail {
                Severity::Fail
            } else {
                Severity::Warn
            };
            out.push(Raw { kind: Kind::Crack, severity, at: p, s: m.s(t), value: gap, limit: limits.crack_fail });
        }
    }
}

fn clip(subject: &[(f64, f64)], tri: [(f64, f64); 3]) -> Vec<(f64, f64)> {
    let orient = (tri[1].0 - tri[0].0) * (tri[2].1 - tri[0].1) - (tri[1].1 - tri[0].1) * (tri[2].0 - tri[0].0);
    let sign = orient.signum();
    let mut poly = subject.to_vec();
    for k in 0..3 {
        let (a, b) = (tri[k], tri[(k + 1) % 3]);
        let side = |p: (f64, f64)| sign * ((b.0 - a.0) * (p.1 - a.1) - (b.1 - a.1) * (p.0 - a.0));
        let mut next = Vec::with_capacity(poly.len() + 1);
        for i in 0..poly.len() {
            let (p, q) = (poly[i], poly[(i + 1) % poly.len()]);
            let (sp, sq) = (side(p), side(q));
            if sp >= 0.0 {
                next.push(p);
            }
            if (sp >= 0.0) != (sq >= 0.0) {
                let u = sp / (sp - sq);
                next.push((p.0 + u * (q.0 - p.0), p.1 + u * (q.1 - p.1)));
            }
        }
        poly = next;
        if poly.is_empty() {
            break;
        }
    }
    poly
}

fn area_and_centroid(poly: &[(f64, f64)]) -> (f64, (f64, f64)) {
    let (mut a, mut cx, mut cy) = (0.0, 0.0, 0.0);
    for i in 0..poly.len() {
        let (p, q) = (poly[i], poly[(i + 1) % poly.len()]);
        let c = p.0 * q.1 - q.0 * p.1;
        a += c;
        cx += (p.0 + q.0) * c;
        cy += (p.1 + q.1) * c;
    }
    if a.abs() < 1e-15 {
        return (0.0, poly.first().copied().unwrap_or((0.0, 0.0)));
    }
    (0.5 * a.abs(), (cx / (3.0 * a), cy / (3.0 * a)))
}

fn height_in(tri: [Vec3; 3], x: f64, y: f64) -> Option<f64> {
    let [a, b, c] = tri;
    let det = (b.y - c.y) * (a.x - c.x) + (c.x - b.x) * (a.y - c.y);
    if det.abs() < 1e-12 {
        return None;
    }
    let w0 = ((b.y - c.y) * (x - c.x) + (c.x - b.x) * (y - c.y)) / det;
    let w1 = ((c.y - a.y) * (x - c.x) + (a.x - c.x) * (y - c.y)) / det;
    Some(w0 * a.z + w1 * b.z + (1.0 - w0 - w1) * c.z)
}

fn looks_alike(a: Material, b: Material) -> bool {
    let paved = |m: Material| matches!(m, Material::Asphalt | Material::Line | Material::RunoffAsphalt);
    a == b || (paved(a) && paved(b))
}

fn overlaps(m: &Mesh, limits: &Limits, out: &mut Vec<Raw>) {
    for (ta, tb, at, apart) in overlap_pairs(m, limits) {
        let material = |t: usize| m.vertices[m.triangles[t][0] as usize].material;
        let severity = if looks_alike(material(ta), material(tb)) { Severity::Info } else { Severity::Fail };
        out.push(Raw { kind: Kind::Overlap, severity, at, s: m.s(ta), value: apart, limit: limits.overlap_height });
    }
}

fn overlap_pairs(m: &Mesh, limits: &Limits) -> Vec<(usize, usize, Vec3, f64)> {
    let cell = 2.0;
    let key = |x: f64, y: f64| ((x / cell).floor() as i64, (y / cell).floor() as i64);
    let bbox = |t: usize| {
        let p = m.corners(t);
        let lo = (p.iter().map(|q| q.x).fold(f64::MAX, f64::min), p.iter().map(|q| q.y).fold(f64::MAX, f64::min));
        let hi = (p.iter().map(|q| q.x).fold(f64::MIN, f64::max), p.iter().map(|q| q.y).fold(f64::MIN, f64::max));
        (lo, hi)
    };
    let usable: Vec<bool> = (0..m.triangles.len())
        .map(|t| {
            let [a, b, c] = m.corners(t);
            let n = (b - a).cross(c - a);
            n.length() > 2.0 * limits.degenerate_area && n.z.abs() > limits.sliver_normal_z * n.length()
        })
        .collect();
    let mut grid: HashMap<(i64, i64), Vec<u32>> = HashMap::new();
    for t in (0..m.triangles.len()).filter(|&t| usable[t]) {
        let (lo, hi) = bbox(t);
        let (a, b) = (key(lo.0, lo.1), key(hi.0, hi.1));
        for x in a.0..=b.0 {
            for y in a.1..=b.1 {
                grid.entry((x, y)).or_default().push(t as u32);
            }
        }
    }
    let mut cells: Vec<_> = grid.into_iter().collect();
    cells.sort_unstable_by_key(|(k, _)| *k);
    let mut found: Vec<(usize, usize, Vec3, f64)> = Vec::new();
    for (k, list) in &cells {
        for (i, &ta) in list.iter().enumerate() {
            let (ta, wa) = (ta as usize, m.welded(ta as usize));
            let (la, ha) = bbox(ta);
            for &tb in &list[i + 1..] {
                let tb = tb as usize;
                let wb = m.welded(tb);
                if wa.iter().any(|v| wb.contains(v)) {
                    continue;
                }
                let (lb, hb) = bbox(tb);
                let (lo, hi) = ((la.0.max(lb.0), la.1.max(lb.1)), (ha.0.min(hb.0), ha.1.min(hb.1)));
                if lo.0 >= hi.0 || lo.1 >= hi.1 || key(lo.0, lo.1) != *k {
                    continue;
                }
                let (pa, pb) = (m.corners(ta), m.corners(tb));
                let poly = clip(&pa.map(|p| (p.x, p.y)), pb.map(|p| (p.x, p.y)));
                if poly.len() < 3 {
                    continue;
                }
                let (area, (cx, cy)) = area_and_centroid(&poly);
                if area < limits.overlap_area {
                    continue;
                }
                let (Some(za), Some(zb)) = (height_in(pa, cx, cy), height_in(pb, cx, cy)) else { continue };
                let apart = (za - zb).abs();
                if apart < limits.overlap_height {
                    found.push((ta, tb, Vec3::new(cx, cy, za.max(zb)), apart));
                }
            }
        }
    }
    found.sort_by_key(|f| (f.0, f.1));
    found
}

pub fn profile(stations: &[Station], limits: &Limits) -> Vec<Finding> {
    let n = stations.len();
    let mut raw = Vec::new();
    if n < 3 {
        return Vec::new();
    }
    let plan = |a: &Station, b: &Station| (b.centre.x - a.centre.x).phypot(b.centre.y - a.centre.y).max(1e-6);
    let grade = |i: usize| {
        let (a, b) = (&stations[i % n], &stations[(i + 1) % n]);
        (b.centre.z - a.centre.z) / plan(a, b)
    };
    for i in 0..n {
        let (a, b) = (&stations[i], &stations[(i + 1) % n]);
        let ds = plan(a, b);
        let checks = [
            (Kind::WidthJump, 2.0 * (b.half_width - a.half_width).abs() / ds, limits.width_rate),
            (Kind::BankJump, (b.bank - a.bank).abs().to_degrees() / ds, limits.bank_rate),
            (Kind::GradeJump, (grade(i + 1) - grade(i)).abs() / ds, limits.grade_change),
        ];
        for (kind, value, band) in checks {
            if let Some(severity) = band.judge(value) {
                raw.push(Raw { kind, severity, at: b.centre, s: Some(b.s), value, limit: band.warn });
            }
        }
    }
    cluster("profile", raw, limits.cluster)
}

pub fn surface(name: &'static str, vertices: &[RenderVertex], indices: &[u32], band: Band, reach: f64, collision: impl Fn(Vec3) -> Collision) -> (Vec<Finding>, usize) {
    let mut raw = Vec::new();
    let mut samples = 0;
    for tri in indices.as_chunks::<3>().0 {
        let [a, b, c] = [0, 1, 2].map(|k| vertices[tri[k] as usize].position);
        if (b - a).cross(c - a).z.abs() < 1e-9 {
            continue;
        }
        let points = [(a + b + c) * (1.0 / 3.0), a * (2.0 / 3.0) + (b + c) * (1.0 / 6.0), b * (2.0 / 3.0) + (a + c) * (1.0 / 6.0), c * (2.0 / 3.0) + (a + b) * (1.0 / 6.0)];
        let mut worst: Option<(f64, Vec3)> = None;
        let mut missing: Option<Vec3> = None;
        for p in points {
            match collision(p) {
                Collision::Height(z) => {
                    samples += 1;
                    let d = (p.z - z).abs();
                    if worst.is_none_or(|(w, _)| d > w) {
                        worst = Some((d, p));
                    }
                }
                Collision::Missing => {
                    samples += 1;
                    missing = Some(p);
                }
                Collision::Skip => {}
            }
        }
        let s = Some(vertices[tri[0] as usize].s).filter(|s| *s != 0.0);
        if let Some(at) = missing {
            raw.push(Raw { kind: Kind::NoCollision, severity: Severity::Fail, at, s, value: 1.0, limit: 0.0 });
        }
        if let Some((d, at)) = worst
            && let Some(severity) = band.judge(d)
        {
            raw.push(Raw { kind: Kind::SurfaceMismatch, severity, at, s, value: d, limit: band.warn });
        }
    }
    (cluster(name, raw, reach), samples)
}

fn cluster(mesh: &'static str, raw: Vec<Raw>, reach: f64) -> Vec<Finding> {
    let mut out: Vec<Finding> = Vec::new();
    let mut open: HashMap<Kind, Vec<usize>> = HashMap::new();
    for r in raw {
        let list = open.entry(r.kind).or_default();
        let near = list.iter().copied().find(|&i| {
            let f: &Finding = &out[i];
            (f.at.x - r.at.x).phypot(f.at.y - r.at.y) <= reach
        });
        match near {
            Some(i) => {
                let f = &mut out[i];
                f.count += 1;
                if (r.severity, r.value.abs()) > (f.severity, f.value.abs()) {
                    (f.severity, f.at, f.s, f.value, f.limit) = (r.severity, r.at, r.s, r.value, r.limit);
                }
            }
            None => {
                list.push(out.len());
                out.push(Finding { kind: r.kind, severity: r.severity, mesh, at: r.at, s: r.s, value: r.value, limit: r.limit, count: 1 });
            }
        }
    }
    out
}

impl Track {
    fn render_sink(&self, tri: &crate::Triangle, w: [f64; 3]) -> f64 {
        tri.v.iter().zip(w).map(|(&k, wk)| self.nodes[k as usize].render_drop * wk).sum()
    }

    fn under_pit_wall(&self, p: Vec3) -> bool {
        let at = self.locate(p, None);
        let side = usize::from(at.offset >= 0.0);
        self.pit_wall_offset(at.index)[side].is_some_and(|wall| (at.offset.abs() - wall).abs() < PIT_WALL_COVER)
    }

    pub fn validate(&self, limits: &Limits) -> Report {
        let (track_v, track_i) = self.track_render_mesh();
        let (terrain_v, terrain_i) = self.terrain_render_mesh();
        let mut findings = mesh("track", &track_v, &track_i, limits, |p| self.under_pit_wall(p));
        findings.extend(mesh("terrain", &terrain_v, &terrain_i, limits, |_| false));
        findings.extend(profile(&self.stations, limits));
        let (on_track, track_samples) = surface("track", &track_v, &track_i, limits.track_mismatch, limits.cluster, |p| match self.triangle_at(p) {
            Some((tri, w, flat)) => Collision::Height(self.felt_height(tri, w, p, flat) - self.render_sink(tri, w)),
            None => Collision::Missing,
        });
        findings.extend(on_track);
        let on_track = |x: f64, y: f64| self.triangle_at(Vec3::new(x, y, 1e6)).is_some();
        let reach = 1.5 * RENDER_TERRAIN_CELL;
        let near_track = |p: Vec3| [(0.0, 0.0), (reach, 0.0), (-reach, 0.0), (0.0, reach), (0.0, -reach)].iter().any(|&(dx, dy)| on_track(p.x + dx, p.y + dy));
        let reach = crate::terrain_mesh::TrackBlocks::build(self);
        let (off_track, terrain_samples) = surface("terrain", &terrain_v, &terrain_i, limits.terrain_mismatch, limits.terrain_cluster, |p| {
            if near_track(p) || !reach.within_reach(p.x, p.y) { Collision::Skip } else { Collision::Height(self.terrain.height(p.x, p.y)) }
        });
        findings.extend(off_track);
        findings.sort_by(|a, b| b.severity.cmp(&a.severity).then(a.kind.cmp(&b.kind)).then(a.at.x.total_cmp(&b.at.x)).then(a.at.y.total_cmp(&b.at.y)));
        Report {
            findings,
            checked: Checked {
                track_triangles: track_i.len() / 3,
                terrain_triangles: terrain_i.len() / 3,
                track_pieces: pieces(&track_v, &track_i, limits.weld),
                stations: self.stations.len(),
                surface_samples: track_samples + terrain_samples,
            },
        }
    }
}


#[cfg(test)]
mod tests;
