use apex_core::fmath::PortableMath;
use crate::{GripLimits, RacingLine, Track, TrackError};
use apex_core::math::Vec3;
use serde::Deserialize;
use std::collections::HashMap;
use std::path::Path;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum BarrierKind {
    GuardRail,
    TyreWall,
    Wall,
    PitWall,
    CatchFence,
    Fence,
}

impl BarrierKind {
    pub fn name(self) -> &'static str {
        match self {
            Self::GuardRail => "guard_rail",
            Self::TyreWall => "tyre_wall",
            Self::Wall => "wall",
            Self::PitWall => "pit_wall",
            Self::CatchFence => "catch_fence",
            Self::Fence => "fence",
        }
    }

    pub fn height(self) -> f64 {
        match self {
            Self::GuardRail => 0.8,
            Self::TyreWall => 0.95,
            Self::Wall => 1.1,
            Self::PitWall => 1.1,
            Self::CatchFence => 3.5,
            Self::Fence => 1.6,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum BuildingKind {
    #[default]
    Block,
    Grandstand,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Side {
    Left,
    Right,
}

impl Side {
    pub fn sign(self) -> f64 {
        match self {
            Self::Left => 1.0,
            Self::Right => -1.0,
        }
    }

    fn index(self) -> usize {
        match self {
            Self::Left => 1,
            Self::Right => 0,
        }
    }

    fn other(self) -> Self {
        match self {
            Self::Left => Self::Right,
            Self::Right => Self::Left,
        }
    }
}

#[derive(Debug, Clone, Default, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct SceneryFile {
    #[serde(default)]
    pub trees: Vec<[f64; 4]>,
    #[serde(default)]
    pub trackside: TracksideSettings,
    #[serde(default)]
    pub barrier: Vec<BarrierDef>,
    #[serde(default)]
    pub building: Vec<BuildingDef>,
    #[serde(default)]
    pub far: Option<crate::far::FarRef>,
    #[serde(default)]
    pub ground: Option<GroundRef>,
    #[serde(default)]
    pub pond: Vec<Pond>,
}

#[derive(Debug, Clone, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Pond {
    pub level: f64,
    pub outline: Vec<[f64; 2]>,
}

#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct GroundRef {
    pub file: String,
    pub origin: [f64; 2],
    pub cell: f64,
    pub cols: usize,
    pub rows: usize,
    #[serde(default)]
    pub region: crate::GroundRegion,
}

#[derive(Debug, Clone, PartialEq)]
pub struct GroundCover {
    pub origin: [f64; 2],
    pub cell: f64,
    pub cols: usize,
    pub rows: usize,
    pub texels: Vec<[f32; 4]>,
    pub region: crate::GroundRegion,
}

impl GroundCover {
    pub fn from_bytes(r: &GroundRef, bytes: &[u8]) -> Result<Self, String> {
        if bytes.len() != 2 * r.cols * r.rows || r.cell.is_nan() || r.cell <= 0.0 {
            return Err(format!("ground cover {}: {} bytes for {} x {} texels (need {})", r.file, bytes.len(), r.cols, r.rows, 2 * r.cols * r.rows));
        }
        let q = |v: u8| f32::from(v) / 15.0;
        let texels = bytes.as_chunks::<2>().0.iter().map(|b| [q(b[0] & 15), q(b[0] >> 4), q(b[1] & 15), q(b[1] >> 4)]).collect();
        Ok(Self { origin: r.origin, cell: r.cell, cols: r.cols, rows: r.rows, texels, region: r.region })
    }

    pub fn at(&self, x: f64, y: f64) -> [f32; 4] {
        let (fx, fy) = ((x - self.origin[0]) / self.cell, (y - self.origin[1]) / self.cell);
        if self.cols < 2 || self.rows < 2 || fx < 0.0 || fy < 0.0 || fx > (self.cols - 1) as f64 || fy > (self.rows - 1) as f64 {
            return [0.0; 4];
        }
        let (c, r) = ((fx.floor() as usize).min(self.cols - 2), (fy.floor() as usize).min(self.rows - 2));
        let (u, v) = ((fx - c as f64) as f32, (fy - r as f64) as f32);
        let t = |c: usize, r: usize| self.texels[r * self.cols + c];
        let (a, b, cc, d) = (t(c, r), t(c + 1, r), t(c, r + 1), t(c + 1, r + 1));
        std::array::from_fn(|k| (a[k] * (1.0 - u) + b[k] * u) * (1.0 - v) + (cc[k] * (1.0 - u) + d[k] * u) * v)
    }
}

#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct TracksideSettings {
    pub pit_side: Option<Side>,
    #[serde(default = "yes")]
    pub pits: bool,
    #[serde(default = "yes")]
    pub grandstand: bool,
    #[serde(default = "yes")]
    pub barriers: bool,
    #[serde(default = "yes")]
    pub rails: bool,
    #[serde(default = "yes")]
    pub woods: bool,
}

fn yes() -> bool {
    true
}

impl Default for TracksideSettings {
    fn default() -> Self {
        Self { pit_side: None, pits: true, grandstand: true, barriers: true, rails: true, woods: true }
    }
}

#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct BarrierDef {
    pub kind: BarrierKind,
    pub points: Vec<[f64; 2]>,
    #[serde(default = "yes")]
    pub solid: bool,
}

#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct BuildingDef {
    #[serde(default)]
    pub kind: BuildingKind,
    pub height: f64,
    pub footprint: Vec<[f64; 2]>,
    #[serde(default = "yes")]
    pub roof: bool,
    pub colour: Option<[u8; 3]>,
}

#[derive(Debug, Clone, PartialEq)]
pub struct Barrier {
    pub kind: BarrierKind,
    pub points: Vec<Vec3>,
    pub solid: bool,
}

#[derive(Debug, Clone, PartialEq)]
pub struct Building {
    pub footprint: Vec<[f64; 2]>,
    pub base: f64,
    pub top: f64,
    pub garages: Vec<usize>,
    pub colour: Option<[u8; 3]>,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Block {
    pub front: Vec3,
    pub along: Vec3,
    pub back: Vec3,
    pub length: f64,
    pub depth: f64,
    pub height: f64,
    pub roof: bool,
    pub colour: Option<[u8; 3]>,
}

impl Block {
    pub fn corners(&self) -> [Vec3; 4] {
        let h = self.along * (0.5 * self.length);
        let d = self.back * self.depth;
        [self.front - h, self.front + h, self.front + h + d, self.front - h + d]
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Tree {
    pub base: Vec3,
    pub height: f64,
    pub crown: f64,
    pub conifer: bool,
    pub seed: u32,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Placement {
    pub position: Vec3,
    pub facing: Vec3,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct BrakeBoard {
    pub at: Placement,
    pub bars: u8,
}

#[derive(Debug, Clone, PartialEq)]
pub struct Pits {
    pub lane: Vec<[Vec3; 2]>,
    pub garages: Option<Block>,
    pub side: Side,
    pub in_track: bool,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Gantry {
    pub centre: Vec3,
    pub forward: Vec3,
    pub left: Vec3,
    pub half_span: f64,
    pub clearance: f64,
}

#[derive(Debug, Clone, Default, PartialEq)]
pub struct Scenery {
    pub barriers: Vec<Barrier>,
    pub buildings: Vec<Building>,
    pub grandstands: Vec<Block>,
    pub trees: Vec<Tree>,
    pub pits: Option<Pits>,
    pub gantry: Option<Gantry>,
    pub marshal_posts: Vec<Placement>,
    pub brake_boards: Vec<BrakeBoard>,
    pub measured_trees: bool,
    pub far: Option<std::sync::Arc<crate::far::FarLand>>,
    pub ground: Option<std::sync::Arc<GroundCover>>,
    pub ponds: Vec<Pond>,
    pub region: crate::GroundRegion,
}

const BARRIER_STEP: f64 = 2.0;
const BARRIER_GAP: f64 = 1.5;
const MAPPED_CLEARANCE: f64 = 4.0;
const TYRE_WALL_RADIUS: f64 = 90.0;
const TYRE_WALL_EXTEND: f64 = 20.0;
const TYRE_WALL_DEPTH: f64 = 1.25;
const MARSHAL_SPACING: f64 = 280.0;
const MARSHAL_BEHIND: f64 = 2.5;
const MARSHAL_BARRIER_REACH: f64 = 60.0;
const PIT_WALL_HALF: f64 = 0.15;
const PIT_STRAIGHT: f64 = 1.0 / 400.0;
const PIT_BEFORE: f64 = 220.0;
const PIT_AFTER: f64 = 160.0;
const PIT_MIN_LENGTH: f64 = 90.0;
const PIT_LANE_WIDTH: f64 = 11.0;
const GARAGE_DEPTH: f64 = 14.0;
const GARAGE_HEIGHT: f64 = 5.0;
const GARAGE_REACH: f64 = 4.0;
const GARAGE_MIN: f64 = 30.0;
const STAND_LENGTH: f64 = 55.0;
const STAND_DEPTH: f64 = 11.0;
const STAND_HEIGHT: f64 = 8.5;
const GANTRY_CLEARANCE: f64 = 5.5;
const WOODS_CELL: f64 = 7.0;
const WOODS_NEAR: f64 = 18.0;
const WOODS_FAR: f64 = 420.0;

impl Scenery {
    pub fn load_file(data_dir: &Path, track_file: &str) -> Result<SceneryFile, TrackError> {
        let path = data_dir.join(scenery_path(track_file));
        match std::fs::read_to_string(&path) {
            Ok(text) => toml::from_str(&text).map_err(TrackError::Parse),
            Err(e) if e.kind() == std::io::ErrorKind::NotFound => Ok(SceneryFile::default()),
            Err(e) => Err(TrackError::Io(e)),
        }
    }

    pub fn load(data_dir: &Path, track_file: &str, track: &Track) -> Result<Self, TrackError> {
        let file = Self::load_file(data_dir, track_file)?;
        Self::build(track, &file).with_far(data_dir, track_file, &file)?.with_ground(data_dir, track_file, &file)
    }

    pub fn with_far(mut self, data_dir: &Path, track_file: &str, file: &SceneryFile) -> Result<Self, TrackError> {
        if let Some(far) = &file.far {
            let path = data_dir.join(scenery_path(track_file));
            let dir = path.parent().unwrap_or(data_dir);
            self.far = Some(std::sync::Arc::new(crate::far::FarLand::load(dir, far)?));
        }
        Ok(self)
    }

    pub fn with_ground(mut self, data_dir: &Path, track_file: &str, file: &SceneryFile) -> Result<Self, TrackError> {
        self.ground = Self::load_ground(data_dir, track_file, file)?.map(std::sync::Arc::new);
        Ok(self)
    }

    pub fn load_ground(data_dir: &Path, track_file: &str, file: &SceneryFile) -> Result<Option<GroundCover>, TrackError> {
        let Some(g) = &file.ground else { return Ok(None) };
        let path = data_dir.join(scenery_path(track_file));
        let bytes = std::fs::read(path.parent().unwrap_or(data_dir).join(&g.file)).map_err(TrackError::Io)?;
        GroundCover::from_bytes(g, &bytes).map(Some).map_err(TrackError::Invalid)
    }

    pub fn build(track: &Track, file: &SceneryFile) -> Self {
        let near = NearTrack::new(track);
        let settings = &file.trackside;
        let ground = |x: f64, y: f64| ground_height(track, x, y);
        let mut sc = Scenery::default();

        let beside_track = |p: &Vec3| {
            matches!(track.material_at(Vec3::new(p.x, p.y, 1e6)), crate::Material::Grass | crate::Material::Gravel | crate::Material::RunoffAsphalt) && near.beyond_asphalt(p.x, p.y, 1.0) >= 0.0
        };
        for def in &file.barrier {
            if def.points.len() < 2 {
                continue;
            }
            let pts: Vec<Vec3> = def.points.iter().map(|&[x, y]| Vec3::new(x, y, 0.0)).collect();
            for run in split_runs(&densify(track, &pts, 2.0), beside_track) {
                if run.len() >= 2 {
                    sc.barriers.push(Barrier { kind: def.kind, points: run, solid: def.solid });
                }
            }
        }

        let mut footprints: Vec<Vec<[f64; 2]>> = Vec::new();
        for def in &file.building {
            if def.footprint.len() < 3 || def.height.is_nan() || def.height <= 0.5 {
                continue;
            }
            let mut fp = def.footprint.clone();
            if polygon_area(&fp) < 0.0 {
                fp.reverse();
            }
            if fp.iter().any(|&[x, y]| track.on_mesh(x, y)) {
                continue;
            }
            let zs: Vec<f64> = fp.iter().map(|&[x, y]| ground(x, y)).collect();
            let base = zs.iter().copied().fold(f64::INFINITY, f64::min);
            let mean = zs.iter().sum::<f64>() / zs.len() as f64;
            match def.kind {
                BuildingKind::Block => sc.buildings.push(Building { footprint: fp.clone(), base, top: mean + def.height, garages: Vec::new(), colour: def.colour }),
                BuildingKind::Grandstand => {
                    if let Some(b) = grandstand_from_footprint(&fp, &near, base, mean + def.height - base) {
                        sc.grandstands.push(Block { roof: def.roof, colour: def.colour, ..b });
                    }
                }
            }
            footprints.push(fp);
        }

        if let Some(lane) = track.pit_lane() {
            let near_lane = lane.stations().iter().fold([f64::MAX, f64::MAX, f64::MIN, f64::MIN], |r, p| {
                let w = p.half_width + GARAGE_REACH;
                [r[0].min(p.centre.x - w), r[1].min(p.centre.y - w), r[2].max(p.centre.x + w), r[3].max(p.centre.y + w)]
            });
            let mut best: Option<(usize, Vec<usize>, f64)> = None;
            for (k, b) in sc.buildings.iter().enumerate() {
                if b.footprint.iter().any(|&[x, y]| x >= near_lane[0] && y >= near_lane[1] && x <= near_lane[2] && y <= near_lane[3]) {
                    let fronts = garage_fronts(lane, &b.footprint);
                    let n = b.footprint.len();
                    let length: f64 = fronts.iter().map(|&e| (b.footprint[(e + 1) % n][0] - b.footprint[e][0]).phypot(b.footprint[(e + 1) % n][1] - b.footprint[e][1])).sum();
                    if length > 0.0 && best.as_ref().is_none_or(|b| length > b.2) {
                        best = Some((k, fronts, length));
                    }
                }
            }
            if let Some((k, fronts, _)) = best {
                sc.buildings[k].garages = fronts;
            }
        }

        let straight = start_straight(track);
        let lane_side = track.pit_lane().map(|p| if p.side() > 0.0 { Side::Left } else { Side::Right });
        let pit_side = lane_side.or(settings.pit_side).unwrap_or_else(|| default_pit_side(track, &footprints));
        if settings.pits {
            sc.pits = match track.pit_lane() {
                Some(lane) => Some(pits_beside_lane(track, lane, pit_side, &footprints)),
                None => straight.and_then(|(from, to)| place_pits(track, from, to, pit_side, &footprints)),
            };
        }
        if settings.grandstand
            && !file.building.iter().any(|b| b.kind == BuildingKind::Grandstand)
            && let Some((from, to)) = straight
            && let Some(stand) = place_grandstand(track, from, to, pit_side.other(), &footprints)
        {
            sc.grandstands.push(stand);
        }

        if settings.barriers {
            let mapped: Vec<&Barrier> = sc.barriers.iter().filter(|b| b.kind != BarrierKind::Fence).collect();
            let mapped_grid = PointGrid::new(mapped.iter().flat_map(|b| b.points.iter().copied()), MAPPED_CLEARANCE);
            let pit_wall = match lane_side {
                Some(side) => settings.pits.then_some(PitWall::Lane(side)),
                None => straight.filter(|_| settings.pits).map(|r| PitWall::Straight(pit_side, r)),
            };
            let placed = place_barriers(track, &near, &mapped_grid, pit_wall, straight, settings.rails);
            sc.barriers.extend(placed);
        }

        sc.ponds = file.pond.iter().filter(|p| p.outline.len() >= 3 && p.level.is_finite()).cloned().collect();
        sc.region = file.ground.as_ref().map_or_else(crate::GroundRegion::default, |g| g.region);
        sc.gantry = place_gantry(track);
        sc.marshal_posts = place_marshal_posts(track, &near, &sc);
        sc.brake_boards = place_brake_boards(track, &near);

        let blocked = Blocked::new(&sc);
        if !file.trees.is_empty() {
            sc.measured_trees = true;
            for (k, &[x, y, h, r]) in file.trees.iter().enumerate() {
                if h < 1.0 || track.on_mesh(x, y) || blocked.hits(x, y, 1.0) {
                    continue;
                }
                let seed = hash2(x.to_bits() ^ (k as u64), y.to_bits()) as u32;
                sc.trees.push(Tree { base: Vec3::new(x, y, ground(x, y)), height: h, crown: r.clamp(0.8, 0.45 * h + 1.0), conifer: seed % 100 < 12, seed });
            }
        } else if settings.woods {
            sc.trees = place_woods(track, &near, &blocked);
        }
        sc
    }

    pub fn occupied(&self, x: f64, y: f64, margin: f64) -> bool {
        Blocked::new(self).hits(x, y, margin)
    }
}

pub fn scenery_path(track_file: &str) -> String {
    match track_file.strip_suffix(".toml") {
        Some(stem) => format!("{stem}.scenery.toml"),
        None => format!("{track_file}.scenery.toml"),
    }
}

pub fn ground_height(track: &Track, x: f64, y: f64) -> f64 {
    track.render_surface(Vec3::new(x, y, 1e6)).map_or_else(|| track.terrain().height(x, y), |(z, _)| z)
}

struct NearTrack<'a> {
    track: &'a Track,
    cell: f64,
    buckets: HashMap<(i64, i64), Vec<usize>>,
}

impl<'a> NearTrack<'a> {
    fn new(track: &'a Track) -> Self {
        let cell = 40.0;
        let mut buckets: HashMap<(i64, i64), Vec<usize>> = HashMap::new();
        for (i, st) in track.stations().iter().enumerate() {
            buckets.entry(((st.centre.x / cell).floor() as i64, (st.centre.y / cell).floor() as i64)).or_default().push(i);
        }
        Self { track, cell, buckets }
    }

    fn nearest(&self, x: f64, y: f64, reach: f64) -> Option<(usize, f64)> {
        let r = (reach / self.cell).ceil() as i64;
        let (kx, ky) = ((x / self.cell).floor() as i64, (y / self.cell).floor() as i64);
        let st = self.track.stations();
        let mut best: Option<(usize, f64)> = None;
        for bx in kx - r..=kx + r {
            for by in ky - r..=ky + r {
                for &i in self.buckets.get(&(bx, by)).into_iter().flatten() {
                    let d = (st[i].centre.x - x).phypot(st[i].centre.y - y);
                    if d <= reach && best.is_none_or(|b| d < b.1) {
                        best = Some((i, d));
                    }
                }
            }
        }
        best
    }

    fn beyond_asphalt(&self, x: f64, y: f64, reach: f64) -> f64 {
        match self.nearest(x, y, reach + 20.0) {
            Some((i, d)) => {
                let st = self.track.stations()[i];
                (d - st.half_width * st.bank.pcos()).min(reach)
            }
            None => reach,
        }
    }

    fn clearance(&self, x: f64, y: f64, reach: f64) -> f64 {
        match self.nearest(x, y, reach + 20.0) {
            Some((i, d)) => {
                let kerb = self.track.kerb_strip(i);
                (d - self.track.stations()[i].half_width - kerb[0].max(kerb[1])).min(reach)
            }
            None => reach,
        }
    }
}

struct PointGrid {
    cell: f64,
    buckets: HashMap<(i64, i64), Vec<Vec3>>,
}

impl PointGrid {
    fn new(points: impl Iterator<Item = Vec3>, cell: f64) -> Self {
        let mut buckets: HashMap<(i64, i64), Vec<Vec3>> = HashMap::new();
        for p in points {
            buckets.entry(((p.x / cell).floor() as i64, (p.y / cell).floor() as i64)).or_default().push(p);
        }
        Self { cell, buckets }
    }

    fn any_within(&self, x: f64, y: f64, r: f64) -> bool {
        let (kx, ky) = ((x / self.cell).floor() as i64, (y / self.cell).floor() as i64);
        let k = (r / self.cell).ceil() as i64;
        (kx - k..=kx + k).any(|bx| {
            (ky - k..=ky + k).any(|by| self.buckets.get(&(bx, by)).is_some_and(|ps| ps.iter().any(|p| (p.x - x).phypot(p.y - y) <= r)))
        })
    }
}

struct Blocked {
    polygons: Vec<(Vec<[f64; 2]>, [f64; 4])>,
}

impl Blocked {
    fn new(sc: &Scenery) -> Self {
        let mut polygons: Vec<Vec<[f64; 2]>> = sc.buildings.iter().map(|b| b.footprint.clone()).collect();
        let block = |b: &Block| b.corners().map(|c| [c.x, c.y]).to_vec();
        polygons.extend(sc.grandstands.iter().map(block));
        if let Some(p) = &sc.pits {
            polygons.extend(p.garages.iter().map(block));
            for w in p.lane.windows(2) {
                polygons.push([w[0][0], w[0][1], w[1][1], w[1][0]].map(|c| [c.x, c.y]).to_vec());
            }
        }
        let polygons = polygons
            .into_iter()
            .map(|p| {
                let b = p.iter().fold([f64::MAX, f64::MAX, f64::MIN, f64::MIN], |b, q| [b[0].min(q[0]), b[1].min(q[1]), b[2].max(q[0]), b[3].max(q[1])]);
                (p, b)
            })
            .collect();
        Self { polygons }
    }

    fn hits(&self, x: f64, y: f64, margin: f64) -> bool {
        self.polygons.iter().any(|(p, b)| {
            x >= b[0] - margin && x <= b[2] + margin && y >= b[1] - margin && y <= b[3] + margin && (point_in_polygon(p, x, y) || distance_to_polygon(p, x, y) < margin)
        })
    }
}

pub const POND_DRAWN_TOLERANCE: f64 = 1.0;

pub fn drawn_pond_outline(outline: &[[f64; 2]]) -> Vec<[f64; 2]> {
    simplify_ring(outline, POND_DRAWN_TOLERANCE)
}

pub fn simplify_ring(ring: &[[f64; 2]], tolerance: f64) -> Vec<[f64; 2]> {
    let Some(&first) = ring.first() else { return Vec::new() };
    let far = (0..ring.len()).max_by(|&a, &b| dist2(ring[a], first).total_cmp(&dist2(ring[b], first))).unwrap_or(0);
    let mut out = simplify_line(&ring[..=far], tolerance);
    let back: Vec<[f64; 2]> = ring[far..].iter().copied().chain([first]).collect();
    out.extend(simplify_line(&back, tolerance).into_iter().skip(1));
    out.pop();
    out
}

fn dist2(a: [f64; 2], b: [f64; 2]) -> f64 {
    (a[0] - b[0]).powi(2) + (a[1] - b[1]).powi(2)
}

fn simplify_line(p: &[[f64; 2]], tolerance: f64) -> Vec<[f64; 2]> {
    if p.len() < 3 {
        return p.to_vec();
    }
    let mut keep = vec![false; p.len()];
    keep[0] = true;
    keep[p.len() - 1] = true;
    let mut stack = vec![(0, p.len() - 1)];
    while let Some((a, b)) = stack.pop() {
        let (pa, pb) = (p[a], p[b]);
        let (dx, dy) = (pb[0] - pa[0], pb[1] - pa[1]);
        let len = dx.phypot(dy).max(1e-9);
        let (mut worst, mut at) = (0.0, a);
        for (k, q) in p.iter().enumerate().take(b).skip(a + 1) {
            let d = ((q[0] - pa[0]) * dy - (q[1] - pa[1]) * dx).abs() / len;
            if d > worst {
                worst = d;
                at = k;
            }
        }
        if worst > tolerance {
            keep[at] = true;
            stack.push((a, at));
            stack.push((at, b));
        }
    }
    p.iter().zip(keep).filter(|(_, k)| *k).map(|(q, _)| *q).collect()
}

pub fn polygon_area(p: &[[f64; 2]]) -> f64 {
    let n = p.len();
    0.5 * (0..n).map(|i| p[i][0] * p[(i + 1) % n][1] - p[(i + 1) % n][0] * p[i][1]).sum::<f64>()
}

pub fn point_in_polygon(p: &[[f64; 2]], x: f64, y: f64) -> bool {
    let n = p.len();
    let mut inside = false;
    let mut j = n - 1;
    for i in 0..n {
        let (a, b) = (p[i], p[j]);
        if (a[1] > y) != (b[1] > y) && x < (b[0] - a[0]) * (y - a[1]) / (b[1] - a[1]) + a[0] {
            inside = !inside;
        }
        j = i;
    }
    inside
}

pub fn distance_to_polygon(p: &[[f64; 2]], x: f64, y: f64) -> f64 {
    let n = p.len();
    (0..n)
        .map(|i| {
            let (a, b) = (p[i], p[(i + 1) % n]);
            let (dx, dy) = (b[0] - a[0], b[1] - a[1]);
            let t = (((x - a[0]) * dx + (y - a[1]) * dy) / (dx * dx + dy * dy).max(1e-12)).clamp(0.0, 1.0);
            (a[0] + t * dx - x).phypot(a[1] + t * dy - y)
        })
        .fold(f64::INFINITY, f64::min)
}

pub fn min_area_rect(points: &[[f64; 2]]) -> Option<([f64; 2], [f64; 2], [f64; 2])> {
    let hull = convex_hull(points);
    if hull.len() < 3 {
        return None;
    }
    type Candidate = (f64, [f64; 2], [f64; 2], [f64; 2]);
    let mut best: Option<Candidate> = None;
    for i in 0..hull.len() {
        let (a, b) = (hull[i], hull[(i + 1) % hull.len()]);
        let len = (b[0] - a[0]).phypot(b[1] - a[1]);
        if len < 1e-9 {
            continue;
        }
        let u = [(b[0] - a[0]) / len, (b[1] - a[1]) / len];
        let v = [-u[1], u[0]];
        let (mut lo, mut hi) = ([f64::MAX; 2], [f64::MIN; 2]);
        for q in &hull {
            let (s, t) = (q[0] * u[0] + q[1] * u[1], q[0] * v[0] + q[1] * v[1]);
            lo = [lo[0].min(s), lo[1].min(t)];
            hi = [hi[0].max(s), hi[1].max(t)];
        }
        let area = (hi[0] - lo[0]) * (hi[1] - lo[1]);
        if best.is_none_or(|b| area < b.0) {
            let (cs, ct) = (0.5 * (lo[0] + hi[0]), 0.5 * (lo[1] + hi[1]));
            best = Some((area, [cs * u[0] + ct * v[0], cs * u[1] + ct * v[1]], u, [0.5 * (hi[0] - lo[0]), 0.5 * (hi[1] - lo[1])]));
        }
    }
    best.map(|(_, c, u, h)| (c, u, h))
}

pub fn convex_hull(points: &[[f64; 2]]) -> Vec<[f64; 2]> {
    let mut p: Vec<[f64; 2]> = points.to_vec();
    p.sort_by(|a, b| a[0].total_cmp(&b[0]).then(a[1].total_cmp(&b[1])));
    p.dedup();
    if p.len() < 3 {
        return p;
    }
    let cross = |o: [f64; 2], a: [f64; 2], b: [f64; 2]| (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0]);
    let mut hull: Vec<[f64; 2]> = Vec::with_capacity(2 * p.len());
    for pass in 0..2 {
        let start = hull.len();
        let iter: Box<dyn Iterator<Item = &[f64; 2]>> = if pass == 0 { Box::new(p.iter()) } else { Box::new(p.iter().rev()) };
        for &q in iter {
            while hull.len() >= start + 2 && cross(hull[hull.len() - 2], hull[hull.len() - 1], q) <= 0.0 {
                hull.pop();
            }
            hull.push(q);
        }
        hull.pop();
    }
    hull
}

fn garage_fronts(lane: &crate::PitLane, fp: &[[f64; 2]]) -> Vec<usize> {
    let st = lane.stations();
    let on_lane = |x: f64, y: f64| {
        st.iter().any(|p| {
            let (dx, dy) = (x - p.centre.x, y - p.centre.y);
            (dx * p.tangent.x + dy * p.tangent.y).abs() <= 1.5 && (dx * p.left.x + dy * p.left.y).abs() <= p.half_width
        })
    };
    let n = fp.len();
    let mut fronts = Vec::new();
    let mut length = 0.0;
    for k in 0..n {
        let (a, b) = (fp[k], fp[(k + 1) % n]);
        let (dx, dy) = (b[0] - a[0], b[1] - a[1]);
        let len = dx.phypot(dy);
        if len < 3.0 {
            continue;
        }
        let out = [dy / len, -dx / len];
        let faces = [0.25, 0.5, 0.75].iter().filter(|&&t| {
            let (x, y) = (a[0] + dx * t, a[1] + dy * t);
            (1..=(GARAGE_REACH as usize)).any(|d| on_lane(x + out[0] * d as f64, y + out[1] * d as f64))
        });
        if faces.count() >= 2 {
            fronts.push(k);
            length += len;
        }
    }
    if length >= GARAGE_MIN { fronts } else { Vec::new() }
}

fn grandstand_from_footprint(fp: &[[f64; 2]], near: &NearTrack, base: f64, height: f64) -> Option<Block> {
    let (c, u, h) = min_area_rect(fp)?;
    let (u, h) = if h[0] >= h[1] { (u, h) } else { ([-u[1], u[0]], [h[1], h[0]]) };
    let v = [-u[1], u[0]];
    let (i, _) = near.nearest(c[0], c[1], 400.0)?;
    let st = near.track.stations()[i];
    let to_track = [st.centre.x - c[0], st.centre.y - c[1]];
    let toward_centre = if v[0] * to_track[0] + v[1] * to_track[1] > 0.0 { [-v[0], -v[1]] } else { v };
    let front_of = |back: [f64; 2]| [c[0] - back[0] * h[1], c[1] - back[1] * h[1]];
    let faces_its_nearest = |back: [f64; 2]| {
        let front = front_of(back);
        near.nearest(front[0], front[1], 500.0).is_some_and(|(k, _)| {
            let st = near.track.stations()[k];
            (front[0] - st.centre.x) * back[0] + (front[1] - st.centre.y) * back[1] > 0.0
        })
    };
    let turned = [-toward_centre[0], -toward_centre[1]];
    let back = if !faces_its_nearest(toward_centre) && faces_its_nearest(turned) { turned } else { toward_centre };
    let front = front_of(back);
    Some(Block {
        front: Vec3::new(front[0], front[1], base),
        along: Vec3::new(u[0], u[1], 0.0),
        back: Vec3::new(back[0], back[1], 0.0),
        length: 2.0 * h[0],
        depth: 2.0 * h[1],
        height: height.max(3.0),
        roof: true,
        colour: None,
    })
}

fn split_runs(points: &[Vec3], keep: impl Fn(&Vec3) -> bool) -> Vec<Vec<Vec3>> {
    let mut runs = vec![Vec::new()];
    for p in points {
        if keep(p) {
            runs.last_mut().expect("never empty").push(*p);
        } else if !runs.last().expect("never empty").is_empty() {
            runs.push(Vec::new());
        }
    }
    runs.retain(|r| !r.is_empty());
    runs
}

fn densify(track: &Track, points: &[Vec3], step: f64) -> Vec<Vec3> {
    let mut out = vec![Vec3::new(points[0].x, points[0].y, ground_height(track, points[0].x, points[0].y))];
    for w in points.windows(2) {
        let d = (w[1].x - w[0].x).phypot(w[1].y - w[0].y);
        let k = (d / step).ceil().max(1.0) as usize;
        for j in 1..=k {
            let t = j as f64 / k as f64;
            let (x, y) = (w[0].x + (w[1].x - w[0].x) * t, w[0].y + (w[1].y - w[0].y) * t);
            out.push(Vec3::new(x, y, ground_height(track, x, y)));
        }
    }
    out
}

fn start_straight(track: &Track) -> Option<(f64, f64)> {
    let st = track.stations();
    let ds = track.length() / st.len() as f64;
    let k = (10.0 / ds).round() as isize;
    let straight = |s: f64| {
        let i = track.station_index(s) as isize;
        let n = st.len() as isize;
        let c: f64 = (-k..=k).map(|d| st[(i + d).rem_euclid(n) as usize].curvature).sum::<f64>() / (2 * k + 1) as f64;
        c.abs() < PIT_STRAIGHT
    };
    let mut best: Option<(f64, f64)> = None;
    let mut run: Option<f64> = None;
    let mut s = -PIT_BEFORE;
    while s <= PIT_AFTER + 1e-9 {
        match (straight(s), run) {
            (true, None) => run = Some(s),
            (false, Some(a)) => {
                if best.is_none_or(|b| s - ds - a > b.1 - b.0) {
                    best = Some((a, s - ds));
                }
                run = None;
            }
            _ => {}
        }
        s += ds;
    }
    if let Some(a) = run
        && best.is_none_or(|b| PIT_AFTER - a > b.1 - b.0)
    {
        best = Some((a, PIT_AFTER));
    }
    best.filter(|(a, b)| b - a >= PIT_MIN_LENGTH)
}

fn default_pit_side(track: &Track, footprints: &[Vec<[f64; 2]>]) -> Side {
    let st0 = track.stations()[0];
    let mut area = [0.0; 2];
    for fp in footprints {
        let n = fp.len() as f64;
        let c = fp.iter().fold([0.0, 0.0], |a, p| [a[0] + p[0] / n, a[1] + p[1] / n]);
        let d = Vec3::new(c[0] - st0.centre.x, c[1] - st0.centre.y, 0.0);
        let (along, across) = (d.dot(st0.tangent), d.dot(st0.left));
        if along.abs() < 200.0 && across.abs() < 100.0 {
            area[usize::from(across > 0.0)] += polygon_area(fp).abs();
        }
    }
    if area[0].max(area[1]) > 200.0 {
        return if area[1] > area[0] { Side::Left } else { Side::Right };
    }
    let n = track.stations().len() as f64;
    let mid = track.stations().iter().fold(Vec3::ZERO, |a, s| a + s.centre * (1.0 / n));
    if (mid - st0.centre).dot(st0.left) > 0.0 { Side::Left } else { Side::Right }
}

fn barrier_offset(track: &Track, i: usize, side: Side) -> Option<f64> {
    let st = track.stations()[i];
    let k = side.index();
    let outer = track.verge_outer(i)[k];
    let offset = if track.verge_meets_neighbour(i)[k] { outer } else { outer + BARRIER_GAP };
    let inside = (st.curvature > 0.0) == (side == Side::Left);
    if inside && st.curvature.abs() > 1e-6 && offset > 0.7 / st.curvature.abs() {
        return None;
    }
    Some(offset)
}

#[derive(Debug, Clone, Copy)]
enum PitWall {
    Lane(Side),
    Straight(Side, (f64, f64)),
}

fn place_barriers(track: &Track, near: &NearTrack, mapped: &PointGrid, pit_wall: Option<PitWall>, straight: Option<(f64, f64)>, rails: bool) -> Vec<Barrier> {
    let st = track.stations();
    let n = st.len();
    let length = track.length();
    let step = ((BARRIER_STEP / (length / n as f64)).round() as usize).max(1);
    let samples: Vec<usize> = (0..n).step_by(step).collect();
    let m = samples.len();
    let mut out = Vec::new();
    let in_range = |s: f64, (from, to): (f64, f64)| {
        let rel = if s > length / 2.0 { s - length } else { s };
        rel >= from && rel <= to
    };
    for side in [Side::Right, Side::Left] {
        let k = side.index();
        let raw: Vec<Option<f64>> = samples.iter().map(|&i| barrier_offset(track, i, side)).collect();
        let shared: Vec<bool> = samples.iter().map(|&i| track.verge_meets_neighbour(i)[k]).collect();
        let smooth: Vec<Option<f64>> = (0..m)
            .map(|j| {
                let o = raw[j]?;
                if shared[j] {
                    return Some(o);
                }
                let w: Vec<f64> = (-4isize..=4).filter_map(|d| raw[(j as isize + d).rem_euclid(m as isize) as usize]).collect();
                Some(w.iter().sum::<f64>() / w.len() as f64)
            })
            .collect();
        let pit_range = match pit_wall {
            Some(PitWall::Straight(s, r)) if s == side => Some(r),
            _ => None,
        };
        let lane_wall = matches!(pit_wall, Some(PitWall::Lane(s)) if s == side);
        let points: Vec<Option<(Vec3, BarrierKind)>> = (0..m)
            .map(|j| {
                let i = samples[j];
                let s = st[i];
                if let Some(o) = track.pit_wall_offset(i)[k].filter(|_| lane_wall) {
                    let (x, y) = (s.centre.x + s.left.x * side.sign() * o, s.centre.y + s.left.y * side.sign() * o);
                    let on_grass = [-PIT_WALL_HALF, 0.0, PIT_WALL_HALF].iter().all(|&d| track.material_at(Vec3::new(x + s.left.x * d, y + s.left.y * d, 1e6)) == crate::Material::Grass);
                    if mapped.any_within(x, y, MAPPED_CLEARANCE) || !on_grass {
                        return None;
                    }
                    return Some((Vec3::new(x, y, ground_height(track, x, y)), BarrierKind::PitWall));
                }
                let offset = smooth[j]?;
                let (x, y) = (s.centre.x + s.left.x * side.sign() * offset, s.centre.y + s.left.y * side.sign() * offset);
                if shared[j] {
                    let (_, other) = nearest_other_part(track, near, i, x, y)?;
                    if other < i {
                        return None;
                    }
                } else if track.on_mesh(x, y) || near.clearance(x, y, 10.0) < 1.0 {
                    return None;
                }
                if mapped.any_within(x, y, MAPPED_CLEARANCE) {
                    return None;
                }
                let kind = match pit_range {
                    Some(r) if in_range(s.s, r) => BarrierKind::PitWall,
                    _ => BarrierKind::GuardRail,
                };
                if !rails && kind == BarrierKind::GuardRail {
                    return None;
                }
                Some((Vec3::new(x, y, ground_height(track, x, y)), kind))
            })
            .collect();
        let start = (0..m).find(|&j| points[j].is_none() || points[(j + m - 1) % m].map(|p| p.1) != points[j].map(|p| p.1)).unwrap_or(0);
        let mut run: Vec<Vec3> = Vec::new();
        let mut kind = None;
        let flush = |run: &mut Vec<Vec3>, kind: Option<BarrierKind>, out: &mut Vec<Barrier>| {
            if let Some(kind) = kind
                && run.len() >= 3
            {
                out.push(Barrier { kind, points: std::mem::take(run), solid: true });
            }
            run.clear();
        };
        for t in 0..=m {
            let j = (start + t) % m;
            let p = if t == m { None } else { points[j] };
            match p {
                Some((q, kd)) if Some(kd) == kind => {
                    if let Some(last) = run.last()
                        && (last.x - q.x).phypot(last.y - q.y) > 4.0 * BARRIER_STEP
                    {
                        flush(&mut run, kind, &mut out);
                    }
                    run.push(q);
                }
                Some((q, kd)) => {
                    let joint = run.last().copied();
                    flush(&mut run, kind, &mut out);
                    run.extend(joint);
                    run.push(q);
                    kind = Some(kd);
                }
                None => {
                    flush(&mut run, kind, &mut out);
                    kind = None;
                }
            }
        }
        let tight: Vec<bool> = samples.iter().map(|&i| st[i].curvature.abs() > 1.0 / TYRE_WALL_RADIUS && (st[i].curvature > 0.0) != (side == Side::Left)).collect();
        let reach = (TYRE_WALL_EXTEND / (step as f64 * length / n as f64)).ceil() as isize;
        let tyres: Vec<Option<Vec3>> = (0..m)
            .map(|j| {
                let near_tight = (-reach..=reach).any(|d| tight[(j as isize + d).rem_euclid(m as isize) as usize]);
                let (_, kind) = points[j]?;
                if !near_tight || kind != BarrierKind::GuardRail || shared[j] {
                    return None;
                }
                let s = st[samples[j]];
                let o = smooth[j]? - 0.5 * TYRE_WALL_DEPTH - 0.1;
                let (x, y) = (s.centre.x + s.left.x * side.sign() * o, s.centre.y + s.left.y * side.sign() * o);
                (!track.on_mesh(x, y)).then(|| Vec3::new(x, y, ground_height(track, x, y)))
            })
            .collect();
        for r in split_runs_opt(&tyres) {
            if r.len() >= 3 {
                out.push(Barrier { kind: BarrierKind::TyreWall, points: r, solid: true });
            }
        }
        if let Some(range) = straight.filter(|_| pit_range.is_none() && !lane_wall) {
            let fence: Vec<Option<Vec3>> = (0..m)
                .map(|j| {
                    let s = st[samples[j]];
                    let (_, kind) = points[j]?;
                    if kind != BarrierKind::GuardRail || !in_range(s.s, range) {
                        return None;
                    }
                    let o = smooth[j]? + 0.6;
                    let (x, y) = (s.centre.x + s.left.x * side.sign() * o, s.centre.y + s.left.y * side.sign() * o);
                    (!track.on_mesh(x, y)).then(|| Vec3::new(x, y, ground_height(track, x, y)))
                })
                .collect();
            for r in split_runs_opt(&fence) {
                if r.len() >= 3 {
                    out.push(Barrier { kind: BarrierKind::CatchFence, points: r, solid: true });
                }
            }
        }
    }
    out
}

fn nearest_other_part(track: &Track, near: &NearTrack, i: usize, x: f64, y: f64) -> Option<(f64, usize)> {
    let st = track.stations();
    let length = track.length();
    let reach = 60.0;
    let kk = (reach / near.cell).ceil() as i64;
    let (kx, ky) = ((x / near.cell).floor() as i64, (y / near.cell).floor() as i64);
    let mut best: Option<(f64, usize)> = None;
    for bx in kx - kk..=kx + kk {
        for by in ky - kk..=ky + kk {
            for &j in near.buckets.get(&(bx, by)).into_iter().flatten() {
                let along = (st[j].s - st[i].s).abs().min(length - (st[j].s - st[i].s).abs());
                if along < 60.0 {
                    continue;
                }
                let d = (st[j].centre.x - x).phypot(st[j].centre.y - y);
                if best.is_none_or(|b| d < b.0) {
                    best = Some((d, j));
                }
            }
        }
    }
    best
}

fn split_runs_opt(points: &[Option<Vec3>]) -> Vec<Vec<Vec3>> {
    let mut runs = vec![Vec::new()];
    for p in points {
        match p {
            Some(q) => runs.last_mut().expect("never empty").push(*q),
            None if !runs.last().expect("never empty").is_empty() => runs.push(Vec::new()),
            None => {}
        }
    }
    runs.retain(|r| !r.is_empty());
    runs
}

fn clear_of(track: &Track, footprints: &[Vec<[f64; 2]>], corners: &[Vec3]) -> bool {
    let mut pts: Vec<Vec3> = Vec::new();
    for k in 0..corners.len() {
        let (a, b) = (corners[k], corners[(k + 1) % corners.len()]);
        for t in 0..8 {
            pts.push(a + (b - a) * (f64::from(t) / 8.0));
        }
    }
    let n = corners.len() as f64;
    pts.push(corners.iter().fold(Vec3::ZERO, |a, &c| a + c * (1.0 / n)));
    let quad: Vec<[f64; 2]> = corners.iter().map(|c| [c.x, c.y]).collect();
    pts.iter().all(|p| !track.on_mesh(p.x, p.y) && !footprints.iter().any(|f| point_in_polygon(f, p.x, p.y)))
        && !footprints.iter().any(|f| f.iter().any(|q| point_in_polygon(&quad, q[0], q[1])))
}

fn place_pits(track: &Track, from: f64, to: f64, side: Side, footprints: &[Vec<[f64; 2]>]) -> Option<Pits> {
    let st = track.stations();
    let k = side.index();
    let wall = |s: f64| {
        let i = track.station_index(s);
        barrier_offset(track, i, side).filter(|_| !track.verge_meets_neighbour(i)[k])
    };
    let section = |s: f64, offset: f64, width: f64| {
        let t = st[track.station_index(s)];
        let p = |o: f64| {
            let (x, y) = (t.centre.x + t.left.x * side.sign() * o, t.centre.y + t.left.y * side.sign() * o);
            Vec3::new(x, y, ground_height(track, x, y) + 0.02)
        };
        [p(offset + 0.4), p(offset + 0.4 + width)]
    };
    let ok = |s: f64, width: f64| {
        wall(s).is_some_and(|o| {
            let [a, b] = section(s, o, width);
            (0..=width.ceil() as usize).all(|k| {
                let p = a + (b - a) * (k as f64 / width.ceil());
                !track.on_mesh(p.x, p.y) && !footprints.iter().any(|f| point_in_polygon(f, p.x, p.y))
            })
        })
    };
    let step = 2.0;
    let mid = (0.5 * (from + to) / step).round() * step;
    let width = [PIT_LANE_WIDTH, 9.0, 7.5, 6.0].into_iter().find(|&w| ok(mid, w))?;
    let (mut a, mut b) = (mid, mid);
    while a - step >= from && ok(a - step, width) {
        a -= step;
    }
    while b + step <= to && ok(b + step, width) {
        b += step;
    }
    if b - a < PIT_MIN_LENGTH {
        return None;
    }
    let mut offsets: Vec<f64> = (0..=((b - a) / step) as usize).filter_map(|j| wall(a + j as f64 * step)).collect();
    offsets.sort_by(f64::total_cmp);
    let offset = offsets[offsets.len() / 2];
    let lane: Vec<[Vec3; 2]> = (0..=((b - a) / step) as usize).map(|j| section(a + j as f64 * step, offset, width)).collect();
    let ends = 25.0;
    let garages = (b - a - 2.0 * ends >= 40.0)
        .then(|| {
            let mid = 0.5 * (a + b);
            let t = st[track.station_index(mid)];
            let out = t.left * side.sign();
            let o = offset + 0.4 + width + 0.5;
            let front_xy = Vec3::new(t.centre.x + out.x * o, t.centre.y + out.y * o, 0.0);
            let mut block = Block { front: front_xy, along: t.tangent.with_z(0.0).normalized(), back: out, length: b - a - 2.0 * ends, depth: GARAGE_DEPTH, height: GARAGE_HEIGHT, roof: true, colour: None };
            let base = block.corners().iter().map(|c| track.terrain().height(c.x, c.y)).fold(f64::INFINITY, f64::min);
            block.front.z = base;
            block
        })
        .filter(|g| clear_of(track, footprints, &g.corners()));
    Some(Pits { lane, garages, side, in_track: false })
}

fn pits_beside_lane(track: &Track, lane: &crate::PitLane, side: Side, footprints: &[Vec<[f64; 2]>]) -> Pits {
    let st = lane.stations();
    let sign = side.sign();
    let edge = |k: usize, towards_lap: bool| {
        let p = &st[k];
        let o = if towards_lap { -sign } else { sign } * p.half_width;
        let (x, y) = (p.centre.x + p.left.x * o, p.centre.y + p.left.y * o);
        Vec3::new(x, y, ground_height(track, x, y))
    };
    let mut ks: Vec<usize> = (0..st.len()).step_by(2).collect();
    if ks.last() != Some(&(st.len() - 1)) {
        ks.push(st.len() - 1);
    }
    let lane_sections: Vec<[Vec3; 2]> = ks.iter().map(|&k| [edge(k, true), edge(k, false)]).collect();
    let ds = lane.length() / (st.len() - 1).max(1) as f64;
    let span = ((10.0 / ds).round() as usize).max(1);
    let walled: Vec<bool> = (0..st.len())
        .map(|k| {
            let (p, q) = (st[k.saturating_sub(span)].tangent, st[(k + span).min(st.len() - 1)].tangent);
            let turn = (p.x * q.y - p.y * q.x).patan2(p.x * q.x + p.y * q.y).abs();
            track.pit_wall_offset(st[k].lap_index)[side.index()].is_some() && turn < 2.0 * span as f64 * ds * PIT_STRAIGHT
        })
        .collect();
    let (mut best, mut start) = ((0, 0), None);
    for (k, &w) in walled.iter().chain([false].iter()).enumerate() {
        match (w, start) {
            (true, None) => start = Some(k),
            (false, Some(a)) => {
                if k - a > best.1 - best.0 {
                    best = (a, k);
                }
                start = None;
            }
            _ => {}
        }
    }
    let ends = (10.0 / ds).round() as usize;
    let (a, b) = (best.0 + ends, best.1.saturating_sub(ends + 1));
    let garages = (b > a)
        .then(|| {
            let (p, q) = (edge(a, false), edge(b, false));
            let along = Vec3::new(q.x - p.x, q.y - p.y, 0.0);
            let length = along.length();
            let along = along.try_normalize()?;
            let back = Vec3::new(-along.y, along.x, 0.0) * sign;
            let mid = Vec3::new(0.5 * (p.x + q.x), 0.5 * (p.y + q.y), 0.0);
            let reach = (a..=b).map(|k| (edge(k, false) - mid).with_z(0.0).dot(back)).fold(f64::MIN, f64::max);
            let mut block = Block { front: mid + back * (reach + crate::PIT_SKIRT + 0.2), along, back, length, depth: GARAGE_DEPTH, height: GARAGE_HEIGHT, roof: true, colour: None };
            block.front.z = block.corners().iter().map(|c| track.terrain().height(c.x, c.y)).fold(f64::INFINITY, f64::min);
            Some(block)
        })
        .flatten()
        .filter(|g| g.length >= 40.0 && clear_of(track, footprints, &g.corners()));
    Pits { lane: lane_sections, garages, side, in_track: true }
}

fn place_grandstand(track: &Track, from: f64, to: f64, side: Side, footprints: &[Vec<[f64; 2]>]) -> Option<Block> {
    let st = track.stations();
    let mid = (0.5 * STAND_LENGTH + 5.0).min(0.5 * (from + to).max(0.0) + 30.0).clamp(from + 0.5 * STAND_LENGTH, (to - 0.5 * STAND_LENGTH).max(from + 0.5 * STAND_LENGTH));
    let i = track.station_index(mid);
    if track.verge_meets_neighbour(i)[side.index()] {
        return None;
    }
    let t = st[i];
    let out = t.left * side.sign();
    let o = barrier_offset(track, i, side)? + 4.0;
    let mut block = Block {
        front: Vec3::new(t.centre.x + out.x * o, t.centre.y + out.y * o, 0.0),
        along: t.tangent.with_z(0.0).normalized(),
        back: out,
        length: STAND_LENGTH.min(to - from),
        depth: STAND_DEPTH,
        height: STAND_HEIGHT,
        roof: true,
        colour: None,
    };
    block.front.z = block.corners().iter().map(|c| track.terrain().height(c.x, c.y)).fold(f64::INFINITY, f64::min);
    clear_of(track, footprints, &block.corners()).then_some(block)
}

fn place_gantry(track: &Track) -> Option<Gantry> {
    let st = track.stations()[0];
    let half_span = track.pit_wall_offset(0).iter().flatten().fold(st.half_width + track.kerb_strip(0)[0].max(track.kerb_strip(0)[1]) + 1.2, |a, &o| a.min(o));
    let ok = |side: f64| {
        let p = st.centre + st.left * (side * half_span);
        let k = usize::from(side > 0.0);
        let on_pit_wall = track.pit_wall_offset(0)[k].is_some() && track.material_at(Vec3::new(p.x, p.y, 1e6)) == crate::Material::Grass;
        track.verge_outer(0)[k] > half_span + 0.3 || !track.on_mesh(p.x, p.y) || on_pit_wall
    };
    (ok(1.0) && ok(-1.0)).then(|| Gantry {
        centre: st.centre,
        forward: st.tangent.with_z(0.0).normalized(),
        left: st.left,
        half_span,
        clearance: GANTRY_CLEARANCE,
    })
}

fn place_marshal_posts(track: &Track, near: &NearTrack, sc: &Scenery) -> Vec<Placement> {
    let st = track.stations();
    let length = track.length();
    let count = (length / MARSHAL_SPACING).round().max(2.0) as usize;
    let blocked = Blocked::new(sc);
    let mut out = Vec::new();
    for k in 0..count {
        let s = (k as f64 + 0.5) * length / count as f64;
        let turn: f64 = (0..60).map(|j| st[track.station_index(s + 2.0 * j as f64)].curvature).sum();
        let preferred = if turn > 0.0 { Side::Right } else { Side::Left };
        for side in [preferred, preferred.other()] {
            let i = track.station_index(s);
            let Some(offset) = barrier_offset(track, i, side).filter(|_| !track.verge_meets_neighbour(i)[side.index()]) else { continue };
            let t = st[i];
            let edge = t.half_width + track.kerb_strip(i)[side.index()];
            let outward = t.left * side.sign();
            let from = t.centre + outward * edge;
            let o = match first_solid_barrier(&sc.barriers, from, outward, MARSHAL_BARRIER_REACH) {
                Some(d) => edge + d + MARSHAL_BEHIND,
                None => offset + MARSHAL_BEHIND,
            };
            let (x, y) = (t.centre.x + outward.x * o, t.centre.y + outward.y * o);
            let own = o - edge;
            let position = Vec3::new(x, y, t.centre.z);
            if track.material_at(Vec3::new(x, y, 1e6)) != crate::Material::Grass
                || near.clearance(x, y, own + 20.0) < own - 0.5
                || blocked.hits(x, y, 2.0)
                || in_front_of_a_barrier(track, near, &sc.barriers, position).is_some()
            {
                continue;
            }
            let facing = (t.left * -side.sign()).with_z(0.0).normalized();
            out.push(Placement { position: Vec3::new(x, y, ground_height(track, x, y)), facing });
            break;
        }
    }
    out
}

fn in_front_of_a_barrier(track: &Track, near: &NearTrack, barriers: &[Barrier], position: Vec3) -> Option<(f64, f64)> {
    let (i, _) = near.nearest(position.x, position.y, 500.0)?;
    let st = track.stations()[i];
    let side = if (position - st.centre).dot(st.left) > 0.0 { Side::Left } else { Side::Right };
    let from = st.centre + st.left * (side.sign() * (st.half_width + track.kerb_strip(i)[side.index()]));
    let to_post = (position - from).with_z(0.0);
    let reach = to_post.length();
    let first = first_solid_barrier(barriers, from, to_post.normalized(), reach + 30.0)?;
    (first > reach).then_some((st.s, (position - st.centre).with_z(0.0).length()))
}

fn first_solid_barrier(barriers: &[Barrier], from: Vec3, dir: Vec3, reach: f64) -> Option<f64> {
    barriers
        .iter()
        .filter(|b| b.solid)
        .flat_map(|b| b.points.windows(2))
        .filter_map(|w| ray_meets_segment(from, dir, w[0], w[1]))
        .filter(|&d| d <= reach)
        .min_by(f64::total_cmp)
}

fn ray_meets_segment(from: Vec3, dir: Vec3, a: Vec3, b: Vec3) -> Option<f64> {
    let e = [b.x - a.x, b.y - a.y];
    let denom = dir.x * e[1] - dir.y * e[0];
    if denom.abs() < 1e-12 {
        return None;
    }
    let w = [a.x - from.x, a.y - from.y];
    let along_ray = (w[0] * e[1] - w[1] * e[0]) / denom;
    let along_segment = (w[0] * dir.y - w[1] * dir.x) / denom;
    (along_ray >= 0.0 && (0.0..=1.0).contains(&along_segment)).then_some(along_ray)
}

fn place_brake_boards(track: &Track, near: &NearTrack) -> Vec<BrakeBoard> {
    let st = track.stations();
    let n = st.len();
    let line = RacingLine::centreline(track);
    let grip = GripLimits::uniform(13.0, 13.0, 7.0, 62.0, 0.0);
    let profile = line.speed_profile(&grip, |v| 150.0 / v.max(5.0), |v| 0.0005 * v * v + 0.15);
    let ds = track.length() / n as f64;
    let braking: Vec<bool> = profile.accel.iter().map(|&a| a < -3.0).collect();
    let mut out = Vec::new();
    for e in 0..n {
        if !braking[e] || braking[(e + 1) % n] {
            continue;
        }
        let mut b = e;
        let mut len = 0.0;
        while braking[(b + n - 1) % n] && len < track.length() / 2.0 {
            b = (b + n - 1) % n;
            len += ds;
        }
        let drop = profile.speed[b] - profile.speed[e];
        if len < 45.0 || drop < 12.0 {
            continue;
        }
        let mut approach = len;
        while approach < 320.0 && st[(e + n - ((approach / ds) as usize % n)) % n].curvature.abs() < 1.0 / 150.0 {
            approach += ds;
        }
        let turn: f64 = (0..40).map(|j| st[(e + j) % n].curvature).sum();
        let side = if turn > 0.0 { Side::Right } else { Side::Left };
        for (bars, d) in [(3u8, 300.0), (2, 200.0), (1, 100.0)] {
            if d > approach {
                continue;
            }
            let i = (e + n - ((d / ds).round() as usize % n)) % n;
            let t = st[i];
            let outer = track.verge_outer(i)[side.index()];
            let kerb = track.kerb_strip(i)[side.index()];
            let o = (t.half_width + kerb + 2.5).min(outer - 0.8);
            if o < t.half_width + kerb + 0.8 {
                continue;
            }
            let (x, y) = (t.centre.x + t.left.x * side.sign() * o, t.centre.y + t.left.y * side.sign() * o);
            if near.nearest(x, y, 80.0).is_some_and(|(j, _)| {
                let along = (st[j].s - t.s).abs().min(track.length() - (st[j].s - t.s).abs());
                along > 40.0
            }) {
                continue;
            }
            out.push(BrakeBoard {
                at: Placement { position: Vec3::new(x, y, ground_height(track, x, y)), facing: (-t.tangent).with_z(0.0).normalized() },
                bars,
            });
        }
    }
    out
}

fn place_woods(track: &Track, near: &NearTrack, blocked: &Blocked) -> Vec<Tree> {
    let st = track.stations();
    let (lo, hi) = st.iter().fold(((f64::MAX, f64::MAX), (f64::MIN, f64::MIN)), |(lo, hi), s| {
        ((lo.0.min(s.centre.x), lo.1.min(s.centre.y)), (hi.0.max(s.centre.x), hi.1.max(s.centre.y)))
    });
    let verge = track.definition.kerb_width + track.definition.verge_width;
    let mut trees = Vec::new();
    let (nx, ny) = (((hi.0 - lo.0 + 2.0 * WOODS_FAR) / WOODS_CELL) as i64, ((hi.1 - lo.1 + 2.0 * WOODS_FAR) / WOODS_CELL) as i64);
    for iy in 0..ny {
        for ix in 0..nx {
            let h = hash2(ix as u64, iy as u64);
            let jx = unit(h) - 0.5;
            let jy = unit(h >> 20) - 0.5;
            let x = lo.0 - WOODS_FAR + (ix as f64 + 0.5 + 0.8 * jx) * WOODS_CELL;
            let y = lo.1 - WOODS_FAR + (iy as f64 + 0.5 + 0.8 * jy) * WOODS_CELL;
            let density = value_noise(x / 140.0, y / 140.0) * 0.7 + value_noise(x / 45.0 + 17.3, y / 45.0 - 3.1) * 0.3;
            let single = unit(h >> 40) < 0.012;
            if density < 0.62 && !single {
                continue;
            }
            let clearance = near.clearance(x, y, WOODS_FAR + 50.0);
            if clearance < verge + WOODS_NEAR || clearance >= WOODS_FAR || track.on_mesh(x, y) || blocked.hits(x, y, 4.0) {
                continue;
            }
            let seed = hash2(h, 0x5eed);
            let height = 9.0 + 14.0 * unit(seed) * (0.6 + 0.4 * density.min(1.0));
            let conifer = unit(seed >> 24) < 0.15;
            let crown = if conifer { 0.22 * height } else { (0.3 + 0.12 * unit(seed >> 36)) * height };
            trees.push(Tree { base: Vec3::new(x, y, ground_height(track, x, y)), height, crown, conifer, seed: seed as u32 });
        }
    }
    trees
}

pub(crate) fn hash2(a: u64, b: u64) -> u64 {
    let mut h = a.wrapping_mul(0x9E37_79B9_7F4A_7C15) ^ b.wrapping_add(0x6A09_E667_F3BC_C909).rotate_left(29);
    h ^= h >> 31;
    h = h.wrapping_mul(0xBF58_476D_1CE4_E5B9);
    h ^= h >> 27;
    h = h.wrapping_mul(0x94D0_49BB_1331_11EB);
    h ^ (h >> 33)
}

pub(crate) fn unit(h: u64) -> f64 {
    (h & 0xFFFFF) as f64 / f64::from(0x100000)
}

pub(crate) fn value_noise(x: f64, y: f64) -> f64 {
    let (ix, iy) = (x.floor(), y.floor());
    let (fx, fy) = (x - ix, y - iy);
    let (sx, sy) = (fx * fx * (3.0 - 2.0 * fx), fy * fy * (3.0 - 2.0 * fy));
    let v = |dx: f64, dy: f64| unit(hash2((ix + dx) as i64 as u64, (iy + dy) as i64 as u64));
    let a = v(0.0, 0.0) + (v(1.0, 0.0) - v(0.0, 0.0)) * sx;
    let b = v(0.0, 1.0) + (v(1.0, 1.0) - v(0.0, 1.0)) * sx;
    a + (b - a) * sy
}

trait Horizontal {
    fn with_z(self, z: f64) -> Self;
    fn normalized(self) -> Self;
}

impl Horizontal for Vec3 {
    fn with_z(self, z: f64) -> Self {
        Vec3::new(self.x, self.y, z)
    }
    fn normalized(self) -> Self {
        self.try_normalize().unwrap_or(Vec3::X)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::path::PathBuf;

    fn data() -> PathBuf {
        PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../data")
    }

    fn zandvoort() -> Track {
        Track::load(&data(), "tracks/zandvoort.toml").unwrap()
    }

    #[test]
    fn scenery_files_sit_beside_their_tracks() {
        assert_eq!(scenery_path("tracks/zandvoort.toml"), "tracks/zandvoort.scenery.toml");
        assert_eq!(scenery_path("x"), "x.scenery.toml");
    }

    #[test]
    fn rectangles_and_hulls() {
        let square = [[0.0, 0.0], [2.0, 0.0], [2.0, 1.0], [0.0, 1.0], [1.0, 0.5]];
        assert_eq!(convex_hull(&square).len(), 4);
        assert!((polygon_area(&convex_hull(&square)) - 2.0).abs() < 1e-12, "counter-clockwise");
        let (s, c) = 0.6f64.psin_cos();
        let pts: Vec<[f64; 2]> = [[-2.0, -0.5], [2.0, -0.5], [2.0, 0.5], [-2.0, 0.5]].iter().map(|p| [10.0 + c * p[0] - s * p[1], 5.0 + s * p[0] + c * p[1]]).collect();
        let (centre, u, h) = min_area_rect(&pts).unwrap();
        assert!((centre[0] - 10.0).abs() < 1e-9 && (centre[1] - 5.0).abs() < 1e-9);
        let (long, short) = if h[0] > h[1] { (h[0], h[1]) } else { (h[1], h[0]) };
        assert!((long - 2.0).abs() < 1e-9 && (short - 0.5).abs() < 1e-9, "{h:?}");
        assert!((u[0] * u[0] + u[1] * u[1] - 1.0).abs() < 1e-12);
        assert!(point_in_polygon(&pts, 10.0, 5.0) && !point_in_polygon(&pts, 13.0, 5.0));
    }

    #[test]
    fn zandvoort_gets_placed_scenery() {
        let track = zandvoort();
        let sc = Scenery::build(&track, &SceneryFile::default());
        eprintln!("pits {:?} stands {} gantry {} posts {} boards {} trees {} barriers {:?}", sc.pits.as_ref().map(|p| (p.side, p.lane.len(), p.garages.is_some())), sc.grandstands.len(), sc.gantry.is_some(), sc.marshal_posts.len(), sc.brake_boards.len(), sc.trees.len(), sc.barriers.iter().map(|b| (b.kind, b.points.len())).collect::<Vec<_>>());
        assert!(!sc.measured_trees);
        let rails: f64 = sc.barriers.iter().filter(|b| b.kind == BarrierKind::GuardRail).map(|b| polyline_length(&b.points)).sum();
        assert!(rails > 1.4 * track.length(), "guard rails along most of both sides: {rails:.0} m");
        assert!(sc.barriers.iter().any(|b| b.kind == BarrierKind::TyreWall), "tyre walls at the tight bends");
        assert!(sc.barriers.iter().any(|b| b.kind == BarrierKind::PitWall));
        let pits = sc.pits.as_ref().expect("pits on the start straight");
        assert!(pits.garages.is_some());
        assert_eq!(sc.grandstands.len(), 1);
        assert!(sc.gantry.is_some());
        assert!(sc.marshal_posts.len() >= 5, "{}", sc.marshal_posts.len());
        assert!(sc.brake_boards.len() >= 3, "{}", sc.brake_boards.len());
        assert!(sc.brake_boards.iter().any(|b| b.bars == 3));
        assert!(sc.trees.len() > 500, "{} trees", sc.trees.len());
        check_clear_of_track(&track, &sc);
    }

    #[test]
    fn pits_follow_the_track_pit_lane() {
        let track = zandvoort();
        let sc = Scenery::build(&track, &SceneryFile::default());
        let pits = sc.pits.as_ref().expect("pits");
        assert!(pits.in_track && pits.side == Side::Right);
        let side = pits.side.index();
        let lane = track.pit_lane().unwrap();
        let near = NearTrack::new(&track);
        let mut wall = 0.0;
        for b in sc.barriers.iter().filter(|b| b.kind == BarrierKind::PitWall) {
            wall += polyline_length(&b.points);
            for p in &b.points {
                let (i, _) = near.nearest(p.x, p.y, 50.0).unwrap();
                let st = track.stations()[i];
                let o = (*p - st.centre).with_z(0.0).dot(st.left) * lane.side();
                let grass = track.material_at(Vec3::new(p.x, p.y, 1e6)) == crate::Material::Grass;
                assert!(o > track.verge_outer(i)[side] - 0.3 && grass, "wall at {o:.2} m, verge {:.2}, at {p:?}", track.verge_outer(i)[side]);
            }
        }
        assert!(wall > 250.0, "{wall:.0} m of pit wall");
        let g = pits.garages.expect("garages behind the lane");
        assert!(g.length > 100.0, "{:.0} m of garages", g.length);
        let ps = lane.stations().iter().min_by(|a, b| (a.centre - g.front).with_z(0.0).length().total_cmp(&(b.centre - g.front).with_z(0.0).length())).unwrap();
        let behind = (g.front - ps.centre).with_z(0.0).dot(g.back) - ps.half_width;
        assert!(behind > crate::PIT_SKIRT && behind < crate::PIT_SKIRT + 1.0, "garages {behind:.1} m behind the lane");
    }

    #[test]
    fn zandvoort_has_its_stands_pit_building_and_dunes() {
        let track = zandvoort();
        let sc = Scenery::load(&data(), "tracks/zandvoort.toml", &track).unwrap();
        let open: Vec<&Block> = sc.grandstands.iter().filter(|g| !g.roof).collect();
        assert!(sc.grandstands.len() >= 12 && open.len() + 1 == sc.grandstands.len(), "{} stands, {} open", sc.grandstands.len(), open.len());
        assert!(open.iter().all(|g| g.colour.is_some() && g.height > 8.0 && g.height < 25.0 && g.depth > 10.0));
        let near = NearTrack::new(&track);
        for g in &sc.grandstands {
            let back = g.front + g.back * g.depth;
            let (_, df) = near.nearest(g.front.x, g.front.y, 600.0).unwrap();
            let (_, db) = near.nearest(back.x, back.y, 600.0).unwrap();
            assert!(df < db, "a stand at {:?} faces away", g.front);
        }
        let pit: Vec<&Building> = sc.buildings.iter().filter(|b| !b.garages.is_empty()).collect();
        assert_eq!(pit.len(), 1, "one pit building");
        let fp = &pit[0].footprint;
        let fronts: f64 = pit[0].garages.iter().map(|&k| {
            let (a, b) = (fp[k], fp[(k + 1) % fp.len()]);
            (b[0] - a[0]).phypot(b[1] - a[1])
        }).sum();
        assert!(fronts > 150.0, "{fronts:.0} m of garage fronts");
        let ground = sc.ground.as_ref().expect("the ground's cover");
        let (cols, rows, origin, cell) = track.terrain().grid();
        assert_eq!((ground.cols, ground.rows), (cols, rows), "a texel a node");
        assert!((ground.origin[0] - origin.0).abs() < 1e-6 && (ground.origin[1] - origin.1).abs() < 1e-6 && (ground.cell - cell).abs() < 1e-9);
        let n = ground.texels.len() as f32;
        let mean = |q: usize| ground.texels.iter().map(|t| t[q]).sum::<f32>() / n;
        assert!(mean(1) > 0.3 && mean(0) > 0.05 && mean(0) < 0.4, "sand {:.2}, marram {:.2}", mean(0), mean(1));
    }

    #[test]
    fn ground_cover_unpacks_and_blends() {
        let r: GroundRef = toml::from_str("file = \"x\"
origin = [10.0, 20.0]
cell = 2.0
cols = 2
rows = 2
region = \"mediterranean\"").unwrap();
        let bytes = [0x0F, 0x00, 0xF0, 0x00, 0x00, 0x0F, 0x00, 0xF0];
        let g = GroundCover::from_bytes(&r, &bytes).unwrap();
        assert_eq!(g.region, crate::GroundRegion::Mediterranean);
        assert_eq!(g.at(10.0, 20.0), [1.0, 0.0, 0.0, 0.0]);
        assert_eq!(g.at(12.0, 22.0), [0.0, 0.0, 0.0, 1.0]);
        assert_eq!(g.at(11.0, 21.0), [0.25; 4]);
        assert_eq!(g.at(9.0, 20.0), [0.0; 4], "lawn outside");
        assert!(GroundCover::from_bytes(&r, &bytes[..6]).is_err());
    }

    fn polyline_length(p: &[Vec3]) -> f64 {
        p.windows(2).map(|w| (w[1].x - w[0].x).phypot(w[1].y - w[0].y)).sum()
    }

    pub(crate) fn check_clear_of_track(track: &Track, sc: &Scenery) {
        let near = NearTrack::new(track);
        let on_asphalt = |p: Vec3| near.clearance(p.x, p.y, 50.0) < 0.0;
        for b in &sc.barriers {
            assert!(b.points.len() >= 2);
            let on_asphalt = |p: Vec3| match b.kind {
                BarrierKind::PitWall => track.material_at(Vec3::new(p.x, p.y, 1e6)) != crate::Material::Grass,
                _ => !matches!(track.material_at(Vec3::new(p.x, p.y, 1e6)), crate::Material::Grass | crate::Material::Gravel | crate::Material::RunoffAsphalt) || near.beyond_asphalt(p.x, p.y, 50.0) < 0.0,
            };
            for p in &b.points {
                assert!(!on_asphalt(*p), "{:?} barrier on the track at {p:?}", b.kind);
                assert!((p.z - ground_height(track, p.x, p.y)).abs() < 1e-6, "on the ground");
            }
            for w in b.points.windows(2) {
                let mid = (w[0] + w[1]) * 0.5;
                assert!(!on_asphalt(mid), "{:?} barrier crosses the track at {mid:?}", b.kind);
            }
        }
        for t in &sc.trees {
            assert!(!track.on_mesh(t.base.x, t.base.y), "tree on the track mesh at {:?}", t.base);
            assert!(t.height > 0.0 && t.crown > 0.0);
        }
        for b in &sc.buildings {
            assert!(b.footprint.iter().all(|&[x, y]| !track.on_mesh(x, y)));
            assert!(b.top > b.base);
            assert!(polygon_area(&b.footprint) > 0.0);
        }
        let blocks = sc.grandstands.iter().chain(sc.pits.iter().filter_map(|p| p.garages.as_ref()));
        for g in blocks {
            for c in g.corners() {
                assert!(!track.on_mesh(c.x, c.y), "block corner on the track mesh at {c:?}");
            }
            let (i, _) = near.nearest(g.front.x, g.front.y, 500.0).unwrap();
            assert!((g.front - track.stations()[i].centre).with_z(0.0).dot(g.back) > 0.0);
        }
        if let Some(p) = sc.pits.as_ref().filter(|p| !p.in_track) {
            for [a, b] in &p.lane {
                assert!(!on_asphalt(*a) && !on_asphalt(*b));
            }
        }
        if let Some(g) = &sc.gantry {
            let st = track.stations()[0];
            let on_pit_wall = track.pit_wall_offset(0).iter().flatten().any(|&o| (o - g.half_span).abs() < 1e-9);
            assert!(g.half_span > st.half_width + track.kerb_strip(0)[0].max(track.kerb_strip(0)[1]) || (on_pit_wall && g.half_span > st.half_width + crate::PIT_TIGHT_STRIP), "gantry posts {:.2} m out", g.half_span);
            assert!(g.clearance >= 5.0);
        }
        for p in sc.marshal_posts.iter().chain(sc.brake_boards.iter().map(|b| &b.at)) {
            assert!(!on_asphalt(p.position), "post on the track at {:?}", p.position);
            assert!((p.facing.length() - 1.0).abs() < 1e-9);
        }
    }

    #[test]
    fn mapped_scenery_is_placed_and_kept_off_the_track() {
        let track = zandvoort();
        let st = track.stations();
        let i0 = 3300;
        let s = st[i0];
        let out = |o: f64| s.centre + s.left * o;
        let p = |v: Vec3| [v.x, v.y];
        let across = [p(out(-40.0)), p(out(40.0))];
        let rail = |i: usize| st[i].centre + st[i].left * (track.verge_outer(i)[1] + BARRIER_GAP);
        let beside: Vec<[f64; 2]> = (0..20).map(|k| p(rail(i0 - 10 + k))).collect();
        let house = [p(out(60.0)), p(out(60.0) + s.tangent * 10.0), p(out(70.0) + s.tangent * 10.0), p(out(70.0))];
        let stand = [p(out(-45.0) - s.tangent * 30.0), p(out(-45.0) + s.tangent * 30.0), p(out(-55.0) + s.tangent * 30.0), p(out(-55.0) - s.tangent * 30.0)];
        let tree = out(-80.0) + s.tangent * 40.0;
        let file = SceneryFile {
            trees: vec![[tree.x, tree.y, 15.0, 4.0], [s.centre.x, s.centre.y, 15.0, 4.0]],
            barrier: vec![
                BarrierDef { kind: BarrierKind::Fence, points: across.to_vec(), solid: true },
                BarrierDef { kind: BarrierKind::GuardRail, points: beside, solid: true },
            ],
            building: vec![
                BuildingDef { kind: BuildingKind::Block, height: 6.0, footprint: house.to_vec(), roof: true, colour: None },
                BuildingDef { kind: BuildingKind::Grandstand, height: 9.0, footprint: stand.to_vec(), roof: true, colour: None },
            ],
            trackside: TracksideSettings::default(),
            far: None,
            ground: None,
            pond: vec![
                Pond { level: 1.5, outline: vec![p(out(90.0)), p(out(90.0) + s.tangent * 20.0), p(out(110.0) + s.tangent * 20.0)] },
                Pond { level: f64::NAN, outline: vec![p(out(90.0)), p(out(95.0)), p(out(99.0))] },
                Pond { level: 1.5, outline: vec![p(out(90.0)), p(out(95.0))] },
            ],
        };
        let sc = Scenery::build(&track, &file);
        assert_eq!(sc.ponds, file.pond[..1]);
        assert_eq!(sc.region, crate::GroundRegion::Dunes);
        check_clear_of_track(&track, &sc);
        let fences: Vec<&Barrier> = sc.barriers.iter().filter(|b| b.kind == BarrierKind::Fence).collect();
        assert_eq!(fences.len(), 2, "the fence across the track is cut in two");
        assert_eq!(sc.buildings.len(), 1);
        assert!((sc.buildings[0].top - sc.buildings[0].base - 6.0).abs() < 1.0);
        assert_eq!(sc.grandstands.len(), 1, "the mapped grandstand, none placed");
        let g = sc.grandstands[0];
        assert!((g.length - 60.0).abs() < 0.1 && (g.depth - 10.0).abs() < 0.1, "{g:?}");
        assert!(sc.measured_trees && sc.trees.len() == 1, "the tree on the track is dropped");
        let mapped_mid = rail(i0);
        assert!(sc.barriers.iter().any(|b| b.kind == BarrierKind::GuardRail && b.points.len() == 20), "the mapped rail is kept");
        let placed_near = sc
            .barriers
            .iter()
            .filter(|b| b.kind == BarrierKind::GuardRail && b.points.len() > 2 && b.points.len() != 20)
            .flat_map(|b| b.points.iter())
            .any(|q| (q.x - mapped_mid.x).phypot(q.y - mapped_mid.y) < 2.0);
        assert!(!placed_near);
    }

    #[test]
    fn measured_barriers_stand_on_the_verge_and_replace_the_placed_rails() {
        let track = zandvoort();
        let st = track.stations();
        let i0 = 3300;
        let at = |i: usize, o: f64| {
            let s = st[i];
            let d = s.half_width + track.kerb_strip(i)[1] + o;
            [s.centre.x + s.left.x * d, s.centre.y + s.left.y * d]
        };
        let on_verge: Vec<[f64; 2]> = (0..20).map(|k| at(i0 - 10 + k, 2.0)).collect();
        assert!(on_verge.iter().all(|p| track.on_mesh(p[0], p[1])), "on the verge's mesh");
        let behind: Vec<[f64; 2]> = (0..20).map(|k| at(i0 - 10 + k, 2.5)).collect();
        let mut file = SceneryFile {
            barrier: vec![
                BarrierDef { kind: BarrierKind::Wall, points: on_verge, solid: true },
                BarrierDef { kind: BarrierKind::CatchFence, points: behind, solid: false },
            ],
            ..SceneryFile::default()
        };
        file.trackside.rails = false;
        let sc = Scenery::build(&track, &file);
        check_clear_of_track(&track, &sc);
        let wall: f64 = sc.barriers.iter().filter(|b| b.kind == BarrierKind::Wall).map(|b| polyline_length(&b.points)).sum();
        assert!(wall > 15.0, "the wall on the verge stands: {wall:.1} m");
        assert!(sc.barriers.iter().filter(|b| b.kind == BarrierKind::Wall).all(|b| b.solid));
        assert!(sc.barriers.iter().filter(|b| b.kind == BarrierKind::CatchFence).all(|b| !b.solid), "the fence stays loose, none placed");
        assert!(!sc.barriers.iter().any(|b| matches!(b.kind, BarrierKind::GuardRail | BarrierKind::TyreWall)), "no placed rails");
        assert!(sc.barriers.iter().any(|b| b.kind == BarrierKind::PitWall && b.solid), "the pit wall still");
        let sc = Scenery::build(&track, &SceneryFile::default());
        assert!(sc.barriers.iter().any(|b| b.kind == BarrierKind::GuardRail) && sc.barriers.iter().all(|b| b.solid));
    }

    #[test]
    fn every_library_track_has_sound_scenery() {
        let lib = crate::TrackLibrary::load(&data()).expect("library");
        for t in &lib.tracks {
            let track = Track::load(&data(), &t.file).unwrap();
            let file = Scenery::load_file(&data(), &t.file).unwrap_or_else(|e| panic!("{}: scenery file: {e}", t.id));
            let sc = Scenery::build(&track, &file);
            check_clear_of_track(&track, &sc);
            assert!(sc.barriers.len() >= 4, "{}", t.id);
            assert!(sc.gantry.is_some(), "{}: no start gantry", t.id);
            assert!(!sc.trees.is_empty(), "{}", t.id);
            if t.country != "--" && data().join(scenery_path(&t.file)).exists() {
                assert!(sc.measured_trees && !file.trees.is_empty(), "{}: imported, but no measured trees (rebuild it: track-editor build ID --apply)", t.id);
                assert!(!sc.buildings.is_empty(), "{}", t.id);
            }
            println!(
                "{}: {} trees, {} buildings, {} grandstands, {} barriers, pits {}, {} marshal posts, {} braking boards",
                t.id,
                sc.trees.len(),
                sc.buildings.len(),
                sc.grandstands.len(),
                sc.barriers.len(),
                sc.pits.as_ref().map_or("none".to_string(), |p| format!("{:.0} m ({})", p.lane.len() as f64 * 2.0, if p.garages.is_some() { "garages" } else { "mapped building" })),
                sc.marshal_posts.len(),
                sc.brake_boards.len()
            );
        }
    }

    fn posts_in_front_of_a_barrier(track: &Track, sc: &Scenery) -> Vec<(f64, f64)> {
        let near = NearTrack::new(track);
        sc.marshal_posts.iter().filter_map(|p| in_front_of_a_barrier(track, &near, &sc.barriers, p.position)).collect()
    }

    #[test]
    fn marshal_posts_stand_behind_their_barriers() {
        let lib = crate::TrackLibrary::load(&data()).expect("library");
        for t in &lib.tracks {
            let track = Track::load(&data(), &t.file).unwrap();
            let sc = Scenery::build(&track, &Scenery::load_file(&data(), &t.file).unwrap());
            let bad = posts_in_front_of_a_barrier(&track, &sc);
            println!("{}: {} of {} marshal posts in front of a barrier {bad:.0?}", t.id, bad.len(), sc.marshal_posts.len());
            assert!(bad.is_empty(), "{}: marshal posts between the track and its barrier at (s, m from the centreline) {bad:.1?}", t.id);
        }
    }

    #[test]
    fn a_ray_meets_a_segment_where_it_crosses() {
        let (a, b) = (Vec3::new(5.0, -1.0, 0.0), Vec3::new(5.0, 1.0, 0.0));
        let x = Vec3::new(1.0, 0.0, 0.0);
        assert_eq!(ray_meets_segment(Vec3::ZERO, x, a, b), Some(5.0));
        assert_eq!(ray_meets_segment(Vec3::ZERO, x * -1.0, a, b), None, "behind the ray");
        assert_eq!(ray_meets_segment(Vec3::new(0.0, 2.0, 0.0), x, a, b), None, "past the segment's end");
        assert_eq!(ray_meets_segment(Vec3::ZERO, Vec3::new(0.0, 1.0, 0.0), a, b), None, "parallel");
    }

    #[test]
    fn one_barrier_between_parts_side_by_side() {
        let track = zandvoort();
        let sc = Scenery::build(&track, &SceneryFile::default());
        check_clear_of_track(&track, &sc);
        let shared: Vec<Vec3> = sc
            .barriers
            .iter()
            .filter(|b| b.kind == BarrierKind::GuardRail)
            .flat_map(|b| b.points.iter().copied())
            .filter(|p| {
                let near = NearTrack::new(&track);
                let (i, _) = near.nearest(p.x, p.y, 100.0).unwrap();
                let loc = track.locate(*p, Some(i));
                let side = usize::from(loc.offset > 0.0);
                track.verge_meets_neighbour(loc.index)[side]
            })
            .collect();
        for (k, a) in shared.iter().enumerate() {
            let twins = shared[k + 1..].iter().filter(|b| (b.x - a.x).phypot(b.y - a.y) < 0.5).count();
            assert_eq!(twins, 0, "two barriers at {a:?}");
        }
    }
}
