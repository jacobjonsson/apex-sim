use crate::geotiff::Photo;
use crate::ponds::{self, Pond};
use apex_track::{GroundRegion, Track};
use apex_track::far::{FarLand, LandUse};
use std::fmt::Write as _;

pub const CELL: f64 = 2.0;
const MOWN: f64 = 3.0;
const MIN_SORTED: f64 = 0.25;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Class {
    Sand = 0,
    Marram = 1,
    Scrub = 2,
    Paved = 3,
    Lawn = 4,
    Other = 5,
    Water = 6,
}

const CLASSES: [Class; 5] = [Class::Sand, Class::Marram, Class::Scrub, Class::Paved, Class::Lawn];

fn names(region: GroundRegion) -> [&'static str; 5] {
    let n = region.classes().names;
    [n[0], n[1], n[2], n[3], "lawn"]
}

pub fn class_in(region: GroundRegion, rgb: [u8; 3]) -> Class {
    if region == GroundRegion::Dunes {
        return class(rgb);
    }
    if painted(rgb) {
        return Class::Other;
    }
    match class(rgb) {
        Class::Marram if region == GroundRegion::Mediterranean && leafy(rgb) => Class::Scrub,
        Class::Other if earthy(rgb) => Class::Sand,
        c => c,
    }
}

fn earthy([r, g, b]: [u8; 3]) -> bool {
    let (ri, gi, bi) = (i32::from(r), i32::from(g), i32::from(b));
    let y = crate::kerbs::luma([r, g, b]);
    ri > gi && gi > bi && (90.0..=210.0).contains(&y) && f64::from(ri - bi) <= 0.55 * f64::from(ri)
}

fn painted([r, g, b]: [u8; 3]) -> bool {
    let (r, g, b) = (i32::from(r), i32::from(g), i32::from(b));
    (b >= r + 35 && b >= g + 10) || (r >= g + 30 && b + 8 >= g)
}

fn leafy([r, g, b]: [u8; 3]) -> bool {
    let (ri, gi, bi) = (i32::from(r), i32::from(g), i32::from(b));
    crate::kerbs::luma([r, g, b]) < 125.0 && gi >= ri && gi - bi >= 20
}

pub fn class([r, g, b]: [u8; 3]) -> Class {
    let (ri, gi, bi) = (i32::from(r), i32::from(g), i32::from(b));
    let hi = ri.max(gi).max(bi);
    let lo = ri.min(gi).min(bi);
    let sat = f64::from(hi - lo) / f64::from(hi.max(1));
    let y = crate::kerbs::luma([r, g, b]);
    if y < 40.0 || (y < 80.0 && bi >= ri + 2) || (y > 235.0 && sat < 0.06) {
        return Class::Other;
    }
    if sat < 0.055 && (55.0..=210.0).contains(&y) {
        return Class::Paved;
    }
    if y >= 165.0 && gi <= ri + 2 && f64::from(bi) >= 0.78 * f64::from(ri) && ri - bi >= 8 {
        return Class::Sand;
    }
    if y < 85.0 && gi >= ri - 5 && gi >= bi {
        return Class::Scrub;
    }
    if gi - ri >= 10 && gi - bi >= 30 {
        return Class::Lawn;
    }
    if (70.0..=200.0).contains(&y) && sat < 0.4 && gi >= bi {
        return Class::Marram;
    }
    Class::Other
}

pub struct Cover {
    pub origin: (f64, f64),
    pub cols: usize,
    pub rows: usize,
    pub texels: Vec<[u8; 4]>,
    pub report: Vec<String>,
    pub image: (usize, usize, Vec<u8>),
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum From {
    Photo,
    Unsorted,
    FarLand,
    MownVerge,
    Water,
}

const FILL_PASSES: usize = 12;

pub fn measure(photo: &Photo, frame: (f64, f64), track: &Track, far: Option<&FarLand>, map: ((f64, f64), f64, usize, usize), ponds: &[Pond], region: GroundRegion) -> Cover {
    let names = names(region);
    let ((mx, my), mcell, mcols, mrows) = map;
    let step = (CELL / mcell).round().max(1.0) as usize;
    let cols = (mcols - 1) / step + 1;
    let rows = (mrows - 1) / step + 1;
    let origin = (mx, my);
    let n = (CELL / photo.pixel).round() as usize;
    let mut texels = vec![[0u8; 4]; cols * rows];
    let mut from = vec![From::FarLand; cols * rows];
    let mut totals = [0usize; 6];
    let mut colour_sums = [[0u64; 3]; 5];
    let mut texel_class = vec![Class::Other; cols * rows];
    let strip = mown_strip(track, origin, cols, rows);
    let wet = under_water(ponds, frame, origin, cols, rows);
    let mut by_use = [([0.0f64; 4], 0usize); 16];
    for r in 0..rows {
        for c in 0..cols {
            let k = r * cols + c;
            let (x, y) = (origin.0 + c as f64 * CELL, origin.1 + r as f64 * CELL);
            if strip[k] {
                from[k] = From::MownVerge;
                continue;
            }
            if wet[k] {
                from[k] = From::Water;
                continue;
            }
            let mut counts = [0usize; 6];
            let mut seen = 0;
            for j in 0..n {
                for i in 0..n {
                    let (e, nn) = (x - 0.5 * CELL + (i as f64 + 0.5) * photo.pixel + frame.0, y - 0.5 * CELL + (j as f64 + 0.5) * photo.pixel + frame.1);
                    if let Some(p) = photo.at(e, nn) {
                        seen += 1;
                        let q = class_in(region, p) as usize;
                        counts[q] += 1;
                        if q < 5 {
                            for ch in 0..3 {
                                colour_sums[q][ch] += u64::from(p[ch]);
                            }
                        }
                    }
                }
            }
            if seen < n * n {
                continue;
            }
            for (t, v) in totals.iter_mut().zip(counts) {
                *t += v;
            }
            let sorted: usize = counts[..5].iter().sum();
            if (sorted as f64) < MIN_SORTED * (n * n) as f64 {
                from[k] = From::Unsorted;
                continue;
            }
            from[k] = From::Photo;
            texel_class[k] = CLASSES[(0..5).max_by_key(|&j| counts[j]).unwrap_or(4)];
            texels[k] = std::array::from_fn(|j| (counts[j] as f64 / sorted as f64 * 15.0).round() as u8);
            if let Some(u) = far.and_then(|f| land_at(f, x, y)) {
                let m = &mut by_use[u as usize];
                for q in 0..4 {
                    m.0[q] += counts[q] as f64 / sorted as f64;
                }
                m.1 += 1;
            }
        }
    }
    let mean_cover = |u: LandUse| {
        let (sum, m) = by_use[u as usize];
        (measured_beyond(region, u) && m >= MIN_USE_TEXELS).then(|| unpaved_beyond(region, u, sum.map(|v| v / m as f64)).map(|v| (v * 15.0).round() as u8))
    };
    for r in 0..rows {
        for c in 0..cols {
            let k = r * cols + c;
            if from[k] == From::FarLand {
                let (x, y) = (origin.0 + c as f64 * CELL, origin.1 + r as f64 * CELL);
                texels[k] = far.map_or([0; 4], |f| {
                    let cover_at = |i: usize, j: usize| {
                        let u = f.land_use(i, j).0;
                        mean_cover(u).unwrap_or_else(|| default_cover(u)).map(f64::from)
                    };
                    let (fx, fy) = ((x - f.origin[0]) / f.cell, (y - f.origin[1]) / f.cell);
                    if fx < 0.0 || fy < 0.0 || fx >= (f.cols - 1) as f64 || fy >= (f.rows - 1) as f64 {
                        return [0; 4];
                    }
                    let (i, j) = (fx.floor() as usize, fy.floor() as usize);
                    let (u, v) = (fx - i as f64, fy - j as f64);
                    let (a, b, c, d) = (cover_at(i, j), cover_at(i + 1, j), cover_at(i, j + 1), cover_at(i + 1, j + 1));
                    std::array::from_fn(|q| ((a[q] * (1.0 - u) + b[q] * u) * (1.0 - v) + (c[q] * (1.0 - u) + d[q] * u) * v).round() as u8)
                });
            }
        }
    }
    let mut known: Vec<bool> = from.iter().map(|&f| !matches!(f, From::Unsorted | From::Water)).collect();
    for _ in 0..FILL_PASSES {
        let mut next = known.clone();
        for r in 0..rows {
            for c in 0..cols {
                let k = r * cols + c;
                if known[k] {
                    continue;
                }
                let mut sum = [0u32; 4];
                let mut m = 0;
                for (dc, dr) in [(-1, 0), (1, 0), (0, -1), (0, 1)] {
                    let (cc, rr) = (c as isize + dc, r as isize + dr);
                    if cc >= 0 && rr >= 0 && (cc as usize) < cols && (rr as usize) < rows {
                        let j = rr as usize * cols + cc as usize;
                        if known[j] && !matches!(from[j], From::MownVerge | From::Water) {
                            m += 1;
                            for q in 0..4 {
                                sum[q] += u32::from(texels[j][q]);
                            }
                        }
                    }
                }
                if m > 0 {
                    texels[k] = sum.map(|v| (f64::from(v) / f64::from(m)).round() as u8);
                    next[k] = true;
                }
            }
        }
        known = next;
    }
    let count = |f: From| from.iter().filter(|&&g| g == f).count();
    let mut report = vec![format!(
        "cover: {cols} x {rows} texels {CELL} m apart over the heightmap: {} from the photo, {} under shade or roofs there (filled from round about), {} beyond it from the far land, {} on the track's mown verge, {} under the ponds' water ({:.3} km^2, their beds' cover from their banks)",
        count(From::Photo),
        count(From::Unsorted),
        count(From::FarLand),
        count(From::MownVerge),
        count(From::Water),
        count(From::Water) as f64 * CELL * CELL / 1e6
    )];
    let all: usize = totals.iter().sum();
    report.push(format!(
        "  the photo's pixels: {}, not sorted (shade, water, roofs, paint) {:.0} %",
        CLASSES.iter().zip(names).map(|(&k, name)| format!("{name} {:.1} %", 100.0 * totals[k as usize] as f64 / all.max(1) as f64)).collect::<Vec<_>>().join(", "),
        100.0 * totals[5] as f64 / all.max(1) as f64
    ));
    let photo_texels: Vec<&[u8; 4]> = texels.iter().zip(&from).filter(|(_, f)| matches!(f, From::Photo | From::Unsorted)).map(|(t, _)| t).collect();
    let share = |q: usize| photo_texels.iter().map(|t| f64::from(t[q]) / 15.0).sum::<f64>();
    report.push(format!(
        "  the photo's texels: {} (lawn the rest); {:.0} m^2 of {}",
        names[..4].iter().enumerate().map(|(q, name)| format!("{name} {:.1} %", 100.0 * share(q) / photo_texels.len().max(1) as f64)).collect::<Vec<_>>().join(", "),
        share(0) * CELL * CELL,
        if names[0].starts_with("bare") { names[0].to_string() } else { format!("bare {}", names[0]) }
    ));
    let far_texels: Vec<&[u8; 4]> = texels.iter().zip(&from).filter(|(_, f)| **f == From::FarLand).map(|(t, _)| t).collect();
    let far_share = |q: usize| 100.0 * far_texels.iter().filter(|t| t[q] > 0).count() as f64 / far_texels.len().max(1) as f64;
    report.push(format!(
        "  beyond the photo, from the far land: {} {:.1} %, {} {:.1} %, {} {:.1} %, {} {:.1} % of its texels have some",
        names[0],
        far_share(0),
        names[1],
        far_share(1),
        names[2],
        far_share(2),
        names[3],
        far_share(3)
    ));
    for u in [LandUse::Dune, LandUse::Scrub, LandUse::Sand, LandUse::Pasture, LandUse::Arable, LandUse::Orchard, LandUse::Wood, LandUse::Built, LandUse::Bare, LandUse::Water, LandUse::Unmapped] {
        let (sum, m) = by_use[u as usize];
        if m > 0 {
            report.push(format!(
                "  the photo on the far land's {u:?} ({:.2} km^2): {} (lawn the rest){}",
                m as f64 * CELL * CELL / 1e6,
                names[..4].iter().zip(sum).map(|(name, v)| format!("{name} {:.0} %", 100.0 * v / m as f64)).collect::<Vec<_>>().join(", "),
                if measured_beyond(region, u) && m >= MIN_USE_TEXELS { "; beyond the photo, this" } else { "" }
            ));
        }
    }
    report.push(format!(
        "  the classes' mean colours in the photo (sRGB): {}",
        CLASSES
            .iter()
            .zip(names)
            .map(|(&k, name)| {
                let (s, m) = (colour_sums[k as usize], totals[k as usize].max(1) as u64);
                format!("{name} [{}, {}, {}]", s[0] / m, s[1] / m, s[2] / m)
            })
            .collect::<Vec<_>>()
            .join(", ")
    ));
    for (k, f) in from.iter().enumerate() {
        if *f == From::Water {
            texel_class[k] = Class::Water;
        } else if *f != From::Photo && *f != From::MownVerge {
            let t = texels[k];
            texel_class[k] = if t.iter().all(|&v| v == 0) { Class::Lawn } else { CLASSES[(0..4).max_by_key(|&j| t[j]).unwrap_or(0)] };
        }
    }
    let image = picture(photo, frame, origin, cols, rows, &texel_class);
    Cover { origin, cols, rows, texels, report, image }
}

fn under_water(ponds: &[Pond], frame: (f64, f64), origin: (f64, f64), cols: usize, rows: usize) -> Vec<bool> {
    let boxes: Vec<[f64; 4]> = ponds
        .iter()
        .map(|p| p.outline.iter().fold([f64::MAX, f64::MAX, f64::MIN, f64::MIN], |b, q| [b[0].min(q[0]), b[1].min(q[1]), b[2].max(q[0]), b[3].max(q[1])]))
        .collect();
    (0..cols * rows)
        .map(|k| {
            let (e, n) = (origin.0 + (k % cols) as f64 * CELL + frame.0, origin.1 + (k / cols) as f64 * CELL + frame.1);
            ponds.iter().zip(&boxes).any(|(p, b)| e >= b[0] && e <= b[2] && n >= b[1] && n <= b[3] && ponds::contains(p, e, n))
        })
        .collect()
}

fn land_at(far: &FarLand, x: f64, y: f64) -> Option<LandUse> {
    let (i, j) = (((x - far.origin[0]) / far.cell).round(), ((y - far.origin[1]) / far.cell).round());
    (i >= 0.0 && j >= 0.0 && (i as usize) < far.cols && (j as usize) < far.rows).then(|| far.land_use(i as usize, j as usize).0)
}

const MIN_USE_TEXELS: usize = 500;

fn unpaved_beyond(region: GroundRegion, u: LandUse, share: [f64; 4]) -> [f64; 4] {
    if region == GroundRegion::Dunes || u == LandUse::Built || share[3] >= 1.0 {
        return share;
    }
    let open = 1.0 - share[3];
    [share[0] / open, share[1] / open, share[2] / open, 0.0]
}

fn measured_beyond(region: GroundRegion, u: LandUse) -> bool {
    match region {
        GroundRegion::Dunes => matches!(u, LandUse::Dune | LandUse::Scrub | LandUse::Sand),
        GroundRegion::Mediterranean | GroundRegion::Temperate => !matches!(u, LandUse::Water | LandUse::Unmapped),
    }
}

fn default_cover(u: LandUse) -> [u8; 4] {
    match u {
        LandUse::Sand => [10, 5, 0, 0],
        LandUse::Dune => [0, 15, 0, 0],
        LandUse::Scrub => [0, 0, 15, 0],
        LandUse::Built => [0, 0, 0, 8],
        LandUse::Wood => [0, 5, 10, 0],
        _ => [0; 4],
    }
}

fn mown_strip(track: &Track, origin: (f64, f64), cols: usize, rows: usize) -> Vec<bool> {
    let mut on = vec![false; cols * rows];
    for (i, st) in track.stations().iter().enumerate() {
        let kerb = track.kerb_strip(i);
        for (side, sign) in [(0, -1.0), (1, 1.0)] {
            let reach = st.half_width + kerb[side] + MOWN;
            let mut d = 0.0;
            while d <= reach {
                let (x, y) = (st.centre.x + st.left.x * sign * d, st.centre.y + st.left.y * sign * d);
                let (c, r) = (((x - origin.0) / CELL).round(), ((y - origin.1) / CELL).round());
                if c >= 0.0 && r >= 0.0 && (c as usize) < cols && (r as usize) < rows {
                    on[r as usize * cols + c as usize] = true;
                }
                d += 0.5 * CELL;
            }
        }
    }
    on
}

pub fn bytes(c: &Cover) -> Vec<u8> {
    c.texels.iter().flat_map(|t| [t[0] | (t[1] << 4), t[2] | (t[3] << 4)]).collect()
}

pub fn table(c: &Cover, file: &str, region: GroundRegion) -> String {
    let mut t = String::new();
    if region == GroundRegion::Dunes {
        let _ = writeln!(t, "\n# The ground's cover measured in the 2024 aerial photo (APE-359): the dunes' sand, marram");
        let _ = writeln!(t, "# grass and scrub, and the paving, on a grid over the photo (track-import's cover.rs).");
    } else {
        let n = region.classes().names;
        let _ = writeln!(t, "\n# The ground's cover measured in the aerial photo (APE-359, APE-432), as the {} region's", region.name());
        let _ = writeln!(t, "# classes: {}, {}, {} and {}, on a grid over the photo (track-import's cover.rs).", n[0], n[1], n[2], n[3]);
    }
    let _ = writeln!(t, "[ground]\nfile = {file:?}\norigin = [{:.1}, {:.1}]\ncell = {CELL:.1}\ncols = {}\nrows = {}", c.origin.0, c.origin.1, c.cols, c.rows);
    if region != GroundRegion::Dunes {
        let _ = writeln!(t, "region = {:?}", region.name());
    }
    t
}

fn picture(photo: &Photo, frame: (f64, f64), origin: (f64, f64), cols: usize, rows: usize, class: &[Class]) -> (usize, usize, Vec<u8>) {
    let w = 2 * cols + 4;
    let mut img = vec![0u8; 3 * w * rows];
    for r in 0..rows {
        for c in 0..cols {
            let (x, y) = (origin.0 + c as f64 * CELL, origin.1 + r as f64 * CELL);
            let row = rows - 1 - r;
            let p = photo.at(x + frame.0, y + frame.1).unwrap_or([0; 3]);
            let k = 3 * (row * w + c);
            img[k..k + 3].copy_from_slice(&p);
            let rgb = match class[r * cols + c] {
                Class::Sand => [235, 205, 120],
                Class::Marram => [150, 150, 95],
                Class::Scrub => [30, 70, 30],
                Class::Paved => [110, 110, 115],
                Class::Lawn => [70, 160, 50],
                Class::Other => [0, 0, 0],
                Class::Water => [40, 80, 160],
            };
            let k = 3 * (row * w + cols + 4 + c);
            img[k..k + 3].copy_from_slice(&rgb);
        }
    }
    (w, rows, img)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn sorts_the_dunes_colours() {
        assert_eq!(class([226, 218, 196]), Class::Sand, "a blow-out's pale sand");
        assert_eq!(class([205, 190, 160]), Class::Sand, "a path's sand");
        assert_eq!(class([182, 173, 154]), Class::Sand, "sandy ground");
        assert_eq!(class([250, 250, 250]), Class::Other, "a white roof");
        assert_eq!(class([168, 168, 161]), Class::Paved, "concrete");
        assert_eq!(class([95, 96, 100]), Class::Paved, "asphalt in sun");
        assert_eq!(class([121, 125, 105]), Class::Marram, "marram grass");
        assert_eq!(class([172, 170, 131]), Class::Marram, "dry grass");
        assert_eq!(class([160, 145, 100]), Class::Marram, "straw");
        assert_eq!(class([63, 71, 57]), Class::Scrub, "dark scrub");
        assert_eq!(class([101, 122, 81]), Class::Lawn, "a mown verge");
        assert_eq!(class([40, 50, 70]), Class::Other, "shade");
    }

    #[test]
    fn sorts_other_regions_colours() {
        for region in [GroundRegion::Mediterranean, GroundRegion::Temperate] {
            for paint in [[107, 185, 223], [86, 120, 170], [206, 146, 141], [180, 144, 146], [190, 80, 85]] {
                assert_eq!(class_in(region, paint), Class::Other, "{region:?}: run-off paint {paint:?}");
            }
            assert_eq!(class_in(region, [205, 190, 160]), Class::Sand, "{region:?}: pale stony ground");
            assert_eq!(class_in(region, [168, 168, 161]), Class::Paved, "{region:?}: concrete");
            assert_eq!(class_in(region, [160, 145, 100]), Class::Marram, "{region:?}: dry grass");
            assert_eq!(class_in(region, [63, 71, 57]), Class::Scrub, "{region:?}: dark scrub");
            assert_eq!(class_in(region, [170, 130, 100]), Class::Sand, "{region:?}: red soil is bare ground, not paint");
            assert_eq!(class_in(region, [40, 50, 70]), Class::Other, "{region:?}: shade");
            assert_eq!(class_in(region, [250, 250, 250]), Class::Other, "{region:?}: a white roof");
        }
        assert_eq!(class_in(GroundRegion::Mediterranean, [105, 112, 88]), Class::Scrub, "garrigue's grey-green bushes");
        assert_eq!(class_in(GroundRegion::Temperate, [105, 112, 88]), Class::Marram, "long grass");
        for rgb in [[107, 185, 223], [206, 146, 141], [121, 125, 105], [226, 218, 196], [63, 71, 57]] {
            assert_eq!(class_in(GroundRegion::Dunes, rgb), class(rgb), "the dunes keep their own sorting");
        }
    }

    #[test]
    fn keeps_the_paving_off_the_far_land() {
        let share = [0.1, 0.4, 0.1, 0.4];
        let open = unpaved_beyond(GroundRegion::Mediterranean, LandUse::Pasture, share);
        assert!((open[0] - 0.1 / 0.6).abs() < 1e-12 && open[3] == 0.0, "{open:?}");
        assert_eq!(unpaved_beyond(GroundRegion::Mediterranean, LandUse::Built, share), share);
        assert_eq!(unpaved_beyond(GroundRegion::Dunes, LandUse::Pasture, share), share);
        assert!(measured_beyond(GroundRegion::Temperate, LandUse::Pasture) && !measured_beyond(GroundRegion::Dunes, LandUse::Pasture));
    }

    #[test]
    fn writes_the_region_into_the_ground_table() {
        let c = Cover { origin: (0.0, 0.0), cols: 1, rows: 1, texels: vec![[0; 4]], report: Vec::new(), image: (0, 0, Vec::new()) };
        assert!(!table(&c, "x.ground", GroundRegion::Dunes).contains("region"));
        let t = table(&c, "x.ground", GroundRegion::Mediterranean);
        let parsed: toml::Value = toml::from_str(&t).unwrap();
        assert_eq!(parsed["ground"]["region"].as_str(), Some("mediterranean"), "{t}");
        assert!(t.contains("garrigue"));
    }

    #[test]
    fn packs_two_classes_a_byte() {
        let c = Cover { origin: (0.0, 0.0), cols: 1, rows: 1, texels: vec![[1, 2, 3, 4]], report: Vec::new(), image: (0, 0, Vec::new()) };
        assert_eq!(bytes(&c), vec![0x21, 0x43]);
    }
}
