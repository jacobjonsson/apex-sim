//! The ground's cover measured in the aerial photo (APE-359): where the
//! dunes' bare sand, their marram grass and their low scrub lie, and where
//! the ground is paved (the paddock, car parks, service roads), so the sim
//! draws them instead of one lawn round the whole circuit.
//!
//! Each pixel is sorted by its colour ([`class`]): sand is pale, warm and
//! fairly unsaturated (paler than dry grass, warmer than concrete and
//! white roofs); vegetation is green or olive, and of it scrub is dark,
//! lawn lush green (more saturated, greener than red by a margin), and the
//! rest marram grass (grey-green, straw); paved is grey like the track
//! (the run-off measurement's rule); the rest (shade, water, roofs, cars,
//! paint) is left out. A texel of the cover grid ([`CELL`], on the
//! heightmap's nodes) holds the share of each class among its sorted
//! pixels, in sixteenths. Texels with too few sorted pixels, and the
//! track's own mown strip ([`MOWN`] beyond the kerbs), are lawn.
//!
//! The file (`<track>.ground`, named in the scenery file's `[ground]`
//! table): two bytes a texel, row by row from the south-west, sand and
//! marram grass in the first byte's low and high nibble, scrub and paving
//! in the second's.
//!
//! Diagnostics: `cover.png`, the photo and the classes side by side
//! (sand yellow, marram grass pale olive, scrub dark green, lawn green,
//! paved grey, not sorted black), and the classes' median colours in the
//! report (the renderer's tones are set from them).

use crate::geotiff::Photo;
use apex_track::Track;
use apex_track::far::{FarLand, LandUse};
use std::fmt::Write as _;

/// The cover grid's texel [m] (the heightmap's own: one texel a node).
pub const CELL: f64 = 2.0;
/// Within this of the kerbs' outer edge the ground is the track's mown
/// verge, whatever the photo shows (paint, kerbs, tyre marks) [m].
const MOWN: f64 = 3.0;
/// A texel needs this share of its pixels sorted.
const MIN_SORTED: f64 = 0.25;

/// What a pixel shows.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Class {
    Sand = 0,
    Marram = 1,
    Scrub = 2,
    Paved = 3,
    Lawn = 4,
    Other = 5,
}

const CLASSES: [Class; 5] = [Class::Sand, Class::Marram, Class::Scrub, Class::Paved, Class::Lawn];
const NAMES: [&str; 5] = ["sand", "marram grass", "scrub", "paved", "lawn"];

/// Sorts a pixel (sRGB) by its colour (see the module docs). The 2024
/// photo is hazy and pale: its lawn reads about (101, 122, 81), marram
/// grass (121, 125, 105), a blow-out's sand (210, 200, 185).
pub fn class([r, g, b]: [u8; 3]) -> Class {
    let (ri, gi, bi) = (i32::from(r), i32::from(g), i32::from(b));
    let hi = ri.max(gi).max(bi);
    let lo = ri.min(gi).min(bi);
    let sat = f64::from(hi - lo) / f64::from(hi.max(1));
    let y = crate::kerbs::luma([r, g, b]);
    // Shade on anything and open water (dark, blue over red), white roofs
    // and paint.
    if y < 40.0 || (y < 80.0 && bi >= ri + 2) || (y > 235.0 && sat < 0.06) {
        return Class::Other;
    }
    // Grey like the track or concrete.
    if sat < 0.055 && (55.0..=210.0).contains(&y) {
        return Class::Paved;
    }
    // Sand: pale, warm, its blue not far under its red (dry grass and
    // straw are yellower: less blue).
    if y >= 165.0 && gi <= ri + 2 && f64::from(bi) >= 0.78 * f64::from(ri) && ri - bi >= 8 {
        return Class::Sand;
    }
    // Low scrub: dark, green or olive.
    if y < 85.0 && gi >= ri - 5 && gi >= bi {
        return Class::Scrub;
    }
    // Lawn: green well over red and blue.
    if gi - ri >= 10 && gi - bi >= 30 {
        return Class::Lawn;
    }
    // The rest of the natural colours: the dunes' grassland, marram grass
    // and straw, grey-green to pale olive.
    if (70.0..=200.0).contains(&y) && sat < 0.4 && gi >= bi {
        return Class::Marram;
    }
    Class::Other
}

/// The cover grid: on the heightmap's nodes, in the track frame.
pub struct Cover {
    pub origin: (f64, f64),
    pub cols: usize,
    pub rows: usize,
    /// Per texel, fifteenths of [sand, marram, scrub, paved] (lawn the
    /// rest).
    pub texels: Vec<[u8; 4]>,
    pub report: Vec<String>,
    /// `cover.png`.
    pub image: (usize, usize, Vec<u8>),
}

/// Where a texel's cover comes from.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum From {
    Photo,
    /// In the photo, but too little of it sorted (shade, roofs): filled
    /// from its neighbours.
    Unsorted,
    /// Beyond the photo: the far land's land use.
    FarLand,
    MownVerge,
}

/// Passes of the fill under shade and roofs (a texel each).
const FILL_PASSES: usize = 12;

/// Measures the cover over the heightmap's nodes (`origin`, `cell`,
/// `cols` x `rows` in the track frame): from the photo where it reaches
/// (`frame`: the track frame's origin on the photo's grid), else from the
/// far land's land use (APE-361: its sand, dune grassland and heath, scrub
/// and built land), if there is one.
pub fn measure(photo: &Photo, frame: (f64, f64), track: &Track, far: Option<&FarLand>, map: ((f64, f64), f64, usize, usize)) -> Cover {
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
    // Per far land use: the photo's shares summed, and the texels.
    let mut by_use = [([0.0f64; 4], 0usize); 16];
    for r in 0..rows {
        for c in 0..cols {
            let k = r * cols + c;
            let (x, y) = (origin.0 + c as f64 * CELL, origin.1 + r as f64 * CELL);
            if strip[k] {
                from[k] = From::MownVerge;
                continue;
            }
            let mut counts = [0usize; 6];
            let mut seen = 0;
            for j in 0..n {
                for i in 0..n {
                    let (e, nn) = (x - 0.5 * CELL + (i as f64 + 0.5) * photo.pixel + frame.0, y - 0.5 * CELL + (j as f64 + 0.5) * photo.pixel + frame.1);
                    if let Some(p) = photo.at(e, nn) {
                        seen += 1;
                        let q = class(p) as usize;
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
                // Beyond the photo: the far land's, below.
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
            // What the photo shows on each of the far land's land uses.
            if let Some(u) = far.and_then(|f| land_at(f, x, y)) {
                let m = &mut by_use[u as usize];
                for q in 0..4 {
                    m.0[q] += counts[q] as f64 / sorted as f64;
                }
                m.1 += 1;
            }
        }
    }
    // Beyond the photo: on the dunes' land uses (sand, grassland and
    // heath, scrub), the cover the photo shows on average on that land use
    // (APE-361: OpenStreetMap maps the dunes as scrub, heath and grassland,
    // the photo shows each a mix); on the rest, what the land use stands
    // for (`default_cover`).
    let mean_cover = |u: LandUse| {
        let (sum, m) = by_use[u as usize];
        (matches!(u, LandUse::Dune | LandUse::Scrub | LandUse::Sand) && m >= MIN_USE_TEXELS).then(|| sum.map(|v| (v / m as f64 * 15.0).round() as u8))
    };
    for r in 0..rows {
        for c in 0..cols {
            let k = r * cols + c;
            if from[k] == From::FarLand {
                let (x, y) = (origin.0 + c as f64 * CELL, origin.1 + r as f64 * CELL);
                // Bilinear between the far land's samples round it, so
                // its areas' edges are soft, not 20 m steps.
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
    // Texels under shade or roofs: their measured neighbours' mean, grown
    // in from all round.
    let mut known: Vec<bool> = from.iter().map(|&f| f != From::Unsorted).collect();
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
                        if known[j] && from[j] != From::MownVerge {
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
        "cover: {cols} x {rows} texels {CELL} m apart over the heightmap: {} from the photo, {} under shade or roofs there (filled from round about), {} beyond it from the far land, {} on the track's mown verge",
        count(From::Photo),
        count(From::Unsorted),
        count(From::FarLand),
        count(From::MownVerge)
    )];
    let all: usize = totals.iter().sum();
    report.push(format!(
        "  the photo's pixels: {}, not sorted (shade, water, roofs, paint) {:.0} %",
        CLASSES.iter().zip(NAMES).map(|(&k, name)| format!("{name} {:.1} %", 100.0 * totals[k as usize] as f64 / all.max(1) as f64)).collect::<Vec<_>>().join(", "),
        100.0 * totals[5] as f64 / all.max(1) as f64
    ));
    let photo_texels: Vec<&[u8; 4]> = texels.iter().zip(&from).filter(|(_, f)| matches!(f, From::Photo | From::Unsorted)).map(|(t, _)| t).collect();
    let share = |q: usize| photo_texels.iter().map(|t| f64::from(t[q]) / 15.0).sum::<f64>();
    report.push(format!(
        "  the photo's texels: {} (lawn the rest); {:.0} m^2 of bare sand",
        NAMES[..4].iter().enumerate().map(|(q, name)| format!("{name} {:.1} %", 100.0 * share(q) / photo_texels.len().max(1) as f64)).collect::<Vec<_>>().join(", "),
        share(0) * CELL * CELL
    ));
    let far_texels: Vec<&[u8; 4]> = texels.iter().zip(&from).filter(|(_, f)| **f == From::FarLand).map(|(t, _)| t).collect();
    let far_share = |q: usize| 100.0 * far_texels.iter().filter(|t| t[q] > 0).count() as f64 / far_texels.len().max(1) as f64;
    report.push(format!(
        "  beyond the photo, from the far land: sand {:.1} %, marram grass {:.1} %, scrub {:.1} %, paved {:.1} % of its texels have some",
        far_share(0),
        far_share(1),
        far_share(2),
        far_share(3)
    ));
    for u in [LandUse::Dune, LandUse::Scrub, LandUse::Sand, LandUse::Pasture, LandUse::Wood, LandUse::Built, LandUse::Water, LandUse::Unmapped] {
        let (sum, m) = by_use[u as usize];
        if m > 0 {
            report.push(format!(
                "  the photo on the far land's {u:?} ({:.2} km^2): {} (lawn the rest){}",
                m as f64 * CELL * CELL / 1e6,
                NAMES[..4].iter().zip(sum).map(|(name, v)| format!("{name} {:.0} %", 100.0 * v / m as f64)).collect::<Vec<_>>().join(", "),
                if matches!(u, LandUse::Dune | LandUse::Scrub | LandUse::Sand) && m >= MIN_USE_TEXELS { "; beyond the photo, this" } else { "" }
            ));
        }
    }
    report.push(format!(
        "  the classes' mean colours in the photo (sRGB): {}",
        CLASSES
            .iter()
            .zip(NAMES)
            .map(|(&k, name)| {
                let (s, m) = (colour_sums[k as usize], totals[k as usize].max(1) as u64);
                format!("{name} [{}, {}, {}]", s[0] / m, s[1] / m, s[2] / m)
            })
            .collect::<Vec<_>>()
            .join(", ")
    ));
    for (k, f) in from.iter().enumerate() {
        if *f != From::Photo && *f != From::MownVerge {
            let t = texels[k];
            texel_class[k] = if t.iter().all(|&v| v == 0) { Class::Lawn } else { CLASSES[(0..4).max_by_key(|&j| t[j]).unwrap_or(0)] };
        }
    }
    let image = picture(photo, frame, origin, cols, rows, &texel_class);
    Cover { origin, cols, rows, texels, report, image }
}

/// The far land's land use at (x, y), the nearest sample's.
fn land_at(far: &FarLand, x: f64, y: f64) -> Option<LandUse> {
    let (i, j) = (((x - far.origin[0]) / far.cell).round(), ((y - far.origin[1]) / far.cell).round());
    (i >= 0.0 && j >= 0.0 && (i as usize) < far.cols && (j as usize) < far.rows).then(|| far.land_use(i as usize, j as usize).0)
}

/// A land use needs this many texels in the photo for its mean there to
/// stand for it beyond.
const MIN_USE_TEXELS: usize = 500;

/// The cover a land use stands for where the photo shows too little of
/// it: its sand, dune grassland and heath (marram grass), scrub, and its
/// built land half paved.
fn default_cover(u: LandUse) -> [u8; 4] {
    match u {
        // Mapped sand in the dunes: blow-outs, a third of them grown over.
        LandUse::Sand => [10, 5, 0, 0],
        LandUse::Dune => [0, 15, 0, 0],
        LandUse::Scrub => [0, 0, 15, 0],
        LandUse::Built => [0, 0, 0, 8],
        // A wood's floor: dark, as under the scrub.
        LandUse::Wood => [0, 5, 10, 0],
        _ => [0; 4],
    }
}

/// The texels within [`MOWN`] of the lap's kerb strips (or on them):
/// each station's cross-section stepped across every half texel.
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

/// The file's bytes (see the module docs).
pub fn bytes(c: &Cover) -> Vec<u8> {
    c.texels.iter().flat_map(|t| [t[0] | (t[1] << 4), t[2] | (t[3] << 4)]).collect()
}

/// The scenery file's `[ground]` table.
pub fn table(c: &Cover, file: &str) -> String {
    let mut t = String::new();
    let _ = writeln!(t, "\n# The ground's cover measured in the 2024 aerial photo (APE-359): the dunes' sand, marram");
    let _ = writeln!(t, "# grass and scrub, and the paving, on a grid over the photo (track-import's cover.rs).");
    let _ = writeln!(t, "[ground]\nfile = {file:?}\norigin = [{:.1}, {:.1}]\ncell = {CELL:.1}\ncols = {}\nrows = {}", c.origin.0, c.origin.1, c.cols, c.rows);
    t
}

/// `cover.png`: the photo (left) and the texels' main class (right),
/// 1 px a texel, north up.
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

    /// Colours as the 2024 photo shows them at Zandvoort.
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
    fn packs_two_classes_a_byte() {
        let c = Cover { origin: (0.0, 0.0), cols: 1, rows: 1, texels: vec![[1, 2, 3, 4]], report: Vec::new(), image: (0, 0, Vec::new()) };
        assert_eq!(bytes(&c), vec![0x21, 0x43]);
    }
}
