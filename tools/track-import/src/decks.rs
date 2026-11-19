//! Bridge decks the lap runs over (APE-417): a LiDAR ground model (DTM)
//! leaves the deck out, so where the lap crosses a road on a bridge the
//! ground along it drops to the road below: at the Nurburgring, 7-8 m over
//! some 40 m, twice (the lap crosses the B258's cutting by the
//! Mercedes-Arena on both its carriageways). The despike (`build`) is for
//! dips of decimetres over a few metres; these are far deeper and longer
//! than any window that keeps real crests and dips.
//!
//! The surface model (DSM) has the deck. Along the lap's outline, every
//! [`STEP`], a deck is a run where the surface stands over [`ABOVE`] above
//! the ground, at most [`MAX_LENGTH`] long, whose surface keeps within
//! [`ON_LINE`] (median) of the straight line between the ground at its
//! ends, and whose ground drops at least [`MIN_DROP`] below that line. A
//! footbridge or gantry over the track (the surface high above a ground
//! that does not dip) or trees overhanging it (a canopy far above the
//! line) are not decks. Each deck's ground is then filled, out to
//! [`REACH`] from the outline (the asphalt's width and the build's
//! cross-section samples), up to the line: the heights the build measures
//! there are the deck's.

use crate::geotiff::Raster;

/// Sample spacing along the outline [m].
pub const STEP: f64 = 1.0;
/// The surface stands this far above the ground over a deck [m].
pub const ABOVE: f64 = 1.5;
/// A deck is at most this long [m] ...
pub const MAX_LENGTH: f64 = 150.0;
/// ... its surface within this of the line between its ends (median) [m]
/// ...
pub const ON_LINE: f64 = 0.6;
/// ... and the ground under it at least this far below the line [m].
pub const MIN_DROP: f64 = 2.0;
/// A run is widened along its flanks, by up to `FLANK_MAX`, to where the
/// surface comes within `FLANK` of the ground: the line is drawn from the
/// abutments, not from part-way down the cutting's slope [m].
pub const FLANK: f64 = 0.3;
pub const FLANK_MAX: f64 = 15.0;
/// Gaps in a run this short are closed (a lamp post's shadow in the
/// surface, a seam) [m].
pub const GAP: f64 = 4.0;
/// The ground is filled out to this from the outline [m]: half the widest
/// asphalt and the build's cross-section reach, and a margin.
pub const REACH: f64 = 14.0;

/// One deck found: the outline's points over it (grid, with the deck's
/// height), its length [m] and how far the ground dropped [m].
#[derive(Debug, Clone)]
pub struct Deck {
    pub line: Vec<(f64, f64, f64)>,
    pub length: f64,
    pub drop: f64,
}

/// The closed outline resampled every STEP.
fn resample(outline: &[(f64, f64)]) -> Vec<(f64, f64)> {
    let n = outline.len();
    let mut out = Vec::new();
    let mut carry = 0.0;
    for i in 0..n {
        let (a, b) = (outline[i], outline[(i + 1) % n]);
        let len = (b.0 - a.0).hypot(b.1 - a.1);
        let mut t = carry;
        while t < len {
            out.push((a.0 + (b.0 - a.0) * t / len, a.1 + (b.1 - a.1) * t / len));
            t += STEP;
        }
        carry = t - len;
    }
    out
}

/// The decks along the closed `outline` (grid points).
pub fn find(outline: &[(f64, f64)], dtm: &Raster, dsm: &Raster) -> Vec<Deck> {
    let pts = resample(outline);
    let n = pts.len();
    if n < 3 {
        return Vec::new();
    }
    let ground: Vec<Option<f64>> = pts.iter().map(|p| dtm.sample(p.0, p.1)).collect();
    let surface: Vec<Option<f64>> = pts.iter().map(|p| dsm.sample(p.0, p.1)).collect();
    let mut over: Vec<bool> = (0..n).map(|i| matches!((ground[i], surface[i]), (Some(g), Some(s)) if s - g > ABOVE)).collect();
    // Close short gaps.
    let gap = (GAP / STEP).round() as usize;
    let snapshot = over.clone();
    for i in 0..n {
        if !snapshot[i] && (1..=gap).any(|k| snapshot[(i + n - k) % n]) && (1..=gap).any(|k| snapshot[(i + k) % n]) {
            over[i] = true;
        }
    }
    let Some(start) = over.iter().position(|&o| !o) else { return Vec::new() };
    let mut decks = Vec::new();
    let mut k = 0;
    while k < n {
        let i = (start + k) % n;
        if !over[i] {
            k += 1;
            continue;
        }
        let mut len = 0;
        while len < n && over[(i + len) % n] {
            len += 1;
        }
        k += len;
        // Out along the flanks to where the surface meets the ground (the
        // deck's abutments).
        let gap_at = |j: usize| match (ground[j % n], surface[j % n]) {
            (Some(g), Some(s)) => s - g,
            _ => 0.0,
        };
        let flank = (FLANK_MAX / STEP).round() as usize;
        let mut i = i;
        for _ in 0..flank {
            if gap_at(i + n - 1) <= FLANK {
                break;
            }
            i = (i + n - 1) % n;
            len += 1;
        }
        for _ in 0..flank {
            if gap_at(i + len) <= FLANK {
                break;
            }
            len += 1;
        }
        let (a, b) = ((i + n - 1) % n, (i + len) % n);
        let length = (len + 1) as f64 * STEP;
        let (Some(ga), Some(gb)) = (ground[a], ground[b]) else { continue };
        if length > MAX_LENGTH {
            continue;
        }
        let line = |j: usize| ga + (gb - ga) * (j + 1) as f64 / (len + 1) as f64;
        let mut off: Vec<f64> = (0..len).filter_map(|j| surface[(i + j) % n].map(|s| (s - line(j)).abs())).collect();
        off.sort_by(f64::total_cmp);
        let drop = (0..len).filter_map(|j| ground[(i + j) % n].map(|g| line(j) - g)).fold(0.0, f64::max);
        if off.is_empty() || off[off.len() / 2] > ON_LINE || drop < MIN_DROP {
            continue;
        }
        let mut deck: Vec<(f64, f64, f64)> = vec![(pts[a].0, pts[a].1, ga)];
        deck.extend((0..len).map(|j| (pts[(i + j) % n].0, pts[(i + j) % n].1, line(j))));
        deck.push((pts[b].0, pts[b].1, gb));
        decks.push(Deck { line: deck, length, drop });
    }
    decks
}

/// Fills the ground under each deck, out to REACH from its line, up to
/// the line's height (never down). Returns the cells raised.
pub fn fill(dtm: &mut Raster, decks: &[Deck]) -> usize {
    let mut raised = 0;
    let (px, py) = dtm.pixel;
    for d in decks {
        let (lo_x, hi_x) = d.line.iter().fold((f64::MAX, f64::MIN), |(lo, hi), p| (lo.min(p.0), hi.max(p.0)));
        let (lo_y, hi_y) = d.line.iter().fold((f64::MAX, f64::MIN), |(lo, hi), p| (lo.min(p.1), hi.max(p.1)));
        let c0 = (((lo_x - REACH - dtm.origin.0) / px).floor().max(0.0)) as usize;
        let c1 = (((hi_x + REACH - dtm.origin.0) / px).ceil().max(0.0) as usize).min(dtm.cols);
        let r0 = (((dtm.origin.1 - hi_y - REACH) / py).floor().max(0.0)) as usize;
        let r1 = (((dtm.origin.1 - lo_y + REACH) / py).ceil().max(0.0) as usize).min(dtm.rows);
        for r in r0..r1 {
            for c in c0..c1 {
                let (x, y) = (dtm.origin.0 + (c as f64 + 0.5) * px, dtm.origin.1 - (r as f64 + 0.5) * py);
                // The nearest point on the deck's line, inside it (not
                // past its ends), and its height.
                let mut best: Option<(f64, f64)> = None;
                for w in d.line.windows(2) {
                    let (a, b) = (w[0], w[1]);
                    let (dx, dy) = (b.0 - a.0, b.1 - a.1);
                    let l2 = dx * dx + dy * dy;
                    if l2 == 0.0 {
                        continue;
                    }
                    let t = ((x - a.0) * dx + (y - a.1) * dy) / l2;
                    if !(0.0..=1.0).contains(&t) {
                        continue;
                    }
                    let dist = (x - a.0 - t * dx).hypot(y - a.1 - t * dy);
                    if best.is_none_or(|bst| dist < bst.0) {
                        best = Some((dist, a.2 + t * (b.2 - a.2)));
                    }
                }
                if let Some((dist, z)) = best
                    && dist <= REACH
                {
                    let v = &mut dtm.data[r * dtm.cols + c];
                    if f64::from(*v) < z || !v.is_finite() {
                        *v = z as f32;
                        raised += 1;
                    }
                }
            }
        }
    }
    raised
}

/// Finds the decks and fills the ground under them; lines for the report.
pub fn bridge(dtm: &mut Raster, dsm: &Raster, outline: &[(f64, f64)]) -> Vec<String> {
    let decks = find(outline, dtm, dsm);
    let raised = fill(dtm, &decks);
    let mut lines = vec![format!(
        "bridges: {} deck(s) the lap crosses, found where the surface model holds a deck over a dip in the ground ({} ground cells raised to it)",
        decks.len(),
        raised
    )];
    for d in &decks {
        let mid = d.line[d.line.len() / 2];
        lines.push(format!("  deck at E {:.0}, N {:.0}: {:.0} m long, the ground {:.1} m below it", mid.0, mid.1, d.length, d.drop));
    }
    lines
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A straight lap (a long thin loop) over a flat 100 m ground with a
    /// 30 m cutting 7 m deep across it: the surface model holds the deck
    /// at the road's level over it, a footbridge 6 m up elsewhere, and a
    /// tree's canopy beside the road. Only the deck is found; the ground
    /// under it is filled to 100 m, the footbridge's ground left.
    #[test]
    fn finds_a_deck_not_a_footbridge_or_trees() {
        let (cols, rows) = (400, 40);
        let mut dtm = Raster::blank(cols, rows, (0.0, 40.0), 1.0, -9999.0, Some(25832));
        let mut dsm = dtm.clone();
        for r in 0..rows {
            for c in 0..cols {
                let x = c as f64 + 0.5;
                let cut = (100.0..130.0).contains(&x);
                dtm.data[r * cols + c] = if cut { 93.0 } else { 100.0 };
                dsm.data[r * cols + c] = if (250.0..253.0).contains(&x) {
                    106.0
                } else if (300.0..320.0).contains(&x) {
                    112.0
                } else {
                    100.0
                };
            }
        }
        // Down the middle and back a metre over (a closed outline).
        let outline = vec![(5.0, 20.0), (395.0, 20.0), (395.0, 21.0), (5.0, 21.0)];
        let decks = find(&outline, &dtm, &dsm);
        assert_eq!(decks.len(), 2, "{decks:?}");
        assert!(decks.iter().all(|d| (d.drop - 7.0).abs() < 0.1 && (29.0..34.0).contains(&d.length)), "{decks:?}");
        let raised = fill(&mut dtm, &decks);
        assert!(raised > 30 * 20, "{raised}");
        assert_eq!(dtm.sample(115.5, 20.5), Some(100.0));
        assert_eq!(dtm.sample(115.5, 39.5), Some(93.0), "beyond REACH stays the road");
        assert_eq!(dtm.sample(251.5, 20.5), Some(100.0));
    }
}
