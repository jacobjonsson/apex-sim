//! The nearest station to a point, for [`crate::Track::locate`] (APE-394).
//!
//! A lookup runs several times every physics step (the lap timer, the
//! robot, its marshal), so it reads the stations' centres as columns of
//! their own: 16 bytes a station rather than a whole `Station`. Without
//! a hint it searches a grid of the centres outward from the point,
//! rather than every station; with one it searches a narrow window round
//! the hint and widens to the full window only when it cannot prove the
//! narrow one holds the answer.
//!
//! Both choose exactly the station the plain scans chose (the reference
//! scans below, which the tests hold them to): the least squared
//! horizontal distance, computed the same way, and among equal distances
//! the first in the scan's order.

#![deny(clippy::disallowed_types)]

/// A hinted lookup searches this many stations either side of the hint.
pub(crate) const HINT_REACH: usize = 60;
/// A hinted lookup first searches this far either side of the hint [m]
/// (in stations, at least one): far enough for the car's next position
/// and for its wheels round its own station.
const NEAR_REACH: f64 = 16.0;
/// Grid cell size [m]: a cell holds a few metres of centreline (two runs
/// of it where the track passes itself), so a point on the track settles
/// in the 3 x 3 cells round it.
const CELL: f64 = 8.0;
/// Rounding allowance [m] when a distance bound rules stations out: a
/// station is passed over only when it is certainly farther, by more than
/// the rounding in distances of a few kilometres (~1e-12 m).
const MARGIN: f64 = 1e-6;

/// The stations' centres, and the indexes over them.
#[derive(Debug)]
pub(crate) struct StationCentres {
    /// Centre per station, horizontal [m].
    x: Vec<f64>,
    y: Vec<f64>,
    /// A hinted lookup's narrow window: this many stations either side.
    near: usize,
    /// Per station: the least horizontal distance from its centre to the
    /// centre of any station more than `near` and at most [`HINT_REACH`]
    /// away, either way round [m]. A point within d of the hint is at
    /// least this less d from all of those. Minus infinity when the hint
    /// window wraps onto itself (fewer than 2 x [`HINT_REACH`] + 1
    /// stations), so the narrow window is never trusted there.
    clear: Vec<f64>,
    /// Grid of the stations by centre, [`CELL`] square from `min`, row by
    /// row; each cell's stations are `items[starts[c]..starts[c + 1]]`, in
    /// increasing index.
    min: (f64, f64),
    dims: (usize, usize),
    starts: Vec<u32>,
    items: Vec<u32>,
}

impl StationCentres {
    /// Indexes the centres (x, y per station, in order round the lap)
    /// of stations `spacing` apart [m].
    pub(crate) fn build(centres: impl IntoIterator<Item = (f64, f64)>, spacing: f64) -> Self {
        let (x, y): (Vec<f64>, Vec<f64>) = centres.into_iter().unzip();
        let n = x.len();
        let near = ((NEAR_REACH / spacing).ceil() as usize).clamp(1, HINT_REACH);
        let clear = (0..n)
            .map(|i| {
                if n < 2 * HINT_REACH + 1 {
                    return f64::NEG_INFINITY;
                }
                (near + 1..=HINT_REACH)
                    .flat_map(|k| [(i + k) % n, (i + n - k) % n])
                    .map(|j| (x[j] - x[i]).hypot(y[j] - y[i]))
                    .fold(f64::INFINITY, f64::min)
            })
            .collect();

        let lo = (x.iter().copied().fold(f64::INFINITY, f64::min), y.iter().copied().fold(f64::INFINITY, f64::min));
        let hi = (x.iter().copied().fold(f64::NEG_INFINITY, f64::max), y.iter().copied().fold(f64::NEG_INFINITY, f64::max));
        let (lo, hi) = if n == 0 { ((0.0, 0.0), (0.0, 0.0)) } else { (lo, hi) };
        let dims = (((hi.0 - lo.0) / CELL).floor() as usize + 1, ((hi.1 - lo.1) / CELL).floor() as usize + 1);
        let mut centres = Self { x, y, near, clear, min: lo, dims, starts: Vec::new(), items: Vec::new() };
        // Compressed rows: count per cell, prefix sums, then fill in
        // station order (so each cell lists its stations in index order).
        let cell_of = |c: &Self, i: usize| {
            let (cx, cy) = c.cell_of(c.x[i], c.y[i]);
            cy as usize * c.dims.0 + cx as usize
        };
        let mut starts = vec![0u32; dims.0 * dims.1 + 1];
        for i in 0..n {
            starts[cell_of(&centres, i) + 1] += 1;
        }
        for c in 1..starts.len() {
            starts[c] += starts[c - 1];
        }
        let mut fill = starts.clone();
        let mut items = vec![0u32; n];
        for i in 0..n {
            let c = cell_of(&centres, i);
            items[fill[c] as usize] = i as u32;
            fill[c] += 1;
        }
        centres.starts = starts;
        centres.items = items;
        centres
    }

    /// Squared horizontal distance from station `i`'s centre to (px, py)
    /// [m^2], in the reference scans' arithmetic (ties must stay ties).
    #[inline]
    fn dist2(&self, i: usize, px: f64, py: f64) -> f64 {
        (self.x[i] - px).powi(2) + (self.y[i] - py).powi(2)
    }

    /// The grid cell holding (x, y), clamped into the grid.
    fn cell_of(&self, x: f64, y: f64) -> (i64, i64) {
        let c = |v: f64, lo: f64, dim: usize| (((v - lo) / CELL).floor() as i64).clamp(0, dim as i64 - 1);
        (c(x, self.min.0, self.dims.0), c(y, self.min.1, self.dims.1))
    }

    /// The station nearest (px, py), with a hint (the previous result's
    /// index) among those within [`HINT_REACH`] of it, else among all.
    /// Equal to [`Self::scan`] (with no stations, 0).
    pub(crate) fn nearest(&self, px: f64, py: f64, hint: Option<usize>) -> usize {
        match hint {
            Some(h) => self.nearest_near(px, py, h),
            None => self.nearest_anywhere(px, py),
        }
    }

    /// Hinted: the narrow window first. A station outside it but inside
    /// the full one is at least `clear[h]` from the hint's centre, so at
    /// least that less the point's distance from the hint from the point:
    /// when the narrow window's best is nearer than that, it is the full
    /// window's best, and the first of its ties in the full window's order
    /// too (the narrow window is a run of that order). Else the full
    /// window, as the scan.
    fn nearest_near(&self, px: f64, py: f64, hint: usize) -> usize {
        let n = self.x.len();
        if n == 0 {
            return 0;
        }
        let h = hint % n;
        let first_min = |reach: usize| {
            let r = reach as isize;
            let mut best = (f64::INFINITY, None);
            for k in -r..=r {
                let i = (h as isize + k).rem_euclid(n as isize) as usize;
                let d = self.dist2(i, px, py);
                // Strictly less: the first of equals stays (NaN never wins,
                // as total_cmp ranks it last).
                if best.1.is_none() || d.total_cmp(&best.0).is_lt() {
                    best = (d, Some(i));
                }
            }
            (best.0, best.1.unwrap_or(0))
        };
        let (d2, best) = first_min(self.near);
        if d2.sqrt() + MARGIN < self.clear[h] - self.dist2(h, px, py).sqrt() {
            return best;
        }
        first_min(HINT_REACH).1
    }

    /// Unhinted: the grid's cells in growing squares round the point's
    /// cell, until no station outside the square can be as near as the
    /// best found. Among equal distances the lowest index, as the scan.
    fn nearest_anywhere(&self, px: f64, py: f64) -> usize {
        let n = self.x.len();
        if n == 0 || !(px.is_finite() && py.is_finite()) {
            return self.scan_all(px, py);
        }
        let (cx, cy) = self.cell_of(px, py);
        let last = (self.dims.0 as i64 - 1, self.dims.1 as i64 - 1);
        let mut best = (f64::INFINITY, usize::MAX);
        let mut visit = |c: (i64, i64)| {
            let cell = c.1 as usize * self.dims.0 + c.0 as usize;
            for &i in &self.items[self.starts[cell] as usize..self.starts[cell + 1] as usize] {
                let (i, d) = (i as usize, self.dist2(i as usize, px, py));
                if d < best.0 || (d == best.0 && i < best.1) {
                    best = (d, i);
                }
            }
            best.0
        };
        let mut found = visit((cx, cy));
        for r in 1.. {
            // The searched square: cells cx - r + 1 ..= cx + r - 1 (and
            // so on), clamped. Nothing lies beyond a side at the grid's
            // edge; the rest are this far from the point at least.
            let (x0, x1, y0, y1) = ((cx - r + 1).max(0), (cx + r - 1).min(last.0), (cy - r + 1).max(0), (cy + r - 1).min(last.1));
            let edge = |k: i64| k as f64 * CELL;
            let bound = [
                (x0 > 0).then(|| px - (self.min.0 + edge(x0))),
                (x1 < last.0).then(|| self.min.0 + edge(x1 + 1) - px),
                (y0 > 0).then(|| py - (self.min.1 + edge(y0))),
                (y1 < last.1).then(|| self.min.1 + edge(y1 + 1) - py),
            ]
            .into_iter()
            .flatten()
            .fold(f64::INFINITY, |a, b| a.min(b.max(0.0)));
            if found.sqrt() + MARGIN < bound || bound == f64::INFINITY {
                break;
            }
            // The ring r out: its top and bottom rows, then its sides.
            for x in (cx - r).max(0)..=(cx + r).min(last.0) {
                for y in [cy - r, cy + r] {
                    if (0..=last.1).contains(&y) {
                        found = visit((x, y));
                    }
                }
            }
            for y in (cy - r + 1).max(0)..=(cy + r - 1).min(last.1) {
                for x in [cx - r, cx + r] {
                    if (0..=last.0).contains(&x) {
                        found = visit((x, y));
                    }
                }
            }
        }
        best.1
    }

    /// Every station, first of the least: the reference for an unhinted
    /// lookup (and its fallback for a point that is not finite).
    fn scan_all(&self, px: f64, py: f64) -> usize {
        (0..self.x.len()).min_by(|&a, &b| self.dist2(a, px, py).total_cmp(&self.dist2(b, px, py))).unwrap_or(0)
    }

    /// The plain scan [`Self::nearest`] must equal: all stations without a
    /// hint, else the [`HINT_REACH`] either side of it, in order from
    /// `hint - HINT_REACH`, the first of the least.
    #[cfg(test)]
    fn scan(&self, px: f64, py: f64, hint: Option<usize>) -> usize {
        let n = self.x.len();
        match hint {
            Some(h) => {
                let r = HINT_REACH as isize;
                (-r..=r)
                    .map(|k| (h as isize + k).rem_euclid(n as isize) as usize)
                    .min_by(|&a, &b| self.dist2(a, px, py).total_cmp(&self.dist2(b, px, py)))
                    .unwrap_or(0)
            }
            None => self.scan_all(px, py),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Deterministic uniform numbers in [0, 1) (xorshift).
    struct Rng(u64);
    impl Rng {
        fn next(&mut self) -> f64 {
            self.0 ^= self.0 << 13;
            self.0 ^= self.0 >> 7;
            self.0 ^= self.0 << 17;
            (self.0 >> 11) as f64 / (1u64 << 53) as f64
        }
        fn below(&mut self, n: usize) -> usize {
            (self.next() * n as f64) as usize % n.max(1)
        }
    }

    /// Checks `nearest` against the scan at `points` points: without a
    /// hint, and with hints near the answer (as the lap timer's) and
    /// anywhere. Returns how many tied (more than one station at the
    /// least distance), so a test can insist ties were exercised.
    fn agrees(c: &StationCentres, points: usize, point: &mut dyn FnMut(&mut Rng) -> (f64, f64), seed: u64) -> usize {
        let mut rng = Rng(seed);
        let n = c.x.len();
        let mut ties = 0;
        for _ in 0..points {
            let (px, py) = point(&mut rng);
            let want = c.scan(px, py, None);
            assert_eq!(c.nearest(px, py, None), want, "no hint, ({px}, {py})");
            let least = c.dist2(want, px, py);
            ties += usize::from((0..n).filter(|&i| c.dist2(i, px, py) == least).count() > 1);
            let near = (want + n + rng.below(2 * c.near + 3)).saturating_sub(c.near + 1) % n;
            for h in [want, near, rng.below(n), want + 3 * n] {
                assert_eq!(c.nearest(px, py, Some(h)), c.scan(px, py, Some(h)), "hint {h}, ({px}, {py})");
            }
        }
        ties
    }

    /// A long thin loop of whole-metre centres, 300 x 6 m (its ends are
    /// hairpins, where stations within the hint window come within 6 m of
    /// each other), queried at half metres: many exact ties.
    #[test]
    fn the_index_chooses_as_the_scan_does_ties_included() {
        let mut centres = Vec::new();
        centres.extend((0..300).map(|x| (f64::from(x), 0.0)));
        centres.extend((0..6).map(|y| (300.0, f64::from(y))));
        centres.extend((1..=300).rev().map(|x| (f64::from(x), 6.0)));
        centres.extend((1..=6).rev().map(|y| (0.0, f64::from(y))));
        // A station repeated: an exact tie wherever the point is.
        centres.insert(150, centres[150]);
        let c = StationCentres::build(centres, 1.0);
        let mut grid = |r: &mut Rng| ((r.next() * 640.0).floor() * 0.5 - 10.0, (r.next() * 52.0).floor() * 0.5 - 10.0);
        let ties = agrees(&c, 20_000, &mut grid, 0x9E37_79B9_7F4A_7C15);
        assert!(ties > 1000, "ties exercised: {ties}");
        // Anywhere, near and far (far outside the grid too).
        let mut wide = |r: &mut Rng| (r.next() * 3000.0 - 1500.0, r.next() * 3000.0 - 1500.0);
        agrees(&c, 5_000, &mut wide, 7);
    }

    /// Zandvoort's stations, at random points on and round the track and
    /// across its whole extent.
    #[test]
    fn the_index_chooses_as_the_scan_does_at_zandvoort() {
        let t = crate::zandvoort_with(|_| {});
        let st = t.stations();
        let c = StationCentres::build(st.iter().map(|s| (s.centre.x, s.centre.y)), t.length() / st.len() as f64);
        let mut on = |r: &mut Rng| {
            let s = st[r.below(st.len())];
            let offset = (r.next() * 2.0 - 1.0) * 30.0;
            let p = s.centre + s.left * offset + s.tangent * (r.next() - 0.5);
            (p.x, p.y)
        };
        agrees(&c, 20_000, &mut on, 1);
        let (x0, x1) = st.iter().fold((f64::MAX, f64::MIN), |a, s| (a.0.min(s.centre.x), a.1.max(s.centre.x)));
        let (y0, y1) = st.iter().fold((f64::MAX, f64::MIN), |a, s| (a.0.min(s.centre.y), a.1.max(s.centre.y)));
        let mut anywhere = |r: &mut Rng| (x0 - 100.0 + r.next() * (x1 - x0 + 200.0), y0 - 100.0 + r.next() * (y1 - y0 + 200.0));
        agrees(&c, 5_000, &mut anywhere, 2);
    }

    /// Fewer stations than the hint window: it wraps onto itself, and
    /// the narrow window is never trusted.
    #[test]
    fn a_short_loop_scans_its_whole_window() {
        let c = StationCentres::build((0..50).map(|k| (f64::from(k).cos() * 8.0, f64::from(k).sin() * 8.0)), 1.0);
        let mut point = |r: &mut Rng| (r.next() * 30.0 - 15.0, r.next() * 30.0 - 15.0);
        agrees(&c, 2_000, &mut point, 3);
        let empty = StationCentres::build(std::iter::empty(), 1.0);
        assert_eq!((empty.nearest(1.0, 2.0, None), empty.nearest(1.0, 2.0, Some(4))), (0, 0));
    }
}

