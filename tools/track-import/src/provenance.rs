//! Measurement provenance (APE-412): the build's `stations.csv` in the
//! diagnostics folder, one row per 1 m station of the lap from the start
//! line, saying where each number came from before it was smoothed, so the
//! track editor (its findings, `track-editor findings`) and an agent can
//! tell a measured edge from one interpolated over a gap.
//!
//! ```text
//! s,E,N,left_src,left_raw,left_off,left_half,right_src,right_raw,right_off,right_half,shift,fit_rms,refit,despiked,limit,z_measured,bank_measured,z,bank,elevation
//! ```
//!
//! - `s`: distance along the built centreline from the start line [m]
//!   (the track file's own s differs by centimetres: match rows to its
//!   stations by `E`, `N`);
//! - `E`, `N`: the station's centre on the source grid [m];
//! - per side (`left`, `right`, in the direction of travel):
//!   - `src`: where the edge came from: `photo` (the aerial photo's
//!     asphalt-ness band), `intensity` (LiDAR intensity), `grass` (the
//!     mapped grass), `hand` (an `[[edge]]` of the edits file), `filled`
//!     (nothing found: interpolated over the gap) or `none` (nothing found
//!     on that side anywhere on the lap);
//!   - `raw`: the edge as measured, its distance along the search ray from
//!     the search's base point [m] (empty where nothing was found);
//!   - `off`: that measured point's distance from the final centreline,
//!     outwards [m] (empty where nothing was found);
//!   - `half`: the final, smoothed half-width [m] (level, as seen from
//!     above): `off - half` is what the smoothing moved the edge;
//! - `shift`: the centre shift applied (positive left) [m];
//! - `fit_rms`: the surface plane fit's RMS residual [m];
//! - `refit`: 1 where that fit was redone without outlying ground;
//! - `despiked`: 1 where the height and bank were bridged over a spike;
//! - `limit`: the limits that held the width or the centre there, joined by
//!   `+` (empty: none): `band_max` / `band_min` (the measured width held to
//!   the typical + 3.5 m / - 1.5 m), `shift` (the measured centre shift held
//!   to 3 m), `bend` (the hairpin cap, an outer edge not found), `fold`
//!   (the same cap where hand edges set the width, the inside giving way
//!   first), `hand_min` (hand edges closer than the narrowest width). On
//!   the stations a hand edge sets, `band_*` is only the measured side's
//!   half band and `shift` does not act (APE-422);
//! - `z_measured`, `bank_measured`: the height (in the terrain's own
//!   vertical datum [m], what an elevation edit's `set` gives) and bank
//!   [deg] as measured and smoothed; `z`, `bank`: as built, after the
//!   elevation edits (APE-424);
//! - `elevation`: the elevation edits that changed the station, joined by
//!   `+` (empty: none).

use crate::build::{Built, EdgeFrom};
use std::fmt::Write as _;

/// The file's name in the diagnostics folder.
pub const FILE: &str = "stations.csv";

/// The header line.
pub const HEADER: &str = "s,E,N,left_src,left_raw,left_off,left_half,right_src,right_raw,right_off,right_half,shift,fit_rms,refit,despiked,limit,z_measured,bank_measured,z,bank,elevation";

/// The edge source's name for a side: the band by what it is (`what`: the
/// build's `edges_what`), `none` for a side never found anywhere.
fn source_name(from: EdgeFrom, what: &str, side_found: bool) -> &'static str {
    match from {
        EdgeFrom::Band if what.contains("photo") => "photo",
        EdgeFrom::Band => "intensity",
        EdgeFrom::Grass => "grass",
        EdgeFrom::Hand => "hand",
        EdgeFrom::Filled if side_found => "filled",
        EdgeFrom::Filled => "none",
    }
}

/// `stations.csv` for a build.
pub fn csv(built: &Built) -> String {
    let p = &built.provenance;
    let found: [bool; 2] = std::array::from_fn(|side| p.source.iter().any(|s| s[side] != EdgeFrom::Filled));
    let mut out = String::with_capacity(96 * p.s.len() + HEADER.len() + 1);
    out.push_str(HEADER);
    out.push('\n');
    let opt = |v: Option<f64>| v.map_or(String::new(), |v| format!("{v:.3}"));
    for (j, st) in built.stations.iter().enumerate().take(p.s.len()) {
        let half = 0.5 * st[4];
        let _ = write!(out, "{:.2},{:.2},{:.2}", p.s[j], st[0], st[1]);
        for side in 0..2 {
            let _ = write!(out, ",{},{},{},{half:.3}", source_name(p.source[j][side], built.edges_what, found[side]), opt(p.raw[j][side]), opt(p.raw_offset[j][side]));
        }
        let limit = p.limit.get(j).map_or(String::new(), |l| l.names());
        let _ = write!(out, ",{:.3},{:.3},{},{},{limit}", p.shift[j], p.fit_rms[j], u8::from(p.refit[j]), u8::from(p.despiked[j]));
        let (z0, b0) = (p.z_measured.get(j).copied().unwrap_or(st[2]), p.bank_measured.get(j).copied().unwrap_or(st[3]));
        let by = p.elevation.get(j).map_or(String::new(), |v| v.join("+"));
        let _ = writeln!(out, ",{z0:.3},{b0:.2},{:.3},{:.2},{by}", st[2], st[3]);
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::build::{Heightmap, Limits, Provenance};

    fn built(sources: Vec<[EdgeFrom; 2]>, what: &'static str) -> Built {
        let n = sources.len();
        let raw: Vec<[Option<f64>; 2]> = sources.iter().map(|s| s.map(|f| (f != EdgeFrom::Filled).then_some(5.25))).collect();
        Built {
            knots: Vec::new(),
            profile: Vec::new(),
            width: 10.0,
            width_measured: (1.0, 0.0),
            width_from_recipe: false,
            edges_from_intensity: 0.0,
            edges_found: 0.0,
            edges_what: what,
            edges_from_grass_alone: None,
            origin: (0.0, 0.0, 0.0),
            heightmap: Heightmap { origin: (0.0, 0.0), cell: 2.0, cols: 0, rows: 0, z: Vec::new() },
            report: Vec::new(),
            stations: (0..n).map(|i| [100.0 + i as f64, 200.0, 5.0, 0.0, 10.5]).collect(),
            start_miss: 0.0,
            max_grade: 0.0,
            fit_residual: 0.0,
            missing_ground: 0,
            forced_edges_set: Vec::new(),
            provenance: Provenance {
                s: (0..n).map(|i| i as f64).collect(),
                raw_offset: raw.iter().map(|r| r.map(|v| v.map(|v| v - 0.1))).collect(),
                raw,
                source: sources,
                shift: vec![0.5; n],
                limit: (0..n)
                    .map(|i| match i {
                        1 => Limits::BAND_MAX,
                        2 => {
                            let mut l = Limits::SHIFT;
                            l.add(Limits::FOLD);
                            l
                        }
                        _ => Limits::NONE,
                    })
                    .collect(),
                fit_rms: vec![0.0123; n],
                refit: (0..n).map(|i| i == 1).collect(),
                despiked: (0..n).map(|i| i == 2).collect(),
                z_measured: vec![4.5; n],
                bank_measured: vec![0.0; n],
                elevation: (0..n).map(|i| if i == 3 { vec!["z1".to_string(), "z2".to_string()] } else { Vec::new() }).collect(),
            },
            elevation: Vec::new(),
            lift: crate::elevation::Lift::none(),
        }
    }

    /// One row a station; each side's source by name (the band by what it
    /// is), empty raw values where nothing was found, `none` for a side
    /// never found.
    #[test]
    fn writes_one_row_a_station() {
        use EdgeFrom::*;
        let b = built(vec![[Band, Filled], [Grass, Filled], [Hand, Filled], [Filled, Filled]], "the aerial photo");
        let text = csv(&b);
        let lines: Vec<&str> = text.lines().collect();
        assert_eq!(lines[0], HEADER);
        assert_eq!(lines.len(), 5);
        assert_eq!(lines[1], "0.00,100.00,200.00,photo,5.250,5.150,5.250,none,,,5.250,0.500,0.012,0,0,,4.500,0.00,5.000,0.00,");
        assert_eq!(lines[2], "1.00,101.00,200.00,grass,5.250,5.150,5.250,none,,,5.250,0.500,0.012,1,0,band_max,4.500,0.00,5.000,0.00,");
        assert!(lines[3].starts_with("2.00,102.00,200.00,hand,") && lines[3].ends_with(",0,1,shift+fold,4.500,0.00,5.000,0.00,"), "{}", lines[3]);
        assert!(lines[4].contains(",filled,,,5.250,") && lines[4].ends_with(",5.000,0.00,z1+z2"), "{}", lines[4]);
        assert_eq!(lines.iter().map(|l| l.split(',').count()).collect::<Vec<_>>(), [21; 5]);
        let lidar = csv(&built(vec![[Band, Band]], "LiDAR intensity"));
        assert!(lidar.lines().nth(1).unwrap().contains(",intensity,"));
    }
}
