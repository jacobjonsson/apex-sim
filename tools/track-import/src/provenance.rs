use crate::build::{Built, EdgeFrom};
use std::fmt::Write as _;

pub const FILE: &str = "stations.csv";

pub const HEADER: &str = "s,E,N,left_src,left_raw,left_off,left_half,right_src,right_raw,right_off,right_half,shift,fit_rms,refit,despiked,limit,z_measured,bank_measured,z,bank,elevation";

fn source_name(from: EdgeFrom, what: &str, side_found: bool) -> &'static str {
    match from {
        EdgeFrom::Band if what.contains("photo") => "photo",
        EdgeFrom::Band => "intensity",
        EdgeFrom::Grass => "grass",
        EdgeFrom::Hand => "hand",
        EdgeFrom::Barrier => "barrier",
        EdgeFrom::Filled if side_found => "filled",
        EdgeFrom::Filled => "none",
    }
}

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
