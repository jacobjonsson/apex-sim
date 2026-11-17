//! Track statistics: length, sectors and track limits, surface grip by
//! material (painted lines, wetness), corners (with radius and where), elevation,
//! terrain (its range and steepest slope, and the steepest verge against
//! the old flat z = 0 ground), and a centreline CSV for plotting.
//!
//! Usage: track-info [TRACK]   (a library id such as zandvoort, or a
//!                              track file relative to data/; default: the
//!                              library's first track, zandvoort)
//! Writes out/track-info/<file stem>.csv: s, x, y, z, bank_deg, radius.

use apex_core::telemetry::{Channel, Recorder};
use apex_track::{Material, Track, TrackLibrary};
use std::path::Path;

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let arg = std::env::args().nth(1);
    let data = Path::new("data");
    let (sel, track) = Track::open(data, arg.as_deref())?;
    let file = sel.file.clone();
    match sel.id.as_deref().and_then(|id| TrackLibrary::load(data).ok()?.get(id).cloned()) {
        Some(e) => println!("track {}: {} ({}), {}\n  credits: {}\n  licence: {}", e.id, e.name, e.layout, e.country, e.credits, e.licence),
        None => println!("track file {file} (not in the track library)"),
    }
    println!("  data digest {:016x}", track.data_digest());
    let st = track.stations();
    let def = &track.definition;
    let (narrow, wide) = track.edge_offset_range();
    println!("{}: {:.0} m, {:.1} .. {:.1} m wide, {} stations", track.name(), track.length(), 2.0 * narrow, 2.0 * wide, st.len());
    let (lo, hi) = st.iter().fold((f64::MAX, f64::MIN), |(lo, hi), s| (lo.min(s.centre.z), hi.max(s.centre.z)));
    println!("elevation {lo:.1} .. {hi:.1} m");
    let [_, s2, s3] = track.sector_starts();
    println!(
        "sectors: 0 .. {s2:.0} .. {s3:.0} .. {:.0} m; track limits {narrow:.1} .. {wide:.1} m either side of the centreline (edge line inside)",
        track.length()
    );
    let c = track.conditions();
    let grip = |m: Material| track.properties(m).grip;
    println!(
        "surface: painted lines {:.2} dry, wetness {:.2}: grip asphalt {:.3}, lines {:.3}, kerbs {:.3}, grass {:.3}",
        c.line_grip,
        c.wetness,
        grip(Material::Asphalt),
        grip(Material::Line),
        grip(Material::Kerb),
        grip(Material::Grass)
    );

    // Terrain, and the verges against the old flat z = 0 ground.
    let mut flat_def = def.clone();
    flat_def.terrain = false;
    flat_def.heightmap = None;
    let flat = Track::build(flat_def)?;
    let (t_lo, t_hi) = track.terrain().range();
    let (steepest, sx, sy) = track.terrain_max_slope();
    println!(
        "terrain {t_lo:.2} .. {t_hi:.2} m, steepest off the track {:.2} deg at ({sx:.0}, {sy:.0}); verge meets it within {:.2} mm",
        steepest.to_degrees(),
        1e3 * track.verge_edge_step()
    );
    for (label, t) in [("flat ground", &flat), ("terrain", &track)] {
        let v = t.verge_slope();
        println!(
            "  verge slope, {label:<11}: max {:>5.2} deg at s = {:>4.0} m ({}), 95 % under {:.2} deg",
            v.max.to_degrees(),
            v.s,
            if v.side > 0.0 { "left" } else { "right" },
            v.p95.to_degrees()
        );
    }

    // Corners: runs where the radius is under 150 m.
    println!("\ncorners (radius < 150 m):");
    let n = st.len();
    let mut i = 0;
    // Start outside a corner so none is split across the line.
    while i < n && st[i].curvature.abs() > 1.0 / 150.0 {
        i += 1;
    }
    let start = i;
    let mut count = 0;
    for k in 0..n {
        let idx = (start + k) % n;
        let curved = st[idx].curvature.abs() > 1.0 / 150.0;
        let prev = st[(idx + n - 1) % n].curvature.abs() > 1.0 / 150.0;
        if curved && !prev {
            // Walk the corner.
            let mut j = idx;
            let mut tightest = idx;
            let mut turn = 0.0;
            while st[j].curvature.abs() > 1.0 / 150.0 {
                if st[j].curvature.abs() > st[tightest].curvature.abs() {
                    tightest = j;
                }
                turn += st[j].curvature * track.length() / n as f64;
                j = (j + 1) % n;
                if j == idx {
                    break;
                }
            }
            count += 1;
            let dir = if turn > 0.0 { "left" } else { "right" };
            println!(
                "  T{count:<2} s = {:>5.0} m  {dir:<5} {:>4.0} deg  min radius {:>5.1} m at ({:.0}, {:.0})",
                st[idx].s,
                turn.to_degrees().abs(),
                1.0 / st[tightest].curvature.abs(),
                st[tightest].centre.x,
                st[tightest].centre.y
            );
        }
    }

    // Kerbs: runs per side.
    println!("\nkerbs:");
    let kerbs = track.kerbs();
    for (side, name) in [(1, "left"), (0, "right")] {
        let first = (0..n).find(|&i| !kerbs[i][side]).unwrap_or(0);
        let mut runs = Vec::new();
        let mut from = None;
        for k in 1..=n {
            let i = (first + k) % n;
            match (kerbs[i][side], from) {
                (true, None) => from = Some(st[i].s),
                (false, Some(a)) => {
                    runs.push(format!("{a:.0}-{:.0}", st[i].s));
                    from = None;
                }
                _ => {}
            }
        }
        println!("  {name:<5}: {}", if runs.is_empty() { "none".to_string() } else { runs.join(", ") });
    }

    let reach = wide + track.widest_kerb_strip();
    let close = track.close_approaches(2.0 * (reach + def.verge_width));
    if !close.is_empty() {
        println!("\nverges overlap at (s1, s2, distance): {close:.0?}");
    }

    let channels = ["s", "x", "y", "z", "bank_deg", "radius"].map(|name| Channel::new(name, ""));
    let mut rec = Recorder::new(channels.to_vec());
    for s in st {
        rec.record(&[s.s, s.centre.x, s.centre.y, s.centre.z, s.bank.to_degrees(), 1.0 / s.curvature.abs().max(1e-6)]);
    }
    let stem = Path::new(&file).file_stem().and_then(|s| s.to_str()).unwrap_or("track");
    let out = Path::new("out/track-info").join(format!("{stem}.csv"));
    std::fs::create_dir_all("out/track-info")?;
    rec.write_csv(std::io::BufWriter::new(std::fs::File::create(&out)?))?;
    println!("\nwrote {}", out.display());
    Ok(())
}
