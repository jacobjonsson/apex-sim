use super::*;
use std::path::Path;

type Sheet = (Vec<RenderVertex>, Vec<u32>);

fn vertex(x: f64, y: f64, z: f64, material: Material) -> RenderVertex {
    RenderVertex { position: Vec3::new(x, y, z), normal: Vec3::Z, color: [0.0; 3], material, offset: 0.0, s: 0.0 }
}

fn sheet(origin: (f64, f64, f64), n: (usize, usize), cell: f64, material: Material) -> Sheet {
    let mut v = Vec::new();
    let mut idx = Vec::new();
    for j in 0..n.1 {
        for i in 0..n.0 {
            let base = v.len() as u32;
            let (x, y) = (origin.0 + i as f64 * cell, origin.1 + j as f64 * cell);
            v.extend([(x, y), (x + cell, y), (x + cell, y + cell), (x, y + cell)].map(|(x, y)| vertex(x, y, origin.2, material)));
            idx.extend([0, 1, 2, 0, 2, 3].map(|k| base + k));
        }
    }
    (v, idx)
}

fn join(a: Sheet, b: Sheet) -> Sheet {
    let (mut v, mut idx) = a;
    let base = v.len() as u32;
    v.extend(b.0);
    idx.extend(b.1.iter().map(|k| k + base));
    (v, idx)
}

fn check(m: &Sheet) -> Vec<Finding> {
    mesh("fixture", &m.0, &m.1, &Limits::default(), |_| false)
}

fn kinds(f: &[Finding]) -> Vec<(Kind, Severity)> {
    let mut k: Vec<_> = f.iter().map(|f| (f.kind, f.severity)).collect();
    k.sort();
    k.dedup();
    k
}

#[test]
fn a_clean_sheet_has_no_findings() {
    assert_eq!(check(&sheet((0.0, 0.0, 1.0), (20, 10), 1.0, Material::Asphalt)), vec![]);
}

#[test]
fn a_reversed_triangle_is_inverted_and_flips_its_neighbours() {
    let mut m = sheet((0.0, 0.0, 0.0), (10, 10), 1.0, Material::Asphalt);
    let t = 3 * (2 * 55);
    m.1.swap(t + 1, t + 2);
    let f = check(&m);
    assert_eq!(kinds(&f), vec![(Kind::FlippedNeighbour, Severity::Fail), (Kind::InvertedNormal, Severity::Fail)]);
    let at = f.iter().find(|f| f.kind == Kind::InvertedNormal).unwrap().at;
    assert!((at.x - 5.67).abs() < 0.01 && (at.y - 5.33).abs() < 0.01, "{at:?}");
}

#[test]
fn a_triangle_facing_down_is_found() {
    let mut m = sheet((0.0, 0.0, 0.0), (10, 10), 1.0, Material::Grass);
    for k in 0..4 {
        m.0[4 * 23 + k].normal = -Vec3::Z;
    }
    let f = check(&m);
    assert_eq!(kinds(&f), vec![(Kind::FacesDown, Severity::Fail)]);
    assert!((f[0].at.x - 3.5).abs() < 0.2 && (f[0].at.y - 2.5).abs() < 0.2, "{:?}", f[0].at);
}

#[test]
fn a_third_triangle_on_an_edge_is_nonmanifold() {
    let mut m = sheet((0.0, 0.0, 0.0), (10, 10), 1.0, Material::Asphalt);
    let base = m.0.len() as u32;
    m.0.extend([vertex(4.0, 4.0, 0.0, Material::Asphalt), vertex(5.0, 5.0, 0.0, Material::Asphalt), vertex(4.5, 4.5, 0.8, Material::Asphalt)]);
    m.1.extend([base, base + 1, base + 2]);
    let f = check(&m);
    let edge = f.iter().find(|f| f.kind == Kind::NonManifoldEdge).expect("found");
    assert_eq!((edge.severity, edge.value), (Severity::Fail, 3.0));
    assert!((edge.at.x - 4.5).abs() < 0.5 && (edge.at.y - 4.5).abs() < 0.5, "{edge:?}");
}

#[test]
fn a_loose_piece_is_an_island() {
    let m = join(sheet((0.0, 0.0, 0.0), (20, 20), 1.0, Material::Grass), sheet((50.0, 50.0, 0.0), (2, 1), 1.0, Material::Grass));
    let f = check(&m);
    assert_eq!(kinds(&f), vec![(Kind::Island, Severity::Warn)]);
    assert!((f[0].at.x - 51.0).abs() < 0.1 && (f[0].value - 4.0).abs() < 1e-9, "{f:?}");
    assert_eq!(pieces(&m.0, &m.1, 1e-3), 2);
}

#[test]
fn a_seam_with_a_step_is_a_crack_unless_covered() {
    let m = join(sheet((0.0, 0.0, 0.0), (10, 10), 1.0, Material::Asphalt), sheet((10.0, 0.0, 0.03), (10, 10), 1.0, Material::Grass));
    let f = check(&m);
    assert_eq!(kinds(&f), vec![(Kind::Crack, Severity::Fail)]);
    assert!(f.iter().all(|f| (f.at.x - 10.0).abs() < 1e-9 && (f.value - 0.03).abs() < 1e-6), "{f:?}");
    let covered = mesh("fixture", &m.0, &m.1, &Limits::default(), |p| p.x > 9.0 && p.x < 11.0);
    assert_eq!(kinds(&covered), vec![(Kind::Crack, Severity::Info)]);
    let small = join(sheet((0.0, 0.0, 0.0), (10, 10), 1.0, Material::Asphalt), sheet((10.01, 0.0, 0.0), (10, 10), 1.0, Material::Asphalt));
    assert_eq!(kinds(&check(&small)), vec![(Kind::Crack, Severity::Warn)]);
}

#[test]
fn a_boundary_of_short_edges_is_not_a_crack_along_itself() {
    assert_eq!(check(&sheet((0.0, 0.0, 1.0), (30, 4), 0.03, Material::Grass)), vec![]);
}

#[test]
fn edges_that_end_over_another_surface_are_no_crack() {
    let overlapping = join(sheet((0.0, 0.0, 0.0), (10, 10), 1.0, Material::Grass), sheet((9.97, 0.0, 0.0), (10, 10), 1.0, Material::Grass));
    assert!(check(&overlapping).iter().all(|f| f.kind != Kind::Crack), "{:?}", check(&overlapping));
    let apart = join(sheet((0.0, 0.0, 0.0), (10, 10), 1.0, Material::Grass), sheet((10.03, 0.0, 0.0), (10, 10), 1.0, Material::Grass));
    assert_eq!(kinds(&check(&apart)), vec![(Kind::Crack, Severity::Fail)]);
}

#[test]
fn two_surfaces_at_one_height_overlap() {
    let lower = sheet((0.0, 0.0, 0.0), (10, 10), 1.0, Material::Asphalt);
    let grass = join(lower.clone(), sheet((4.3, 4.3, 0.004), (2, 2), 1.0, Material::Grass));
    let f = check(&grass);
    let o = f.iter().find(|f| f.kind == Kind::Overlap).expect("an overlap");
    assert_eq!(o.severity, Severity::Fail);
    assert!((4.3..=6.3).contains(&o.at.x) && (o.value - 0.004).abs() < 1e-9, "{o:?}");
    let same = join(lower.clone(), sheet((4.3, 4.3, 0.004), (2, 2), 1.0, Material::Line));
    assert!(check(&same).iter().filter(|f| f.kind == Kind::Overlap).all(|f| f.severity == Severity::Info));
    let stacked = join(lower, sheet((4.3, 4.3, 0.05), (2, 2), 1.0, Material::Grass));
    assert!(check(&stacked).iter().all(|f| f.kind != Kind::Overlap));
}

#[test]
fn a_vertical_step_is_a_sliver() {
    let mut m = sheet((0.0, 0.0, 0.0), (4, 4), 1.0, Material::Kerb);
    let base = m.0.len() as u32;
    m.0.extend([vertex(2.0, 2.0, 0.0, Material::Kerb), vertex(3.0, 2.0005, 0.0, Material::Kerb), vertex(2.5, 2.0, 0.07, Material::Kerb)]);
    for k in 0..3 {
        m.0[base as usize + k].normal = Vec3::new(0.0, -1.0, 0.01);
    }
    m.1.extend([base, base + 1, base + 2]);
    let f = check(&m);
    assert!(f.iter().any(|f| f.kind == Kind::Sliver && f.severity == Severity::Warn), "{f:?}");
}

#[test]
fn mismatched_and_missing_collision_is_found_where_it_is() {
    let m = sheet((0.0, 0.0, 1.0), (20, 20), 1.0, Material::Asphalt);
    let band = Limits::default().track_mismatch;
    let (clean, samples) = surface("fixture", &m.0, &m.1, band, 5.0, |_| Collision::Height(1.0));
    assert_eq!((clean, samples), (vec![], 20 * 20 * 2 * 4));
    let (f, _) = surface("fixture", &m.0, &m.1, band, 5.0, |p| {
        if p.x < 2.0 && p.y < 2.0 {
            Collision::Missing
        } else if (12.0..14.0).contains(&p.x) && (5.0..7.0).contains(&p.y) {
            Collision::Height(1.2)
        } else {
            Collision::Height(1.0)
        }
    });
    assert_eq!(kinds(&f), vec![(Kind::SurfaceMismatch, Severity::Fail), (Kind::NoCollision, Severity::Fail)]);
    let mismatch = f.iter().find(|f| f.kind == Kind::SurfaceMismatch).unwrap();
    assert!((12.0..14.0).contains(&mismatch.at.x) && (5.0..7.0).contains(&mismatch.at.y) && (mismatch.value - 0.2).abs() < 1e-9, "{mismatch:?}");
    assert!(f.iter().find(|f| f.kind == Kind::NoCollision).is_some_and(|f| f.at.x < 2.0 && f.at.y < 2.0));
}

fn oval() -> Track {
    Track::from_toml_str(crate::tests::OVAL).unwrap()
}

#[test]
fn profile_jumps_are_found_at_their_station() {
    let t = oval();
    assert_eq!(profile(t.stations(), &Limits::default()), vec![]);
    let k = t.stations().len() / 3;
    let at_k = |f: &[Finding], kind: Kind| {
        let of: Vec<_> = f.iter().filter(|f| f.kind == kind).collect();
        !of.is_empty() && of.iter().all(|f| (f.s.unwrap() - t.stations()[k].s).abs() < 3.0)
    };
    let mut wide = t.stations().to_vec();
    wide[k].half_width += 0.6;
    let f = profile(&wide, &Limits::default());
    assert!(at_k(&f, Kind::WidthJump) && f.iter().all(|f| f.kind == Kind::WidthJump && f.severity == Severity::Fail), "{f:?}");
    let mut banked = t.stations().to_vec();
    banked[k].bank += 1.0_f64.to_radians();
    assert!(at_k(&profile(&banked, &Limits::default()), Kind::BankJump));
    let mut bumped = t.stations().to_vec();
    bumped[k].centre.z += 0.05;
    let f = profile(&bumped, &Limits::default());
    assert!(at_k(&f, Kind::GradeJump) && f.iter().any(|f| f.severity == Severity::Fail), "{f:?}");
}

#[test]
fn the_oval_is_sound() {
    let r = oval().validate(&Limits::default());
    assert_eq!(r.worst(), None, "{}", r.text());
    assert_eq!(r.checked.track_pieces, 1);
}

#[test]
fn zandvoort_validates_the_same_twice_with_every_finding_placed() {
    let data = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../data");
    let t = Track::load(&data, "tracks/zandvoort.toml").unwrap();
    let r = t.validate(&Limits::default());
    assert_eq!(r, Track::load(&data, "tracks/zandvoort.toml").unwrap().validate(&Limits::default()));
    assert!(r.checked.track_triangles > 100_000 && r.checked.terrain_triangles > 100_000 && r.checked.surface_samples > 1_000_000, "{}", r.summary());
    assert_eq!(r.checked.track_pieces, 2, "the lap and the pit lane");
    for kind in [Kind::NonManifoldEdge, Kind::FlippedNeighbour, Kind::Island, Kind::InvertedNormal, Kind::FacesDown, Kind::WidthJump, Kind::BankJump, Kind::GradeJump, Kind::NoCollision] {
        assert_eq!(r.of(kind).count(), 0, "{}", r.text());
    }
    assert!(r.findings.iter().filter(|f| f.mesh == "track").all(|f| t.locate(f.at, None).offset.abs() < 250.0), "{}", r.text());
    assert!(r.of(Kind::Crack).filter(|f| f.severity == Severity::Info).count() > 10, "the seams under the pit wall are found and called covered");
    let worst_verge = r.of(Kind::SurfaceMismatch).filter(|f| f.mesh == "track").map(|f| f.value).fold(0.0, f64::max);
    assert!(worst_verge < 0.15, "the drawn track sits off the ground the tires feel by {worst_verge} m: {}", r.text());
    assert_eq!(r.of(Kind::SurfaceMismatch).filter(|f| f.mesh == "terrain").count(), 0, "the drawn ground follows the felt ground: {}", r.text());
    for kind in [Kind::Overlap, Kind::Crack, Kind::Sliver] {
        assert!(r.of(kind).all(|f| f.severity == Severity::Info), "no fold, gap or step where the pit lane meets the lap: {}", r.text());
    }
}
