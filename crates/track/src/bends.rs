use crate::{Station, VERGE_FLAT};

pub(crate) const FOLD_SHARE: f64 = 0.9;
const BEND_SLOPE: f64 = 3.0;

pub(crate) fn fit_verge(flat: f64, slope: f64, room: f64) -> (f64, f64) {
    if flat + slope <= room {
        return (flat, slope);
    }
    let mut left = room.max(0.0);
    let mut take = |want: f64| {
        let got = want.clamp(0.0, left);
        left -= got;
        got
    };
    let flat_first = take(flat.min(VERGE_FLAT));
    let slope_first = take(slope.min(BEND_SLOPE));
    let flat_rest = take(flat - flat_first);
    let slope_rest = take(slope - slope_first);
    (flat_first + flat_rest, slope_first + slope_rest)
}

fn bisector(a: &Station, b: &Station, sign: f64) -> Option<f64> {
    let w = (b.centre.x - a.centre.x, b.centre.y - a.centre.y);
    let toward = sign * (w.0 * a.left.x + w.1 * a.left.y);
    (toward > 1e-9).then(|| (w.0 * w.0 + w.1 * w.1) / (2.0 * toward))
}

pub(crate) fn fold_limits(stations: &[Station], reach: &[[f64; 2]], window: usize) -> Vec<[f64; 2]> {
    let n = stations.len();
    let window = window.min(n / 2).max(1) as isize;
    (0..n)
        .map(|i| {
            let a = &stations[i];
            std::array::from_fn(|side| {
                let sign = if side == 0 { -1.0 } else { 1.0 };
                (-window..=window)
                    .filter(|&k| k != 0)
                    .filter_map(|k| {
                        let j = (i as isize + k).rem_euclid(n as isize) as usize;
                        bisector(a, &stations[j], sign).filter(|&d| FOLD_SHARE * d < reach[i][side])
                    })
                    .fold(f64::INFINITY, f64::min)
                    * FOLD_SHARE
            })
        })
        .collect()
}


#[cfg(test)]
mod tests {
    use super::*;
    use apex_core::fmath::PortableMath;
    use crate::validate::{Kind, Limits, Severity};
    use crate::{Material, Track};

    const STADIUM: &str = r#"
        name = "stadium"
        width = 12.0
        roughness = 0.0
        points = [[0, 0, 0], [100, 0, 0], [200, 0, 0], [209.567, 1.903, 0], [217.678, 7.322, 0], [223.097, 15.433, 0], [225, 25, 0], [223.097, 34.567, 0], [217.678, 42.678, 0], [209.567, 48.097, 0], [200, 50, 0], [100, 50, 0], [0, 50, 0], [-9.567, 48.097, 0], [-17.678, 42.678, 0], [-23.097, 34.567, 0], [-25, 25, 0], [-23.097, 15.433, 0], [-17.678, 7.322, 0], [-9.567, 1.903, 0]]

        [[runoff]]
        surface = "gravel"
        side = "left"
        from = 150
        to = 330
        depth = 40
    "#;

    #[test]
    fn a_verge_gives_its_slope_before_its_gravel_and_keeps_its_grass_flat_first() {
        assert_eq!(fit_verge(20.0, 5.0, 40.0), (20.0, 5.0));
        assert_eq!(fit_verge(20.0, 5.0, 23.0), (20.0, 3.0));
        assert_eq!(fit_verge(20.0, 5.0, 10.0), (7.0, 3.0));
        assert_eq!(fit_verge(20.0, 5.0, 4.0), (3.0, 1.0));
        assert_eq!(fit_verge(20.0, 5.0, 2.0), (2.0, 0.0));
        assert_eq!(fit_verge(20.0, 5.0, -1.0), (0.0, 0.0));
    }

    #[test]
    fn a_hairpins_inside_reaches_its_own_centre_without_folding() {
        let t = Track::from_toml_str(STADIUM).unwrap();
        let apex = t.station_index(239.0);
        let st = &t.stations()[apex];
        let radius = 1.0 / st.curvature.abs();
        let reach = t.verge_outer(apex)[1];
        assert!(reach > 0.8 * radius + 1.0 && reach <= FOLD_SHARE * 25.0 + 1e-6, "the inside reaches {reach:.2} m at a {radius:.1} m bend");
        let report = t.validate(&Limits::default());
        for kind in [Kind::NonManifoldEdge, Kind::FlippedNeighbour, Kind::InvertedNormal, Kind::FacesDown, Kind::Overlap] {
            assert!(report.of(kind).all(|f| f.severity == Severity::Info), "{}", report.text());
        }
        let (vertices, _) = t.track_render_mesh();
        let plan = |a: apex_core::math::Vec3, b: apex_core::math::Vec3| (a.x - b.x).phypot(a.y - b.y);
        for v in vertices.iter().filter(|v| v.material != Material::RunoffAsphalt) {
            let own = plan(v.position, t.stations()[t.station_index(v.s)].centre);
            let nearest = t.stations().iter().map(|st| plan(v.position, st.centre)).fold(f64::INFINITY, f64::min);
            assert!(own < nearest + 0.6, "a vertex of s {:.1} lies {own:.2} m from its own centre, {nearest:.2} m from another", v.s);
        }
    }
}
