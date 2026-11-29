use crate::{Station, VERGE_FLAT};
use apex_core::fmath::PortableMath;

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

pub type Plan = [f64; 2];

const PROPER: f64 = 1e-9;
const FAN_HOLD: f64 = 0.5;

fn crossing(a: Plan, b: Plan, c: Plan, d: Plan) -> Option<Plan> {
    let r = [b[0] - a[0], b[1] - a[1]];
    let s = [d[0] - c[0], d[1] - c[1]];
    let den = r[0] * s[1] - r[1] * s[0];
    if den.abs() < 1e-12 {
        return None;
    }
    let q = [c[0] - a[0], c[1] - a[1]];
    let t = (q[0] * s[1] - q[1] * s[0]) / den;
    let u = (q[0] * r[1] - q[1] * r[0]) / den;
    let inside = |x: f64| x > PROPER && x < 1.0 - PROPER;
    (inside(t) && inside(u)).then(|| [a[0] + t * r[0], a[1] + t * r[1]])
}

fn reaches_another_centre(centre: &[Plan], edge: &[Plan], reach: &[f64], i: usize, window: usize) -> bool {
    let n = centre.len();
    (1..=window).flat_map(|k| [(i + k) % n, (i + n - k) % n]).any(|j| (edge[i][0] - centre[j][0]).phypot(edge[i][1] - centre[j][1]) < FAN_HOLD * reach[i])
}

pub fn fan_inside(centre: &[Plan], left: &[Plan], reach: &[f64], sign: f64, window: usize) -> Result<Vec<Option<Plan>>, usize> {
    let n = centre.len();
    let window = window.min(n / 2).max(2);
    let mut edge: Vec<Plan> = (0..n).map(|i| [centre[i][0] + sign * reach[i] * left[i][0], centre[i][1] + sign * reach[i] * left[i][1]]).collect();
    let mut fan = vec![None; n];
    for _ in 0..n {
        let mut widest: Option<(usize, usize, Plan)> = None;
        for i in 0..n {
            let shortest = widest.map_or(1, |w| w.1 + 1);
            let found = (shortest..=window).rev().find_map(|k| {
                let j = (i + k) % n;
                crossing(centre[i], edge[i], centre[j], edge[j]).map(|x| (k, x))
            });
            if let Some((k, x)) = found {
                widest = Some((i, k, x));
            }
        }
        let Some((i, span, x)) = widest else {
            return match (0..n).find(|&i| reaches_another_centre(centre, &edge, reach, i, window)) {
                Some(i) => Err(i),
                None => Ok(fan),
            };
        };
        for k in 0..=span {
            let j = (i + k) % n;
            if (x[0] - centre[j][0]).phypot(x[1] - centre[j][1]) < FAN_HOLD * reach[j] {
                return Err(j);
            }
            edge[j] = x;
            fan[j] = Some(x);
        }
    }
    Err(0)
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

    fn rounded_triangle(corners: &[(Plan, f64)]) -> Vec<Plan> {
        let m = corners.len();
        let unit = |a: Plan, b: Plan| {
            let l = (b[0] - a[0]).phypot(b[1] - a[1]);
            [(b[0] - a[0]) / l, (b[1] - a[1]) / l]
        };
        let mut out = Vec::new();
        for k in 0..m {
            let (v, r) = corners[k];
            let (u_in, u_out) = (unit(corners[(k + m - 1) % m].0, v), unit(v, corners[(k + 1) % m].0));
            let turn = (u_in[0] * u_out[1] - u_in[1] * u_out[0]).patan2(u_in[0] * u_out[0] + u_in[1] * u_out[1]);
            let t = r * (0.5 * turn.abs()).ptan();
            let start = [v[0] - u_in[0] * t, v[1] - u_in[1] * t];
            let centre = [start[0] - u_in[1] * r * turn.signum(), start[1] + u_in[0] * r * turn.signum()];
            let a0 = (start[1] - centre[1]).patan2(start[0] - centre[0]);
            let steps = (turn.abs() / 0.1).ceil() as usize;
            out.extend((0..=steps).map(|j| {
                let a = a0 + turn * j as f64 / steps as f64;
                [centre[0] + r * a.pcos(), centre[1] + r * a.psin()]
            }));
            let end = [v[0] + u_out[0] * t, v[1] + u_out[1] * t];
            let next = corners[(k + 1) % m];
            let span = (next.0[0] - end[0]).phypot(next.0[1] - end[1]) - 60.0;
            out.extend((1..(span / 10.0) as usize).map(|j| [end[0] + u_out[0] * 10.0 * j as f64, end[1] + u_out[1] * 10.0 * j as f64]));
        }
        out
    }

    const HAIRPIN_RADIUS: f64 = 9.0;

    fn hairpin() -> String {
        let pts = rounded_triangle(&[([0.0, 0.0], HAIRPIN_RADIUS), ([-72.8, -200.0], 40.0), ([72.8, -200.0], 40.0)]);
        let points: Vec<String> = pts.iter().map(|p| format!("[{:.3}, {:.3}, 0]", p[0], p[1])).collect();
        format!("name = \"hairpin\"\nwidth = 20.0\nroughness = 0.0\npoints = [{}]\n", points.join(", "))
    }

    #[test]
    fn a_hairpin_whose_asphalt_passes_its_centre_fans_its_inside_round_it() {
        let t = Track::from_toml_str(&hairpin()).unwrap();
        let apex = (0..t.stations().len()).min_by(|&a, &b| t.stations()[a].centre.y.total_cmp(&t.stations()[b].centre.y).reverse()).unwrap();
        let st = &t.stations()[apex];
        assert!(st.half_width + t.kerb_strip(apex)[0].max(t.kerb_strip(apex)[1]) > 1.0 / st.curvature.abs(), "the asphalt reaches past the centre at a {:.1} m bend", 1.0 / st.curvature.abs());
        let report = t.validate(&Limits::default());
        for kind in [Kind::NonManifoldEdge, Kind::FlippedNeighbour, Kind::InvertedNormal, Kind::FacesDown, Kind::Overlap] {
            assert!(report.of(kind).all(|f| f.severity == Severity::Info), "{}", report.text());
        }
        let inside = st.centre + st.left * (st.curvature.signum() * 0.9 * st.half_width);
        assert!(matches!(t.material_at(inside), Material::Asphalt | Material::Line), "{:?} at 0.9 of the half width inside the apex", t.material_at(inside));
    }

    #[test]
    fn crossing_cross_sections_fan_to_one_point_and_the_rest_stay_straight() {
        let n = 400;
        let centre: Vec<Plan> = (0..n).map(|i| {
            let a = std::f64::consts::TAU * i as f64 / n as f64;
            [60.0 * a.pcos(), 60.0 * a.psin()]
        }).collect();
        let left: Vec<Plan> = centre.iter().map(|c| [-c[0] / 60.0, -c[1] / 60.0]).collect();
        let mut reach = vec![10.0; n];
        assert!(fan_inside(&centre, &left, &reach, 1.0, 40).unwrap().iter().all(Option::is_none));
        for k in 0..5 {
            reach[100 + k] = 59.0 + k as f64;
        }
        let fan = fan_inside(&centre, &left, &reach, 1.0, 40).unwrap();
        let fanned: Vec<usize> = (0..n).filter(|&i| fan[i].is_some()).collect();
        assert!(!fanned.is_empty() && fanned.iter().all(|&i| fan[i] == fan[fanned[0]] && (99..=105).contains(&i)), "{fanned:?}");
    }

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
