use crate::photo::Service;
use serde_json::Value;

pub const FILE: &str = "photo_dates.json";
const IGN_WFS: &str = "https://data.geopf.fr/wfs/ows";
const IGN_GRAPH: &str = "ORTHOIMAGERY.ORTHOPHOTOS.GRAPHE-MOSAIQUAGE:graphe_bdortho";
const MIN_SHARE: f64 = 0.02;

pub struct Flight {
    pub year: u32,
    pub rings: Vec<Vec<[f64; 2]>>,
}

pub fn url(svc: Service, [e0, n0, e1, n1]: [f64; 4]) -> Option<String> {
    let crs = svc.crs();
    (svc == Service::Ign).then(|| {
        format!(
            "{IGN_WFS}?service=WFS&version=2.0.0&request=GetFeature&typeNames={IGN_GRAPH}&outputFormat=application/json&srsName=EPSG:{crs}&bbox={e0:.0},{n0:.0},{e1:.0},{n1:.0},urn:ogc:def:crs:EPSG::{crs}&count=1000"
        )
    })
}

pub fn parse(text: &str) -> Result<Vec<Flight>, String> {
    let root: Value = serde_json::from_str(text).map_err(|e| format!("photo dates: not JSON ({e})"))?;
    let features = root.get("features").and_then(Value::as_array).ok_or("photo dates: no features (not a GeoJSON FeatureCollection)")?;
    let ring = |r: &Value| -> Vec<[f64; 2]> { r.as_array().into_iter().flatten().filter_map(|p| Some([p.get(0)?.as_f64()?, p.get(1)?.as_f64()?])).collect() };
    features
        .iter()
        .map(|f| {
            let year = f.pointer("/properties/pva").and_then(Value::as_u64).ok_or("photo dates: a shot without its year (pva)")? as u32;
            let geometry = f.get("geometry").ok_or("photo dates: a shot without its outline")?;
            let coords = geometry.get("coordinates").and_then(Value::as_array).ok_or("photo dates: an outline without coordinates")?;
            let rings = match geometry.get("type").and_then(Value::as_str) {
                Some("Polygon") => coords.iter().map(ring).collect(),
                Some("MultiPolygon") => coords.iter().flat_map(|p| p.as_array().into_iter().flatten().map(ring)).collect(),
                other => return Err(format!("photo dates: outline of type {other:?}")),
            };
            Ok(Flight { year, rings })
        })
        .collect()
}

fn inside(rings: &[Vec<[f64; 2]>], [x, y]: [f64; 2]) -> bool {
    let mut odd = false;
    for r in rings {
        for (a, b) in r.iter().zip(r.iter().cycle().skip(1)) {
            if (a[1] > y) != (b[1] > y) && x < a[0] + (y - a[1]) / (b[1] - a[1]) * (b[0] - a[0]) {
                odd = !odd;
            }
        }
    }
    odd
}

pub fn shares(flights: &[Flight], points: &[[f64; 2]]) -> Vec<(u32, f64)> {
    let mut years: Vec<(u32, usize)> = Vec::new();
    for &p in points {
        if let Some(f) = flights.iter().find(|f| inside(&f.rings, p)) {
            match years.iter_mut().find(|(y, _)| *y == f.year) {
                Some((_, n)) => *n += 1,
                None => years.push((f.year, 1)),
            }
        }
    }
    years.sort_unstable();
    years.into_iter().map(|(y, n)| (y, n as f64 / points.len().max(1) as f64)).collect()
}

pub fn credited(shares: &[(u32, f64)]) -> Vec<u32> {
    shares.iter().filter(|(_, s)| *s >= MIN_SHARE).map(|(y, _)| *y).collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    const TWO_FLIGHTS: &str = r#"{"type":"FeatureCollection","features":[
        {"type":"Feature","geometry":{"type":"MultiPolygon","coordinates":[[[[0,0],[100,0],[100,100],[0,100],[0,0]]]]},"properties":{"dep":"83","pva":2026,"date_vol":"2026-04-16Z"}},
        {"type":"Feature","geometry":{"type":"Polygon","coordinates":[[[100,0],[200,0],[200,100],[100,100],[100,0]]]},"properties":{"dep":"83","pva":2023,"date_vol":"2023-07-13Z"}}
    ]}"#;

    #[test]
    fn years_of_the_shots_under_the_lap() {
        let flights = parse(TWO_FLIGHTS).unwrap();
        let lap: Vec<[f64; 2]> = (0..100).map(|k| [5.0 + 1.5 * f64::from(k), 50.0]).collect();
        let s = shares(&flights, &lap);
        assert_eq!(s.iter().map(|x| x.0).collect::<Vec<_>>(), vec![2023, 2026]);
        assert!((s[1].1 - 0.64).abs() < 0.02, "{s:?}");
        assert_eq!(credited(&s), vec![2023, 2026]);
        assert_eq!(credited(&shares(&flights, &[[50.0, 50.0]])), vec![2026]);
        assert!(credited(&shares(&flights, &[[500.0, 50.0]])).is_empty());
    }

    #[test]
    fn only_ign_serves_its_dates() {
        let u = url(Service::Ign, [720700.0, 4786500.0, 732700.0, 4798500.0]).unwrap();
        assert!(u.contains("graphe_bdortho") && u.contains("srsName=EPSG:32631") && u.contains("bbox=720700,4786500,732700,4798500,"), "{u}");
        assert!(url(Service::Pdok, [0.0; 4]).is_none());
        assert!(parse("{}").is_err() && parse("<html>").is_err());
    }
}
