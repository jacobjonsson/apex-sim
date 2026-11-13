//! OpenStreetMap ways from an Overpass API answer (`out geom;`, JSON).

use crate::json::Json;

#[derive(Debug, Clone)]
pub struct Way {
    pub id: u64,
    /// Node ids, in order.
    pub nodes: Vec<u64>,
    /// (lat, lon) [deg] of each node.
    pub points: Vec<(f64, f64)>,
    pub tags: Vec<(String, String)>,
}

impl Way {
    pub fn tag(&self, key: &str) -> Option<&str> {
        self.tags.iter().find(|(k, _)| k == key).map(|(_, v)| v.as_str())
    }
}

/// Every way with geometry in an Overpass JSON answer.
pub fn parse(text: &str) -> Result<Vec<Way>, String> {
    let root = Json::parse(text)?;
    let elements = root.get("elements").and_then(Json::as_array).ok_or("Overpass JSON: no elements (is this an error page?)")?;
    let mut ways = Vec::new();
    for e in elements {
        if e.get("type").and_then(Json::as_str) != Some("way") {
            continue;
        }
        let id = e.get("id").and_then(Json::as_f64).ok_or("way without an id")? as u64;
        let geometry = e.get("geometry").and_then(Json::as_array).ok_or(format!("way {id}: no geometry (query with `out geom;`)"))?;
        let points = geometry
            .iter()
            .map(|p| Some((p.get("lat")?.as_f64()?, p.get("lon")?.as_f64()?)))
            .collect::<Option<Vec<_>>>()
            .ok_or(format!("way {id}: bad geometry"))?;
        let nodes = match e.get("nodes").and_then(Json::as_array) {
            Some(n) => n.iter().map(|v| v.as_f64().map(|x| x as u64)).collect::<Option<Vec<_>>>().ok_or(format!("way {id}: bad nodes"))?,
            None => Vec::new(),
        };
        let tags = match e.get("tags") {
            Some(Json::Obj(m)) => m.iter().filter_map(|(k, v)| Some((k.clone(), v.as_str()?.to_string()))).collect(),
            _ => Vec::new(),
        };
        ways.push(Way { id, nodes, points, tags });
    }
    Ok(ways)
}

/// The closed loop through `ids` in order: each way must start at the node
/// the previous one ends at, and the last must end where the first starts.
/// Returns (lat, lon) without repeating the closing point.
pub fn chain(ways: &[Way], ids: &[u64]) -> Result<Vec<(f64, f64)>, String> {
    let find = |id: u64| ways.iter().find(|w| w.id == id).ok_or(format!("way {id} is not in the outline file"));
    let mut out: Vec<(f64, f64)> = Vec::new();
    for (k, &id) in ids.iter().enumerate() {
        let w = find(id)?;
        if w.nodes.len() != w.points.len() || w.points.len() < 2 {
            return Err(format!("way {id}: needs node ids and at least two points"));
        }
        let next = find(ids[(k + 1) % ids.len()])?;
        if w.nodes.last() != next.nodes.first() {
            return Err(format!("way {id} ({}) does not end where way {} starts", w.tag("name").unwrap_or("unnamed"), next.id));
        }
        out.extend_from_slice(&w.points[..w.points.len() - 1]);
    }
    Ok(out)
}

#[cfg(test)]
mod tests {
    use super::*;

    const ANSWER: &str = r#"{"elements": [
        {"type": "node", "id": 9},
        {"type": "way", "id": 1, "nodes": [10, 11, 12], "tags": {"name": "A", "highway": "raceway"},
         "geometry": [{"lat": 0.0, "lon": 0.0}, {"lat": 0.0, "lon": 1.0}, {"lat": 1.0, "lon": 1.0}]},
        {"type": "way", "id": 2, "nodes": [12, 13, 10],
         "geometry": [{"lat": 1.0, "lon": 1.0}, {"lat": 1.0, "lon": 0.0}, {"lat": 0.0, "lon": 0.0}]}
    ]}"#;

    #[test]
    fn chains_ways_into_a_loop() {
        let ways = parse(ANSWER).unwrap();
        assert_eq!(ways.len(), 2);
        assert_eq!(ways[0].tag("name"), Some("A"));
        assert_eq!(chain(&ways, &[1, 2]).unwrap(), vec![(0.0, 0.0), (0.0, 1.0), (1.0, 1.0), (1.0, 0.0)]);
        assert!(chain(&ways, &[2, 1]).is_ok());
        assert!(chain(&ways, &[1]).unwrap_err().contains("does not end"));
        assert!(chain(&ways, &[1, 3]).unwrap_err().contains("not in"));
        assert!(parse("{\"remark\": \"busy\"}").is_err());
    }
}
