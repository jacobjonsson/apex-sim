use serde_json::Value;

#[derive(Debug, Clone)]
pub struct Way {
    pub id: u64,
    pub nodes: Vec<u64>,
    pub points: Vec<(f64, f64)>,
    pub tags: Vec<(String, String)>,
}

impl Way {
    pub fn tag(&self, key: &str) -> Option<&str> {
        self.tags.iter().find(|(k, _)| k == key).map(|(_, v)| v.as_str())
    }
}

pub fn parse(text: &str) -> Result<Vec<Way>, String> {
    let root = serde_json::from_str::<Value>(text).map_err(|e| format!("Overpass JSON: {e}"))?;
    let elements = root.get("elements").and_then(Value::as_array).ok_or("Overpass JSON: no elements (is this an error page?)")?;
    let mut ways = Vec::new();
    for e in elements {
        if e.get("type").and_then(Value::as_str) != Some("way") {
            continue;
        }
        let id = e.get("id").and_then(Value::as_f64).ok_or("way without an id")? as u64;
        let geometry = e.get("geometry").and_then(Value::as_array).ok_or(format!("way {id}: no geometry (query with `out geom;`)"))?;
        let points = geometry
            .iter()
            .map(|p| Some((p.get("lat")?.as_f64()?, p.get("lon")?.as_f64()?)))
            .collect::<Option<Vec<_>>>()
            .ok_or(format!("way {id}: bad geometry"))?;
        let nodes = match e.get("nodes").and_then(Value::as_array) {
            Some(n) => n.iter().map(|v| v.as_f64().map(|x| x as u64)).collect::<Option<Vec<_>>>().ok_or(format!("way {id}: bad nodes"))?,
            None => Vec::new(),
        };
        ways.push(Way { id, nodes, points, tags: tags_of(e) });
    }
    Ok(ways)
}

fn tags_of(e: &Value) -> Vec<(String, String)> {
    match e.get("tags") {
        Some(Value::Object(m)) => m.iter().filter_map(|(k, v)| Some((k.clone(), v.as_str()?.to_string()))).collect(),
        _ => Vec::new(),
    }
}

#[derive(Debug, Clone)]
pub struct Relation {
    pub id: u64,
    pub tags: Vec<(String, String)>,
    pub members: Vec<Vec<(f64, f64)>>,
}

impl Relation {
    pub fn tag(&self, key: &str) -> Option<&str> {
        self.tags.iter().find(|(k, _)| k == key).map(|(_, v)| v.as_str())
    }
}

pub fn parse_relations(text: &str) -> Result<Vec<Relation>, String> {
    let root = serde_json::from_str::<Value>(text).map_err(|e| format!("Overpass JSON: {e}"))?;
    let elements = root.get("elements").and_then(Value::as_array).ok_or("Overpass JSON: no elements (is this an error page?)")?;
    let mut out = Vec::new();
    for e in elements {
        if e.get("type").and_then(Value::as_str) != Some("relation") {
            continue;
        }
        let id = e.get("id").and_then(Value::as_f64).ok_or("relation without an id")? as u64;
        let mut members = Vec::new();
        for m in e.get("members").and_then(Value::as_array).map_or(&[][..], Vec::as_slice) {
            if m.get("type").and_then(Value::as_str) != Some("way") {
                continue;
            }
            let Some(g) = m.get("geometry").and_then(Value::as_array) else { continue };
            let pts: Vec<(f64, f64)> = g.iter().filter_map(|p| Some((p.get("lat")?.as_f64()?, p.get("lon")?.as_f64()?))).collect();
            if pts.len() >= 2 {
                members.push(pts);
            }
        }
        out.push(Relation { id, tags: tags_of(e), members });
    }
    Ok(out)
}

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

    #[test]
    fn reads_relations_with_member_geometry() {
        let text = r#"{"elements": [
            {"type": "relation", "id": 7, "tags": {"type": "multipolygon", "natural": "wood"}, "members": [
                {"type": "way", "ref": 1, "role": "outer", "geometry": [{"lat": 0.0, "lon": 0.0}, {"lat": 0.0, "lon": 1.0}, {"lat": 1.0, "lon": 0.0}]},
                {"type": "node", "ref": 3, "role": "label", "lat": 0.5, "lon": 0.5},
                {"type": "way", "ref": 2, "role": "inner", "geometry": [{"lat": 0.1, "lon": 0.1}, {"lat": 0.2, "lon": 0.1}]}]},
            {"type": "way", "id": 1, "nodes": [1, 2], "geometry": [{"lat": 0.0, "lon": 0.0}, {"lat": 0.0, "lon": 1.0}]}
        ]}"#;
        let r = parse_relations(text).unwrap();
        assert_eq!(r.len(), 1);
        assert_eq!((r[0].id, r[0].tag("natural"), r[0].members.len()), (7, Some("wood"), 2));
        assert_eq!(parse(text).unwrap().len(), 1);
    }
}
