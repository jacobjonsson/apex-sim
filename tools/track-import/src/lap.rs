//! Finding the lap in OpenStreetMap ways: from the start/finish node and a
//! layout hint, walk the connected raceway ways until they close the loop.
//!
//! The way through the start node (OpenStreetMap tags it
//! `raceway=start-finish`) comes first, from its first node. From each
//! way's last node the walk continues on any way that starts there (or,
//! for a way not tagged `oneway=yes`, ends there; it is then driven
//! backwards). Every simple loop back to the first way's first node is a
//! candidate layout. Ways that cannot be part of a lap are left out first:
//! pit lanes (`raceway=pit_lane` or `pitlane`, or "pit" in the name), disused, abandoned
//! or `access=no` ways, unpaved surfaces, closed ways other than the
//! first (a separate loop such as a rally stage) and the hint's `avoid`.
//! Of the loops through every `via` way, `pick` chooses the shortest (the
//! default) or the longest: at Brands Hatch, Indy is the shortest loop
//! from the line and the GP circuit the longest.

use crate::osm::Way;
use serde::Deserialize;

/// Which layout to take when several loops start at the line.
#[derive(Debug, Clone, Default, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Hint {
    /// Ways the lap must use: names (`name` or `alt_name`, any case) or ids.
    #[serde(default)]
    pub via: Vec<String>,
    /// Ways it must not use, the same way.
    #[serde(default)]
    pub avoid: Vec<String>,
    #[serde(default)]
    pub pick: Pick,
}

#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum Pick {
    #[default]
    Shortest,
    Longest,
}

/// One way of the lap.
#[derive(Debug, Clone, PartialEq)]
pub struct Leg {
    pub id: u64,
    pub name: String,
    /// Driven from its last node to its first.
    pub reversed: bool,
}

/// The chosen loop.
#[derive(Debug, Clone)]
pub struct Lap {
    pub legs: Vec<Leg>,
    /// (lat, lon) round the loop, without repeating the closing point.
    pub points: Vec<(f64, f64)>,
    /// Approximate length [m].
    pub length: f64,
    /// Every loop found that the hint allowed: (length [m], way names).
    pub candidates: Vec<(f64, String)>,
}

/// A loop: its ways, points and length [m].
type Candidate = (Vec<Leg>, Vec<(f64, f64)>, f64);

/// Most loops searched before giving up (a guard against huge networks).
const MAX_LOOPS: usize = 10_000;

fn name_of(w: &Way) -> String {
    w.tag("name").unwrap_or("unnamed").to_string()
}

fn matches(w: &Way, key: &str) -> bool {
    let key = key.trim();
    key == w.id.to_string() || [w.tag("name"), w.tag("alt_name")].into_iter().flatten().any(|n| n.eq_ignore_ascii_case(key))
}

/// Why a way cannot be part of the lap, if it cannot.
fn excluded(w: &Way, first: u64, hint: &Hint) -> Option<&'static str> {
    if w.id == first {
        return None;
    }
    let pit = matches!(w.tag("raceway"), Some("pit_lane" | "pitlane")) || w.tag("name").is_some_and(|n| n.to_ascii_lowercase().contains("pit"));
    let unpaved = w.tag("surface").is_some_and(|s| matches!(s, "unpaved" | "gravel" | "dirt" | "grass" | "ground" | "sand" | "compacted"));
    if pit {
        Some("pit lane")
    } else if w.tag("disused") == Some("yes") || w.tag("abandoned") == Some("yes") || w.tag("historic").is_some() {
        // Not `access=no`: on a circuit that means no public entry (all
        // of Monza's lap is tagged so), not that it is out of use; its old
        // banked oval is `historic=ruins`.
        Some("not in use")
    } else if unpaved {
        Some("unpaved")
    } else if w.nodes.len() > 1 && w.nodes.first() == w.nodes.last() {
        Some("a separate loop")
    } else if hint.avoid.iter().any(|a| matches(w, a)) {
        Some("avoided")
    } else {
        None
    }
}

/// Approximate distance [m] between two (lat, lon) points.
fn metres(a: (f64, f64), b: (f64, f64)) -> f64 {
    let lat = (0.5 * (a.0 + b.0)).to_radians();
    let (dy, dx) = ((b.0 - a.0) * 111_195.0, (b.1 - a.1) * 111_195.0 * lat.cos());
    dx.hypot(dy)
}

/// The lap through `start_node` that `hint` describes.
pub fn find(ways: &[Way], start_node: u64, hint: &Hint) -> Result<Lap, String> {
    for w in ways {
        if w.nodes.len() != w.points.len() {
            return Err(format!("way {}: no node ids (query Overpass with `out geom;`)", w.id));
        }
    }
    let through: Vec<&Way> = ways.iter().filter(|w| w.nodes.contains(&start_node)).collect();
    let first = match through.as_slice() {
        [] => return Err(format!("start node {start_node} is on none of the outline's ways")),
        [w] => *w,
        // At a junction: the way that starts there.
        many => *many.iter().find(|w| w.nodes.first() == Some(&start_node)).ok_or(format!("start node {start_node} is on several ways ({:?}) but starts none", many.iter().map(|w| w.id).collect::<Vec<_>>()))?,
    };
    for v in &hint.via {
        if !ways.iter().any(|w| matches(w, v)) {
            return Err(format!("layout hint: no way called {v:?} in the outline file"));
        }
    }
    let usable: Vec<&Way> = ways.iter().filter(|w| w.points.len() >= 2 && excluded(w, first.id, hint).is_none()).collect();
    let goal = first.nodes[0];
    let mut loops: Vec<Vec<(usize, bool)>> = Vec::new();

    if first.nodes.len() > 1 && first.nodes.first() == first.nodes.last() {
        // The whole lap is one closed way.
        let k = usable.iter().position(|w| w.id == first.id).ok_or("start way not usable")?;
        loops.push(vec![(k, false)]);
    } else {
        // Depth-first over simple paths: (way index, reversed).
        let k0 = usable.iter().position(|w| w.id == first.id).ok_or("start way not usable")?;
        let end = |(k, rev): (usize, bool)| if rev { usable[k].nodes[0] } else { *usable[k].nodes.last().unwrap_or(&0) };
        let begin = |(k, rev): (usize, bool)| if rev { *usable[k].nodes.last().unwrap_or(&0) } else { usable[k].nodes[0] };
        let mut path = vec![(k0, false)];
        let mut stack: Vec<Vec<(usize, bool)>> = vec![Vec::new()];
        let next_from = |node: u64, path: &[(usize, bool)]| -> Vec<(usize, bool)> {
            let mut out = Vec::new();
            for (k, w) in usable.iter().enumerate() {
                if path.iter().any(|&(p, _)| p == k) {
                    continue;
                }
                if w.nodes[0] == node {
                    out.push((k, false));
                } else if w.tag("oneway") != Some("yes") && w.nodes.last() == Some(&node) {
                    out.push((k, true));
                }
            }
            out
        };
        stack[0] = next_from(end(path[0]), &path);
        while let Some(options) = stack.last_mut() {
            let Some(step) = options.pop() else {
                stack.pop();
                path.pop();
                continue;
            };
            let at = end(step);
            let visited = path.iter().any(|&p| begin(p) == at);
            if at == goal {
                let mut l = path.clone();
                l.push(step);
                loops.push(l);
                if loops.len() >= MAX_LOOPS {
                    return Err(format!("more than {MAX_LOOPS} loops from the start line; narrow the layout hint"));
                }
            } else if !visited {
                path.push(step);
                let more = next_from(at, &path);
                stack.push(more);
            }
        }
    }

    let build = |l: &[(usize, bool)]| -> (Vec<Leg>, Vec<(f64, f64)>) {
        let mut legs = Vec::new();
        let mut points = Vec::new();
        for &(k, rev) in l {
            let w = usable[k];
            let mut p = w.points.clone();
            if rev {
                p.reverse();
            }
            // Each way's last point is the next one's first (or, for a
            // single closed way, its own first).
            if l.len() > 1 || p.first() == p.last() {
                p.pop();
            }
            points.extend(p);
            legs.push(Leg { id: w.id, name: name_of(w), reversed: rev });
        }
        (legs, points)
    };
    let length = |p: &[(f64, f64)]| (0..p.len()).map(|i| metres(p[i], p[(i + 1) % p.len()])).sum::<f64>();
    let mut built: Vec<Candidate> = loops
        .iter()
        .map(|l| build(l))
        .filter(|(legs, _)| hint.via.iter().all(|v| legs.iter().any(|g| ways.iter().any(|w| w.id == g.id && matches(w, v)))))
        .map(|(legs, p)| {
            let len = length(&p);
            (legs, p, len)
        })
        .collect();
    if built.is_empty() {
        return Err(format!(
            "no closed loop from start node {start_node} (way {} {}){}; {} loops ignoring the hint. Check the bbox covers the whole layout",
            first.id,
            name_of(first),
            if hint.via.is_empty() { String::new() } else { format!(" through {:?}", hint.via) },
            loops.len()
        ));
    }
    built.sort_by(|a, b| a.2.total_cmp(&b.2));
    let candidates = built
        .iter()
        .map(|(legs, _, len)| {
            let mut names: Vec<&str> = Vec::new();
            for g in legs {
                if names.last() != Some(&g.name.as_str()) {
                    names.push(&g.name);
                }
            }
            (*len, names.join(", "))
        })
        .collect();
    let (legs, points, length) = match hint.pick {
        Pick::Shortest => built.swap_remove(0),
        Pick::Longest => built.pop().ok_or("no loop")?,
    };
    Ok(Lap { legs, points, length, candidates })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::osm::parse;

    /// The Brands Hatch network in miniature (same way ids, names, tags
    /// and junctions; geometry made up): Indy and GP share the line, part
    /// with a link at Surtees, and meet again at Clearways. The pit lane
    /// joins Brabham Straight mid-way; the rally stage is a closed loop.
    const BRANDS: &str = r#"{"elements": [
      {"type":"way","id":25805012,"nodes":[148,766,158],"tags":{"name":"Brabham Straight","highway":"raceway","oneway":"yes"},"geometry":[{"lat":0.0,"lon":0.0},{"lat":0.0,"lon":0.001},{"lat":0.0,"lon":0.002}]},
      {"type":"way","id":25804653,"nodes":[158,42],"tags":{"name":"Paddock Hill","highway":"raceway","oneway":"yes"},"geometry":[{"lat":0.0,"lon":0.002},{"lat":-0.001,"lon":0.003}]},
      {"type":"way","id":171570161,"nodes":[42,47],"tags":{"name":"Hailwoods Hill","highway":"raceway","oneway":"yes"},"geometry":[{"lat":-0.001,"lon":0.003},{"lat":-0.001,"lon":0.004}]},
      {"type":"way","id":25804669,"nodes":[47,960],"tags":{"name":"Druids Bend","highway":"raceway","oneway":"yes"},"geometry":[{"lat":-0.001,"lon":0.004},{"lat":-0.002,"lon":0.004}]},
      {"type":"way","id":171570167,"nodes":[960,75],"tags":{"highway":"raceway","oneway":"yes"},"geometry":[{"lat":-0.002,"lon":0.004},{"lat":-0.002,"lon":0.003}]},
      {"type":"way","id":25804846,"nodes":[75,109],"tags":{"name":"Graham Hill Bend","highway":"raceway","oneway":"yes"},"geometry":[{"lat":-0.002,"lon":0.003},{"lat":-0.002,"lon":0.002}]},
      {"type":"way","id":25804824,"nodes":[109,793],"tags":{"name":"Cooper Straight","highway":"raceway","oneway":"yes"},"geometry":[{"lat":-0.002,"lon":0.002},{"lat":-0.002,"lon":0.001}]},
      {"type":"way","id":25804875,"nodes":[793,933],"tags":{"name":"Surtees","highway":"raceway","oneway":"yes"},"geometry":[{"lat":-0.002,"lon":0.001},{"lat":-0.002,"lon":0.0005}]},
      {"type":"way","id":4928103,"nodes":[933,85],"tags":{"name":"McLaren","highway":"raceway","oneway":"yes"},"geometry":[{"lat":-0.002,"lon":0.0005},{"lat":-0.002,"lon":0.0}]},
      {"type":"way","id":820329315,"nodes":[85,998],"tags":{"name":"Clearways","highway":"raceway","oneway":"yes"},"geometry":[{"lat":-0.002,"lon":0.0},{"lat":-0.0015,"lon":-0.0005}]},
      {"type":"way","id":25804641,"nodes":[998,14],"tags":{"name":"Clark Curve","highway":"raceway","oneway":"yes"},"geometry":[{"lat":-0.0015,"lon":-0.0005},{"lat":-0.0005,"lon":-0.0005}]},
      {"type":"way","id":171570166,"nodes":[14,148],"tags":{"highway":"raceway","oneway":"yes"},"geometry":[{"lat":-0.0005,"lon":-0.0005},{"lat":0.0,"lon":0.0}]},
      {"type":"way","id":820329314,"nodes":[933,133],"tags":{"name":"Surtees","highway":"raceway","oneway":"yes"},"geometry":[{"lat":-0.002,"lon":0.0005},{"lat":-0.003,"lon":0.0005}]},
      {"type":"way","id":25804935,"nodes":[133,981],"tags":{"name":"Pilgrims Drop","highway":"raceway","oneway":"yes"},"geometry":[{"lat":-0.003,"lon":0.0005},{"lat":-0.006,"lon":0.0005}]},
      {"type":"way","id":25805072,"nodes":[981,85],"tags":{"name":"Stirlings Bend","alt_name":"Stirlings","highway":"raceway","oneway":"yes"},"geometry":[{"lat":-0.006,"lon":0.0005},{"lat":-0.002,"lon":0.0}]},
      {"type":"way","id":4906930,"nodes":[772,782],"tags":{"name":"Pit Lane","highway":"raceway","oneway":"yes"},"geometry":[{"lat":0.0005,"lon":-0.0005},{"lat":0.0005,"lon":0.002}]},
      {"type":"way","id":115379564,"nodes":[665,666,665],"tags":{"name":"Rally Stage 1","highway":"raceway","surface":"unpaved"},"geometry":[{"lat":0.01,"lon":0.0},{"lat":0.01,"lon":0.001},{"lat":0.01,"lon":0.0}]}
    ]}"#;

    const INDY: [u64; 12] = [25805012, 25804653, 171570161, 25804669, 171570167, 25804846, 25804824, 25804875, 4928103, 820329315, 25804641, 171570166];

    fn ids(lap: &Lap) -> Vec<u64> {
        lap.legs.iter().map(|l| l.id).collect()
    }

    #[test]
    fn indy_is_the_shortest_loop_and_gp_the_longest() {
        let ways = parse(BRANDS).unwrap();
        let indy = find(&ways, 766, &Hint::default()).unwrap();
        assert_eq!(ids(&indy), INDY);
        assert_eq!(indy.candidates.len(), 2, "{:?}", indy.candidates);
        // Same points as chaining the hand-written list.
        assert_eq!(indy.points, crate::osm::chain(&ways, &INDY).unwrap());
        let via = Hint { via: vec!["mclaren".into()], ..Hint::default() };
        assert_eq!(ids(&find(&ways, 766, &via).unwrap()), INDY);

        let gp = find(&ways, 766, &Hint { pick: Pick::Longest, ..Hint::default() }).unwrap();
        assert!(gp.legs.iter().any(|l| l.name == "Pilgrims Drop") && !gp.legs.iter().any(|l| l.name == "McLaren"));
        let by_alt = find(&ways, 766, &Hint { via: vec!["Stirlings".into()], ..Hint::default() }).unwrap();
        assert_eq!(ids(&by_alt), ids(&gp));
        let avoid = find(&ways, 766, &Hint { avoid: vec!["4928103".into()], ..Hint::default() }).unwrap();
        assert_eq!(ids(&avoid), ids(&gp));
        assert!(gp.length > indy.length);
    }

    #[test]
    fn explains_what_is_missing() {
        let ways = parse(BRANDS).unwrap();
        assert!(find(&ways, 12345, &Hint::default()).unwrap_err().contains("none of"));
        assert!(find(&ways, 766, &Hint { via: vec!["Westfield".into()], ..Hint::default() }).unwrap_err().contains("Westfield"));
        // The GP without its way back (as when the bbox cuts it off).
        let cut: Vec<Way> = ways.iter().filter(|w| w.id != 25805072).cloned().collect();
        let err = find(&cut, 766, &Hint { via: vec!["Pilgrims Drop".into()], ..Hint::default() }).unwrap_err();
        assert!(err.contains("no closed loop"), "{err}");
    }

    /// Monza in miniature: the lap is `access=no` (no public entry) and
    /// is found; the ruined oval (`historic=ruins`), which offers a longer
    /// loop from the same straight, is not.
    #[test]
    fn closed_to_the_public_is_in_use_and_ruins_are_not() {
        let text = r#"{"elements": [
          {"type":"way","id":1,"nodes":[1,2,3],"tags":{"highway":"raceway","access":"no","oneway":"yes"},"geometry":[{"lat":0.0,"lon":0.0},{"lat":0.0,"lon":0.001},{"lat":0.0,"lon":0.002}]},
          {"type":"way","id":2,"nodes":[3,4,1],"tags":{"highway":"raceway","access":"no","oneway":"yes"},"geometry":[{"lat":0.0,"lon":0.002},{"lat":-0.001,"lon":0.001},{"lat":0.0,"lon":0.0}]},
          {"type":"way","id":3,"nodes":[3,5,1],"tags":{"highway":"raceway","historic":"ruins","oneway":"yes"},"geometry":[{"lat":0.0,"lon":0.002},{"lat":0.005,"lon":0.001},{"lat":0.0,"lon":0.0}]}
        ]}"#;
        let ways = parse(text).unwrap();
        let lap = find(&ways, 2, &Hint { pick: Pick::Longest, ..Hint::default() }).unwrap();
        assert_eq!(ids(&lap), [1, 2]);
        assert_eq!(lap.candidates.len(), 1, "{:?}", lap.candidates);
    }

    #[test]
    fn two_way_links_are_driven_backwards_and_one_way_is_a_loop() {
        let text = r#"{"elements": [
          {"type":"way","id":1,"nodes":[1,2,3],"tags":{"highway":"raceway"},"geometry":[{"lat":0.0,"lon":0.0},{"lat":0.0,"lon":0.001},{"lat":0.001,"lon":0.001}]},
          {"type":"way","id":2,"nodes":[1,4,3],"tags":{"highway":"raceway"},"geometry":[{"lat":0.0,"lon":0.0},{"lat":0.001,"lon":0.0},{"lat":0.001,"lon":0.001}]},
          {"type":"way","id":3,"nodes":[7,8,9,7],"tags":{"highway":"raceway"},"geometry":[{"lat":1.0,"lon":0.0},{"lat":1.0,"lon":0.001},{"lat":1.001,"lon":0.0},{"lat":1.0,"lon":0.0}]}
        ]}"#;
        let ways = parse(text).unwrap();
        let lap = find(&ways, 2, &Hint::default()).unwrap();
        assert_eq!(lap.legs.iter().map(|l| (l.id, l.reversed)).collect::<Vec<_>>(), vec![(1, false), (2, true)]);
        assert_eq!(lap.points, vec![(0.0, 0.0), (0.0, 0.001), (0.001, 0.001), (0.001, 0.0)]);
        let ring = find(&ways, 8, &Hint::default()).unwrap();
        assert_eq!(ring.points.len(), 3);
        assert!((ring.length - (111.2 + 111.2 * 2f64.sqrt() + 111.2)).abs() < 1.0, "{}", ring.length);
    }
}
