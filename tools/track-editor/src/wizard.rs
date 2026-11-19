//! The "new circuit" import wizard's server side (APE-417): find a circuit
//! by name (Nominatim), its raceway ways from Overpass with a suggested
//! lap (the importer's `lap` module), the terrain sources that cover it,
//! a recipe written from what was chosen, then `track-import fetch`'s plan
//! (a dry run) and the fetch itself as a job. docs/TRACK_EDITOR.md, "Import
//! a new circuit", has the contract.
//!
//! OpenStreetMap's services are called only when someone asks (a search,
//! a map of raceways), through the system `curl` with the importer's
//! generic User-Agent, Nominatim at most once a second. Every answer is
//! kept in `out/track-editor/wizard/cache/`, so a view again does not
//! fetch again (`refresh=1` does).

use crate::api::Server;
use crate::http::{Request, Response};
use crate::jobs::{self, Kind, Spec, Tool};
use crate::util::{now_iso, write_atomic};
use apex_track_import::fetch::{self, Attempt};
use apex_track_import::lap::{self, Hint, Pick};
use apex_track_import::osm::{self, Way};
use apex_track_import::terrain::{self, Source};
use serde::Deserialize;
use serde_json::{Value, json};
use std::path::{Path, PathBuf};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

pub const NOMINATIM: &str = "https://nominatim.openstreetmap.org/search";
/// Nominatim's usage policy: at most one request a second.
const NOMINATIM_GAP: Duration = Duration::from_secs(1);
/// When the last Nominatim request went out.
static LAST_SEARCH: Mutex<Option<Instant>> = Mutex::new(None);
/// The first line of every recipe the wizard writes: only such a recipe
/// may be overwritten.
pub const MARK: &str = "# Written by the track editor's import wizard";
/// Most ways tried as a lap's first when no start/finish node is tagged.
const MAX_TRIES: usize = 80;
/// Most lap candidates answered.
const MAX_CANDIDATES: usize = 12;

type Answer = Result<Response, Response>;

fn bad(msg: impl std::fmt::Display) -> Response {
    Response::error(400, &msg.to_string())
}

/// `/api/wizard/...`, or None for any other path.
pub fn route(server: &Arc<Server>, r: &Request) -> Option<Response> {
    let seg = r.segments();
    let ["api", "wizard", rest @ ..] = seg.as_slice() else { return None };
    let get = matches!(r.method.as_str(), "GET" | "HEAD");
    let answer = match (r.method.as_str(), rest) {
        (_, ["search"]) if get => search(server, r),
        (_, ["raceways"]) if get => raceways(server, r),
        (_, ["sources"]) if get => sources(r),
        ("POST", ["recipe"]) => post_recipe(server, r),
        ("POST", [id, "fetch-plan"]) => fetch_plan(server, id),
        ("POST", [id, "fetch"]) => start_fetch(server, id, r),
        _ => Err(Response::error(404, "not found")),
    };
    Some(answer.unwrap_or_else(|e| e))
}

// ------------------------------------------------------------ the network

/// Where the answers are kept.
fn cache_dir(server: &Server) -> PathBuf {
    server.ws.out.join("track-editor").join("wizard").join("cache")
}

/// FNV-1a, for cache file names.
fn fnv(s: &str) -> u64 {
    s.bytes().fold(0xcbf2_9ce4_8422_2325, |h, b| (h ^ u64::from(b)).wrapping_mul(0x0100_0000_01b3))
}

/// Percent-encoding of a query value.
pub fn encode(s: &str) -> String {
    s.bytes()
        .map(|b| match b {
            b'A'..=b'Z' | b'a'..=b'z' | b'0'..=b'9' | b'-' | b'_' | b'.' | b'~' => (b as char).to_string(),
            _ => format!("%{b:02X}"),
        })
        .collect()
}

/// Tries of a busy service (HTTP 429/502-504, a network hiccup, an
/// Overpass runtime error), as `track-import fetch` does.
const ATTEMPTS: u32 = 4;
/// The first wait between them (then 2x, 4x): ~40 s in all.
const FIRST_WAIT: Duration = Duration::from_secs(5);

/// GET (or POST `data=query`) through the system curl, tried again with
/// backoff while the service is busy (Overpass often is: "all query
/// workers are busy"); the body, or why not. `check` sorts a 200's body
/// (an Overpass runtime error comes back as a 200 with a `remark`).
fn curl(url: &str, post: Option<&str>, check: impl Fn(&str) -> Attempt) -> Result<String, String> {
    let mut body = String::new();
    let mut last = String::new();
    fetch::with_backoff(
        ATTEMPTS,
        FIRST_WAIT,
        |_| match curl_once(url, post) {
            Ok(t) => match check(&t) {
                Attempt::Ok => {
                    body = t;
                    Attempt::Ok
                }
                a => a,
            },
            Err((a, why)) => {
                last = why;
                a
            }
        },
        |wait, why| {
            eprintln!("wizard: {url}: {why}; trying again in {} s", wait.as_secs());
            std::thread::sleep(wait);
        },
    )
    .map(|_| body)
    .map_err(|e| if last.is_empty() { format!("{url}: {e}") } else { format!("{last} ({e})") })
}

/// One curl run: the body of a 2xx, else how it failed (worth retrying or not) and why.
fn curl_once(url: &str, post: Option<&str>) -> Result<String, (Attempt, String)> {
    let mut cmd = std::process::Command::new("curl");
    cmd.args(["--silent", "--show-error", "--location", "--connect-timeout", "20", "--max-time", "120", "--user-agent", apex_track_import::fetch::USER_AGENT]);
    cmd.args(["--write-out", "\n%{http_code}"]);
    if let Some(q) = post {
        cmd.args(["--data-urlencode".to_string(), format!("data={q}")]);
    }
    cmd.arg(url);
    #[cfg(windows)]
    {
        use std::os::windows::process::CommandExt;
        cmd.creation_flags(0x0800_0000);
    }
    let out = cmd.output().map_err(|e| (Attempt::Fail(format!("could not run curl: {e}")), format!("could not run curl: {e}")))?;
    let text = String::from_utf8_lossy(&out.stdout).into_owned();
    let (body, code) = text.rsplit_once('\n').unwrap_or(("", text.as_str()));
    let http = code.trim().parse::<u16>().unwrap_or(0);
    match fetch::classify(out.status.code().unwrap_or(-1), http) {
        Attempt::Ok => Ok(body.to_string()),
        a if http != 0 => Err((a, format!("{url}: HTTP {http}: {}", body.chars().take(200).collect::<String>()))),
        a => Err((a, format!("{url}: {}", String::from_utf8_lossy(&out.stderr).trim()))),
    }
}

/// Whether an Overpass answer is usable: JSON with `elements` (kept), a
/// runtime error `remark` or an HTML page (busy: try again), else not.
pub fn overpass_check(t: &str) -> Attempt {
    match serde_json::from_str::<Value>(t) {
        Ok(v) if v["remark"].as_str().is_some_and(|r| r.contains("error")) => Attempt::Retry(format!("Overpass: {}", v["remark"].as_str().unwrap_or(""))),
        Ok(v) if v["elements"].is_array() => Attempt::Ok,
        Ok(_) => Attempt::Fail("Overpass JSON without elements".into()),
        Err(_) if t.trim_start().starts_with('<') => Attempt::Retry("Overpass answered with a page, not JSON".into()),
        Err(e) => Attempt::Fail(format!("Overpass: {e}")),
    }
}

/// An answer from the cache, else fetched (and kept when `keep` says it is
/// good). Returns the text and whether it came from the cache.
fn cached(server: &Server, file: &str, refresh: bool, fetch: impl FnOnce() -> Result<String, String>, keep: impl Fn(&str) -> bool) -> Result<(String, bool), String> {
    let path = cache_dir(server).join(file);
    if !refresh && let Ok(t) = std::fs::read_to_string(&path) {
        return Ok((t, true));
    }
    let text = fetch()?;
    if keep(&text) {
        write_atomic(&path, text.as_bytes())?;
    }
    Ok((text, false))
}

// ---------------------------------------------------------------- search

/// Why a Nominatim result is a motor-racing place, if it is.
pub fn racing_reason(category: &str, kind: &str, name: &str, sport: Option<&str>) -> Option<String> {
    let lname = name.to_lowercase();
    let words = ["circuit", "raceway", "autodromo", "autódromo", "autodrom", "motorsport", "speedway", "racetrack", "race track"];
    if (category, kind) == ("highway", "raceway") {
        return Some("highway=raceway".into());
    }
    if let Some(s) = sport.filter(|s| s.split(';').any(|p| matches!(p.trim(), "motor" | "karting" | "motocross" | "motorsport")))
        && matches!(category, "leisure" | "landuse" | "amenity" | "tourism" | "highway" | "building")
    {
        return Some(format!("{category}={kind}, sport={s}"));
    }
    if (category == "leisure" && matches!(kind, "track" | "raceway" | "sports_centre" | "stadium") || category == "landuse" && matches!(kind, "raceway" | "motor" | "racetrack"))
        && (words.iter().any(|w| lname.contains(w)) || lname.split_whitespace().any(|w| w.ends_with("ring")))
    {
        return Some(format!("{category}={kind}"));
    }
    // A name alone, but not a town, a road or a boundary.
    if !matches!(category, "place" | "boundary" | "highway" | "railway" | "waterway" | "natural" | "shop" | "office")
        && (words.iter().any(|w| lname.contains(w)) || lname.split_whitespace().any(|w| w.len() > 5 && w.ends_with("ring")))
    {
        let w = words.iter().find(|w| lname.contains(*w)).copied().unwrap_or("ring");
        return Some(format!("{category}={kind}, name has \"{w}\""));
    }
    None
}

fn as_f64(v: &Value) -> Option<f64> {
    v.as_f64().or_else(|| v.as_str()?.parse().ok())
}

/// Nominatim's `jsonv2` answer as places: `{results, others}`, the motor
/// racing places and the rest (each with `why` it counts).
pub fn parse_search(text: &str) -> Result<Value, String> {
    let v: Value = serde_json::from_str(text).map_err(|e| format!("Nominatim: {e}"))?;
    let list = v.as_array().ok_or("Nominatim: not a list")?;
    let (mut results, mut others) = (Vec::new(), Vec::new());
    let mut seen = std::collections::HashSet::new();
    for p in list {
        let (Some(osm_type), Some(osm_id)) = (p["osm_type"].as_str(), p["osm_id"].as_u64()) else { continue };
        if !seen.insert((osm_type.to_string(), osm_id)) {
            continue;
        }
        let category = p["category"].as_str().or(p["class"].as_str()).unwrap_or("");
        let kind = p["type"].as_str().unwrap_or("");
        let display = p["display_name"].as_str().unwrap_or("");
        let name = p["name"].as_str().filter(|n| !n.is_empty()).unwrap_or_else(|| display.split(',').next().unwrap_or(""));
        let (Some(lat), Some(lon)) = (as_f64(&p["lat"]), as_f64(&p["lon"])) else { continue };
        // Nominatim's boundingbox is [south, north, west, east].
        let bb: Vec<f64> = p["boundingbox"].as_array().map(|a| a.iter().filter_map(as_f64).collect()).unwrap_or_default();
        let bbox = if bb.len() == 4 { json!([bb[0], bb[2], bb[1], bb[3]]) } else { Value::Null };
        let sport = p["extratags"]["sport"].as_str();
        let why = racing_reason(category, kind, name, sport);
        let place = json!({
            "name": name,
            "display_name": display,
            "lat": lat,
            "lon": lon,
            "bbox": bbox,
            "osm_type": osm_type,
            "osm_id": osm_id,
            "category": category,
            "type": kind,
            "sport": sport,
            "country_code": p["address"]["country_code"].as_str().map(str::to_uppercase),
            "why": why,
        });
        if why.is_some() { results.push(place) } else { others.push(place) }
    }
    Ok(json!({ "results": results, "others": others }))
}

/// `GET /api/wizard/search?q=`.
fn search(server: &Server, r: &Request) -> Answer {
    let q = r.param("q").map(str::trim).filter(|q| !q.is_empty()).ok_or_else(|| bad("search needs ?q="))?;
    if q.len() > 200 {
        return Err(bad("a shorter search, please"));
    }
    let url = format!("{NOMINATIM}?q={}&format=jsonv2&limit=40&extratags=1&addressdetails=1&accept-language=en", encode(q));
    let file = format!("search-{:016x}.json", fnv(&q.to_lowercase()));
    let (text, from_cache) = cached(
        server,
        &file,
        r.param("refresh") == Some("1"),
        || {
            let mut last = LAST_SEARCH.lock().unwrap_or_else(std::sync::PoisonError::into_inner);
            if let Some(t) = *last {
                std::thread::sleep(NOMINATIM_GAP.saturating_sub(t.elapsed()));
            }
            let answer = curl(&url, None, |_| Attempt::Ok);
            *last = Some(Instant::now());
            answer
        },
        |t| t.trim_start().starts_with('['),
    )
    .map_err(|e| Response::error(502, &e))?;
    let mut v = parse_search(&text).map_err(|e| Response::error(502, &e))?;
    v["q"] = json!(q);
    v["cached"] = json!(from_cache);
    v["source"] = json!("Nominatim, data (c) OpenStreetMap contributors, ODbL 1.0");
    Ok(Response::json(&v))
}

// -------------------------------------------------------------- raceways

/// `s,w,n,e` in degrees, checked.
pub fn parse_bbox(s: &str) -> Result<[f64; 4], String> {
    let v: Vec<f64> = s.split(',').map(|p| p.trim().parse::<f64>()).collect::<Result<_, _>>().map_err(|_| format!("bbox {s:?}: four numbers s,w,n,e"))?;
    let [s0, w, n, e] = <[f64; 4]>::try_from(v).map_err(|_| format!("bbox {s:?}: four numbers s,w,n,e"))?;
    if !(s0 < n && w < e && (-90.0..=90.0).contains(&s0) && (-90.0..=90.0).contains(&n) && (-180.0..=180.0).contains(&w) && (-180.0..=180.0).contains(&e)) {
        return Err(format!("bbox {s:?}: south < north, west < east, in degrees"));
    }
    if n - s0 > 0.2 || e - w > 0.3 {
        return Err("bbox larger than a circuit needs (> ~20 km)".into());
    }
    Ok([s0, w, n, e])
}

/// The Overpass query: the raceway ways, raceway areas and raceway-tagged
/// nodes (start/finish, timing) in the bbox, with geometry.
pub fn raceways_query([s, w, n, e]: [f64; 4]) -> String {
    let b = format!("({s},{w},{n},{e})");
    format!("[out:json][timeout:60];(way[\"highway\"=\"raceway\"]{b};way[\"area:highway\"=\"raceway\"]{b};node[\"raceway\"]{b};);out geom;")
}

/// What part a way plays on the map.
fn role(w: &Way) -> &'static str {
    let name = w.tag("name").unwrap_or("").to_lowercase();
    if w.tag("highway") != Some("raceway") {
        "area"
    } else if w.tag("raceway") == Some("pit_lane") || w.tag("service") == Some("pit_lane") || name.contains("pit") {
        "pit"
    } else {
        "raceway"
    }
}

/// A tagged raceway node.
#[derive(Debug, Clone)]
pub struct Node {
    pub id: u64,
    pub lat: f64,
    pub lon: f64,
    pub tags: Vec<(String, String)>,
}

impl Node {
    fn tag(&self, k: &str) -> Option<&str> {
        self.tags.iter().find(|(a, _)| a == k).map(|(_, v)| v.as_str())
    }

    /// 0 the start/finish line, 1 a finish line, 2 a start line, None
    /// anything else (timing, marshal posts).
    fn line_rank(&self) -> Option<u8> {
        match self.tag("raceway")? {
            "start-finish" | "start_finish" | "start/finish" => Some(0),
            "finish" | "finish_line" => Some(1),
            "start" | "start_line" => Some(2),
            _ => None,
        }
    }
}

/// The nodes in an Overpass answer.
pub fn parse_nodes(text: &str) -> Result<Vec<Node>, String> {
    let v: Value = serde_json::from_str(text).map_err(|e| format!("Overpass: {e}"))?;
    let el = v["elements"].as_array().ok_or("Overpass JSON: no elements (is this an error page?)")?;
    Ok(el
        .iter()
        .filter(|e| e["type"] == "node")
        .filter_map(|e| {
            let tags = e["tags"].as_object().map(|m| m.iter().filter_map(|(k, v)| Some((k.clone(), v.as_str()?.to_string()))).collect()).unwrap_or_default();
            Some(Node { id: e["id"].as_u64()?, lat: e["lat"].as_f64()?, lon: e["lon"].as_f64()?, tags })
        })
        .collect())
}

fn tags_json(tags: &[(String, String)]) -> Value {
    Value::Object(tags.iter().map(|(k, v)| (k.clone(), json!(v))).collect())
}

/// A loop found by `lap::find` as JSON.
fn candidate(l: &lap::Lap, start_node: u64, from: &str) -> Value {
    let mut names: Vec<&str> = Vec::new();
    for g in &l.legs {
        if names.last() != Some(&g.name.as_str()) {
            names.push(&g.name);
        }
    }
    json!({
        "ways": l.legs.iter().map(|g| json!({ "id": g.id, "reversed": g.reversed })).collect::<Vec<_>>(),
        "length": (l.length * 10.0).round() / 10.0,
        "names": names.join(", "),
        "start_node": start_node,
        "from": from,
    })
}

/// Adds a loop unless one of the same ways is there.
fn add(found: &mut Vec<(Vec<u64>, Value)>, l: &lap::Lap, node: u64, from: &str) {
    let mut key: Vec<u64> = l.legs.iter().map(|g| g.id).collect();
    key.sort_unstable();
    if !found.iter().any(|(k, _)| *k == key) {
        found.push((key, candidate(l, node, from)));
    }
}

/// The suggestion: loops from the tagged start/finish node (the longest
/// and the shortest, as `lap::find` picks them), else from every raceway
/// way in turn (the longest loop through each); the pit-lane ways; the
/// start/finish node.
pub fn suggest(ways: &[Way], nodes: &[Node]) -> Value {
    let lap_ways: Vec<Way> = ways.iter().filter(|w| role(w) != "area").cloned().collect();
    let on_lap = |id: u64| lap_ways.iter().any(|w| role(w) == "raceway" && w.nodes.contains(&id));
    let mut lines: Vec<&Node> = nodes.iter().filter(|n| n.line_rank().is_some()).collect();
    lines.sort_by_key(|n| (!on_lap(n.id), n.line_rank()));
    let line = lines.first().copied().filter(|n| on_lap(n.id));
    let mut found: Vec<(Vec<u64>, Value)> = Vec::new();
    let mut notes = Vec::new();
    if let Some(n) = line {
        for pick in [Pick::Longest, Pick::Shortest] {
            match lap::find(&lap_ways, n.id, &Hint { pick, ..Hint::default() }) {
                Ok(l) => add(&mut found, &l, n.id, "start_finish"),
                Err(e) => notes.push(format!("from the start/finish node {}: {e}", n.id)),
            }
        }
    } else {
        notes.push("no node on the raceway ways is tagged raceway=start-finish: place the start line by hand".into());
    }
    if found.is_empty() {
        let started = Instant::now();
        for w in lap_ways.iter().filter(|w| role(w) == "raceway" && w.nodes.len() >= 3 && w.nodes.first() != w.nodes.last()).take(MAX_TRIES) {
            if started.elapsed() > Duration::from_secs(4) {
                notes.push("stopped looking for loops after 4 s".into());
                break;
            }
            for pick in [Pick::Longest, Pick::Shortest] {
                if let Ok(l) = lap::find(&lap_ways, w.nodes[1], &Hint { pick, ..Hint::default() }) {
                    add(&mut found, &l, w.nodes[1], "chain");
                }
            }
        }
        // A lap that is one closed way.
        for w in lap_ways.iter().filter(|w| role(w) == "raceway" && w.nodes.len() > 3 && w.nodes.first() == w.nodes.last()) {
            if let Ok(l) = lap::find(&lap_ways, w.nodes[1], &Hint::default()) {
                add(&mut found, &l, w.nodes[1], "closed_way");
            }
        }
    }
    let mut candidates: Vec<Value> = found.into_iter().map(|(_, v)| v).collect();
    candidates.sort_by(|a, b| b["length"].as_f64().unwrap_or(0.0).total_cmp(&a["length"].as_f64().unwrap_or(0.0)));
    candidates.truncate(MAX_CANDIDATES);
    if candidates.is_empty() {
        notes.push("no closed loop of raceway ways: is the box round the whole circuit?".into());
    }
    json!({
        "lap": candidates.first().cloned(),
        "candidates": candidates,
        "pit": ways.iter().filter(|w| role(w) == "pit").map(|w| w.id).collect::<Vec<_>>(),
        "start_finish": line.map(|n| json!({ "id": n.id, "lat": n.lat, "lon": n.lon, "raceway": n.tag("raceway") })),
        "notes": notes,
    })
}

/// The raceways answer: ways with roles, nodes, the suggestion.
pub fn raceways_json(text: &str) -> Result<Value, String> {
    let ways = osm::parse(text)?;
    let nodes = parse_nodes(text)?;
    let suggestion = suggest(&ways, &nodes);
    Ok(json!({
        "ways": ways.iter().map(|w| json!({
            "id": w.id,
            "name": w.tag("name"),
            "role": role(w),
            "oneway": w.tag("oneway") == Some("yes"),
            "tags": tags_json(&w.tags),
            "nodes": w.nodes,
            "points": w.points.iter().map(|p| [p.0, p.1]).collect::<Vec<_>>(),
        })).collect::<Vec<_>>(),
        "nodes": nodes.iter().map(|n| json!({ "id": n.id, "lat": n.lat, "lon": n.lon, "tags": tags_json(&n.tags) })).collect::<Vec<_>>(),
        "suggestion": suggestion,
    }))
}

/// `GET /api/wizard/raceways?bbox=s,w,n,e`.
fn raceways(server: &Server, r: &Request) -> Answer {
    let bbox = parse_bbox(r.param("bbox").ok_or_else(|| bad("raceways needs ?bbox=s,w,n,e"))?).map_err(bad)?;
    let key = format!("raceways-{:016x}.json", fnv(&format!("{:.5},{:.5},{:.5},{:.5}", bbox[0], bbox[1], bbox[2], bbox[3])));
    let query = raceways_query(bbox);
    let (text, from_cache) = cached(server, &key, r.param("refresh") == Some("1"), || curl(fetch::OVERPASS, Some(&query), overpass_check), |t| overpass_check(t) == Attempt::Ok)
        .map_err(|e| Response::error(502, &e))?;
    let mut v = raceways_json(&text).map_err(|e| Response::error(502, &e))?;
    v["bbox"] = json!(bbox);
    v["cached"] = json!(from_cache);
    v["query"] = json!(query);
    v["source"] = json!("Overpass API, data (c) OpenStreetMap contributors, ODbL 1.0");
    Ok(Response::json(&v))
}

// --------------------------------------------------------------- sources

/// A source's name in a recipe (`terrain = "..."`): its variant in snake
/// case, as serde reads it.
pub fn source_id(s: Source) -> String {
    s.name().to_string()
}

/// The source a recipe name means.
pub fn source_by_id(id: &str) -> Option<Source> {
    terrain::ALL.iter().copied().find(|s| source_id(*s) == id)
}

/// The ground model's cell [m], read from its description ("... 0.5 m, ...").
fn resolution(s: Source) -> Option<f64> {
    let what = s.dtm([0.0, 0.0, 1000.0, 1000.0]).what;
    let words: Vec<&str> = what.split([' ', '(', ',']).filter(|w| !w.is_empty()).collect();
    words.windows(2).find(|w| w[1] == "m" || w[1].starts_with("m)")).and_then(|w| w[0].parse().ok())
}

/// Whether a source's region holds a point.
fn covers(s: Source, lat: f64, lon: f64) -> bool {
    let ([south, west, north, east], _) = s.region();
    (south..=north).contains(&lat) && (west..=east).contains(&lon)
}

/// What the recipe defaults to with this source.
pub fn defaults(s: Source) -> Value {
    let dsm = s.dsm([0.0, 0.0, 1000.0, 1000.0]).is_some();
    let photo = s.has_photo();
    let intensity = s.has_intensity() && !photo;
    json!({
        "photo": photo,
        "intensity": intensity,
        "kerbs": if photo { "photo" } else { "curvature" },
        "runoff_zones": if photo { "photo" } else { "recipe" },
        "barriers": if dsm { "measured" } else { "mapped" },
        "width": if photo || intensity { Value::Null } else { json!(12.0) },
    })
}

/// One source, all a recipe needs to know of it.
pub fn source_json(s: Source, lat: f64, lon: f64) -> Value {
    let g = [0.0, 0.0, 1000.0, 1000.0];
    let (region, region_name) = s.region();
    let dsm = s.dsm(g);
    let mut notes = Vec::new();
    if dsm.is_none() {
        notes.push("no surface model: no trees, building heights or measured barriers in the scenery".to_string());
    }
    if !s.has_photo() && !s.has_intensity() {
        notes.push("no aerial photo or LiDAR intensity: the asphalt edges come from OpenStreetMap's grass, else the recipe's typical width".into());
    }
    if !s.has_far() {
        notes.push("no far-land grids".into());
    }
    json!({
        "id": source_id(s),
        "covers": covers(s, lat, lon),
        "region": { "name": region_name, "bbox": region },
        "grid": { "name": s.grid().name(), "epsg": s.grid().epsg() },
        "resolution_m": resolution(s),
        "dtm": s.dtm(g).what,
        "dsm": dsm.map(|c| c.what),
        "has_dsm": s.dsm(g).is_some(),
        "has_photo": s.has_photo(),
        "has_intensity": s.has_intensity(),
        "has_far": s.has_far(),
        "datum": s.datum(),
        "time_zone": s.time_zone(),
        "licence": s.licence(),
        "licence_line": s.licence_line(),
        "credits": s.credits(),
        "scenery_credit": s.scenery_credit(),
        "photo_credit": photo_credit(s),
        "defaults": defaults(s),
        "notes": notes,
    })
}

/// The aerial photo's credit for the notes, if the source's region has one:
/// the photo service's own, as the library's credits say it (APE-427: it
/// was a placeholder outside the Netherlands, written into the track file).
fn photo_credit(s: Source) -> Option<String> {
    s.photo().map(|p| p.credits().trim().trim_start_matches("Asphalt edges: ").to_string())
}

/// `GET /api/wizard/sources?lat=&lon=`.
fn sources(r: &Request) -> Answer {
    let num = |k: &str| r.param(k).and_then(|v| v.parse::<f64>().ok()).filter(|v| v.is_finite()).ok_or_else(|| bad(format!("sources needs ?lat=&lon= ({k})")));
    let (lat, lon) = (num("lat")?, num("lon")?);
    Ok(Response::json(&sources_at(lat, lon)))
}

pub fn sources_at(lat: f64, lon: f64) -> Value {
    // The worldwide source placed where the point is (its UTM zone, and the
    // national source there for a photo), listed after the national ones.
    let here = [lat, lon, lat, lon];
    let all: Vec<Source> = terrain::ALL.iter().map(|s| s.located(here)).collect();
    let (cover, other): (Vec<Source>, Vec<Source>) = all.iter().partition(|s| covers(**s, lat, lon));
    let national = cover.iter().filter(|s| !matches!(s, Source::CopernicusGlo30 { .. })).count();
    let mut missing = Vec::new();
    if national == 0 {
        missing.push(format!(
            "no national LiDAR covers {lat:.4}, {lon:.4}: only the worldwide Copernicus GLO-30 (30 m, a surface model: trees and buildings in it; heights good to about 0.4 m RMS along a lap, no barriers or trees measured). National sources: {}",
            all.iter().filter(|s| !matches!(s, Source::CopernicusGlo30 { .. })).map(|s| s.region().1).collect::<Vec<_>>().join(", ")
        ));
    }
    if !cover.iter().any(|s| s.has_photo()) {
        missing.push("no aerial photo is served here: kerbs come from the curvature rule and run-off from the recipe's [[runoff]] (none until added by hand); trace edges in the editor".into());
    }
    json!({
        "lat": lat,
        "lon": lon,
        "sources": cover.iter().map(|s| source_json(*s, lat, lon)).collect::<Vec<_>>(),
        "others": other.iter().map(|s| json!({ "id": source_id(*s), "region": s.region().1 })).collect::<Vec<_>>(),
        "missing": missing,
    })
}

// ---------------------------------------------------------------- recipe

/// The layout hint, as the recipe's `layout = { ... }`.
#[derive(Debug, Clone, Default, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct HintInput {
    #[serde(default)]
    pub via: Vec<String>,
    #[serde(default)]
    pub avoid: Vec<String>,
    pub pick: Option<String>,
}

/// The pit lane, as `[pit_lane]`.
#[derive(Debug, Clone, Default, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct PitInput {
    #[serde(default)]
    pub none: bool,
    pub ways: Option<Vec<u64>>,
    pub width: Option<f64>,
}

/// `POST /api/wizard/recipe`'s body.
#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct RecipeInput {
    pub id: String,
    /// The track's name ("Brands Hatch GP").
    pub name: String,
    /// The venue for the library (default: `name`).
    pub venue: Option<String>,
    /// Which layout ("Grand Prix").
    pub layout: String,
    /// ISO 3166-1 alpha-2.
    pub country: String,
    pub bbox: [f64; 4],
    /// A terrain source's id (`environment_agency`, `ahn4`, ...).
    pub terrain: String,
    /// The lap's way ids in driving order (each starts where the last ends).
    pub ways: Option<Vec<u64>>,
    /// Or: from this node round the ways the hint allows.
    pub start_node: Option<u64>,
    pub hint: Option<HintInput>,
    /// The start/finish line: the centreline point nearest [lat, lon].
    pub start: Option<[f64; 2]>,
    /// Defaults by source (`defaults`).
    pub photo: Option<bool>,
    pub intensity: Option<bool>,
    pub kerbs: Option<String>,
    pub runoff_zones: Option<String>,
    pub barriers: Option<String>,
    pub pit_lane: Option<PitInput>,
    pub width: Option<f64>,
    #[serde(default)]
    pub despike: bool,
    pub grid_offset: Option<f64>,
    /// What was chosen and why, for the comments.
    pub notes: Option<String>,
    /// The lap as chosen: its names and length [m], and the length expected [m].
    pub lap_names: Option<String>,
    pub lap_length: Option<f64>,
    pub expected_length: Option<f64>,
    #[serde(default)]
    pub overwrite: bool,
    /// Only check and answer the text; write nothing.
    #[serde(default)]
    pub dry_run: bool,
}

/// A recipe id: lower case letters, digits and _, starting with a letter.
pub fn check_id(id: &str) -> Result<(), String> {
    let ok = id.len() <= 40 && id.starts_with(|c: char| c.is_ascii_lowercase()) && id.chars().all(|c| c.is_ascii_lowercase() || c.is_ascii_digit() || c == '_');
    if ok { Ok(()) } else { Err(format!("id {id:?}: lower case letters, digits and _, starting with a letter (at most 40)")) }
}

fn q(s: &str) -> String {
    toml::Value::String(s.to_string()).to_string()
}

fn ids(v: &[u64]) -> String {
    v.iter().map(u64::to_string).collect::<Vec<_>>().join(", ")
}

fn strs(v: &[String]) -> String {
    v.iter().map(|s| q(s)).collect::<Vec<_>>().join(", ")
}

/// `# ` comment lines, wrapped at ~76 columns.
fn comment(text: &str) -> String {
    let mut out = String::new();
    for para in text.lines() {
        let mut line = String::from("#");
        for word in para.split_whitespace() {
            if line.len() + 1 + word.len() > 76 && line.len() > 1 {
                out.push_str(&line);
                out.push('\n');
                line = String::from("#");
            }
            line.push(' ');
            line.push_str(word);
        }
        out.push_str(&line);
        out.push('\n');
    }
    out
}

fn km(m: f64) -> String {
    format!("{:.3}", m / 1000.0)
}

/// The recipe's text: the choices with comments that say where each input
/// comes from, under which licence, and why (as Zandvoort's).
pub fn recipe_text(i: &RecipeInput, s: Source, today: &str) -> Result<String, String> {
    check_id(&i.id)?;
    let name = i.name.trim();
    if name.is_empty() || i.layout.trim().is_empty() {
        return Err("the recipe needs a name and a layout".into());
    }
    let country = i.country.trim().to_uppercase();
    if country.len() != 2 || !country.chars().all(|c| c.is_ascii_uppercase()) {
        return Err(format!("country {:?}: an ISO 3166-1 alpha-2 code (GB, NL, FR...)", i.country));
    }
    if i.ways.is_none() && i.start_node.is_none() {
        return Err("the lap needs `ways` (in driving order) or `start_node` and a layout hint".into());
    }
    if i.ways.as_ref().is_some_and(Vec::is_empty) {
        return Err("`ways` is empty".into());
    }
    if i.ways.is_some() && i.start.is_none() && i.start_node.is_none() {
        return Err("with `ways`, place the start line (`start`) or name its node (`start_node`)".into());
    }
    let d = defaults(s);
    let photo = i.photo.unwrap_or(d["photo"] == true);
    let intensity = i.intensity.unwrap_or(d["intensity"] == true) && !photo;
    let kerbs = i.kerbs.clone().unwrap_or_else(|| d["kerbs"].as_str().unwrap_or("curvature").into());
    let runoff = i.runoff_zones.clone().unwrap_or_else(|| d["runoff_zones"].as_str().unwrap_or("recipe").into());
    let barriers = i.barriers.clone().unwrap_or_else(|| d["barriers"].as_str().unwrap_or("mapped").into());
    let width = i.width.or_else(|| d["width"].as_f64());
    let venue = i.venue.as_deref().map(str::trim).filter(|v| !v.is_empty()).unwrap_or(name);
    let id = &i.id;
    let res = resolution(s);
    let has_dsm = s.dsm([0.0, 0.0, 1000.0, 1000.0]).is_some();
    let [bs, bw, bn, be] = i.bbox;

    let mut t = String::new();
    t.push_str(&format!("{MARK} (APE-417) on {today}.\n"));
    t.push_str(&format!("# Recipe for track-import: {name}, {}, from public data.\n#\n", i.layout.trim()));
    t.push_str(&format!("#   cargo run --release -p apex-track-import -- data/tracks/import/{id}.toml\n#\n"));
    t.push_str(&comment(&format!(
        "writes data/tracks/{id}.toml, .height{} and the library entry. Download the inputs into the git-ignored data/raw/{id}/ first (it shows each file, URL and size and asks; --dry-run only shows) with:",
        if has_dsm { ", .scenery.toml" } else { "" }
    )));
    t.push_str(&format!("#\n#   cargo run --release -p apex-track-import -- fetch data/tracks/import/{id}.toml\n#\n"));
    t.push_str(&comment("(OpenStreetMap data changes; the build prints the ways it chained, and writes overlays, plots and a checklist to out/track-import/ to check.) A new track in the library needs a robot_lap window from `drive lap 3` before `cargo test` passes."));
    if let Some(n) = i.notes.as_deref().filter(|n| !n.trim().is_empty()) {
        t.push_str("#\n");
        t.push_str(&comment(&format!("Chosen in the wizard: {}", n.trim())));
    }
    t.push('\n');
    t.push_str(&format!("name = {}\noutput = {}\n\n", q(name), q(&format!("tracks/{id}"))));
    t.push_str("# Area to fetch: [south, west, north, east], WGS84 degrees: the lap's ways\n# with some 150 m round them.\n");
    t.push_str(&format!("bbox = [{bs:.4}, {bw:.4}, {bn:.4}, {be:.4}]\nraw = {}\n\n", q(&format!("raw/{id}"))));

    // Terrain.
    t.push_str(&comment(&format!(
        "Ground{} from {} On {}; heights above {}. {}.",
        if has_dsm { " and surface" } else { " heights" },
        s.credits().trim_start_matches("Terrain: ").trim_start_matches("Terrain and surface: "),
        s.grid().name(),
        s.datum(),
        s.licence()
    )));
    if !has_dsm {
        t.push_str("# No surface model is served: no measured trees, buildings or barriers.\n");
    }
    t.push_str(&format!("terrain = {}\n", q(&source_id(s))));
    if let Some(r) = res.filter(|r| (*r - 1.0).abs() > 1e-9) {
        let tag = if r < 1.0 { format!("{:02}m", (r * 10.0).round() as u32) } else { format!("{r}m") };
        t.push_str(&format!("dtm = {}\n", q(&format!("dtm_{tag}.tif"))));
        if has_dsm {
            t.push_str(&format!("dsm = {}\n", q(&format!("dsm_{tag}.tif"))));
        }
    }
    t.push('\n');

    // The lap.
    let lap_desc = match (&i.lap_names, i.lap_length) {
        (Some(n), Some(l)) => format!(" Round: {n} ({} km in OpenStreetMap{}).", km(l), i.expected_length.map_or(String::new(), |e| format!("; {} km expected", km(e)))),
        (Some(n), None) => format!(" Round: {n}."),
        (None, Some(l)) => format!(" {} km in OpenStreetMap.", km(l)),
        (None, None) => String::new(),
    };
    if let Some(ways) = &i.ways {
        t.push_str(&comment(&format!(
            "The lap: these OpenStreetMap highway=raceway ways in driving order, picked in the wizard (each starts where the one before ends).{lap_desc}"
        )));
        t.push_str(&format!("ways = [{}]\n", ids(ways)));
        if let (Some(n), None) = (i.start_node, i.start) {
            t.push_str(&format!("# The start/finish line: at OpenStreetMap node {n} (tagged raceway=start-finish).\nstart_node = {n}\n"));
        }
    } else if let Some(n) = i.start_node {
        let h = i.hint.clone().unwrap_or_default();
        t.push_str(&comment(&format!(
            "The lap: from node {n} round the connected raceway ways{}{}{}.{lap_desc}",
            if h.via.is_empty() { String::new() } else { format!(", through {}", h.via.join(", ")) },
            if h.avoid.is_empty() { String::new() } else { format!(", not {}", h.avoid.join(", ")) },
            match h.pick.as_deref() {
                Some("longest") => ", the longest such loop",
                _ => ", the shortest such loop",
            }
        )));
        t.push_str(&format!("start_node = {n}\n"));
        let mut parts = Vec::new();
        if !h.via.is_empty() {
            parts.push(format!("via = [{}]", strs(&h.via)));
        }
        if !h.avoid.is_empty() {
            parts.push(format!("avoid = [{}]", strs(&h.avoid)));
        }
        match h.pick.as_deref() {
            None | Some("shortest") => {}
            Some("longest") => parts.push("pick = \"longest\"".into()),
            Some(p) => return Err(format!("hint.pick {p:?}: shortest or longest")),
        }
        if !parts.is_empty() {
            t.push_str(&format!("layout = {{ {} }}\n", parts.join(", ")));
        }
    }
    if let Some([lat, lon]) = i.start {
        t.push_str(&comment("The start/finish line: the centreline point nearest this [lat, lon], placed by hand on the map in the wizard."));
        t.push_str(&format!("start = [{lat:.6}, {lon:.6}]\n"));
    }
    t.push('\n');

    // Edges, kerbs, run-off, barriers.
    if photo {
        t.push_str(&comment("Asphalt edges measured in the aerial photo (its asphalt-ness band, tools/track-import/src/photo.rs); fetch downloads it over the raceway ways. Else from the mapped grass."));
        t.push_str("photo = true\n");
    } else if intensity {
        t.push_str(&comment("Asphalt edges from the National LIDAR Programme intensity tiles (APE-91); where none is found, the mapped grass edges."));
        t.push_str("intensity = true\n");
    } else {
        t.push_str("# Asphalt edges from OpenStreetMap's mapped grass (no photo or intensity here).\n");
    }
    if let Some(w) = width {
        t.push_str("# Typical asphalt width [m] where too few grass edges are mapped to measure it\n# (approximate: set it from published figures).\n");
        t.push_str(&format!("width = {w:.1}\n"));
    }
    if i.despike {
        t.push_str("# Bridge dips in the lap's heights where the ground model has a filled gap\n# under the track (a tunnel).\ndespike = true\n");
    }
    match kerbs.as_str() {
        "photo" => t.push_str("# Kerbs measured in the same photo (tools/track-import/src/kerbs.rs).\nkerbs = \"photo\"\n"),
        "curvature" => t.push_str("# Kerbs: none in the track file; the sim puts them on the bends by curvature.\n"),
        k => return Err(format!("kerbs {k:?}: photo or curvature")),
    }
    match barriers.as_str() {
        "measured" => t.push_str(&comment("Barriers: OpenStreetMap's barrier ways checked against the surface model, and the ones it shows that are not mapped (tools/track-import/src/barriers.rs).")),
        "mapped" => t.push_str("# Barriers: OpenStreetMap's barrier ways; the sim places guard rails where none\n# is mapped.\n"),
        b => return Err(format!("barriers {b:?}: measured or mapped")),
    }
    t.push_str(&format!("barriers = {}\n", q(&barriers)));
    match runoff.as_str() {
        "photo" => t.push_str("# Run-off measured in the same photo beyond the kerbs (tools/track-import/src/runoff.rs).\nrunoff_zones = \"photo\"\n"),
        "recipe" => t.push_str("# Run-off: none yet; add [[runoff]] tables by hand (or in the editor).\n"),
        o => return Err(format!("runoff_zones {o:?}: photo or recipe")),
    }
    t.push_str("kerb_width = 1.0\nverge_width = 8.0\n");
    t.push_str("# The pole car's distance behind the start line [m] (check it on the photo).\n");
    t.push_str(&format!("grid_offset = {:.1}\nmargin = 300.0\ncell = 2.0\n\n", i.grid_offset.unwrap_or(5.0)));

    // Notes (the track file's header).
    let mut notes: Vec<String> = vec![
        format!("{name}, {}{}, built from public data for apex-sim.", i.layout.trim(), i.lap_length.map_or(String::new(), |l| format!(" ({} km)", km(l)))),
        String::new(),
        s.credits(),
        format!("  {}.", s.licence_line()),
    ];
    if photo && let Some(c) = photo_credit(s) {
        notes.push(format!("Asphalt edges: {c}"));
    }
    if intensity {
        notes.push("Asphalt edges: Environment Agency National LIDAR Programme intensity, 1 m.".into());
        notes.push("  (c) Environment Agency copyright and/or database right. All rights reserved.".into());
        notes.push("  Open Government Licence v3.0: https://www.nationalarchives.gov.uk/doc/open-government-licence/version/3/".into());
    }
    notes.extend([
        "Centreline (and track edges where nothing else shows them): (c) OpenStreetMap contributors, https://www.openstreetmap.org/copyright".to_string(),
        "  This file and its .height file are derived from OpenStreetMap data and are".into(),
        "  available under the Open Database License 1.0: https://opendatacommons.org/licenses/odbl/1-0/".into(),
        String::new(),
        format!(
            "Approximate: the width, the kerbs{}, and the ground as the LiDAR was flown.{} Not an official or surveyed model.",
            if kerbs == "photo" { " (from the photo; heights estimated)" } else { " (placed by curvature, not surveyed)" },
            if i.start.is_some() { " The start line is placed by hand." } else { "" }
        ),
    ]);
    t.push_str("notes = [\n");
    for n in &notes {
        t.push_str(&format!("    {},\n", q(n)));
    }
    t.push_str("]\n\n");

    if let Some(p) = &i.pit_lane {
        let mut lines = Vec::new();
        if p.none {
            lines.push("none = true".to_string());
        }
        if let Some(w) = &p.ways {
            lines.push(format!("ways = [{}]", ids(w)));
        }
        if let Some(w) = p.width {
            lines.push(format!("width = {w:.1}"));
        }
        if !lines.is_empty() {
            t.push_str(&comment(if p.none {
                "The pit lane: left out."
            } else {
                "The pit lane (APE-100): as chosen in the wizard (ways entry to exit; width by hand); else found in the raceway ways."
            }));
            t.push_str(&format!("[pit_lane]\n{}\n\n", lines.join("\n")));
        }
    }

    t.push_str("# The entry in data/tracks/library.toml (written by the build).\n[library]\n");
    t.push_str(&format!("name = {}\nlayout = {}\ncountry = {}\n", q(venue), q(i.layout.trim()), q(&country)));
    if i.start.is_some() {
        t.push_str("note = \"start line placed by hand\"\n");
    }
    Ok(t)
}

/// The path of a recipe by id.
fn recipe_path(server: &Server, id: &str) -> PathBuf {
    server.ws.data.join("tracks").join("import").join(format!("{id}.toml"))
}

/// Whether a recipe may be replaced: missing, or written by the wizard.
fn replaceable(path: &Path) -> bool {
    std::fs::read_to_string(path).map_or(true, |t| t.starts_with(MARK))
}

/// Checks a recipe text with the importer's own loader (from a scratch file).
pub fn check_text(dir: &Path, id: &str, text: &str) -> Result<(), String> {
    let path = dir.join(format!("check-{id}-{}.toml", std::process::id()));
    write_atomic(&path, text.as_bytes())?;
    let r = apex_track_import::recipe::load_recipe(&path.to_string_lossy()).map(|_| ()).map_err(|e| e.to_string().replace(&path.to_string_lossy().into_owned(), &format!("{id}.toml")));
    let _ = std::fs::remove_file(&path);
    r
}

/// `POST /api/wizard/recipe`.
fn post_recipe(server: &Server, r: &Request) -> Answer {
    let i: RecipeInput = serde_json::from_slice(&r.body).map_err(|e| bad(format!("recipe: {e}")))?;
    check_id(&i.id).map_err(bad)?;
    let s = source_by_id(&i.terrain).ok_or_else(|| bad(format!("terrain {:?}: one of {}", i.terrain, terrain::ALL.iter().map(|s| source_id(*s)).collect::<Vec<_>>().join(", "))))?;
    let path = recipe_path(server, &i.id);
    let track = server.ws.data.join("tracks").join(format!("{}.toml", i.id));
    let exists = path.exists();
    if exists && !replaceable(&path) {
        return Err(Response::error(409, &format!("{} exists and was not written by the wizard: pick another id", rel(server, &path))));
    }
    if !exists && track.exists() {
        return Err(Response::error(409, &format!("{} exists (another track): pick another id", rel(server, &track))));
    }
    if exists && !i.overwrite && !i.dry_run {
        return Err(Response::error(409, &format!("{} exists: send \"overwrite\": true to replace it", rel(server, &path))));
    }
    let text = recipe_text(&i, s, &now_iso()[..10]).map_err(bad)?;
    let scratch = server.ws.out.join("track-editor").join("wizard");
    check_text(&scratch, &i.id, &text).map_err(bad)?;
    if !i.dry_run {
        write_atomic(&path, text.as_bytes()).map_err(|e| Response::error(500, &e))?;
    }
    Ok(Response::json(&json!({
        "id": i.id,
        "path": rel(server, &path),
        "written": !i.dry_run,
        "replaced": exists && !i.dry_run,
        "exists": exists,
        "raw": format!("data/raw/{}", i.id),
        "track": format!("data/tracks/{}.toml", i.id),
        "text": text,
    })))
}

fn rel(server: &Server, p: &Path) -> String {
    p.strip_prefix(server.ws.root()).unwrap_or(p).to_string_lossy().replace('\\', "/")
}

// ------------------------------------------------------------------ fetch

/// "~85.3 MB" or "146 KB" [bytes].
fn size_bytes(s: &str) -> Option<u64> {
    let s = s.trim().trim_start_matches('~');
    let (n, unit) = s.split_once(' ')?;
    let n: f64 = n.parse().ok()?;
    let f = match unit.trim() {
        "MB" => 1e6,
        "KB" => 1e3,
        "GB" => 1e9,
        "B" => 1.0,
        _ => return None,
    };
    Some((n * f).round() as u64)
}

/// `track-import fetch --dry-run`'s output as a plan: `{files: [{what,
/// path, area, url, query, size, bytes, cap, action}], licences, total_bytes
/// (the files to download), summary}`.
pub fn parse_plan(out: &str) -> Value {
    let mut files: Vec<Value> = Vec::new();
    let (mut licences, mut summary) = (Value::Null, Value::Null);
    for line in out.lines() {
        let l = line.trim_end();
        if let Some(rest) = l.strip_prefix("  ") {
            let Some(f) = files.last_mut() else { continue };
            let Some((k, v)) = rest.trim_start().split_once(':') else { continue };
            let v = v.trim();
            match k {
                "area" | "url" | "query" | "action" => f[k] = json!(v),
                "size" => {
                    let (size, cap) = v.split_once("; stops past ").map_or((v, None), |(a, b)| (a, Some(b)));
                    let size = size.trim_end_matches(" (estimate)");
                    f["size"] = json!(size);
                    f["bytes"] = json!(size_bytes(size));
                    f["cap"] = json!(cap.and_then(size_bytes));
                }
                _ => {}
            }
        } else if let Some(l2) = l.strip_prefix("Licences: ") {
            licences = json!(l2);
        } else if l.starts_with("Dry run:") || l.starts_with("Nothing to download") {
            summary = json!(l);
        } else if let Some((what, path)) = l.rsplit_once(": ")
            && !path.contains(' ')
            && path.contains('/')
        {
            files.push(json!({ "what": what, "path": path, "area": null, "url": null, "query": null, "size": null, "bytes": null, "cap": null, "action": null }));
        }
    }
    let todo = |f: &&Value| f["action"].as_str().is_some_and(|a| a == "download" || a == "replace");
    let total: u64 = files.iter().filter(todo).filter_map(|f| f["bytes"].as_u64()).sum();
    json!({ "files": files, "download": files.iter().filter(todo).count(), "total_bytes": total, "licences": licences, "summary": summary })
}

/// The recipe a wizard id names, relative to the root, if it is there.
fn recipe_arg(server: &Server, id: &str) -> Result<String, Response> {
    check_id(id).map_err(bad)?;
    let path = recipe_path(server, id);
    if !path.is_file() {
        return Err(Response::error(404, &format!("no recipe {}", rel(server, &path))));
    }
    Ok(rel(server, &path))
}

/// `POST /api/wizard/{id}/fetch-plan`: the dry run, synchronously.
fn fetch_plan(server: &Server, id: &str) -> Answer {
    let recipe = recipe_arg(server, id)?;
    let (program, mut args) = jobs::program(Tool::TrackImport, server.exe_dir.as_deref());
    args.extend(["fetch".into(), "--dry-run".into(), recipe.clone()]);
    let mut cmd = std::process::Command::new(&program);
    cmd.args(&args).current_dir(server.ws.root()).stdin(std::process::Stdio::null());
    #[cfg(windows)]
    {
        use std::os::windows::process::CommandExt;
        cmd.creation_flags(0x0800_0000);
    }
    let out = cmd.output().map_err(|e| Response::error(500, &format!("{}: {e}", program.display())))?;
    let stdout = String::from_utf8_lossy(&out.stdout).into_owned();
    let stderr = String::from_utf8_lossy(&out.stderr).into_owned();
    let mut v = parse_plan(&stdout);
    v["ok"] = json!(out.status.success());
    v["command"] = json!(std::iter::once(program.to_string_lossy().into_owned()).chain(args).collect::<Vec<_>>().join(" "));
    v["lines"] = json!(stdout.lines().collect::<Vec<_>>());
    v["stderr"] = json!(stderr.lines().filter(|l| !l.trim_start().starts_with("Compiling") && !l.trim().is_empty()).collect::<Vec<_>>());
    v["recipe"] = json!(recipe);
    if !out.status.success() {
        v["error"] = json!(stderr.lines().rev().find(|l| !l.trim().is_empty()).unwrap_or("track-import fetch --dry-run failed"));
    }
    Ok(Response::json(&v))
}

/// `POST /api/wizard/{id}/fetch {confirm: true}`: the download, as a job.
fn start_fetch(server: &Server, id: &str, r: &Request) -> Answer {
    let recipe = recipe_arg(server, id)?;
    let b: Value = if r.body.is_empty() { json!({}) } else { r.json()? };
    if b["confirm"] != json!(true) {
        return Err(bad(
            "fetch downloads the files the plan lists (POST fetch-plan shows them) from their servers into data/raw/: send \"confirm\": true once they are OKed",
        ));
    }
    let dir = server.ws.editor_dir(id);
    std::fs::create_dir_all(&dir).map_err(|e| Response::error(500, &format!("{}: {e}", dir.display())))?;
    let (program, mut args) = jobs::program(Tool::TrackImport, server.exe_dir.as_deref());
    args.extend(["fetch".into(), recipe]);
    let spec = Spec { kind: Kind::Fetch, track: id.into(), target: "fetch".into(), program, args, cwd: server.ws.root(), summary: dir.join("fetch-summary.json") };
    server.jobs.start(spec, &server.hub).map(|j| Response::json(&j)).map_err(|e| Response::error(409, &e))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn testdata(name: &str) -> String {
        std::fs::read_to_string(Path::new(env!("CARGO_MANIFEST_DIR")).join("testdata").join(name)).unwrap()
    }

    #[test]
    fn source_ids_are_the_recipe_names() {
        for s in terrain::ALL {
            #[derive(Deserialize)]
            struct T {
                terrain: Source,
            }
            let id = source_id(*s);
            assert_eq!(toml::from_str::<T>(&format!("terrain = \"{id}\"")).unwrap().terrain, *s, "{id}");
            assert_eq!(source_by_id(&id), Some(*s));
        }
        assert_eq!(source_id(Source::EnvironmentAgency), "environment_agency");
        assert_eq!(source_id(Source::LombardiaDtm5), "lombardia_dtm5");
        assert_eq!(resolution(Source::Ahn4), Some(0.5));
        assert_eq!(resolution(Source::EnvironmentAgency), Some(1.0));
        assert_eq!(resolution(Source::LombardiaDtm5), Some(5.0));
    }

    /// Brands Hatch: the Environment Agency, then the worldwide source;
    /// Zandvoort: AHN4 with its photo; Paul Ricard: IGN; the Circuit of
    /// the Americas: only the worldwide source, and it says so.
    #[test]
    fn sources_at_points() {
        let ids = |v: &Value| v["sources"].as_array().unwrap().iter().map(|s| s["id"].as_str().unwrap().to_string()).collect::<Vec<_>>();
        let b = sources_at(51.357, 0.26);
        assert_eq!(ids(&b), ["environment_agency", "copernicus_glo30"]);
        assert_eq!(b["sources"][0]["has_intensity"], true);
        assert_eq!(b["sources"][0]["defaults"]["intensity"], true);
        assert_eq!(b["sources"][0]["grid"]["epsg"], 27700);
        let z = sources_at(52.389, 4.541);
        assert_eq!(z["sources"][0]["id"], "ahn4");
        assert_eq!(z["sources"][0]["defaults"]["kerbs"], "photo");
        assert_eq!(z["missing"].as_array().unwrap().len(), 0);
        assert_eq!(ids(&sources_at(43.25, 5.79))[0], "ign_lidar_hd");
        let c = sources_at(30.133, -97.641);
        assert_eq!(ids(&c), ["copernicus_glo30"]);
        assert!(c["missing"][0].as_str().unwrap().contains("Copernicus GLO-30"), "{c}");
    }

    /// Overpass under load (APE-427): a runtime-error remark or an HTML
    /// page is tried again (and not cached), JSON with elements is kept.
    #[test]
    fn overpass_answers_are_sorted_for_retry() {
        assert_eq!(overpass_check(r#"{"elements": []}"#), Attempt::Ok);
        let busy = r#"{"elements": [], "remark": "runtime error: Query timed out in \"query\" at line 1 after 61 seconds."}"#;
        assert!(matches!(overpass_check(busy), Attempt::Retry(_)));
        assert!(matches!(overpass_check("<html><body>Too Many Requests</body></html>"), Attempt::Retry(_)));
        assert!(matches!(overpass_check(r#"{"version": 0.6}"#), Attempt::Fail(_)));
        assert!(matches!(overpass_check("not json"), Attempt::Fail(_)));
        // A busy gateway (502, as overpass-api.de answers when its queue is full) is retried.
        assert!(matches!(fetch::classify(0, 502), Attempt::Retry(_)));
    }

    #[test]
    fn nominatim_answers_are_sorted_into_circuits_and_others() {
        let v = parse_search(&testdata("nominatim_search.json")).unwrap();
        let r = v["results"].as_array().unwrap();
        let names: Vec<&str> = r.iter().map(|p| p["name"].as_str().unwrap()).collect();
        assert!(names.contains(&"Brands Hatch Circuit"), "{names:?}");
        assert!(names.contains(&"Circuit Paul Ricard"), "{names:?}");
        let b = r.iter().find(|p| p["name"] == "Brands Hatch Circuit").unwrap();
        assert_eq!(b["country_code"], "GB");
        assert_eq!(b["osm_type"], "way");
        assert_eq!(b["osm_id"], 770_743_966);
        // [south, west, north, east] from Nominatim's [south, north, west, east].
        assert_eq!(b["bbox"], json!([51.3518623, 0.2525099, 51.3631173, 0.269483]));
        assert!(b["why"].as_str().unwrap().contains("sport=motor"));
        let others: Vec<&str> = v["others"].as_array().unwrap().iter().map(|p| p["name"].as_str().unwrap()).collect();
        assert!(others.contains(&"Brands Hatch Road"), "{others:?}");
        assert!(racing_reason("leisure", "track", "Nürburgring Nordschleife", None).is_some());
        assert!(racing_reason("place", "village", "Spring", None).is_none());
        assert!(racing_reason("leisure", "track", "Athletics track", Some("running")).is_none());
    }

    /// The Overpass fixture: Brands Hatch in miniature with its start/finish
    /// node: the GP (longest) and Indy (shortest) loops from the line, the
    /// pit lane, an area left out of the lap.
    #[test]
    fn overpass_raceways_and_the_suggested_lap() {
        let v = raceways_json(&testdata("overpass_raceways.json")).unwrap();
        let roles: Vec<(u64, &str)> = v["ways"].as_array().unwrap().iter().map(|w| (w["id"].as_u64().unwrap(), w["role"].as_str().unwrap())).collect();
        assert!(roles.contains(&(4906930, "pit")) && roles.contains(&(999, "area")), "{roles:?}");
        let s = &v["suggestion"];
        assert_eq!(s["start_finish"]["id"], 766);
        assert_eq!(s["pit"], json!([4906930]));
        let c = s["candidates"].as_array().unwrap();
        assert_eq!(c.len(), 2, "{c:?}");
        assert!(c[0]["names"].as_str().unwrap().contains("Pilgrims Drop"));
        assert!(c[1]["names"].as_str().unwrap().contains("McLaren"));
        assert!(c[0]["length"].as_f64().unwrap() > c[1]["length"].as_f64().unwrap());
        assert_eq!(s["lap"], c[0]);
        assert_eq!(c[0]["ways"][0]["id"], 25805012);
        assert_eq!(v["nodes"].as_array().unwrap().len(), 2);
        // Without the tagged node: the loops are found from the ways.
        let text = testdata("overpass_raceways.json").replace("\"start-finish\"", "\"timing\"");
        let v = raceways_json(&text).unwrap();
        let c = v["suggestion"]["candidates"].as_array().unwrap();
        assert!(c.len() >= 2 && c[0]["from"] == "chain", "{c:?}");
        assert!(c[0]["names"].as_str().unwrap().contains("Pilgrims Drop"));
        assert!(v["suggestion"]["start_finish"].is_null());
        assert!(parse_bbox("51.35,0.25,51.36,0.27").is_ok());
        assert!(parse_bbox("51.36,0.25,51.35,0.27").is_err());
        assert!(parse_bbox("51,0,52,1").is_err());
        assert!(raceways_query([1.0, 2.0, 3.0, 4.0]).contains("node[\"raceway\"](1,2,3,4)"));
    }

    fn brands() -> RecipeInput {
        RecipeInput {
            id: "brands_hatch_gp".into(),
            name: "Brands Hatch GP".into(),
            venue: Some("Brands Hatch".into()),
            layout: "Grand Prix".into(),
            country: "gb".into(),
            bbox: [51.3518, 0.2550, 51.3615, 0.2700],
            terrain: "environment_agency".into(),
            ways: None,
            start_node: Some(1_825_805_766),
            hint: Some(HintInput { via: vec!["Pilgrims Drop".into()], avoid: vec!["4906930".into()], pick: Some("longest".into()) }),
            start: None,
            photo: None,
            intensity: None,
            kerbs: None,
            runoff_zones: None,
            barriers: None,
            pit_lane: None,
            width: None,
            despike: false,
            grid_offset: Some(15.0),
            notes: Some("the GP loop, the longest from the line".into()),
            lap_names: Some("Brabham Straight, Paddock Hill, ...".into()),
            lap_length: Some(3908.0),
            expected_length: Some(3916.0),
            overwrite: false,
            dry_run: false,
        }
    }

    fn scratch(tag: &str) -> PathBuf {
        let d = std::env::temp_dir().join(format!("track-editor-wizard-{tag}-{}", std::process::id()));
        std::fs::create_dir_all(&d).unwrap();
        d
    }

    /// A Brands Hatch-like recipe from the start node and a hint, and a
    /// Zandvoort-like one from ways and a hand-placed start: both load with
    /// the importer's own loader, with the source's defaults.
    #[test]
    fn recipes_parse_with_load_recipe() {
        let dir = scratch("recipe");
        let text = recipe_text(&brands(), Source::EnvironmentAgency, "2026-11-18").unwrap();
        assert!(text.starts_with(MARK), "{text}");
        check_text(&dir, "brands_hatch_gp", &text).unwrap();
        let p = dir.join("b.toml");
        std::fs::write(&p, &text).unwrap();
        let r = apex_track_import::recipe::load_recipe(&p.to_string_lossy()).unwrap();
        assert_eq!(r.output, "tracks/brands_hatch_gp");
        assert_eq!(r.raw, "raw/brands_hatch_gp");
        assert!(r.intensity && !r.photo);
        assert_eq!(r.start_node, Some(1_825_805_766));
        assert_eq!(r.layout.via, ["Pilgrims Drop"]);
        assert_eq!(r.layout.pick, Pick::Longest);
        assert_eq!(r.barriers, apex_track_import::recipe::BarrierSource::Measured);
        assert_eq!(r.grid_offset, 15.0);
        let lib = r.library.unwrap();
        assert_eq!((lib.name.as_str(), lib.layout.as_str(), lib.country.as_str()), ("Brands Hatch", "Grand Prix", "GB"));
        assert!(text.contains("Open Government Licence v3.0"));
        assert!(text.replace("\n# ", " ").contains("3.908 km in OpenStreetMap; 3.916 km expected"), "{text}");

        // Zandvoort-like: AHN4, ways and a start point, photo defaults.
        let mut z = brands();
        z.id = "zandvoort_test".into();
        z.name = "Circuit Zandvoort".into();
        z.venue = None;
        z.country = "NL".into();
        z.bbox = [52.3820, 4.5340, 52.3960, 4.5570];
        z.terrain = "ahn4".into();
        z.start_node = None;
        z.hint = None;
        z.ways = Some(vec![1_311_522_211, 23_285_809]);
        z.start = Some([52.38945, 4.54118]);
        z.pit_lane = Some(PitInput { none: false, ways: None, width: Some(11.5) });
        z.despike = true;
        let text = recipe_text(&z, Source::Ahn4, "2026-11-18").unwrap();
        std::fs::write(&p, &text).unwrap();
        let r = apex_track_import::recipe::load_recipe(&p.to_string_lossy()).unwrap();
        assert!(r.photo && !r.intensity && r.despike);
        assert_eq!(r.kerbs, apex_track_import::recipe::KerbSource::Photo);
        assert_eq!(r.runoff_zones, apex_track_import::recipe::RunoffSource::Photo);
        assert_eq!(r.ways, Some(vec![1_311_522_211, 23_285_809]));
        assert_eq!(r.start, Some([52.38945, 4.54118]));
        assert_eq!((r.dtm.as_str(), r.dsm.as_str()), ("dtm_05m.tif", "dsm_05m.tif"));
        assert_eq!(r.pit_lane.width, Some(11.5));
        assert!(text.contains("Beeldmateriaal Nederland") && text.contains("CC0 1.0"));
        assert_eq!(r.library.unwrap().note.as_deref(), Some("start line placed by hand"));

        // Paul Ricard on IGN (APE-427): the photo's credit names the photo,
        // not a placeholder.
        let mut f = z.clone();
        f.id = "paul_ricard_test".into();
        f.country = "FR".into();
        f.bbox = [43.2456, 5.7762, 43.2600, 5.8056];
        f.terrain = "ign_lidar_hd".into();
        f.start = Some([43.25119, 5.79306]);
        let text = recipe_text(&f, Source::IgnLidarHd, "2026-11-19").unwrap();
        assert!(text.contains("\"Asphalt edges: aerial photo IGN BD ORTHO"), "{text}");
        assert!(!text.contains("licence line"), "{text}");

        // Refusals: a bad id, a bad country, no lap, ways without a start,
        // and a bbox outside the source's region (the loader's check).
        let mut b = brands();
        b.id = "Brands-Hatch".into();
        assert!(recipe_text(&b, Source::EnvironmentAgency, "d").unwrap_err().contains("lower case"));
        let mut b = brands();
        b.country = "GBR".into();
        assert!(recipe_text(&b, Source::EnvironmentAgency, "d").is_err());
        let mut b = brands();
        b.start_node = None;
        assert!(recipe_text(&b, Source::EnvironmentAgency, "d").unwrap_err().contains("ways"));
        b.ways = Some(vec![1, 2]);
        assert!(recipe_text(&b, Source::EnvironmentAgency, "d").unwrap_err().contains("start"));
        let text = recipe_text(&brands(), Source::Ahn4, "d").unwrap();
        assert!(check_text(&dir, "x", &text).unwrap_err().contains("outside"));
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn ids() {
        assert!(check_id("brands_hatch_gp").is_ok() && check_id("spa2").is_ok());
        for bad in ["", "2spa", "Spa", "spa-gp", "spa gp", "../x", &"a".repeat(41)] {
            assert!(check_id(bad).is_err(), "{bad}");
        }
    }

    /// A captured dry run (Zandvoort's, everything on disk) and one with
    /// files to download.
    #[test]
    fn fetch_plans_are_parsed() {
        let v = parse_plan(&testdata("fetch_dry_run_zandvoort.txt"));
        let f = v["files"].as_array().unwrap();
        assert_eq!(f.len(), 10);
        assert_eq!(f[0]["path"], "raw/zandvoort/dtm_05m.tif");
        assert_eq!(f[0]["what"], "terrain (AHN4 DTM 0.5 m, tiles assembled into a GeoTIFF, gaps filled)");
        assert_eq!(f[0]["bytes"], 85_300_000);
        assert!(f[0]["url"].as_str().unwrap().starts_with("https://service.pdok.nl/"));
        assert_eq!(f[1]["bytes"], 146_000);
        assert!(f[1]["query"].as_str().unwrap().contains("highway"));
        assert_eq!(f[6]["cap"], 13_000_000);
        assert!(f[0]["action"].as_str().unwrap().starts_with("keep"));
        assert_eq!(v["download"], 0);
        assert_eq!(v["summary"], "Nothing to download.");
        assert!(v["licences"].as_str().unwrap().contains("CC0"));
        let v = parse_plan(&testdata("fetch_dry_run_new.txt"));
        assert!(v["download"].as_u64().unwrap() >= 4, "{v}");
        assert!(v["total_bytes"].as_u64().unwrap() > 1_000_000);
        assert!(v["summary"].as_str().unwrap().starts_with("Dry run: would download"));
        assert_eq!(size_bytes("~1.5 MB"), Some(1_500_000));
        assert_eq!(size_bytes("12 KB"), Some(12_000));
    }

    #[test]
    fn comments_wrap() {
        let c = comment(&"word ".repeat(40));
        assert!(c.lines().all(|l| l.starts_with("# ") && l.len() <= 78), "{c}");
        assert_eq!(encode("Brands Hatch é"), "Brands%20Hatch%20%C3%A9");
    }
}
