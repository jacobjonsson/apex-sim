//! The "new circuit" import wizard's server side (APE-417): find a circuit
//! by name (Nominatim), its raceway ways from Overpass with a suggested
//! lap (the importer's `lap` module), the terrain sources that cover it,
//! a recipe written from what was chosen, then `track-editor fetch`'s plan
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
use crate::jobs::{self, Kind, Spec};
use crate::util::{now_iso, write_atomic};
use crate::workspace::Workspace;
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
fn cache_dir(ws: &Workspace) -> PathBuf {
    ws.out.join("track-editor").join("wizard").join("cache")
}

/// A failed step: the HTTP status the API answers with, and why.
pub type Failure = (u16, String);

fn failure(code: u16) -> impl Fn(String) -> Failure {
    move |e| (code, e)
}

fn respond(answer: Result<Value, Failure>) -> Answer {
    answer.map(|v| Response::json(&v)).map_err(|(code, e)| Response::error(code, &e))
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
/// Overpass runtime error), as the importer's fetch does.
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
fn cached(ws: &Workspace, file: &str, refresh: bool, fetch: impl FnOnce() -> Result<String, String>, keep: impl Fn(&str) -> bool) -> Result<(String, bool), String> {
    let path = cache_dir(ws).join(file);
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
    respond(search_places(&server.ws, r.param("q").unwrap_or(""), r.param("refresh") == Some("1")))
}

/// Places by name from Nominatim (cached): `{results, others, q, cached, source}`.
pub fn search_places(ws: &Workspace, q: &str, refresh: bool) -> Result<Value, Failure> {
    let q = q.trim();
    if q.is_empty() {
        return Err((400, "search needs ?q=".into()));
    }
    if q.len() > 200 {
        return Err((400, "a shorter search, please".into()));
    }
    let url = format!("{NOMINATIM}?q={}&format=jsonv2&limit=40&extratags=1&addressdetails=1&accept-language=en", encode(q));
    let file = format!("search-{:016x}.json", fnv(&q.to_lowercase()));
    let (text, from_cache) = cached(
        ws,
        &file,
        refresh,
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
    .map_err(failure(502))?;
    let mut v = parse_search(&text).map_err(failure(502))?;
    v["q"] = json!(q);
    v["cached"] = json!(from_cache);
    v["source"] = json!("Nominatim, data (c) OpenStreetMap contributors, ODbL 1.0");
    Ok(v)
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
    respond(raceways_in(&server.ws, bbox, r.param("refresh") == Some("1")))
}

/// The raceway ways in a box from Overpass (cached), with the suggested lap.
pub fn raceways_in(ws: &Workspace, bbox: [f64; 4], refresh: bool) -> Result<Value, Failure> {
    let key = format!("raceways-{:016x}.json", fnv(&format!("{:.5},{:.5},{:.5},{:.5}", bbox[0], bbox[1], bbox[2], bbox[3])));
    let query = raceways_query(bbox);
    let (text, from_cache) = cached(ws, &key, refresh, || curl(fetch::OVERPASS, Some(&query), overpass_check), |t| overpass_check(t) == Attempt::Ok).map_err(failure(502))?;
    let mut v = raceways_json(&text).map_err(failure(502))?;
    v["bbox"] = json!(bbox);
    v["cached"] = json!(from_cache);
    v["query"] = json!(query);
    v["source"] = json!("Overpass API, data (c) OpenStreetMap contributors, ODbL 1.0");
    Ok(v)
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
        // The far land from Copernicus GLO-30 (no far grids of its own).
        "far_glo30": s.far_surface_only(),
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

/// The far land, as `[far]` (APE-130, APE-418): a square on the source's
/// grid round the circuit, its ground from the source's own grids scaled
/// down (the Environment Agency's, AHN4) or Copernicus GLO-30 (anywhere
/// else), OpenStreetMap's land use over it.
#[derive(Debug, Clone, Default, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct FarInput {
    /// The square's side [km] (default [`FAR_KM`]).
    pub size_km: Option<f64>,
    /// Its centre [lat, lon] (default: the start line placed by hand, else
    /// the bbox's middle), rounded to 100 m on the grid.
    pub centre: Option<[f64; 2]>,
    /// What OpenStreetMap leaves unmapped: the share of its fields under
    /// crops, and their width [m] (defaults: `far::Unmapped`'s).
    pub arable: Option<f64>,
    pub field: Option<f64>,
    /// The sea's level above the datum [m], where the square reaches the sea.
    pub sea: Option<f64>,
    /// Replace a `[far]` the recipe already has (else it is kept as it is).
    #[serde(default)]
    pub replace: bool,
}

/// The far land's side by default [km] (Zandvoort's, Magny-Cours', the
/// Nurburgring's and Paul Ricard's).
pub const FAR_KM: f64 = 12.0;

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
    /// The far land (None: none written; a recipe's own `[far]` is kept).
    pub far: Option<FarInput>,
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
    t.push_str(&format!("# Import recipe for the track editor: {name}, {}, from public data.\n#\n", i.layout.trim()));
    t.push_str(&format!("#   cargo run --release -p apex-track-editor -- build {id} --apply\n#\n"));
    t.push_str(&comment(&format!(
        "writes data/tracks/{id}.toml, .height{}{} and the library entry (without --apply: a preview into out/track-editor/{id}/preview/). Download the inputs into the git-ignored data/raw/{id}/ first (it shows each file, URL and size and asks; --dry-run only shows) with:",
        if has_dsm { ", .scenery.toml" } else { "" },
        if i.far.is_some() { ", the far land" } else { "" }
    )));
    t.push_str(&format!("#\n#   cargo run --release -p apex-track-editor -- fetch {id}\n#\n"));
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

    if let Some(f) = &i.far {
        t.push_str(&far_text(i, s, f)?);
    }

    t.push_str("# The entry in data/tracks/library.toml (written by the build).\n[library]\n");
    t.push_str(&format!("name = {}\nlayout = {}\ncountry = {}\n", q(venue), q(i.layout.trim()), q(&country)));
    if i.start.is_some() {
        t.push_str("note = \"start line placed by hand\"\n");
    }
    Ok(t)
}

/// The far land's `[far]` table with its comments (APE-429), as was written
/// by hand for Magny-Cours, the Nurburgring and Paul Ricard (APE-418): a
/// square on the source's grid centred on the start line (or the bbox),
/// its corners on whole 100 m, at 10 m.
pub fn far_box(i: &RecipeInput, s: Source, f: &FarInput) -> Result<[f64; 4], String> {
    let km = f.size_km.unwrap_or(FAR_KM);
    if !(4.0..=20.0).contains(&km) {
        return Err(format!("far.size_km {km}: 4 to 20 km"));
    }
    let [bs, bw, bn, be] = i.bbox;
    let [lat, lon] = f.centre.or(i.start).unwrap_or([0.5 * (bs + bn), 0.5 * (bw + be)]);
    let grid = s.located(i.bbox).grid();
    let (e, n) = grid.to_grid(lat, lon);
    let half = (km * 500.0 / 100.0).round() * 100.0;
    let (e, n) = ((e / 100.0).round() * 100.0, (n / 100.0).round() * 100.0);
    let g = [e - half, n - half, e + half, n + half];
    // The far grids' source must serve the square (GLO-30 anywhere; the
    // national ones in their region).
    fetch::check_bbox(s.located(i.bbox).far_source(), fetch::grid_to_bbox(grid, g)).map_err(|e| format!("the far land's square: {e}"))?;
    Ok(g)
}

fn far_text(i: &RecipeInput, s: Source, f: &FarInput) -> Result<String, String> {
    let located = s.located(i.bbox);
    let g = far_box(i, s, f)?;
    let km = (g[2] - g[0]) / 1000.0;
    let unmapped = apex_track_import::far::Unmapped::default();
    let (arable, field) = (f.arable.unwrap_or(unmapped.arable), f.field.unwrap_or(unmapped.field));
    if !(0.0..=1.0).contains(&arable) || !(20.0..=2000.0).contains(&field) {
        return Err(format!("far: arable {arable} is a share (0 to 1), field {field} m a field's width (20 to 2000 m)"));
    }
    let surface_only = located.far_surface_only();
    let centred = match (f.centre, i.start) {
        (Some([lat, lon]), _) => format!("{lat:.5}, {lon:.5} (the start line's node, or a point chosen)"),
        (None, Some(_)) => "the start line".to_string(),
        (None, None) => "the middle of the circuit's box".to_string(),
    };
    let ground = if surface_only {
        "The ground is Copernicus DEM GLO-30 (a surface model, 1 arc-second), its blocks round the box read by HTTP Range and resampled to 10 m; the woods are OpenStreetMap's, the ground under them taken the depth the track's LiDAR measures under the surface model, and the heights moved onto the track's datum by the median against its LiDAR over open land."
    } else {
        "The ground and canopy are the source's own ground and surface models scaled down to 10 m on the server."
    };
    let id = &i.id;
    let mut t = comment(&format!(
        "The far land (APE-418), written by the wizard (APE-429): {km:.0} x {km:.0} km on {} centred on {centred}. {ground} OpenStreetMap's land use, buildings and major roads over it. Fetch with:",
        located.grid().name()
    ));
    t.push_str(&format!("#\n#   cargo run --release -p apex-track-editor -- fetch --far {id}\n[far]\n"));
    t.push_str(&format!("grid = [{:.1}, {:.1}, {:.1}, {:.1}]\ncell = {:.1}\noutput = {}\n", g[0], g[1], g[2], g[3], apex_track_import::copernicus::CELL, q(&format!("tracks/{id}"))));
    if surface_only {
        t.push_str("dtm = \"far_glo30_10m.tif\"\n");
    }
    if let Some(sea) = f.sea {
        t.push_str(&format!("# The sea's level where the square reaches it [m].\nsea = {sea:.1}\n"));
    }
    t.push_str(&comment("What OpenStreetMap leaves unmapped here: the share of its fields under crops, and their width [m] (set from the region's farming)."));
    t.push_str(&format!("unmapped = {{ arable = {arable:?}, field = {field:.1} }}\n\n"));
    Ok(t)
}

/// The path of a recipe by id.
fn recipe_path(ws: &Workspace, id: &str) -> PathBuf {
    ws.data.join("tracks").join("import").join(format!("{id}.toml"))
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
    respond(write_recipe(&server.ws, &i))
}

/// Checks and writes a recipe from the wizard's choices (`dry_run`: only
/// checks), as `POST /api/wizard/recipe` and `track-editor new recipe` do.
/// Over a recipe the wizard wrote before (`overwrite`), the tables and keys
/// its form does not edit are kept (APE-429; `recipe_merge`), its `[far]`
/// too unless `far.replace`. The answer: `{id, path, written, replaced,
/// exists, kept, far_kept, raw, track, text}`.
pub fn write_recipe(ws: &Workspace, i: &RecipeInput) -> Result<Value, Failure> {
    check_id(&i.id).map_err(failure(400))?;
    let s = source_by_id(&i.terrain).ok_or_else(|| (400, format!("terrain {:?}: one of {}", i.terrain, terrain::ALL.iter().map(|s| source_id(*s)).collect::<Vec<_>>().join(", "))))?;
    let path = recipe_path(ws, &i.id);
    let track = ws.data.join("tracks").join(format!("{}.toml", i.id));
    let exists = path.exists();
    if exists && !replaceable(&path) {
        return Err((409, format!("{} exists and was not written by the wizard: pick another id", rel(ws, &path))));
    }
    if !exists && track.exists() {
        return Err((409, format!("{} exists (another track): pick another id", rel(ws, &track))));
    }
    if exists && !i.overwrite && !i.dry_run {
        return Err((409, format!("{} exists: send \"overwrite\": true to replace it", rel(ws, &path))));
    }
    let old = if exists { Some(std::fs::read_to_string(&path).map_err(|e| (500, format!("{}: {e}", path.display())))?.replace("\r\n", "\n")) } else { None };
    // A [far] the recipe has already stays as it is, unless replaced.
    let old_far = old.as_deref().is_some_and(|t| toml::from_str::<toml::Table>(t).is_ok_and(|t| t.contains_key("far")));
    let far_kept = old_far && i.far.as_ref().is_none_or(|f| !f.replace);
    let mut form = i.clone();
    if far_kept {
        form.far = None;
    }
    let text = recipe_text(&form, s, &now_iso()[..10]).map_err(failure(400))?;
    let (text, kept) = match &old {
        Some(old) => crate::recipe_merge::merge(old, &text).map_err(failure(409))?,
        None => (text, Vec::new()),
    };
    let scratch = ws.out.join("track-editor").join("wizard");
    check_text(&scratch, &i.id, &text).map_err(failure(400))?;
    if !i.dry_run {
        write_atomic(&path, text.as_bytes()).map_err(failure(500))?;
    }
    Ok(json!({
        "id": i.id,
        "path": rel(ws, &path),
        "written": !i.dry_run,
        "replaced": exists && !i.dry_run,
        "exists": exists,
        "kept": kept,
        "far_kept": far_kept,
        "raw": format!("data/raw/{}", i.id),
        "track": format!("data/tracks/{}.toml", i.id),
        "text": text,
    }))
}

fn rel(ws: &Workspace, p: &Path) -> String {
    p.strip_prefix(ws.root()).unwrap_or(p).to_string_lossy().replace('\\', "/")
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

/// `track-editor fetch --dry-run`'s output as a plan: `{files: [{what,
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
    let path = recipe_path(&server.ws, id);
    if !path.is_file() {
        return Err(Response::error(404, &format!("no recipe {}", rel(&server.ws, &path))));
    }
    Ok(rel(&server.ws, &path))
}

/// `POST /api/wizard/{id}/fetch-plan`: the dry run, synchronously.
fn fetch_plan(server: &Server, id: &str) -> Answer {
    let recipe = recipe_arg(server, id)?;
    let (program, args) = (jobs::editor_exe(), jobs::fetch_args(&recipe, true));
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
        v["error"] = json!(stderr.lines().rev().find(|l| !l.trim().is_empty()).unwrap_or("track-editor fetch --dry-run failed"));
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
    let (program, args) = (jobs::editor_exe(), jobs::fetch_args(&recipe, false));
    let spec = Spec { kind: Kind::Fetch, track: id.into(), target: "fetch".into(), program, args, cwd: server.ws.root(), summary: dir.join("fetch-summary.json") };
    server.jobs.start(spec, &server.hub).map(|j| Response::json(&j)).map_err(|e| Response::error(409, &e))
}

// ----------------------------------------------------------- command line

pub const NEW_USAGE: &str = "usage: track-editor new STEP ... (a new circuit, the browser wizard's steps; docs/TRACK_EDITOR.md)
  new search QUERY [--refresh] [--json]      places by name (Nominatim): each with its box and the box to look
                                              for raceways in
  new raceways --bbox S,W,N,E [--refresh] [--json]   the raceway ways there (Overpass) and the suggested laps:
                                              each loop's ways in driving order, start node and recipe box
  new sources --at LAT,LON [--json]          the terrain sources that cover a point, with their defaults
  new recipe ID --name N --layout L --country CC --bbox S,W,N,E --terrain SOURCE
      (--ways ID,ID,... [--start-node N | --start LAT,LON] | --start-node N [--via A,B] [--avoid C] [--pick longest])
      [--start LAT,LON] [--venue V] [--edges photo|intensity|grass] [--kerbs photo|curvature]
      [--runoff photo|recipe] [--barriers measured|mapped] [--width M] [--despike] [--grid-offset M]
      [--pit-ways ID,...] [--pit-width M] [--no-pit] [--notes TEXT] [--lap-names TEXT] [--lap-length M]
      [--expected-length M] [--far-km K] [--far-arable A] [--far-field M] [--far-sea H] [--far-centre LAT,LON]
      [--no-far] [--replace-far] [--overwrite] [--dry-run]
                                              writes data/tracks/import/ID.toml (--dry-run: prints it only);
                                              defaults by source, the far land 12 x 12 km. Over a recipe the
                                              wizard wrote, what its form does not edit is kept (its [far] too,
                                              unless --replace-far)
  new recipe --from-json FILE                 the same from the API's JSON body (POST /api/wizard/recipe)
Then: track-editor fetch ID --dry-run (the downloads; fetch them only with Jacob's OK), track-editor build ID
(a preview), track-editor build ID --apply (with his OK), drive lap 3 --track ID (its robot_lap window).";

/// The JS wizard's `metres`: the distance between two [lat, lon] [m].
fn metres(a: [f64; 2], b: [f64; 2]) -> f64 {
    let lat = (0.5 * (a[0] + b[0])).to_radians();
    ((b[0] - a[0]) * 111_195.0).hypot((b[1] - a[1]) * 111_195.0 * lat.cos())
}

/// The JS wizard's `growBox`: a box grown by `margin` [m] each side.
pub fn grow_box([s, w, n, e]: [f64; 4], margin: f64) -> [f64; 4] {
    let dlat = margin / 111_195.0;
    let dlon = margin / (111_195.0 * (0.5 * (s + n)).to_radians().cos());
    let r = |v: f64| (v * 1e5).round() / 1e5;
    [r(s - dlat), r(w - dlon), r(n + dlat), r(e + dlon)]
}

/// The JS wizard's `bboxAround`: the recipe's box round a lap's points with
/// `margin` [m] more each side, rounded out to 1e-4 degrees.
pub fn bbox_around(points: impl Iterator<Item = [f64; 2]>, margin: f64) -> Option<[f64; 4]> {
    let (mut s, mut w, mut n, mut e) = (f64::INFINITY, f64::INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY);
    for [lat, lon] in points {
        (s, n, w, e) = (s.min(lat), n.max(lat), w.min(lon), e.max(lon));
    }
    if !s.is_finite() {
        return None;
    }
    let dlat = margin / 111_195.0;
    let dlon = margin / (111_195.0 * (0.5 * (s + n)).to_radians().cos());
    let (down, up) = (|v: f64| (v * 1e4).floor() / 1e4, |v: f64| (v * 1e4).ceil() / 1e4);
    Some([down(s - dlat), down(w - dlon), up(n + dlat), up(e + dlon)])
}

fn fmt_box(b: &Value) -> String {
    b.as_array().map_or("-".into(), |a| a.iter().map(|v| v.as_f64().map_or("?".into(), |x| format!("{x}"))).collect::<Vec<_>>().join(","))
}

fn from_failure((code, e): Failure) -> String {
    format!("{e} ({code})")
}

/// `track-editor new ...`.
pub fn cli(ws: &Workspace, args: &[String]) -> Result<(), String> {
    use crate::cli::Args;
    let Some((step, rest)) = args.split_first() else { return Err(NEW_USAGE.into()) };
    let a = Args::parse(rest)?;
    if a.has("--help") || matches!(step.as_str(), "help" | "--help" | "-h") {
        outln!("{NEW_USAGE}");
        return Ok(());
    }
    let pair = |k: &str| -> Result<Option<[f64; 2]>, String> {
        a.get(k)
            .map(|v| {
                let p: Vec<f64> = v.split(',').map(|x| x.trim().parse::<f64>()).collect::<Result<_, _>>().map_err(|_| format!("{k} {v:?}: LAT,LON"))?;
                <[f64; 2]>::try_from(p).map_err(|_| format!("{k} {v:?}: LAT,LON"))
            })
            .transpose()
    };
    match step.as_str() {
        "search" => {
            a.only(&["--refresh", "--json"])?;
            let v = search_places(ws, &a.positional.join(" "), a.has("--refresh")).map_err(from_failure)?;
            if a.has("--json") {
                outln!("{}", serde_json::to_string_pretty(&v).unwrap_or_default());
                return Ok(());
            }
            let results = v["results"].as_array().cloned().unwrap_or_default();
            outln!("{} motor-racing place(s) for {:?}{}:", results.len(), v["q"].as_str().unwrap_or(""), if v["cached"] == true { " (cached)" } else { "" });
            for p in &results {
                let bb: Option<[f64; 4]> = p["bbox"].as_array().and_then(|a| a.iter().map(Value::as_f64).collect::<Option<Vec<_>>>()).and_then(|v| v.try_into().ok());
                let look = bb.map(|b| grow_box(b, if metres([b[0], b[1]], [b[2], b[3]]) < 400.0 { 1500.0 } else { 300.0 }));
                outln!(
                    "  {} ({}) at {:.5},{:.5}, {}/{}: {}",
                    p["name"].as_str().unwrap_or("?"),
                    p["country_code"].as_str().unwrap_or("?"),
                    p["lat"].as_f64().unwrap_or(f64::NAN),
                    p["lon"].as_f64().unwrap_or(f64::NAN),
                    p["osm_type"].as_str().unwrap_or("?"),
                    p["osm_id"],
                    p["why"].as_str().unwrap_or("")
                );
                if let Some(l) = look {
                    outln!("      raceways: track-editor new raceways --bbox {},{},{},{}", l[0], l[1], l[2], l[3]);
                }
            }
            let others = v["others"].as_array().map_or(0, Vec::len);
            if others > 0 {
                outln!("and {others} other place(s) (--json lists them)");
            }
            outln!("{}", v["source"].as_str().unwrap_or(""));
            Ok(())
        }
        "raceways" => {
            a.only(&["--bbox", "--refresh", "--json"])?;
            let bbox = parse_bbox(a.get("--bbox").ok_or("raceways needs --bbox S,W,N,E")?)?;
            let v = raceways_in(ws, bbox, a.has("--refresh")).map_err(from_failure)?;
            if a.has("--json") {
                outln!("{}", serde_json::to_string_pretty(&v).unwrap_or_default());
                return Ok(());
            }
            let ways = v["ways"].as_array().cloned().unwrap_or_default();
            let points = |id: &Value| -> Vec<[f64; 2]> {
                ways.iter().find(|w| w["id"] == *id).and_then(|w| w["points"].as_array()).map(|p| p.iter().filter_map(|q| Some([q[0].as_f64()?, q[1].as_f64()?])).collect()).unwrap_or_default()
            };
            let s = &v["suggestion"];
            outln!("{} way(s) in {}{}", ways.len(), fmt_box(&v["bbox"]), if v["cached"] == true { " (cached)" } else { "" });
            match s["start_finish"].as_object() {
                Some(n) => outln!("start/finish: node {} (raceway={}) at {},{}", n["id"], n["raceway"].as_str().unwrap_or("?"), n["lat"], n["lon"]),
                None => outln!("start/finish: no tagged node on the lap (place the start with --start LAT,LON)"),
            }
            for (k, c) in s["candidates"].as_array().into_iter().flatten().enumerate() {
                let ids: Vec<String> = c["ways"].as_array().into_iter().flatten().map(|w| w["id"].to_string()).collect();
                let bb = bbox_around(c["ways"].as_array().into_iter().flatten().flat_map(|w| points(&w["id"])), 150.0);
                outln!("lap {}: {:.1} m ({}): {}", k + 1, c["length"].as_f64().unwrap_or(0.0), c["from"].as_str().unwrap_or(""), c["names"].as_str().unwrap_or(""));
                // The far land centred on the start line's node, as the browser's wizard does.
                let centre = s["start_finish"].as_object().filter(|n| n["id"] == c["start_node"]).map_or(String::new(), |n| format!(" --far-centre {},{}", n["lat"], n["lon"]));
                outln!("    --ways {} --start-node {}{}{centre}", ids.join(","), c["start_node"], bb.map_or(String::new(), |b| format!(" --bbox {},{},{},{}", b[0], b[1], b[2], b[3])));
            }
            let pit: Vec<String> = s["pit"].as_array().into_iter().flatten().map(Value::to_string).collect();
            outln!("pit-lane ways: {}", if pit.is_empty() { "none mapped".to_string() } else { pit.join(",") });
            for n in s["notes"].as_array().into_iter().flatten() {
                outln!("note: {}", n.as_str().unwrap_or(""));
            }
            outln!("{}", v["source"].as_str().unwrap_or(""));
            Ok(())
        }
        "sources" => {
            a.only(&["--at", "--json"])?;
            let [lat, lon] = pair("--at")?.ok_or("sources needs --at LAT,LON")?;
            let v = sources_at(lat, lon);
            if a.has("--json") {
                outln!("{}", serde_json::to_string_pretty(&v).unwrap_or_default());
                return Ok(());
            }
            for x in v["sources"].as_array().into_iter().flatten() {
                let d = &x["defaults"];
                outln!(
                    "{}: {} m, {} ({}); photo {}, intensity {}, surface model {}; defaults: edges {}, kerbs {}, run-off {}, barriers {}",
                    x["id"].as_str().unwrap_or("?"),
                    x["resolution_m"],
                    x["grid"]["name"].as_str().unwrap_or("?"),
                    x["region"]["name"].as_str().unwrap_or("?"),
                    x["has_photo"],
                    x["has_intensity"],
                    x["has_dsm"],
                    if d["photo"] == true { "photo" } else if d["intensity"] == true { "intensity" } else { "grass" },
                    d["kerbs"].as_str().unwrap_or("?"),
                    d["runoff_zones"].as_str().unwrap_or("?"),
                    d["barriers"].as_str().unwrap_or("?")
                );
                for n in x["notes"].as_array().into_iter().flatten() {
                    outln!("    {}", n.as_str().unwrap_or(""));
                }
            }
            for m in v["missing"].as_array().into_iter().flatten() {
                outln!("missing: {}", m.as_str().unwrap_or(""));
            }
            Ok(())
        }
        "recipe" => {
            let input = match a.get("--from-json") {
                Some(file) => {
                    a.only(&["--from-json", "--dry-run", "--overwrite"])?;
                    let text = std::fs::read_to_string(file).map_err(|e| format!("{file}: {e}"))?;
                    let mut i: RecipeInput = serde_json::from_str(&text).map_err(|e| format!("{file}: {e}"))?;
                    i.dry_run |= a.has("--dry-run");
                    i.overwrite |= a.has("--overwrite");
                    i
                }
                None => recipe_input(&a)?,
            };
            let v = write_recipe(ws, &input).map_err(from_failure)?;
            outln!("{}", v["text"].as_str().unwrap_or(""));
            let kept: Vec<&str> = v["kept"].as_array().into_iter().flatten().filter_map(Value::as_str).collect();
            if !kept.is_empty() {
                outln!("kept from the recipe there (not in the form): {}{}", kept.join(", "), if v["far_kept"] == true { " (its [far] as it was: --replace-far to write the form's)" } else { "" });
            }
            if v["written"] == true {
                outln!("wrote {}{}", v["path"].as_str().unwrap_or(""), if v["replaced"] == true { " (replaced)" } else { "" });
                outln!("next: track-editor fetch {} --dry-run", input.id);
            } else {
                outln!("(--dry-run: {} not written{})", v["path"].as_str().unwrap_or(""), if v["exists"] == true { "; it exists: --overwrite replaces it" } else { "" });
            }
            Ok(())
        }
        other => Err(format!("new {other:?}: search, raceways, sources or recipe\n{NEW_USAGE}")),
    }
}

/// The recipe's choices from `new recipe`'s flags.
fn recipe_input(a: &crate::cli::Args) -> Result<RecipeInput, String> {
    a.only(&[
        "--name", "--layout", "--country", "--bbox", "--terrain", "--ways", "--start-node", "--via", "--avoid", "--pick", "--start", "--venue", "--edges", "--kerbs", "--runoff", "--barriers", "--width",
        "--despike", "--grid-offset", "--pit-ways", "--pit-width", "--no-pit", "--notes", "--lap-names", "--lap-length", "--expected-length", "--far-km", "--far-arable", "--far-field", "--far-sea",
        "--far-centre", "--no-far", "--replace-far", "--overwrite", "--dry-run",
    ])?;
    let [id] = a.positional.as_slice() else { return Err(format!("new recipe needs one ID\n{NEW_USAGE}")) };
    let need = |k: &str| a.get(k).map(str::to_string).ok_or(format!("new recipe needs {k}\n{NEW_USAGE}"));
    let ids = |k: &str| -> Result<Option<Vec<u64>>, String> {
        a.get(k).map(|v| v.split(',').map(|x| x.trim().parse::<u64>().map_err(|_| format!("{k} {v:?}: way ids, comma-separated"))).collect()).transpose()
    };
    let list = |k: &str| a.get(k).map(|v| v.split(',').map(|x| x.trim().to_string()).filter(|x| !x.is_empty()).collect::<Vec<_>>()).unwrap_or_default();
    let pair = |k: &str| -> Result<Option<[f64; 2]>, String> {
        a.get(k)
            .map(|v| {
                let p: Vec<f64> = v.split(',').map(|x| x.trim().parse::<f64>()).collect::<Result<_, _>>().map_err(|_| format!("{k} {v:?}: LAT,LON"))?;
                <[f64; 2]>::try_from(p).map_err(|_| format!("{k} {v:?}: LAT,LON"))
            })
            .transpose()
    };
    let start_node = a.get("--start-node").map(|v| v.parse::<u64>().map_err(|_| format!("--start-node {v:?}: a node id"))).transpose()?;
    let ways = ids("--ways")?;
    let (via, avoid) = (list("--via"), list("--avoid"));
    let hint = (ways.is_none() && (!via.is_empty() || !avoid.is_empty() || a.get("--pick").is_some())).then(|| HintInput { via, avoid, pick: a.get("--pick").map(str::to_string) });
    let (photo, intensity) = match a.get("--edges") {
        None => (None, None),
        Some("photo") => (Some(true), Some(false)),
        Some("intensity") => (Some(false), Some(true)),
        Some("grass") => (Some(false), Some(false)),
        Some(o) => return Err(format!("--edges {o:?}: photo, intensity or grass")),
    };
    let pit_ways = ids("--pit-ways")?;
    let pit_width = a.num("--pit-width")?;
    let pit_lane = (a.has("--no-pit") || pit_ways.is_some() || pit_width.is_some()).then(|| PitInput { none: a.has("--no-pit"), ways: pit_ways, width: pit_width });
    let far = (!a.has("--no-far")).then(|| -> Result<FarInput, String> {
        Ok(FarInput {
            size_km: a.num("--far-km")?,
            centre: pair("--far-centre")?,
            arable: a.num("--far-arable")?,
            field: a.num("--far-field")?,
            sea: a.num("--far-sea")?,
            replace: a.has("--replace-far"),
        })
    });
    Ok(RecipeInput {
        id: id.clone(),
        name: need("--name")?,
        venue: a.get("--venue").map(str::to_string),
        layout: need("--layout")?,
        country: need("--country")?,
        bbox: parse_bbox(&need("--bbox")?)?,
        terrain: need("--terrain")?,
        ways,
        start_node,
        hint,
        start: pair("--start")?,
        photo,
        intensity,
        // Without the photo, nothing is measured in it (as the browser's form).
        kerbs: a.get("--kerbs").map(str::to_string).or_else(|| (photo == Some(false)).then(|| "curvature".into())),
        runoff_zones: a.get("--runoff").map(str::to_string).or_else(|| (photo == Some(false)).then(|| "recipe".into())),
        barriers: a.get("--barriers").map(str::to_string),
        pit_lane,
        width: a.num("--width")?,
        despike: a.has("--despike"),
        grid_offset: a.num("--grid-offset")?,
        notes: a.get("--notes").map(str::to_string),
        lap_names: a.get("--lap-names").map(str::to_string),
        lap_length: a.num("--lap-length")?,
        expected_length: a.num("--expected-length")?,
        far: far.transpose()?,
        overwrite: a.has("--overwrite"),
        dry_run: a.has("--dry-run"),
    })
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
            far: None,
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

    /// Paul Ricard as the wizard's form had it (APE-427), from its recipe.
    fn paul_ricard() -> RecipeInput {
        let r = apex_track_import::recipe::load_recipe("../../data/tracks/import/paul_ricard.toml").unwrap();
        RecipeInput {
            id: "paul_ricard".into(),
            name: r.name.clone(),
            venue: Some("Paul Ricard".into()),
            layout: "1A-V2".into(),
            country: "FR".into(),
            bbox: r.bbox,
            terrain: "ign_lidar_hd".into(),
            ways: r.ways.clone(),
            start_node: r.start_node,
            hint: None,
            start: None,
            photo: Some(true),
            intensity: Some(false),
            kerbs: Some("photo".into()),
            runoff_zones: Some("photo".into()),
            barriers: Some("measured".into()),
            pit_lane: None,
            width: None,
            despike: true,
            grid_offset: Some(5.0),
            notes: Some("The 1A-V2 layout.".into()),
            lap_names: None,
            lap_length: Some(5771.0),
            expected_length: Some(5770.0),
            far: Some(FarInput::default()),
            overwrite: true,
            dry_run: false,
        }
    }

    /// A scratch repository holding Paul Ricard's recipe with hand-added
    /// `[[stand]]`, `bridges` and `barrier_closeups` over its hand-added
    /// `[far]` and library note.
    fn scratch_repo(tag: &str, extra: &str) -> (PathBuf, Workspace, String) {
        let dir = scratch(tag);
        let import = dir.join("data/tracks/import");
        std::fs::create_dir_all(&import).unwrap();
        let text = std::fs::read_to_string("../../data/tracks/import/paul_ricard.toml").unwrap().replace("\r\n", "\n");
        let text = text.replace("cell = 2.0\n", "cell = 2.0\n# Decks over the roads (by hand).\nbridges = true\nbarrier_closeups = [[\"Pit exit\", 300.0, 12.0, 60.0]]\n")
            + "\n# The main grandstand, traced by hand.\n[[stand]]\nname = \"Main\"\ncorners = [[726700.0, 4792500.0], [726750.0, 4792500.0], [726750.0, 4792520.0]]\nroof = true\n\n[[stand]]\nname = \"Second\"\ncorners = [[726800.0, 4792500.0], [726850.0, 4792500.0], [726850.0, 4792520.0]]\n"
            + extra;
        std::fs::write(import.join("paul_ricard.toml"), &text).unwrap();
        (dir.clone(), Workspace::at(&dir), text)
    }

    /// APE-429: writing Paul Ricard's recipe again from the form keeps its
    /// own [far], [[stand]], `bridges`, `barrier_closeups` and library note
    /// as they were (comments too), and takes the form's changes.
    #[test]
    fn rewriting_a_recipe_keeps_what_the_form_does_not_edit() {
        let (dir, ws, old) = scratch_repo("keep", "");
        let mut i = paul_ricard();
        i.grid_offset = Some(7.5);
        let v = write_recipe(&ws, &i).unwrap();
        assert_eq!(v["replaced"], true);
        assert_eq!(v["far_kept"], true);
        let text = std::fs::read_to_string(dir.join("data/tracks/import/paul_ricard.toml")).unwrap();
        let (o, n): (toml::Table, toml::Table) = (toml::from_str(&old).unwrap(), toml::from_str(&text).unwrap());
        for k in ["far", "stand", "bridges", "barrier_closeups", "ways", "start_node", "photo", "kerbs", "notes"] {
            assert_eq!(o.get(k), n.get(k), "{k}");
        }
        assert_eq!(n["grid_offset"].as_float(), Some(7.5));
        assert_eq!(o["library"]["note"], n["library"]["note"]);
        assert!(text.contains("# The far land (APE-418), added by hand (APE-427)") && text.contains("# The main grandstand, traced by hand.\n[[stand]]"), "{text}");
        assert!(text.contains("# OpenStreetMap maps no pit lane here") && text.contains("# Decks over the roads (by hand).\nbridges = true"), "{text}");
        // The [far] before the library entry, as written by hand.
        assert!(text.find("\n[far]").unwrap() < text.find("\n[library]").unwrap());
        let kept: Vec<&str> = v["kept"].as_array().unwrap().iter().filter_map(Value::as_str).collect();
        assert_eq!(kept, ["bridges", "barrier_closeups", "[far]", "library.note", "[[stand]]"]);
        apex_track_import::recipe::load_recipe(&dir.join("data/tracks/import/paul_ricard.toml").to_string_lossy()).unwrap();
        // Again with nothing changed: the same text (only the date may move).
        let again = write_recipe(&ws, &i).unwrap();
        assert_eq!(again["text"], v["text"]);

        // far.replace writes the form's [far]: the same square, centred on
        // the start line placed by hand, from GLO-30; the old one goes.
        let mut r = paul_ricard();
        r.start = Some([43.25119, 5.79306]);
        r.far = Some(FarInput { replace: true, arable: Some(0.3), field: Some(150.0), ..FarInput::default() });
        let v = write_recipe(&ws, &r).unwrap();
        let n: toml::Table = toml::from_str(v["text"].as_str().unwrap()).unwrap();
        assert_eq!(v["far_kept"], false);
        assert_eq!(n["far"], o["far"], "{}", v["text"]);
        assert!(v["text"].as_str().unwrap().contains("written by the wizard (APE-429)"));
        let _ = std::fs::remove_dir_all(&dir);
    }

    /// A key the merge cannot keep is not dropped quietly: the write is refused, naming it.
    #[test]
    fn a_key_that_would_be_lost_is_refused() {
        let (dir, ws, text) = scratch_repo("lost", "");
        let path = dir.join("data/tracks/import/paul_ricard.toml");
        let mut i = paul_ricard();
        i.far = Some(FarInput { replace: true, ..FarInput::default() });
        // A key in [far] the form does not write is kept in the form's [far].
        std::fs::write(&path, text.replace("\n[far]\n", "\n[far]\nsea = 1.5\n")).unwrap();
        let v = write_recipe(&ws, &i).unwrap();
        let t: toml::Table = toml::from_str(v["text"].as_str().unwrap()).unwrap();
        assert_eq!(t["far"]["sea"].as_float(), Some(1.5), "{}", v["text"]);
        // One written as a dotted key at the top cannot go into it: refused.
        std::fs::write(&path, text.replace("cell = 2.0\n", "cell = 2.0\nfar.sea = 1.5\n").replace("\n[far]\n", "\n[far_old]\n")).unwrap();
        let e = write_recipe(&ws, &i).unwrap_err();
        assert!(e.0 == 409 && e.1.contains("far.sea"), "{e:?}");
        let _ = std::fs::remove_dir_all(&dir);
    }

    /// The far land written for a new recipe: on the source's grid, 12 km,
    /// centred on the start, at GLO-30's 10 m with its file name (IGN), or
    /// the source's own grids (AHN4); it loads, and fetch can plan it.
    #[test]
    fn the_far_land_is_written_for_a_new_recipe() {
        let mut f = paul_ricard();
        f.start = Some([43.25119, 5.79306]);
        f.far = Some(FarInput::default());
        let text = recipe_text(&f, Source::IgnLidarHd, "2026-11-19").unwrap();
        let t: toml::Table = toml::from_str(&text).unwrap();
        let far = t["far"].as_table().unwrap();
        assert_eq!(far["grid"], toml::Value::try_from([720700.0, 4786500.0, 732700.0, 4798500.0]).unwrap());
        assert_eq!(far["dtm"].as_str(), Some("far_glo30_10m.tif"));
        assert_eq!(far["output"].as_str(), Some("tracks/paul_ricard"));
        assert_eq!(far["unmapped"]["arable"].as_float(), Some(0.5));
        let dir = scratch("far");
        check_text(&dir, "paul_ricard", &text).unwrap();
        // Zandvoort on AHN4: its own grids, no file name of GLO-30's.
        let mut z = brands();
        z.id = "zandvoort_test".into();
        z.country = "NL".into();
        z.bbox = [52.3820, 4.5340, 52.3960, 4.5570];
        z.terrain = "ahn4".into();
        z.start = Some([52.38945, 4.54118]);
        z.far = Some(FarInput { sea: Some(0.0), size_km: Some(8.0), ..FarInput::default() });
        let text = recipe_text(&z, Source::Ahn4, "d").unwrap();
        let t: toml::Table = toml::from_str(&text).unwrap();
        assert!(t["far"].get("dtm").is_none() && t["far"]["sea"].as_float() == Some(0.0), "{text}");
        let g: Vec<f64> = t["far"]["grid"].as_array().unwrap().iter().filter_map(toml::Value::as_float).collect();
        assert!((g[2] - g[0] - 8000.0).abs() < 1e-9 && g.iter().all(|v| (v / 100.0).fract() == 0.0), "{g:?}");
        assert!(text.contains("fetch --far zandvoort_test"));
        z.far = Some(FarInput { size_km: Some(50.0), ..FarInput::default() });
        assert!(recipe_text(&z, Source::Ahn4, "d").unwrap_err().contains("4 to 20"));
        let _ = std::fs::remove_dir_all(&dir);
    }
}
