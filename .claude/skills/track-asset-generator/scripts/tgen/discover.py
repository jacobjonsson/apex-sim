"""Source discovery for a real circuit, from its name.

1. Resolve the circuit: Nominatim (OpenStreetMap geocoder) and Wikidata
   (coordinates, official length, country), or --lat/--lon.
2. Look at OpenStreetMap round it with Overpass, asking only for tags
   and bounding boxes (`out tags bb`, kilobytes): the raceway ways and
   their names, start/finish and pit-lane tags, how many grass edges,
   barriers and buildings are mapped. No geometry is downloaded here.
3. Match the location against the catalogue (tgen.catalog): which
   terrain, imagery and reference sources cover it, under which licence,
   and which of them track-import can fetch by itself.
4. Plan: a curated track-import recipe if the repository has one for the
   circuit, else a draft recipe for the best automated terrain source;
   and the download list (`track-import fetch --dry-run`, which fetches
   nothing).

Writes discovery.json, sources.json and discovery.md. Every network
answer is cached by URL (TRACK_GEN_CACHE), so a rerun is reproducible
and offline-capable (--offline). Requests carry a generic User-Agent and
no personal data; Nominatim's one-request-a-second policy is kept.

Downloading datasets is a separate step (`fetch`) that needs consent.
"""

import hashlib
import json
import os
import re
import subprocess
import time
import urllib.error
import urllib.parse
import urllib.request

from . import catalog, runtime

UA = f"track-asset-generator/{runtime.VERSION} (apex-sim racing simulator; noncommercial)"
_last = {}


class NetError(Exception):
    pass


def http(url, data=None, cache=True, refresh=False, offline=False, min_interval=0.0, timeout=60, retries=3):
    """GET (or POST data) with an on-disk cache, retries with backoff and a
    per-host minimum interval."""
    key = hashlib.sha256((url + "\n" + (data or "")).encode()).hexdigest()[:24]
    path = os.path.join(runtime.cache_dir(), "http", key + ".json")
    if cache and not refresh and os.path.exists(path):
        with open(path, encoding="utf-8") as f:
            rec = json.load(f)
        return rec["body"], {"cached": True, "fetched": rec["fetched"], "url": url}
    if offline:
        raise NetError(f"offline and not cached: {url}")
    host = urllib.parse.urlparse(url).netloc
    err = None
    for attempt in range(retries):
        wait = _last.get(host, 0) + min_interval - time.time()
        if wait > 0:
            time.sleep(wait)
        try:
            req = urllib.request.Request(url, data=data.encode() if data else None, headers={"User-Agent": UA} if data else {"User-Agent": UA, "Accept": "application/json"})
            with urllib.request.urlopen(req, timeout=timeout) as r:
                body = r.read().decode("utf-8", "replace")
            _last[host] = time.time()
            if cache:
                os.makedirs(os.path.dirname(path), exist_ok=True)
                with open(path, "w", encoding="utf-8") as f:
                    json.dump({"url": url, "data": data, "fetched": time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime()), "body": body}, f)
            return body, {"cached": False, "url": url}
        except (urllib.error.URLError, TimeoutError, ConnectionError) as e:
            err = e
            _last[host] = time.time()
            if isinstance(e, urllib.error.HTTPError) and e.code in (400, 403, 404):
                try:
                    err = f"{e} {e.read()[:300].decode('utf-8', 'replace')}"
                except OSError:
                    pass
                break
            time.sleep(2 ** attempt)
    raise NetError(f"{url}: {err}")


def probe_network():
    out = {}
    for name, url in (("nominatim", "https://nominatim.openstreetmap.org/status?format=json"),
                      ("overpass", "https://overpass-api.de/api/status"), ("wikidata", "https://www.wikidata.org/w/api.php?action=query&format=json")):
        try:
            http(url, cache=False, timeout=15, retries=1)
            out[name] = "ok"
        except NetError as e:
            out[name] = f"unreachable: {e}"
    return out


def geocode(name, refresh=False, offline=False):
    q = urllib.parse.urlencode({"q": name, "format": "jsonv2", "limit": 8, "addressdetails": 1, "extratags": 1})
    body, meta = http(f"https://nominatim.openstreetmap.org/search?{q}", refresh=refresh, offline=offline, min_interval=1.1)
    res = json.loads(body)

    def score(r):
        s = 0
        cat, typ = r.get("category") or r.get("class"), r.get("type")
        tags = r.get("extratags") or {}
        if typ == "raceway" or cat == "highway" and typ == "raceway":
            s += 5
        if typ in ("track", "stadium") or tags.get("sport") in ("motor", "motorsport", "motor;karting"):
            s += 4
        if re.search(r"circuit|raceway|racing|motor|ring|speedway|autodrom", r.get("display_name", ""), re.I):
            s += 2
        return s + float(r.get("importance") or 0)

    res.sort(key=score, reverse=True)
    return res, meta


def wikidata(name, refresh=False, offline=False):
    q = urllib.parse.urlencode({"action": "wbsearchentities", "search": name, "language": "en", "format": "json", "type": "item", "limit": 5})
    body, _ = http(f"https://www.wikidata.org/w/api.php?{q}", refresh=refresh, offline=offline)
    hits = json.loads(body).get("search", [])
    if not hits:
        return None
    ids = "|".join(h["id"] for h in hits)
    q = urllib.parse.urlencode({"action": "wbgetentities", "ids": ids, "format": "json", "props": "claims|labels|descriptions", "languages": "en"})
    body, _ = http(f"https://www.wikidata.org/w/api.php?{q}", refresh=refresh, offline=offline)
    ents = json.loads(body).get("entities", {})
    for h in hits:
        e = ents.get(h["id"], {})
        cl = e.get("claims", {})
        desc = (e.get("descriptions", {}).get("en", {}) or {}).get("value", "")
        coord = cl.get("P625", [{}])[0].get("mainsnak", {}).get("datavalue", {}).get("value") if "P625" in cl else None
        if not coord:
            continue
        lengths = []
        for c in cl.get("P2043", []):
            v = c.get("mainsnak", {}).get("datavalue", {}).get("value", {})
            amt, unit = float(v.get("amount", "nan")), v.get("unit", "")
            if unit.endswith("Q828224"):
                amt *= 1000.0
            elif not unit.endswith("Q11573"):
                continue
            lengths.append(amt)
        return {"id": h["id"], "label": h.get("label"), "description": desc, "lat": coord["latitude"], "lon": coord["longitude"],
                "length_m": lengths, "url": f"https://www.wikidata.org/wiki/{h['id']}", "license": "CC0 1.0"}
    return None


def overpass_summary(lat, lon, radius=2500, refresh=False, offline=False):
    a = f"(around:{radius},{lat},{lon})"
    q = (f'[out:json][timeout:60];(way["highway"="raceway"]{a};node["raceway"="start-finish"]{a};'
         f'way["landuse"="grass"]{a};way["barrier"]{a};way["building"]{a};way["leisure"="stadium"]{a};);out tags bb;')
    body, meta = http("https://overpass-api.de/api/interpreter", data="data=" + urllib.parse.quote(q), refresh=refresh, offline=offline)
    els = json.loads(body).get("elements", [])
    race = [e for e in els if e.get("tags", {}).get("highway") == "raceway"]
    out = {"raceway_ways": len(race), "start_finish_nodes": [{"id": e["id"], "lat": e.get("lat"), "lon": e.get("lon")} for e in els if e["type"] == "node"],
           "grass_ways": sum(1 for e in els if e.get("tags", {}).get("landuse") == "grass"),
           "barrier_ways": sum(1 for e in els if "barrier" in e.get("tags", {})),
           "buildings": sum(1 for e in els if "building" in e.get("tags", {})), "names": {}, "pit_lane_ways": 0, "bbox": None}
    sb = []
    for e in race:
        t = e.get("tags", {})
        n = t.get("name", "(unnamed)")
        out["names"][n] = out["names"].get(n, 0) + 1
        if re.search(r"pit", n, re.I) or t.get("service") == "pit_lane" or t.get("raceway") == "pit_lane":
            out["pit_lane_ways"] += 1
        if "bounds" in e and not re.search(r"kart|moto", n, re.I):
            b = e["bounds"]
            sb.append([b["minlat"], b["minlon"], b["maxlat"], b["maxlon"]])
    if sb:
        out["bbox"] = [min(b[0] for b in sb), min(b[1] for b in sb), max(b[2] for b in sb), max(b[3] for b in sb)]
    out["license"] = "ODbL 1.0 (c) OpenStreetMap contributors"
    out["query"] = q
    return out


def curated_recipe(name):
    root = runtime.repo_root()
    if not root:
        return None
    d = os.path.join(root, "data", "tracks", "import")
    if not os.path.isdir(d):
        return None
    want = re.sub(r"[^a-z0-9]", "", name.lower())
    best = None
    for f in sorted(os.listdir(d)):
        if not f.endswith(".toml"):
            continue
        with open(os.path.join(d, f), encoding="utf-8") as fh:
            text = fh.read()
        m = re.search(r'^name\s*=\s*"([^"]+)"', text, re.M)
        nm = re.sub(r"[^a-z0-9]", "", (m.group(1) if m else f).lower())
        stem = re.sub(r"[^a-z0-9]", "", f[:-5].lower())
        if want and (want in nm or nm in want or want in stem or stem in want):
            if best is None or len(nm) > len(best[1]):
                best = (os.path.join(d, f), nm)
    return best[0] if best else None


def draft_recipe(name, bbox, source, start_node, out_dir):
    tid = re.sub(r"[^a-z0-9]+", "_", name.lower()).strip("_")
    pad = 0.0015
    b = [round(bbox[0] - pad, 4), round(bbox[1] - pad, 4), round(bbox[2] + pad, 4), round(bbox[3] + pad, 4)]
    lines = [f"# Draft track-import recipe written by track-gen discover for {name}.",
             "# Review it: the start node, the layout hint and the notes (sources and licences) need a human look.",
             f'name = "{name}"', f'output = "tracks/{tid}"', f"bbox = {b}", f'raw = "raw/{tid}"']
    if source.get("track_import_terrain") and source["track_import_terrain"] != "environment_agency":
        lines.append(f'terrain = "{source["track_import_terrain"]}"')
    if source["track_import_terrain"] in ("wallonia_mnt", "lombardia_dtm5"):
        lines.append('dtm = "dtm_2m.tif"' if source["track_import_terrain"] == "wallonia_mnt" else 'dtm = "dtm_5m.tif"')
    if start_node:
        lines.append(f"start_node = {start_node}")
    else:
        lines.append("# start_node = <OpenStreetMap node id on the start/finish line>  (none is tagged raceway=start-finish here)")
    lines += ["kerb_width = 1.0", "verge_width = 8.0", "grid_offset = 15.0", "margin = 300.0", "cell = 2.0",
              "notes = [", f'    "{name}, built from public data for apex-sim.",', '    "",',
              f'    "Ground and track heights: {source["provider"]} ({source["license"]}).",',
              f'    "  {source.get("attribution", "")}",',
              '    "Centreline and track edges: (c) OpenStreetMap contributors, https://www.openstreetmap.org/copyright",',
              '    "  Derived from OpenStreetMap data: Open Database License 1.0.",', '    "",',
              '    "Approximate: widths from mapped grass edges, kerbs placed by curvature, not surveyed.",', "]"]
    path = os.path.join(out_dir, f"{tid}.recipe.toml")
    with open(path, "w", encoding="utf-8", newline="\n") as f:
        f.write("\n".join(lines) + "\n")
    return path


def track_import_plan(recipe, raw_root=None):
    """`track-import fetch --dry-run` (downloads nothing): the files,
    URLs and sizes the recipe would need, and which are on disk."""
    root = runtime.repo_root()
    if not root or not runtime.cargo():
        return {"available": False, "note": "needs the apex-sim repository and cargo"}
    cwd = raw_root_cwd(root, raw_root)
    p = subprocess.run(["cargo", "run", "--quiet", "--release", "-p", "apex-track-import", "--", "fetch", "--dry-run", os.path.abspath(recipe)],
                       cwd=cwd, capture_output=True, text=True, timeout=1800)
    files = []
    cur = None
    for ln in p.stdout.splitlines():
        m = re.match(r"^(\S.*?): (\S+)$", ln)
        if m and not ln.startswith(" "):
            cur = {"what": m.group(1), "path": m.group(2)}
            files.append(cur)
        elif cur and ln.startswith("  ") and ":" in ln:
            k, v = ln.strip().split(":", 1)
            if k in ("url", "area", "size", "action", "query"):
                cur[k] = v.strip()
    for f in files:
        f["on_disk"] = f.get("action", "").startswith("keep")
    return {"available": True, "exit": p.returncode, "cwd": cwd, "files": files, "stdout_tail": p.stdout.strip().splitlines()[-6:],
            "stderr_tail": p.stderr.strip().splitlines()[-4:]}


def raw_root_cwd(root, raw_root):
    """track-import resolves `raw` against data/ in its working directory;
    the git-ignored data/raw usually lives in the main checkout."""
    if raw_root:
        return os.path.dirname(os.path.abspath(raw_root).rstrip("\\/")) if os.path.basename(os.path.abspath(raw_root)) == "data" else os.path.abspath(raw_root)
    main = runtime.main_checkout(root)
    return main if os.path.isdir(os.path.join(main, "data", "raw")) else root


def discover(name, lat=None, lon=None, out=None, offline=False, probe=False, refresh=False):
    tid = re.sub(r"[^a-z0-9]+", "_", name.lower()).strip("_") or "circuit"
    out = out or runtime.default_out("discover", tid)
    os.makedirs(out, exist_ok=True)
    rec = {"ok": False, "query": name, "id": tid, "dir": out, "steps": []}
    country = None
    try:
        if lat is None or lon is None:
            res, meta = geocode(name, refresh, offline)
            rec["steps"].append({"step": "geocode", "source": "nominatim", "cached": meta["cached"], "candidates": len(res)})
            if res:
                best = res[0]
                lat, lon = float(best["lat"]), float(best["lon"])
                country = (best.get("address") or {}).get("country_code", "").upper() or None
                rec["location"] = {"lat": lat, "lon": lon, "display_name": best.get("display_name"), "osm": f"{best.get('osm_type')}/{best.get('osm_id')}",
                                   "class": best.get("category") or best.get("class"), "type": best.get("type"), "source": "nominatim"}
                rec["alternatives"] = [{"display_name": r.get("display_name"), "lat": float(r["lat"]), "lon": float(r["lon"]), "type": r.get("type")}
                                       for r in res[1:4]]
        wd = wikidata(name, refresh, offline)
        if wd:
            rec["wikidata"] = wd
            rec["steps"].append({"step": "facts", "source": "wikidata", "id": wd["id"]})
            if lat is None:
                lat, lon = wd["lat"], wd["lon"]
                rec["location"] = {"lat": lat, "lon": lon, "source": "wikidata"}
        if lat is None:
            rec["error"] = f"could not locate {name!r}: give --lat and --lon"
            return rec
        rec.setdefault("location", {"lat": lat, "lon": lon, "source": "given"})
        osm = overpass_summary(lat, lon, refresh=refresh, offline=offline)
        rec["osm"] = {k: v for k, v in osm.items() if k != "query"}
        rec["steps"].append({"step": "osm_summary", "source": "overpass (tags and bounding boxes only)", "raceway_ways": osm["raceway_ways"]})
    except NetError as e:
        rec["error"] = str(e)
        rec["network"] = "failed"
        if lat is None:
            return rec
    if not country:
        country = _country_guess(lat, lon)
    rec["location"]["country"] = country
    srcs = catalog.for_location(lat, lon, country)
    ranked = []
    for s in srcs:
        e = dict(s)
        e["download_status"] = "not downloaded (discovery fetches no datasets)"
        e["confidence"] = "high" if s["access"] in ("track_import", "tgen") else ("medium" if s["access"] == "manual" else "n/a")
        ranked.append(e)
    rec["sources"] = ranked
    terrain = [s for s in srcs if s.get("track_import_terrain")]
    rec["plan"] = {}
    curated = curated_recipe(name)
    if curated:
        rec["plan"]["recipe"] = curated
        rec["plan"]["recipe_kind"] = "curated (in the repository, reviewed)"
    elif terrain and rec.get("osm", {}).get("bbox"):
        sn = (rec["osm"]["start_finish_nodes"] or [{}])[0].get("id")
        rec["plan"]["recipe"] = draft_recipe(name, rec["osm"]["bbox"], terrain[0], sn, out)
        rec["plan"]["recipe_kind"] = "draft (needs review: start node, layout hint)"
    else:
        rec["plan"]["recipe"] = None
        rec["plan"]["gap"] = ("no automated terrain source covers this location yet: candidates are listed under sources "
                              "(access: manual); a reconstruction needs a track-import terrain source for one of them (follow-up)")
    if rec["plan"].get("recipe"):
        rec["plan"]["terrain_source"] = terrain[0]["id"] if terrain else None
        plan = track_import_plan(rec["plan"]["recipe"])
        rec["plan"]["downloads"] = plan
    if probe:
        rec["probes"] = {s["id"]: _probe(s) for s in srcs if s.get("url")}
    wl = (rec.get("wikidata") or {}).get("length_m") or []
    rec["reference_length_m"] = wl
    rec["ok"] = True
    with open(os.path.join(out, "discovery.json"), "w", encoding="utf-8") as f:
        json.dump(rec, f, indent=1, default=str)
    with open(os.path.join(out, "sources.json"), "w", encoding="utf-8") as f:
        json.dump({"location": rec["location"], "sources": ranked}, f, indent=1)
    with open(os.path.join(out, "discovery.md"), "w", encoding="utf-8") as f:
        f.write(markdown(rec))
    return rec


def _probe(s):
    try:
        _, meta = http(s["url"], cache=False, timeout=15, retries=1)
        return "answers"
    except NetError as e:
        return f"no answer ({str(e)[:80]})"


def _country_guess(lat, lon):
    for s in catalog.SOURCES:
        b = s.get("bbox")
        if b and b[0] <= lat <= b[2] and b[1] <= lon <= b[3] and isinstance(s.get("countries"), list):
            return s["countries"][0]
    return None


def markdown(rec):
    loc = rec.get("location", {})
    lines = [f"# Discovery: {rec['query']}", "", f"Location: {loc.get('lat'):.5f}, {loc.get('lon'):.5f} ({loc.get('display_name', loc.get('source'))}), country {loc.get('country')}", ""]
    if rec.get("wikidata"):
        w = rec["wikidata"]
        lines.append(f"Wikidata {w['id']} ({w.get('description')}): lengths {w.get('length_m')} m")
    o = rec.get("osm")
    if o:
        lines += ["", f"OpenStreetMap: {o['raceway_ways']} raceway ways ({o['pit_lane_ways']} pit-lane), {len(o['start_finish_nodes'])} start/finish nodes, "
                  f"{o['grass_ways']} grass edges, {o['barrier_ways']} barriers, {o['buildings']} buildings mapped.", ""]
    lines += ["| source | type | resolution | licence | redistribute | access |", "|---|---|---|---|---|---|"]
    for s in rec.get("sources", []):
        lines.append(f"| {s['provider']} | {s['type']} | {s.get('resolution_m', '')} | {s['license']} | {s.get('redistribute', '')} | {s['access']} |")
    p = rec.get("plan", {})
    lines += ["", "## Plan", "", f"Recipe: {p.get('recipe')} ({p.get('recipe_kind', '')})"]
    if p.get("gap"):
        lines.append(f"Gap: {p['gap']}")
    for f in (p.get("downloads") or {}).get("files", []):
        lines.append(f"- {f.get('what')}: {f.get('path')} ({f.get('size', '?')}) {f.get('url', '')[:100]}")
    lines += ["", "Downloads need the user's OK: `track-gen fetch DIR --allow-download`, or `track-gen reconstruct ... --allow-download`."]
    return "\n".join(lines) + "\n"


def fetch(workdir, allow=False, dry_run=False):
    path = os.path.join(workdir, "discovery.json")
    if not os.path.isfile(path):
        return {"ok": False, "error": f"{path} missing: run discover first"}
    with open(path, encoding="utf-8") as f:
        rec = json.load(f)
    recipe = rec.get("plan", {}).get("recipe")
    if not recipe:
        return {"ok": False, "error": rec.get("plan", {}).get("gap", "no recipe")}
    plan = track_import_plan(recipe)
    if dry_run or not allow:
        return {"ok": dry_run, "consent_needed": not dry_run, "recipe": recipe, "downloads": plan,
                "message": "nothing downloaded; after the user agrees to these downloads, rerun with --allow-download"}
    return run_fetch(recipe)


def run_fetch(recipe, raw_root=None):
    root = runtime.repo_root()
    cwd = raw_root_cwd(root, raw_root)
    p = subprocess.run(["cargo", "run", "--quiet", "--release", "-p", "apex-track-import", "--", "fetch", os.path.abspath(recipe)],
                       cwd=cwd, input="y\n", capture_output=True, text=True, timeout=7200)
    return {"ok": p.returncode == 0, "recipe": recipe, "cwd": cwd, "stdout_tail": p.stdout.strip().splitlines()[-12:],
            "stderr_tail": p.stderr.strip().splitlines()[-6:]}
