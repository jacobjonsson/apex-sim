---
name: track-asset-generator
description: Generate, reconstruct, import, validate and export racing circuits headlessly. Original circuits from a JSON spec (layout, elevation, banking, kerbs, run-off, barriers, pit lane, terrain, scenery); real circuits from a name (finds the public data, checks licences, rebuilds via track-import from LiDAR and OpenStreetMap); existing GLB/glTF/OBJ/FBX track assets into one canonical package. Writes a high-resolution physics surface separate from tiled visual GLB LODs, collision GLB, racing/AI metadata, apex-sim track files, renders, validation and provenance reports. Use when asked to create, rebuild, import, check, compare or export a race track or circuit, find data for a real circuit, or debug a generated track.
---

# track-asset-generator

Circuits as data, built without a UI. One CLI; every command prints one
JSON object on stdout and exits 0 ok, 1 gate failed, 2 bad spec/usage,
3 missing runtime, 4 external tool failed, 5 missing stage, 6 network or
source unavailable, 7 consent needed (a download).

```bash
TG="python .claude/skills/track-asset-generator/scripts/track_gen.py"   # or scripts/track-gen(.cmd)
$TG doctor                     # numpy (Blender's bundled Python is used if needed), Blender, cargo
$TG init --template national --name "My Circuit" --out my.json
$TG check my.json --layout     # schema + semantics + layout solve, seconds
$TG generate my.json [--quality draft|standard|high]
$TG discover "Spa-Francorchamps"            # location, OSM summary, sources + licences, plan; no dataset downloads
$TG reconstruct "Spa-Francorchamps"         # exit 7 lists downloads if data is missing; rerun with --allow-download after the user OKs
$TG import asset.glb --license "CC BY 4.0" [--direction clockwise] [--mapping roles.json]
$TG validate DIR | render DIR | export DIR --format glb|sim|package | report DIR | inspect FILE
$TG compare DIR --reference ref.json|ref.png   /   $TG refine DIR --reference ref.json [--max-iter N]
$TG sim-check DIR              # apex-sim loads the track; robot laps with its real vehicle dynamics (no devices)
```

A build writes `out/track-gen/<id>/` (`--out` to change): `track.json`
(canonical package), `physics/road_surface.apxsurf`, `physics/<id>_collision.glb`,
`physics/surfaces.json`, `visual/<id>_lod{0,1,2}.glb` + `streaming.json`,
`meta/racing.json`, `meta/ai.json`, `sim/<id>.toml|.height|.scenery.toml`,
`renders/contact_sheet.png`, `validation/report.md`, `report/quality.json`.
Stages are incremental (`state.json`); `--force` reruns.

## Workflows

**Original circuit.** `init` or copy `assets/examples/fictional_gp/track.json`;
`check --layout` while editing corners; `generate --quality draft`, then
standard. Read `renders/contact_sheet.png` and `validation/report.md`
after every build. Then `sim-check`. Details: `references/workflows.md`.

**Real circuit.** `discover NAME` first and read `discovery.md`: the
sources, their licences and what is automated there. A curated recipe in
`data/tracks/import/` is used when one matches; otherwise a draft recipe
is written that a human must review (start node, layout hint). Then
`reconstruct`. It reports layout deviation from OpenStreetMap, heights
against the raw DTM and length against the published one.

**Existing asset.** `import FILE --license ...`. The road mesh's two edge
loops give the centreline; the physics surface is rebuilt from it (the
visual mesh never becomes the physics surface) and its deviation from
the import is reported.

**Match a reference.** `compare` (polyline or plan image, metrics only),
`refine` (polyline: moves the centreline in checked, smoothed steps).

## Rules

- Never download source data without the user's OK in chat: discovery
  makes lookups only; `reconstruct`/`fetch` stop with exit 7 and the list.
- Never use assets from commercial simulators or anything whose licence
  forbids it; "publicly accessible" is not "redistributable". Record the
  licence of every source (`--license` for imports).
- Never call geometry surveyed or laser-scanned unless a survey source
  backs it; the provenance classes are survey, gis, photogrammetry,
  reference_estimate, procedural, imported_mesh. Grip and drainage values
  are estimates and say so.
- Fix problems in the spec, the recipe or the generator code, not by
  editing outputs. A failed check names the component, measured and
  expected value and a hint.
- `sim-check` runs only device-free modes; never `drive` itself.

## References (read when needed)

- `references/workflows.md`: each workflow step by step, what to look at
- `references/spec-format.md`: every spec field, templates, quality presets
- `references/package-format.md`: track.json, .apxsurf, GLB layout, frames, materials
- `references/sources.md`: discovery, the source catalogue, licensing and consent
- `references/validation.md`: every check id and what to do about it
- `references/integration.md`: apex-sim files, sim-check, sim-install, reading the package in an engine
- `references/limitations.md`: what is approximate or missing, next steps
- `references/install.md`: Claude Code and Codex installation, tests
