# Workflows

All commands: `TG="python .claude/skills/track-asset-generator/scripts/track_gen.py"`.
Every command prints JSON; read `ok`, `exit_code` and the paths it names.

## Original circuit from a spec

1. `$TG init --template club|national|gp|oval --name "Name" --out spec.json`
   (or copy `assets/examples/fictional_gp/track.json`, which lists every
   corner explicitly).
2. Edit corners (`references/spec-format.md`). `$TG check spec.json --layout`
   solves the plan in about a second and prints the length, the number of
   attempts, the angle scale (how much the corner angles had to be scaled
   to close the lap: keep it within 0.8..1.25) and the clearance between
   track parts.
3. `$TG generate spec.json --quality draft` (about 15 s); look at
   `renders/contact_sheet.png` (plan, elevation, profiles, driver,
   trackside and aerial views) and `validation/report.md`. Iterate.
4. `$TG generate spec.json` (standard, about 30 s) and
   `$TG sim-check out/track-gen/<id>`: apex-sim loads the track and its
   robot drives laps with the sim's own vehicle dynamics (device-free).
5. To make it a library track: `$TG sim-install DIR --library`, then add
   the `robot_lap` window from `drive lap 3 --track <id>` (CLAUDE.md).

If the layout does not close, the error lists the attempts and the length
budget. Use `order: free`, fewer or tighter corners, a longer target or a
smaller `min_separation_m`.

## Real circuit from its name

1. `$TG discover "Circuit Name"`: geocodes (Nominatim), reads Wikidata
   (coordinates, published length), summarises OpenStreetMap round it
   (raceway ways and their names, start/finish node, pit lane, grass
   edges, barriers, buildings: tags and bounding boxes only), ranks the
   catalogue's sources for that place with their licences and access,
   and plans. Read `discovery.md`.
2. The plan uses a curated recipe from `data/tracks/import/` when one
   matches; otherwise it writes `<id>.recipe.toml` for the best automated
   terrain source. A draft recipe needs review: `start_node`, the layout
   hint (`via`/`avoid` way names) and the notes (credits and licences).
   Where no automated terrain source covers the place the plan says so
   (`gap`) and lists the manual candidates.
3. `$TG reconstruct "Circuit Name"` (or a recipe path). If raw data is
   missing it exits 7 with the files, URLs and sizes: show the user, and
   only after they agree rerun with `--allow-download`.
4. It runs track-import into the work directory (nothing in `data/tracks`
   changes), converts the result to the package and reports
   `layout_accuracy`: deviation from the OpenStreetMap ways, heights
   against the raw DTM, length against the published length.
5. Read the renders and the report. `report/quality.json` lists which
   elements are survey, gis or procedural. Never describe the result as
   laser-scanned.

An existing apex-sim track file works too:
`$TG reconstruct data/tracks/brands_hatch_indy.toml`.

## Existing asset

`$TG import track.glb --license "CC BY 4.0 (author, URL)" --direction clockwise`

- Roles come from node, mesh and material names (road, kerb, pit,
  runoff, gravel, grass, terrain, barrier, building); `--mapping
  roles.json` (`{"regex": "role"}`) overrides. The road must form two
  boundary loops (its edges); pit-lane asphalt must be its own role.
- `--units` (metres per file unit), `--up y|z`, `--start X,Y` when no
  node is named start/finish/gantry.
- Read `import.surface_fidelity` (rebuilt physics asphalt against the
  imported road mesh) and the normalised meshes
  `visual/<id>_imported_lod{0,1}.glb`.

## Compare and refine

- `$TG compare DIR --reference ref.json` (track-frame polyline, or
  GeoJSON / Overpass JSON for georeferenced packages): distance stats.
- `$TG compare DIR --reference map.png [--scale M_PER_PX]`: aligns the
  plan to the drawn track (similarity transform, ICP), reports the mean
  distance and the overlap, writes `refine/compare_overlay.png`. Shape
  evidence only.
- `$TG refine DIR --reference ref.json --tolerance 0.5 --max-iter 6`:
  moves the centreline toward the reference in smoothed, capped steps,
  keeps a step only if the deviation drops and no geometry check newly
  fails, then rebuilds everything. `refine/iterations.json` and
  `refine/iter_NN.png` record each step.
