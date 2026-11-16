# Integration with apex-sim

## Track files

Every package has `sim/<id>.toml`, `.height` and `.scenery.toml` in
apex-sim's formats (crates/track `TrackDefinition`, `SceneryFile`):

- points every 2 m (4 m when no corner is tighter than 60 m) as
  [x, y, z, bank_deg, width]; apex-sim fits the same centripetal
  Catmull-Rom through them, and `sim.spline_matches` measures the
  difference from the package's centreline;
- `[heightmap]` from the package terrain (int16 cm, border 0);
- `[pit_lane]`, `[[runoff]]`, `sectors`, `grid_offset`, `[surface]`;
- the scenery file: barriers, buildings, grandstands and trees, with
  `[trackside]` turning off the sim's own guard rails and woods when the
  package has them.

apex-sim places kerbs from `kerb_radius` by the rule the package uses
(`tgen.model.place_kerbs` mirrors `Track::build`). It has no crown and
one symmetric width per point: a crown is reported as dropped, an
asymmetric road is exported about its middle. Reconstructions keep
track-import's own files.

## Checking in the sim

`track-gen sim-check DIR [--laps N] [--preview S]` runs, device-free:
`track-info <file>` (loads it as the sim does), `drive lap N --track
<file> --summary ...` (robot laps with the sim's vehicle dynamics) and
optionally `drive preview S --track <file> --shots DIR` (GPU; takes the
machine-wide GPU lock). Results go into the validation report. It never
runs `drive` itself or anything with force feedback.

## Adding to the library

`track-gen sim-install DIR [--id ID] [--library]` copies the files into
`data/tracks/` and, with `--library`, appends an entry to
`data/tracks/library.toml` without `robot_lap`. Run `drive lap 3 --track
ID` and add the window: `cargo test` requires one for every library
track. Real circuits should go through a track-import recipe in
`data/tracks/import/` instead, so their library entry carries the credits.

## Reading the package in another engine

- Drive on `physics/road_surface.apxsurf` (f64 positions, a material code
  per cell; add kerb ridges and roughness from its header); use
  `physics/<id>_collision.glb` for walls, buildings and terrain.
- Draw `visual/<id>_lod*.glb` by tile with `visual/streaming.json`.
- Timing, grid and pit data in `meta/racing.json`; AI line and speeds in
  `meta/ai.json`; friction metadata in `physics/surfaces.json`.
