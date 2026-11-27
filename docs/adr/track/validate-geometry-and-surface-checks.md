# A track's meshes and surfaces are checked by welding the render mesh, judging each defect against a band, and comparing the drawn height with the felt height

- Status: accepted
- Code: `crates/track/src/validate.rs` (`mesh`, `profile`, `surface`, `Track::validate`, `Limits`); `tools/track-import/src/diagnostics.rs` (the checklist line, `geometry.txt`); `tools/track-editor/src/cli.rs` (`validate`)
- Issues: APE-342, APE-347, APE-475, APE-476

## Context

APE-347's folds (clockwise verge triangles at the pit entry, vertical
slivers under Tarzan's kerb) were found by a hand-written test on the
winding of one mesh. An import can break the track in more ways: pieces
that do not join, gaps between pieces, two surfaces at one height
(z-fighting, a fold), width, bank or grade changing faster than a road
does, and the surface drawn not being the surface the tires feel. Each
needs a place along the lap and a severity, the same on every run.

## Decision

- **Topology on welded vertices.** The render meshes emit four vertices
  per quad, so vertices are welded on a 1 mm grid before edges are
  counted. An edge used by more than two triangles is nonmanifold; an
  edge used twice in the same direction has a flipped neighbour.
  Triangles with two welded corners the same have no area and join
  nothing: they are left out of the pieces (else every zero-width strip
  of the ring is an island).
- **Normals.** A triangle whose stored normal faces down fails; one whose
  winding disagrees with its stored normal is culled by the renderer (a
  hole) and fails as inverted; one within 80 degrees of vertical
  (normal z under 0.17) is a sliver (a step), a warning.
- **Cracks** are open edges with another piece's open edge within 5 cm in
  plan: a gap of 2 cm or more fails, less warns. An edge that touches one
  of the vertex's own open neighbours is the same boundary going on, not
  a second one (the verge's narrow ground strips have open boundaries of
  3 cm edges, which read as cracks along themselves, APE-476). And where
  the gap is wider in plan than the weld, the point halfway across must be
  drawn on by no triangle: two boundaries that cross over each other's
  surface (the pit lane's skirt past the lap verge's edge at the lane's
  ends) cover the ground between them. A vertical step has nothing in
  plan to test and stays a crack. Where the lap's verge
  stops at the pit wall the pit lane's own verge starts beside it, and
  the scenery's wall stands on that seam, so a crack within 0.75 m of
  `Track::pit_wall_offset` is information only.
- **Overlaps** are unconnected triangles covering at least 10 cm² of the
  same ground within 1 cm of height (closer than the depth buffer
  separates at a distance). Surfaces that look alike (asphalt, line and
  run-off asphalt; or one material) are information only: the pit lane's
  asphalt runs under the lap's where it joins, sunk by `PIT_RENDER_SINK`
  on purpose. Different materials (grass over asphalt) fail.
- **Profile** rates between neighbouring stations, per metre in plan:
  width 0.2 m/m warns, 0.5 fails; bank 0.5 deg/m warns, 1.5 fails; grade
  change 0.01 /m warns, 0.03 fails. Zandvoort's largest are 0.12 m/m,
  0.23 deg/m and 0.003 /m.
- **Drawn against felt.** At each triangle's centroid and three inner
  points the drawn height is compared with the collision surface's
  (`felt_height` of the triangle `triangle_at` picks, less its nodes'
  intended render sink): 5 cm warns and 15 cm fails on the track
  mesh, and a drawn track point with no collision triangle fails. The
  terrain mesh is compared with `Terrain::height` only where no track
  lies within 6 m (it is sunk under the track on purpose) and within
  `GROUND_REACH` = 40 m of the track mesh, where a car that leaves the
  track can land (beyond it the ground is drawn in plain 4 m cells,
  APE-478): 25 cm warns, 50 cm fails.
- **Clustering.** Raw defects of one kind within 5 m (25 m on the
  terrain) merge into one finding at the worst, with its count, so a
  report lists places, not triangles. Everything is visited in index or
  sorted order: the report is the same bit for bit on every run.
- The import's checklist only warns on geometry findings (it fails on
  the existing hard checks): Zandvoort as built has known findings, and
  a warning keeps the editor's builds going while they are fixed.

## Consequences

- The bands are first estimates, set where a defect starts to show or be
  felt and clear of Zandvoort's design (its smooth profile, its pit lane
  sunk under the lap). A tighter band, or a new kind, is a change here
  and in `Limits::default`.
- On Zandvoort it found the outer verge strip drawn up to ~2 m off the
  ground the tires feel (APE-475), lap verge grass within 1 cm of the pit
  lane's asphalt at the pit entry and exit, one crack at the pit entry and
  two sliver clusters near s 3060 m (APE-476). With those fixed, `cargo
  test` pins that the report is reproducible, free of the topology and
  profile kinds, of overlaps, cracks and slivers above information, and
  that the track is drawn within 15 cm of the felt surface and the
  ground within reach in the terrain's band (APE-478: 183 findings within
  40 m, up to 1.88 m, to none). It is not empty: the pit lane's asphalt
  sunk under the lap's, compared with the lap's surface, remains.
- About 2 s for Zandvoort in the dev profile (188 k track and 365 k
  terrain triangles, 1.1 M height samples).
