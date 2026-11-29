# Scenery is measured where the scenery file has it and placed from the track's geometry everywhere else

- Status: accepted
- Code: `crates/track/src/scenery.rs` (`Scenery::build`, `SceneryFile`, `TracksideSettings`, `BarrierDef::solid`, `check_clear_of_track`)
- Issues: APE-29, APE-357

## Context

Every track needs barriers, buildings, grandstands, trees, the pits, the
start gantry, marshal posts and braking boards, for the renderer and for
the cars to hit (`contact.rs`, APE-29). Imported tracks bring some of it
measured; the rest must still be there.

## Decision

Two sources, combined by `Scenery::build`:

- **Measured**, from `<track>.scenery.toml` next to the track file
  (written by the importer): barriers and building footprints from
  OpenStreetMap, building heights and trees from LiDAR (the surface model
  minus the ground).
- **Placed** from the track's own geometry, so every track has them:
  guard rails a little beyond the verges (a single barrier halfway where
  two parts of the lap run side by side; none where something mapped is
  already there), tyre walls in front of them on the outside of tight
  corners, the pit wall and garages along the track's pit lane (or, on a
  track without one, a pit lane of the scenery's own beside the start
  straight), a grandstand along the start straight, the start gantry over
  the line, marshal posts behind the barriers on the outside of corners,
  braking boards (three, two and one bars at 300, 200 and 100 m) before
  the big stops, and procedural woods where the file brings no trees.

**Measured barriers** (APE-357). Where the file's barriers are measured
round the whole lap, the placed guard rails, tyre walls and catch fences
are off (`rails = false`): a rail placed at the verge would stand in the
run-off, in front of the real one. The pit wall is still placed where
none is mapped. A mapped barrier that stands behind another or out of
reach of the track is drawn, not hit (`solid = false`).

**Ground rules.** Positions are in the track's frame (x east, y north,
z up, metres) and stand on the ground: the terrain, or the mesh where
they are on the verge. Nothing is placed on another part of the lap's
mesh, and no tree or building stands on the track mesh at all.

**Judged from the nearest stretch.** Where two stretches of the lap are
both within reach, a placed thing is judged against the stretch nearest
it, the way the checks see it. A mapped grandstand faces the stretch
nearest its centre unless its front would then turn its back on the
stretch nearest the front, and turning it round fixes that (Magny-Cours,
a stand about 59 m from two stretches). A marshal post is not placed
where, seen from the stretch nearest it, a barrier stands beyond it: on a
barrier's end, the ray from its own station can meet that barrier and the
nearest station's miss it (the Nürburgring at s 1017).

## Consequences

`check_clear_of_track` holds every library track to the ground rules.
