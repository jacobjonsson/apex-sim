# A hairpin whose asphalt reaches past its centre fans its inside round one point, so it keeps its painted width

- Status: accepted
- Code: `crates/track/src/bends.rs` (`fan_inside`, `FAN_HOLD`), `crates/track/src/lib.rs` (`Track::build_with_terrain`, `fan_round_the_inside`, `shut_the_inside_verges`), `tools/track-import/src/build.rs` (`fit_tight_bends`, `fans_round_the_inside`)
- Issues: APE-479, APE-423

## Context

A cross-section is laid straight out from its station
(`bends-fold-limits.md`). On a hairpin whose centreline bends tighter
than half the asphalt and a kerb, straight sections cross before the
inside edge, so the track refused it and the importer capped the width
at 0.85 of the radius. Hand edges then gave way: Nürburgring T1 (the
centre bends at 11.5 m, 19-23 m painted) was built 16.5 m wide, and
its preview failed to load at all (s 396 too tight). Magny-Cours'
Adelaide was 12.1 m against 16.7 m drawn.

The real asphalt there is the set of points within the inside's reach
of the centreline: its inside edge is the inside offset curve with the
loop it makes past the centre cut off. Moving each folded row of nodes
to its own crossing was tried (APE-423) and failed where the run-off
depth ramps: the rows' crossings did not nest.

## Decision

- **Only where straight sections would fold.** A side is fanned only
  if some station's fold limit is short of its kerb's outer edge, the
  case the track refused before. Every track that loaded before builds
  bit for bit the same (Zandvoort, the FF1600 envelope).
- **One point per crossing.** On such a side each station's section
  runs from its centre to the kerb's outer edge. While two sections
  within the fold window cross, the pair furthest apart along the lap
  is taken, and every station from one to the other ends its section at
  their crossing. Sections ending at one point cannot cross each other,
  and the pair furthest apart covers the swallowtail in one step. A
  crossing nearer a station than `FAN_HOLD` = 0.5 of its reach would
  squash its asphalt: the bend is refused (the track) or capped (the
  importer).
- **Columns, not rows.** Every node of a fanned station's inside keeps
  its share of the way out (its offset over the kerb's outer edge) along
  the new section, so the asphalt, line and kerb nodes stay ordered in
  each column and no row needs its own crossing.
- **No verge where there is no room.** On a fanned station, or one
  whose fold limit falls inside its kerb, the inside verge is shut onto
  the kerb's outer node, and that node is set on the terrain, as a verge
  cut short lifts its flat end onto it (APE-489): the kerb's outer edge
  is then the mesh's edge, and it meets the ground without a step (it
  stood up to 0.144 m off at T1 when it kept the kerb's height). All
  nodes at one crossing share a point, so they share its terrain height,
  and the triangles there have no area instead of standing on end. The
  kerb leans over its width by the difference, up to 0.15 m at T1.
- **The importer keeps hand widths that fan.** Where every station over
  the radius cap is set by hand edges and both sides fan with
  `BEND_ROOM` for the kerb, the width is kept and reported; otherwise
  the cap of `build-tight-bends.md` holds as before.

## Consequences

Nürburgring T1's preview loads at its painted width (19.3-20.8 m at s
380-400, the hand lines; was 16.5 m and a refused build), with no fold,
flipped or downward triangle; the inside kerb meets at one point at the
apex. Adelaide is built 14.8-16.7 m round its apex, on the drawn outer
line (was 12.1 m). The fanned inside's nodes no longer lie on their
station's normal, so `locate`'s offset there is the straight section's,
not the mesh's; the surface queries use the mesh. Photo-only widths
over the cap are still capped: a hairpin's outer edge that was not found
is more likely than a real one past the centre.
