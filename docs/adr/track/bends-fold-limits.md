# A cross-section stops short of where it would meet a neighbouring one, so tight bends keep their width and inside run-off without folding

- Status: accepted
- Code: `crates/track/src/bends.rs` (`fold_limits`, `fit_verge`, `FOLD_SHARE`, `BEND_SLOPE`), `crates/track/src/lib.rs` (`Track::build_with_terrain`, `Track::verge_meets_neighbour`)
- Issues: APE-423, APE-363

## Context

Each cross-section is laid straight out from its station along the
banked normal. On a bend's inside the normals converge, and past their
meeting the sections cross: the mesh folds, and a point there is nearer
another station's centreline than its own, so `locate` disagrees with
the mesh. The track used to stop every section's inside at 0.8 of the
tightest radius within its reach along the lap. That took the minimum
over tens of metres: at Zandvoort's Hans Ernst the chicane's tight
right-hander cut the left-hander's 29.5 m gravel trap to 15 m, and a
hairpin's entry and exit were held to its apex's radius (Nürburgring T1
about 15 m wide against 19-23 m painted, Magny-Cours' Adelaide 12.8-13.8
against ~16.5 m).

## Decision

- **Where it meets another.** For station i and side s, with left
  normal n (sign by side), each station j within the same stretch of lap
  (4 x the grass verge's reach either way, the stretch
  `neighbour_limits` leaves alone) has its bisector with i on i's ray at

```text
d_j = |c_j - c_i|^2 / (2 (c_j - c_i) . n)      for (c_j - c_i) . n > 0
```

  the point as far from c_j as from c_i. Past the nearest such point the
  ray is nearer another station, and on a round bend it is the centre of
  curvature (d = R). Only points the section reaches count. The inside
  stops at `FOLD_SHARE` = 0.9 of the nearest: a margin for the curvature
  between stations at 1 m. Every node of the section is held to it, so
  the columns stay ordered and neighbours do not cross. The track still
  refuses a bend whose asphalt and kerb do not fit inside it.
- **What gives way.** Where the limit cuts into the verge, the verge
  keeps first its 3 m grass flat (`VERGE_FLAT`), then a slope to the
  ground of `BEND_SLOPE` = 3 m, then its run-off, then the rest of the
  slope (`fit_verge`). Taking the slope first left 0.5-3 m slopes 0.7 m
  high at Hans Ernst's ends (55 deg) on made-up ground; taking the run-off
  first would end the trap at the old depth.
- A verge stopped by the limit is not one that meets a neighbour
  (`verge_meets_neighbour`): its outer edge lies at the limit.

## Consequences

Zandvoort's build moves only at Hans Ernst (s 3040-3150, left): the
trap's flat reaches 29-31 m from the centreline (was ~15 m); the paved
surface is the same height everywhere, the kerbs' outer normals there
move by up to 0.014. The importer's width cap (`build-tight-bends.md`)
follows at 0.85 of the radius. A hairpin whose asphalt reaches past its
centre of curvature still cannot be built at its painted width: that
would need the inside fanned round the centre.
