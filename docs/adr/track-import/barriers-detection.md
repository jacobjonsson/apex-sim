# Barriers are OpenStreetMap's ways checked against narrow ridges in the LiDAR surface

- Status: accepted
- Code: `tools/track-import/src/barriers.rs` (`measure`, `profile`, `mapped_kind`, `RIDGE_LOW`, `RAIL_UNDER`, `PUSH_IN`, `CLEAR`)
- Issues: APE-357

## Context

OpenStreetMap maps some of a circuit's barriers, not all, and not always
where they stand. The surface model (DSM) minus the ground (DTM) shows
what stands up. Its 0.5 m cells average a 0.3 m rail with the ground
beside it, so rails and tyre walls read 0.4-0.9 m and come and go along
their length; mesh fences mostly do not show at all (only their posts).

## Decision

- **Ridges:** where the surface stands 0.35-2.5 m above the ground with
  bare ground (under 0.2 m) within 2 m on both sides along some
  direction: something narrow standing up. Lower is grass and kerbs;
  higher, or wider, is a building, a wood or a parked lorry.
- **Mapped barriers** within `REACH` (60 m) of the asphalt are walked
  every metre, looking across them up to `SEARCH` either side. The
  profile across is averaged along the way, each metre's heights clipped
  to `PROFILE_CLIP` so a tree or a lorry does not swamp it. **Present**
  where enough metres have a ridge within `PRESENT_WITHIN`; **moved**
  where most have one further off by much the same distance (the way is
  moved onto it); **missing** otherwise. A way is not moved onto a ridge
  another mapped barrier stands on (tyres in front of a fence: the ridge
  is both, both stay).
- **Kinds** from the tags: `guard_rail` (and `fence` with
  `fence_type=guard_rail`) a guard rail; `guard_rail` with
  `material=tyres`, and `tyres`, a tyre wall; `wall` a concrete wall,
  the pit wall where the way says so; `fence` a debris fence within
  `CATCH_FENCE_REACH` (40 m) of the asphalt, a plain fence beyond;
  `barrier=yes` kept only where the DSM shows it. A debris fence whose
  ridge stands out `RAIL_UNDER` (0.25 m) stands on a guard rail
  (OpenStreetMap's note at Zandvoort: "mostly guard rail with a mesh
  fence above"), `WALL_UNDER` on a wall: the car hits that, the fence
  above is drawn.
- **Found:** ridges walking out from each edge, chained along the lap,
  runs of `FOUND_MIN` or more away from every mapped barrier are added
  (pit wall between lap and pit lane, tyre wall when wider than
  `TYRES_WIDE`, concrete wall when `WALL_HIGH` or higher, else a guard
  rail). Found lines count only where a car can reach them: behind a
  mapped barrier a ridge may be anything (a bank, a hedge's foot).
- **Off the asphalt:** a barrier along the edge, on the kerbs or up to
  `PUSH_IN` (2 m) onto the asphalt, stands `CLEAR` (0.3 m) beyond the
  kerb strip instead: the photo's edge and OpenStreetMap's line disagree
  by a metre or so. Deeper in (a fence crossing the track's ends) the sim
  cuts it.
- **Solid** where a car leaving the track can reach it: within `REACH`
  of the edge with nothing but a plain fence between. A fence behind a
  guard rail, or anything out in the dunes, is drawn but not hit.

## Consequences

Mesh fences are found only where mapped. With `barriers = "measured"`
the sim places no rails of its own, so a missed ridge is a missing
barrier. The thresholds were set on Zandvoort's AHN4 (0.5 m) surface.
