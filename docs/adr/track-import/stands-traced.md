# Grandstands are traced on the aerial photo in the recipe and checked against the surface model

- Status: accepted
- Code: `tools/track-import/src/stands.rs` (`measure`, `replaced`, `RAISED`, `IN_DSM`, `HEIGHT_PERCENTILE`, `FRONT`, `RAKE`, `BACK_RAIL`, `SAME`)
- Issues: APE-359

## Context

OpenStreetMap maps few grandstands (`building=grandstand`: Zandvoort's
main grandstand only), and most of a Grand Prix's stands are put up for
the race each summer: the surface model (AHN4, flown in winter) does not
show them; the 2024 photo (flown in the weeks before the race) does.

## Decision

A recipe lists them (`[[stand]]`): a name, the corners traced on the
photo (on the grid), whether a roof covers the seats, and whether it is a
grandstand or a building (the paddock's hospitality and team buildings).

- Where the surface model shows the stand (over 2.5 m above the ground on
  half its footprint), its height is the 90th percentile of the canopy
  height inside: a stand's back and roof are its top; walkways and gaps
  between blocks are lower.
- Else a building takes the recipe's estimate (its storeys), and an open
  stand a temporary stand's rake: the front row 2 m up, rising 0.5 m per
  metre of depth (0.4 m a row of 0.8 m), plus a 1.1 m rail at the back.
- An open stand's seats and a building's roof take their colour from the
  photo (the median inside the footprint, a metre in from its edges).
- A mapped building over half inside a traced outline is the same
  building (or under it) and gives way.

## Consequences

Stands are only as complete as the recipe's list; the edits file's
`[[stand]]` adds more.
