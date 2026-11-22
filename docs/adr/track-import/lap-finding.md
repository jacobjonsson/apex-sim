# The lap is the loop of raceway ways from the start/finish node that a layout hint picks

- Status: accepted
- Code: `tools/track-import/src/lap.rs` (`find`, `excluded`, `Hint`, `MAX_LOOPS`)

## Context

OpenStreetMap maps a circuit's layouts as connected `highway=raceway`
ways sharing the start line (at Brands Hatch, Indy and the GP), with pit
lanes, rally stages and disused loops among them.

## Decision

- The way through the start node (`raceway=start-finish`) comes first,
  from its first node. From each way's last node the walk continues on
  any way that starts there, or, for a way not tagged `oneway=yes`, ends
  there (driven backwards). Every simple loop back to the first node is
  a candidate (depth-first, at most 10,000 loops).
- Left out first: pit lanes (`raceway=pit_lane` or `pitlane`, or "pit"
  in the name), `disused`, `abandoned` or any `historic` way, unpaved
  ones (`surface` unpaved, gravel, dirt, grass, ground, sand, compacted), closed
  ways other than the first (a separate loop such as a rally stage) and
  the hint's `avoid`. Not `access=no`: on a circuit that means no public
  entry (all of Monza's lap is tagged so), not out of use; its old
  banked oval is `historic=ruins`.
- Of the loops through every `via` way, `pick` takes the shortest (the
  default) or the longest: at Brands Hatch, Indy is the shortest loop
  from the line and the GP the longest.

## Consequences

A recipe can list the ways in driving order (`ways`) instead, where the
walk cannot find the layout.
