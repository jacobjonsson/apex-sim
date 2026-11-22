# The wizard's lap uses a local projection and names ways only when all run forwards

- Status: accepted
- Code: `tools/track-editor/web/wizard-logic.js` (`projection`, `lapRecipe`)
- Issues: APE-417

## Context

The wizard's lap map and the recipe it writes work on OpenStreetMap ways
in latitude and longitude.

## Decision

- The lap map uses an equirectangular projection about the circuit
  (metres east and north, mean Earth radius 6371008.8 m): good to well
  under a metre over a circuit's few kilometres.
- The recipe lists `ways` in order only when every way is driven forwards,
  as the importer's `osm::chain` needs. Otherwise it gives the start node
  on the first forward leg and a layout hint through every way, whose
  shortest loop is this lap.

## Consequences

A lap with a way driven against its direction is written as a start node
and a hint, not as a way list.
