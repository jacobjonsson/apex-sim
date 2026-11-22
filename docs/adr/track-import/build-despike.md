# Dips and spikes in the lap's heights are bridged where they stand off a running median

- Status: accepted
- Code: `tools/track-import/src/build.rs` (`spikes_closed`, `bridge_closed`, `despike_closed`, `DESPIKE_HALF`, `DESPIKE_LIMIT`, `DESPIKE_PAD`, `FINE_DESPIKE_HALF`, `FINE_DESPIKE_LIMIT`, `FINE_DESPIKE_PAD`, `COARSE_SIGMA_CELLS`)
- Issues: APE-174

## Context

Coarse grids made from topographic surveys (a 5 m DTM) keep underpasses
cut into a road and bridge decks over it (Monza's main straight and its
old banking), and are stitched from surveys with steps of a metre or so
at the seams; a circuit has no 2 m dip over 30 m. A LiDAR ground model
leaves bridge decks out: where the lap crosses a tunnel the ground under
it is a gap filled from round about and from the tunnel's floor, a dip
of a few decimetres over ten metres at Zandvoort, which throws a car at
170 km/h into the air.

## Decision

A station more than `limit` off the median of the `half` metres either
side is a spike. Each run of spikes is widened by `pad` either side (a
spike's flanks lie under the limit, and the median itself leans toward a
spike that fills part of its window) and replaced by the straight line
between its good neighbours. The bank is bridged over the same stations.

- Coarse terrain, always: half 40 m, limit 0.5 m, pad 10 m, then
  smoothed with sigma 2 cells. The window is over twice the artefacts'
  30 m, so they never make its median.
- Fine terrain, when the recipe asks (`despike`): half 20 m, limit
  0.2 m, pad 5 m.

A crest or dip of radius R stands off the median by about

```text
c ≈ (half / 2)^2 / (2 R)
```

so the fine despike moves a 500 m crest by 0.05 m: real road profiles
are kept. The coarse one would clip curves tighter than ~400 m, which a
flat circuit on such terrain does not have.

## Consequences

A real dip shorter and deeper than the limits allow is flattened. Bridge
decks deeper than these windows (metres over tens of metres) are filled
from the surface model instead (`decks-bridge-decks.md`).
