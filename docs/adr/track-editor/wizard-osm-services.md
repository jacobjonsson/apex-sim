# The wizard handles Overpass's busy answers and Nominatim's box order on purpose

- Status: accepted
- Code: `tools/track-editor/src/wizard.rs` (`curl`, `overpass_check`, `parse_search`)
- Issues: APE-417, APE-427

## Context

The wizard asks Nominatim and Overpass through the system `curl`.
Overpass is often busy ("all query workers are busy"), and both services'
answers have quirks.

## Decision

- An Overpass runtime error comes back as HTTP 200 with a `remark`, so a
  200's body is sorted by a check (`overpass_check`): JSON with `elements`
  is kept; a `remark` or an HTML page is busy, tried again with backoff and
  not cached.
- Nominatim's `boundingbox` is `[south, north, west, east]`; the wizard
  turns it into `[south, west, north, east]`.

## Consequences

A status code alone does not say an Overpass answer is good.
