# The browser applies elevation edits with the importer's own maths

- Status: accepted
- Code: `tools/track-editor/web/elevation.js` (`slopes`, `fade`, `offsetAt`, `applyEdit`, `edited`)
- Issues: APE-424

## Context

The profiles show an elevation edit before it is built, so the browser
must compute what the importer will build.

## Decision

`elevation.js` repeats the importer's maths
(`tools/track-import/src/elevation.rs`) on a built track's stations:
points `[E, N, value]` in driving order, a monotone cubic through the
offsets (Fritsch-Carlson slopes, flat at the ends), faded out beyond the
ends over `blend` metres by a quintic smoothstep. It is pure (no DOM), so
`node --test` covers it.

## Consequences

A change to the importer's elevation maths must be made here too, or the
profiles show something other than what a build gives.
