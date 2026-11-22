# Findings run on plain station arrays, with thresholds tuned for tens of findings a track

- Status: accepted
- Code: `tools/track-editor/src/findings.rs` (`Lap`, `Measured`, the threshold constants, `align`)
- Issues: APE-412

## Context

Findings point a human or an agent at suspicious places on a built track.
Too many and nobody reads them; the detectors also need tests that do not
build a real track.

## Decision

- The detectors work on plain station arrays (`Lap`, `Measured`), so the
  tests run on small synthetic laps.
- The thresholds (the constants in the module; their values are in
  docs/TRACK_EDITOR.md, "Findings") were tuned on Zandvoort and
  Magny-Cours to give tens of findings, not hundreds.
- The build's `stations.csv` rows are matched to the lap's stations by the
  nearest row by grid point, within 1.5 m: the rows run in the same order
  from the same start line, a few centimetres apart in s.

## Consequences

A threshold change should be checked on both tracks for the count it
gives. A station with no row within 1.5 m has no measurement.
