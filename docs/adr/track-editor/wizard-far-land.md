# A new recipe's far land is a 12 km square on the source grid, as written by hand for the other tracks

- Status: accepted
- Code: `tools/track-editor/src/wizard.rs` (`FAR_KM`, `far_box`)
- Issues: APE-418, APE-429

## Context

The wizard writes a recipe's `[far]` table for a new circuit. Magny-Cours,
the Nurburgring and Paul Ricard had theirs written by hand (APE-418).

## Decision

- The default side is 12 km: Zandvoort's, Magny-Cours', the Nurburgring's
  and Paul Ricard's.
- The square is on the source's grid, centred on the start line (else the
  bbox's middle), its corners on whole 100 m, at 10 m; 4 to 20 km is
  accepted. Its far source must serve the whole square (GLO-30 anywhere,
  the national grids in their region).

## Consequences

A wizard-written far land has the hand-written ones' layout.
