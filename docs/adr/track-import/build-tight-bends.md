# The width is capped where a bend would fold the track's inside

- Status: accepted
- Code: `tools/track-import/src/build.rs` (`fit_tight_bends`, `build`, `BEND_SHARE`, `BEND_ROOM`, `BEND_REACH`, `BEND_EASE`, `FOLD_TRIES`)
- Issues: APE-417, APE-422, APE-423

## Context

`apex_track` refuses a track whose inside (half the width and a kerb's
strip) reaches past 0.9 of the way to where its cross-section would meet
a neighbouring one's (on a round bend, the radius; APE-423,
`track/bends-fold-limits.md`): the mesh would fold.
That happens at a hairpin whose outer edge the search cannot find (a
painted line, then paved run-off: Magny-Cours' Adelaide, APE-417). The
centre is then set half the typical width from the inner edge while the
width follows the wider neighbours, so the inside overhangs the kerb.

## Decision

Where the inside would pass `BEND_SHARE` (0.85) of the radius, keeping
`BEND_ROOM` for a kerb's strip, the width is capped over `BEND_REACH`
stations either side of the tightest point and eased in; elsewhere the
widths are left exactly as they are. The margin under 0.9 covers
`apex_track`'s own curvature from the 4 m knots, and the kerbs (0.75
under the 0.8 of the radius `apex_track` held before APE-423).

Where every station over the cap is set by hand edges and the track can
fan the inside round the bend (`track/bends-fan-inside.md`, APE-479),
the hand width is kept and nothing is capped. Otherwise the cap holds
where a hand-drawn edge sets the width too: the track must load. There
the inside gives way first and the hand line is kept. For a
round bend the inside giving way by x moves the centre out by x / 2 and
the cap by `BEND_SHARE` x / 2 per side, so

```text
x = (wide - capped) / (1 + BEND_SHARE)
```

The centre moves out, which eases the bend, so the cap is worked out
again on the new centre, up to `FOLD_TRIES` (4) times; what is left is
capped on both sides (APE-422: Adelaide with its outer edge drawn).
Stations say `bend`, or `fold` where hand edges set the width.

## Consequences

A hairpin's built width can be under the real one where its outer edge
is not found; drawing that edge by hand moves the centreline out instead.
