# Verify --perf previews the Nürburgring too, judged against the GPU budget only

- Status: accepted
- Code: `tools/xtask/src/main.rs` (`HILLY_TRACK`, the `hills` step)
- Issues: APE-420

## Context

Verify's previews and perf gate run at Zandvoort, flat dunes with a
small far land. The Nürburgring's far land (Copernicus GLO-30, 12 x 12 km
of wooded hills, APE-418) draws far more in the mirrors and the scene: on
2026-11-19 its mirrors pass averaged 0.128 ms against the 0.125 ms
budget, and nothing caught it. Culling the grass in 128 m tiles (APE-478)
brought it to 0.074 ms (0.073 at high quality on triple screens), but a
later far-land or scenery change could push it back unseen.

## Decision

- With `--perf`, a `hills` step runs `drive preview 10 --track
  nurburgring_gp`. The preview fails when a pass is over its share of
  the 240 Hz frame (`tools/drive/src/quality.rs`), so the step fails too.
- It is judged against the budget only, not against a machine baseline:
  the perf gate's baseline and tolerances are kept for Zandvoort, and a
  second baseline would double what an approval has to read for a check
  that only guards a ceiling.
- `--track` does not move it: the step exists to look at a second,
  hilly track.

## Consequences

`verify --perf` takes about 15 s more. A pass creeping up at the
Nürburgring shows in the step's line (frame p99, mirrors, scene) long
before it fails; a change in the far land that only costs time is not
flagged until it crosses the budget.
