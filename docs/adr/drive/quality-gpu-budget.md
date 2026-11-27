# The GPU may take half a 240 Hz frame at the 99th percentile, split into per-pass shares

- Status: accepted
- Code: `tools/drive/src/quality.rs` (`TARGET_HZ`, `GPU_SHARE`, `PASS_SHARES`, `Budget::check`, `Quality::preset`)
- Issues: APE-110, APE-132, APE-453

## Context

The rig runs at 240 Hz. The image must never be more than one refresh
behind the physics, whatever display a run happens to be on.

## Decision

- The budget is for the rig's refresh rate, `TARGET_HZ` = 240 Hz: a frame
  lasts 4.17 ms and the GPU may take half of it (`GPU_SHARE`) at the 99th
  percentile, so a frame that starts late or a busier view still makes the
  vblank.

```text
budget = GPU_SHARE / TARGET_HZ = 0.5 / 240 s = 2.083 ms (p99)
```

- Each pass has its share of that, checked on its mean, so a pass that
  grows shows by name before the whole frame runs over:

```text
shadows 0.14, mirrors 0.06, scene 0.45, effects 0.09,
depth 0.03, ao 0.06, ssr 0.05, post 0.12   (sum 1)
```

  The reflections' share came out of the mirrors' and the AO's, which used
  about a third and three quarters of theirs (APE-110). The depth pass
  (the half-resolution copy the AO and reflections read, and the 4x MSAA
  scene made readable) measured 0.040 ms of the AO's 0.138 ms on high at
  5760x1080 (APE-132). It gets 0.03 (0.063 ms): 0.02 from the AO's share
  (0.125 ms left, 0.098 used) and 0.01 from the shadows', which used two
  thirds of theirs (0.199 of 0.312 ms on high).
- Both are over the frames shown: `--shots`' screenshot frames (drawn from
  their own camera, copied out, never presented) are reported apart
  (APE-132).
- The presets trade MSAA, shadow map size, AO, wet reflections, texture
  filtering and level-of-detail distances. Shadows stay on at every level:
  a car's shadow under it is how the eye judges where it meets the track.
  2x MSAA is the least: without it the barriers and kerbs crawl as the car
  moves.

## Consequences

A pass that needs more must take its share from another, with
measurements; `--gpu-budget` overrides the total for a run.

The budget test's passing sample is a Zandvoort frame from `drive bench`
(high, June sky, 5760x1080, 4x MSAA, APE-453): frame p99 1.368 ms (66 %),
pass means shadows 0.108, mirrors 0.075, scene 0.645, effects 0.027,
depth 0.039, AO 0.093, SSR 0, post 0.208 ms. The post pass is the
nearest its share there, at 83 %. The sample it replaced was taken at
Brands Hatch GP, since removed (p99 1.30 ms, post 0.108 ms).
