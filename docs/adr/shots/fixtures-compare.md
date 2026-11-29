# Fixture runs are compared image by image against the base's own rerun, and a scene's suspected pass is the earliest buffer that changed

- Status: accepted
- Code: `tools/shots/src/fixtures.rs` (`compare`, `Metrics`, `ssim`, `suspect`, `STAGES`); `tools/xtask/src/ab/mod.rs` (`compare_fixtures`, the `fixtures` run)
- Issues: APE-340, APE-339

## Context

Two `drive fixtures` runs give, per scene, the picture and its
diagnostic buffers, each with its SHA-256. On one machine they agree bit
for bit; across drivers or GPUs, or with a shader whose rounding varies,
they may not, and a regression check must not cry wolf on that.

## Decision

- **Identical** files (same SHA-256) need no decoding.
- **Metrics** for the rest, on 8-bit RGB: mean and largest absolute
  difference, the share of pixels off by more than 2 of 255 (the
  threshold), PSNR over all channels, and SSIM on luma in 8 x 8 blocks
  (the usual constants, K1 0.01 and K2 0.03): enough to tell a shift of
  a few pixels from a change of tone.
- **Noise.** The base is run twice (`--twice`); the second run is the
  noise floor. An image is within the noise when its changed share and
  mean difference are at most twice the base's own, plus floors of
  0.05 % of pixels and 0.02 of 255 (one or two pixels of rounding with
  no rerun to compare). Without a noise run the floors alone decide.
- **Evidence.** Each image that moved gets base | now | heat map (the
  heat ramp white at 64 of 255, its bounding box outlined) and a mask of
  the changed pixels, and `report.md` / `report.json` list them.
- **Suspected pass.** The buffers follow the frame's dependencies:
  depth (geometry, the camera), object (the draw list), normals, albedo,
  material (the scene pass's inputs), shadow (the shadow map), occlusion
  (the AO pass), beauty (lighting and post). A change upstream shows in
  everything after it, so the earliest buffer that changed names the
  suspect; beauty alone points at lighting and post. A sequence's
  frames (`frame_NN`, APE-496) are compared like any buffer; when only
  they changed and none of the scene's stills, the suspect is `frames`:
  something with a history or a clock, or the camera's path.
- `cargo xtask ab BASE fixtures[:NAMES]` runs `drive fixtures --twice`
  on both sides and this comparison with the base's second run as the
  noise, and lists the images and suspects in `ab.md`.

## Consequences

- A deliberate change (sun visibility capped at 0.6) shows as beauty
  and shadow changed in every scene, depth, normals, albedo, material,
  occlusion and object identical, suspected pass: shadow.
- The suspect is a lead, not a proof: a change in one pass that only
  shows downstream (a shadow bias moving AO) is named by where it first
  shows.
- The floors and the factor of two are first estimates, to revisit when
  a run on another driver shows what its rounding moves.
