# Reconstruction from references

What exists: silhouette comparison against orthographic references
(drawings, blueprints, side / top / front photographs taken from far
away), automatic station repair from those comparisons, camera
calibration from landmarks for perspective photos, and comparison
(metrics, diff images) through a calibrated camera. What does not:
photogrammetry (COLMAP / OpenMVS are not used), learned segmentation,
automatic landmark detection, automatic repair from perspective photos.

## Workflow

1. **Dimensions first.** Put every number you can source into the spec
   as `measured` with `tolerance` and `reference` (wheelbase, track,
   length, width, height, tire sizes). Estimate the rest as `inferred`
   with a note. These are never changed by the loop.
2. **Initial shape.** Start from the class template; set panel lines and
   greenhouse by eye from the side view.
3. **References.** In the spec (`references.images`) or a JSON file
   (`{"images": [...]}`, paths relative to the file):

   ```json
   {"path": "refs/side.png", "view": "left", "kind": "orthographic",
    "frame": [-2.6, -0.05, 2.6, 1.45], "background": "auto", "weight": 1.0}
   ```

   - `view`: left (seen from +y, nose to the left), right, front, rear,
     top (nose to the right, left side up).
   - `frame`: the world rectangle the image covers, [a0, b0, a1, b1] in
     metres along the view's horizontal and vertical axes (left: a = -x,
     b = z; right: a = x; front: a = y; rear: a = -y; top: a = x, b = y).
     With a frame the comparison is metric. Without one the reference is
     auto-aligned to the model: scaled by the horizontal extent and set
     on the ground line, which means it cannot check the length.
   - Masks: the image's alpha if it has one, else everything differing
     from the border colour (holes filled), or an explicit `mask` image
     (white = car). For cluttered photos make the mask yourself.
4. `vehicle-gen compare WORKDIR --references refs.json`: IoU, missing and
   extra pixels, a diff image per reference (green both, red missing
   from the model, blue extra), suggested station edits, conflicts.
5. `vehicle-gen refine WORKDIR --references refs.json [--iterations 6
   --budget-seconds 900 --target-iou 0.97 --tolerance 0.015]`. Each
   iteration builds the current spec (draft), renders silhouettes in the
   references' frames, measures per-column edges and edits stations:

   | View | Edge | Edits |
   |---|---|---|
   | left / right | top edge | `top` (or `belt` where the fenders are higher than the hood) |
   | left / right | bottom edge | `floor_rise` (wheels, splitter, diffuser columns excluded) |
   | top | half width | `hw` (mirror and wing columns excluded) |
   | front / rear | greenhouse half width (0.80-0.96 of height) | `top_hw`, `c5y` in the greenhouse stations |

   Edits are damped (0.8), clamped (0.05 of a fraction per step) and made
   consistent (zmax < belt, top_hw < c5y < hw - sh_in). The loop stops
   when IoU >= target and the largest edge error <= tolerance
   (`converged`), after two iterations without improvement
   (`stagnated`), with no actionable edit, or when the iteration or time
   budget runs out. The best iteration's spec is kept
   (`refine/best_spec.json`); `refine/history.json` records every
   iteration's metrics, conflicts and changes.
6. Rebuild from `best_spec.json`, validate, and report what was checked.

A reference that disagrees with a dimension (a roof above the spec
height, a body wider than the spec width) is listed as a conflict and
not absorbed into the shape: decide which is right.

Measured on synthetic references (a car with roof -35 mm, front fenders
+30 mm and waist -30 mm vs the template, side + top + front silhouettes,
draft preset): IoU 0.988 -> 0.999, edge error 45 -> 5 mm in three
iterations, 20 s; the perturbed station values recovered to within
0.004 of a fraction (about 5 mm). Tested in `tests/test_pipeline.py`.

## Photos and camera calibration

`vehicle-gen calibrate SPEC --landmarks lm.json` with

```json
{"size": [1920, 1080], "pixels": {"wheel_center_FL": [812, 640], "contact_FL": [815, 742], "...": []},
 "world": {"mirror_tip_L": [0.45, 1.17, 0.95]}}
```

Built-in landmark names come from the spec: `wheel_center_XX`,
`contact_XX`, `wheel_top_XX` for FL, FR, RL, RR. Add your own in
`world` or `references.landmarks`. At least six, not all on one plane;
spread them over the image. The DLT solve (Hartley-normalised, RQ
decomposition) returns the camera location, look-at point, lens on a
36 mm sensor, principal-point shift and the RMS reprojection error. On
synthetic landmarks with 0.5 px noise: position within 2-8 cm, lens
within 1 %.

Put the result in the reference's `camera` (`location`, `look_at`,
`lens_mm`) and `compare` renders the model's silhouette through it.
Perspective references give metrics and diff images; they do not drive
automatic edits (yet).

## Uncertainty

- Report which views were compared and how each was aligned (frame or
  auto). A side view says nothing about widths; a front view little
  about lengths.
- IoU near 1 means silhouettes agree at the image's resolution (one
  pixel is `pixel_size_m` in the comparison record), not that the 3D
  surface between the silhouettes is right.
- Keep provenance honest: a value fitted from a reference is `inferred`,
  not `measured`.

## Optional multimodal review

`vehicle-gen review WORKDIR` writes `review_request.json` (renders,
checklist). An agent can read the images and record findings; or set
`VEHICLE_GEN_REVIEW_CMD` to a command that reads that JSON on stdin and
returns findings on stdout (any model or service you configure). Reviews
are advisory and never part of the quality gate.
