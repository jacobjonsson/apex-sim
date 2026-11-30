# The drawn car is built once in a ground frame at one level of detail, sized from the car file, and prepared off the render thread

- Status: accepted
- Code: `tools/drive/src/car_model.rs` (`CarModel`, `Parts`, `CarMeshes::prepare`, `CarMeshes::upload`, `CarMeshes::instances`, `BLUR_FROM`, `HELMET`, `helmet_trim`), `tools/drive/src/cockpit.rs`, `tools/drive/src/arms.rs`, `data/visual/bodies/ff1600.toml`
- Issues: APE-25, APE-183, APE-386, APE-388

## Context

The renderer draws a procedural Formula Ford 1600-class single-seater (original design, no real logos) from the car file. It is posed every frame from a physics snapshot, but nothing here may feed back into physics.

## Decision

- **Sizes from the car definition**: axle positions (wheelbase and CG), tracks, tire sizes (and the 13 in rims they give), the loaded radius at static load (the wheel centre's height at ride height), the wishbones from the suspension linkage (`apex_vehicle::suspension`), the caster. The bodywork's own shape is drawn to fit inside those, from the car's body file (`body-data.md`).
- **Ground frame**: everything (car, cockpit, arms) is built once in body axes (x forward, y left, z up) with the origin on the ground under the CG at design ride height. Each frame `instances` poses the parts from a `Snapshot`: the body with the car, each wheel from its travel, camber, steer and spin, the suspension links between body pivots and the moving uprights.
- **One level of detail**: the coarser levels that drew a field of cars from 15 and 60 m went with the field (APE-386, APE-388). The one car is seen from the cockpit, the chase camera, or a TV camera zoomed to keep it the same size in the picture, never small.
- **Spoke blur**: a wheel turning more than `BLUR_FROM` (0.12 rad) in a frame draws its spokes as a blur, a disc in their plane as opaque as the spokes cover it over the frame: at 240 Hz that is from about 8 m/s, where they no longer look still and soon strobe.
- **Helmet and eye**: the cockpit camera (`cockpit::EYE`, x -0.35, 0.85 m up in the cockpit frame; a body moves both by its `[driver] at`) sits inside the helmet (centre (-0.40, 0, 0.84), radius 0.125 m); all its faces turn away from the eye there and are culled. The visor's seal and peak (`helmet_trim`, a mesh of its own) are tubes a few mm thick only 5 to 10 cm from the eye, which drew a hard, faceted bar across the wheel and its display; they keep only the faces that turn away from every eye the head model can move to (`head::MAX_OFFSET` each way), so they show from outside and never from inside, as a real eyeport edge, out of focus that close, does not.
- **Roll hoop**: the FF1600's (its body file) top (1.02 m) clears the helmet's top by more than 5 cm: 2.5 cm of tube above the helmet would fail scrutineering.
- **Threads**: `CarMeshes::prepare` makes the meshes and packs them into one GPU buffer on any thread (a front end's worker); `CarMeshes::upload` on the render thread only hands out their ids in the same order: no upload, no wait.

## Consequences

The eye and the helmet are tied: moving either needs the culling to still hold. A car file's sizes change the drawn car with no code change.
