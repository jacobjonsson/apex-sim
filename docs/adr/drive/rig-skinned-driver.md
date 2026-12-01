# The sim's driver has skinned arms and gloves on a skeleton the arms' IK drives, built from Blender's CC0 human base meshes

- Status: accepted
- Code: `tools/drive/src/rig.rs` (`Rig::load`, `Rig::pose`, `close`, `BOUNDS`, `KNUCKLE_FLEX`), `tools/drive/src/car_model.rs` (`CarMeshes::pose_driver`, `DriverRig`), `tools/drive/src/arms.rs` (`ArmSize`, `pose_sized`), `tools/blender/driver_rig.py`, `data/visual/driver_arms.glb`, `crates/anim`
- Issues: GitHub issue 9 (phase 4)

## Context

The driver's arms were rigid pieces (a tube, a sleeve and a glove a side) the arms' IK placed; nothing bent at the elbow, wrist or fingers. With skinned meshes in the renderer (`docs/adr/render/skin-gpu-compute.md`) and a skeleton crate (`apex-anim`), the arms can be one bending surface on a skeleton. The model must be committable (the repository is public), so it is built from a CC0 source by a script.

## Decision

- **The model** (`tools/blender/driver_rig.py`, from Blender Studio's Human Base Meshes v1.4.1, CC0, kept in `data/raw/models/human_base_meshes`, gitignored; the output `data/visual/driver_arms.glb`, 0.6 MB, committed and built into the binary):
  - a **suit sleeve** a side from the realistic male body's arm (its first multiresolution level): the faces within 85 mm of the shoulder-elbow-wrist bone line, outboard of 125 mm from the body's middle, ending 35 mm before the wrist; let out 6 mm for the suit's looseness, tucked 3 mm where it ends inside the glove's cuff; reduced to 1800 triangles;
  - a **glove** a side from the separate realistic hand (spread fingers, a right hand, mirrored for the left), its wrist (its narrowest section, z 0.345) put on the body's wrist with its fingers along the body's hand and its palm toward the thigh, scaled to 92 % of the body's hand length; a gauntlet cuff flared 8 mm plus 10 mm over its 75 mm above the wrist, over the sleeve's end; thickened 1.5 mm; reduced to 5200 triangles;
  - **joints**: shoulder, elbow and wrist on the body's arm (the wrist the arm's narrowest section, the elbow the narrow section between upper arm and forearm, both in anthropometric proportion), the fingers' joints along each finger's axis (PCA of its free part) at 49 : 30 : 21 of its length from the knuckle, the thumb's from its base along its own axis; 18 bones a side (upper arm, forearm, hand, three a finger and the thumb); weighted by Blender's automatic (heat) weights, four influences a vertex; the whole scaled 1.12 (an upper arm of 0.30 m, as the arms' IK had).
- **Lengths come from the rig** (`ArmSize`: upper arm 0.299 m, forearm 0.221 m, wrist to grip 0.104 m), and the arms' IK runs with them (`arms::pose_sized`); its rules (wrist roll, elbow tuck, no popping) are unchanged.
- **Retargeting each frame** (`Rig::pose`): the upper arm's bone turns from its rest direction to the IK's shoulder-to-elbow, keeping the elbow's hinge (rest: across the upper arm and the rig's forward, -y; posed: across upper arm and forearm) as its second axis; the forearm likewise to elbow-to-wrist; the hand's bone is placed so its **grip frame** coincides with the IK's hand frame at the grip. The skinning transforms (world times inverse bind) pose all four meshes as one `SkinPose`, dual-quaternion blended so the wrist keeps its volume when the hand rolls.
- **The grip frame** (per side, at load, for the car's grip thickness): the grip's axis along the knuckles (pinky to index), its centre where a 45 deg bend of the knuckles (`KNUCKLE_FLEX`) puts the middle of the proximal phalanx on the grip (distance `hypot(r + tube, l / 2)` from the knuckles, at `45 deg + atan2(r + tube, l / 2)` from the hand's axis toward the palm, `r` a finger's radius, `l` the middle finger's proximal phalanx); the wrist to that centre is `ArmSize::hand`. A bar under the knuckles (the first try) is touched by the straight finger, so the curl never starts.
- **The fingers close on each car's grip at load** (`close`, `apex_anim::curl`): each phalanx turns at its joint, about the axis across the finger and its palm, until it first touches the grip (a cylinder of the car's grip radius plus the phalanx's), at most 110 deg; the thumb's three bones the same way toward the grip's side across from the fingers (at most 40, 70 and 80 deg). Every finger bone ends within 12 mm of the grip; on the F4's grips the knuckles bend 62 to 97 deg, the middle joints 53 to 110.
- **Culling**: each skinned mesh's bounds follow its pose (the renderer unions per-joint spheres; `BOUNDS`, a 0.6 m sphere round shoulders and wheel offset by the driver's seat, is only the first frame's).
- The rigid pieces stay as the fallback where a model brings its own driver; `CarMeshes::pose_driver` returns no pose then.

## Consequences

Bench: triangles -0.7 %, draws +0.7 % against the saved baseline (inside the gate); timings within noise against main (`cargo xtask ab main bench --repeats 3`). The sleeve and glove are plain colours, not the livery's suit print yet (phase 5); the procedural torso and shoulders remain (the sleeve's cut end lies inside them). The forearm has no twist bone: a hand's roll twists the wrist, which dual quaternions keep round.
