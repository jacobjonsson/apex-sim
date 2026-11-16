---
name: vehicle-asset-generator
description: Generate, reconstruct, validate and export racing-car 3D models (GT3 first; GT4 too) headlessly in Blender from a versioned JSON spec. Builds named body panels, glass, aero, wheels, brakes, suspension, cockpit, lights, PBR materials, a stable livery UV layout, LODs and collision, renders standard views, runs geometric/UV/export validators, refines the body against reference images, and writes glTF/GLB (plus apex-sim's [visual] model profile). Use when asked to create, modify, check or export a race car model, fit a car to reference photos or drawings, make LODs or liveries for one, or debug a generated vehicle asset.
---

# vehicle-asset-generator

Procedural racing vehicles from a spec, built in Blender without a UI.
Everything runs through one CLI; every command prints JSON on stdout and
exits 0 (ok), 1 (quality gate failed), 2 (bad spec/usage), 3 (no
Blender), 4 (Blender job failed: the JSON names the log), 5 (missing
prerequisite stage).

```bash
VG="python .claude/skills/vehicle-asset-generator/scripts/vehicle_gen.py"   # or scripts/vehicle-gen(.cmd)
$VG doctor                                   # Blender found? (needs >= 4.2; nothing else required)
$VG init --class gt3 --name "My GT3" --out my_gt3.json
$VG check my_gt3.json                        # schema + semantic checks, provenance summary (no Blender)
$VG build my_gt3.json [--preset draft|standard|high]   # generate, lods, render, export, validate
```

`build` writes `out/vehicle-gen/<id>/` (override with `--out`):
`renders/contact_sheet.png`, `validation/report.md` (+ `.json`),
`export/<id>_lod{0,1,2}.glb`, `<id>_collision.glb`, `<id>.apex.glb`,
`<id>.physics.json`, `livery_template.png`, `livery_layout.json`.
Stages are incremental: unchanged inputs are skipped (`--force` reruns).

## Workflows

**New fictional car.** `init`, edit the spec (dimensions, stations,
panel lines, aero, livery), `build --preset draft` while iterating, then
`build` at standard. Read the contact sheet and `report.md` after every
build (Read the PNG; do not trust the gate alone for looks, nor looks for
the gate). Exemplar: `assets/examples/gt3_fictional/vehicle.json`.

**Change an existing car.** Edit its spec, `build` again. Only stages
whose inputs changed rerun. Shape lives in `body.stations` (fractions of
height and half width per station u: -1 tail, 0 rear axle, 1 front axle,
2 nose); measured dimensions are enforced by the builder.

**Real car from references.** Put measured values in the spec with
`"source": "measured"` and their tolerance; never invent manufacturer
numbers (use `inferred` with a note). Add reference images, then
`compare` (metrics only) or `refine` (edits stations in a loop, keeps the
best, never changes dimensions). Photos need a camera: `calibrate` from
>= 6 landmark pixels. See `references/reconstruction.md`.

**Livery.** Paint on `export/livery_template.png` (layout `stable_v1`),
then `livery WORKDIR --image my.png`: geometry hashes are checked
unchanged and the GLBs are rewritten.

**Visual review (advisory).** `review WORKDIR` packages renders and a
checklist; look at the images yourself or set `VEHICLE_GEN_REVIEW_CMD`.
A review never passes or fails the gate.

## Commands

| Command | Does |
|---|---|
| `init`, `check`, `templates` | new spec from a class template; validate; list classes |
| `generate SPEC` | LOD0, collision, materials, UVs, livery into `build/scene.blend` + `manifest.json` |
| `lods DIR` | coarser levels rebuilt procedurally, decimated to ratio / budget |
| `render DIR [--views a,b] [--levels 0,1]` | EEVEE views, exact-frame silhouettes, contact sheet |
| `export DIR [--profiles gltf,apex]` | GLBs written, reopened and compared; stdlib GLB checks |
| `validate DIR` | all checks; `validation/report.{json,md}`; exit 1 on any error |
| `compare DIR --references F` / `refine DIR --references F` | silhouette metrics / repair loop |
| `calibrate SPEC --landmarks F` | camera from landmarks (DLT) |
| `livery DIR`, `inspect FILE.glb`, `review DIR`, `references-from DIR` | see above; `references-from` makes synthetic references |

## Rules

- Fix problems in the spec or the builder code, never by hand in Blender.
- A failed check names the component, the measured and expected value
  and a hint; act on it, rebuild, revalidate.
- Visual similarity is not geometric accuracy. Report what was measured,
  from which views, and what remains unverified.
- Physics values (mass, CG, aero coefficients) are metadata from the
  spec, never derived from the shape.
- Downloading reference data or textures needs the user's OK.

## References (read when needed)

- `references/spec-format.md`: every spec field, stations, provenance
- `references/modeling.md`: how each component is built, how to extend
- `references/reconstruction.md`: references, calibration, the refine loop
- `references/production.md`: UVs, liveries, materials, LODs, collision, export, engine integration
- `references/validation.md`: every check id and what to do about it
- `references/install.md`: Claude Code and Codex installation, verification, tests
- `references/limitations.md`: what is not supported yet, next steps
- `references/technology.md`: why Blender + numpy, what else was considered
