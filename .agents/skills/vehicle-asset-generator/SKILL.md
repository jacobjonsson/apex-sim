---
name: vehicle-asset-generator
description: Generate, reconstruct, validate and export racing-car 3D models (GT3 first; GT4 too) headlessly in Blender from a versioned JSON spec, with named components, PBR materials, a stable livery UV layout, LODs, collision, renders, validators, a reference-fitting loop and glTF/GLB export. Use when asked to create, modify, check or export a race car model, fit one to reference images, or make LODs or liveries for one.
---

# vehicle-asset-generator (Codex entry)

This repository keeps one copy of the skill, at
`.claude/skills/vehicle-asset-generator/` (paths below are from the
repository root). Read `.claude/skills/vehicle-asset-generator/SKILL.md`
and follow it; its `references/` hold the details.

```bash
VG="python .claude/skills/vehicle-asset-generator/scripts/vehicle_gen.py"
$VG doctor
$VG build .claude/skills/vehicle-asset-generator/assets/examples/gt3_fictional/vehicle.json
```

To install a standalone copy for Codex elsewhere:
`python .claude/skills/vehicle-asset-generator/scripts/install.py --target codex-user`.
