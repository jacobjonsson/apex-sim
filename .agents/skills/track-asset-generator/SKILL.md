---
name: track-asset-generator
description: Generate, reconstruct, import, validate and export racing circuits headlessly - original circuits from a JSON spec, real circuits from a name (public LiDAR and OpenStreetMap via track-import, licences recorded), existing GLB/glTF/OBJ/FBX assets - with a physics surface separate from tiled visual GLB LODs, collision, metadata, apex-sim track files, renders, validation and provenance. Use when asked to create, rebuild, import, check or export a race track.
---

# track-asset-generator (Codex entry)

This repository keeps one copy of the skill, at
`.claude/skills/track-asset-generator/` (paths below are from the
repository root). Read `.claude/skills/track-asset-generator/SKILL.md`
and follow it; its `references/` hold the details.

```bash
TG="python .claude/skills/track-asset-generator/scripts/track_gen.py"
$TG doctor
$TG generate .claude/skills/track-asset-generator/assets/examples/fictional_gp/track.json
```

To install a standalone copy for Codex elsewhere:
`python .claude/skills/track-asset-generator/scripts/install.py --target codex-user`.
