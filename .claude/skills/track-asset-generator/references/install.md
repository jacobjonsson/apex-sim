# Install and verify

Requirements: Python >= 3.10 for the CLI (standard library). The
geometry needs numpy: if the running Python has none, the CLI re-runs
itself under `$TRACK_GEN_PYTHON` or Blender's bundled Python (Blender >=
4.2, found via `TRACK_GEN_BLENDER`, `VEHICLE_GEN_BLENDER`, `BLENDER`,
`PATH` or the default install folders). No pip installs. Optional: cargo
and this repository (`reconstruct`, `sim-check`), Blender (FBX/DAE
import), OpenImageIO (in Blender's Python; JPEG reference images).

Claude Code: the project skill `.claude/skills/track-asset-generator/` is
discovered automatically. Codex: `.agents/skills/track-asset-generator/SKILL.md`
points here. Standalone copies:

```bash
python .claude/skills/track-asset-generator/scripts/install.py --target claude-user|claude-project|codex-user|codex-project [--dest DIR] [--force] [--dry-run]
```

Verify:

```bash
TG="python .claude/skills/track-asset-generator/scripts/track_gen.py"
$TG doctor
$TG generate .claude/skills/track-asset-generator/assets/examples/fictional_gp/track.json --quality draft
$TG test -v        # unit and pipeline tests, under the numpy interpreter
```

`TRACK_GEN_TEST_DIR` keeps the tests' work directories. Tests needing
cargo (apex-sim), the raw Spa data (`data/raw/spa` of the main checkout)
or cached network answers skip when those are absent.
