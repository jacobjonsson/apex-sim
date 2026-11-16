# Install and verify

## Requirements

- Blender >= 4.2 (developed and tested with 5.3 on Windows 11). Found
  through `VEHICLE_GEN_BLENDER`, `BLENDER`, `PATH`, or the default
  install folders. Its bundled Python and numpy do all the geometry,
  rendering and image work.
- Python >= 3.10 for the CLI (standard library only).
- Optional: `jsonschema` (replaces the built-in schema validator). Not
  used: OpenCV, trimesh, Open3D, CadQuery, COLMAP / OpenMVS (see
  limitations.md for why and when they would come in).
- A GPU helps EEVEE renders; Workbench silhouettes and everything else
  run on any machine that runs Blender in background mode.

## Claude Code

Project skill (this repository): `.claude/skills/vehicle-asset-generator/`
is discovered automatically; ask for a race car model or invoke
`/vehicle-asset-generator`.

Elsewhere:

```bash
python .claude/skills/vehicle-asset-generator/scripts/install.py --target claude-user      # ~/.claude/skills
python .claude/skills/vehicle-asset-generator/scripts/install.py --target claude-project --dest /path/to/repo
```

## Codex

Codex reads `SKILL.md` files from `.agents/skills/<name>/` in every
directory from the working directory up to the repository root, and from
`$HOME/.agents/skills/`. This repository has
`.agents/skills/vehicle-asset-generator/SKILL.md`, a pointer to the
skill here (one copy of the code). To install a full copy:

```bash
python .claude/skills/vehicle-asset-generator/scripts/install.py --target codex-user       # ~/.agents/skills
python .claude/skills/vehicle-asset-generator/scripts/install.py --target codex-project --dest /path/to/repo
```

`install.py` copies `SKILL.md`, `scripts/`, `references/`, `assets/` and
`tests/`, skipping caches; `--dry-run` lists what it would write;
existing installs are replaced only with `--force`.

## Verify

```bash
VG="python <skill>/scripts/vehicle_gen.py"
$VG doctor                                                     # exit 0: Blender found
$VG build <skill>/assets/examples/gt3_fictional/vehicle.json   # about 30 s; exit 0, report passed
python -m unittest discover -s <skill>/tests                   # 35 tests, about 2 minutes
```

Set `VEHICLE_GEN_TEST_DIR` to keep the tests' work directories (default:
the system temp folder). Tests that need Blender skip when it is absent;
the spec, CLI-error and GLB-reader tests run without it.
