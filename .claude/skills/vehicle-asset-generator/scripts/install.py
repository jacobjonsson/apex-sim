#!/usr/bin/env python3
"""Install the vehicle-asset-generator skill for Claude Code or Codex.

    python install.py --target claude-user|claude-project|codex-user|codex-project [--dest DIR] [--force] [--dry-run]

claude-user     ~/.claude/skills/vehicle-asset-generator
claude-project  <dest>/.claude/skills/vehicle-asset-generator
codex-user      ~/.agents/skills/vehicle-asset-generator
codex-project   <dest>/.agents/skills/vehicle-asset-generator

Copies SKILL.md, scripts/, references/, assets/ and tests/ (no caches).
Standard library only. Prints JSON.
"""

import argparse
import json
import os
import shutil
import sys

NAME = "vehicle-asset-generator"
SRC = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
PARTS = ["SKILL.md", "scripts", "references", "assets", "tests"]


def target_dir(target, dest):
    home = os.path.expanduser("~")
    base = {
        "claude-user": os.path.join(home, ".claude", "skills"),
        "claude-project": os.path.join(dest or os.getcwd(), ".claude", "skills"),
        "codex-user": os.path.join(home, ".agents", "skills"),
        "codex-project": os.path.join(dest or os.getcwd(), ".agents", "skills"),
    }[target]
    return os.path.join(base, NAME)


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    p.add_argument("--target", required=True, choices=["claude-user", "claude-project", "codex-user", "codex-project"])
    p.add_argument("--dest", help="repository root for *-project targets (default: current directory)")
    p.add_argument("--force", action="store_true", help="replace an existing install")
    p.add_argument("--dry-run", action="store_true")
    a = p.parse_args(argv)
    out = target_dir(a.target, a.dest)
    if os.path.abspath(out) == SRC:
        print(json.dumps({"ok": True, "installed": out, "note": "already the source"}))
        return 0
    files = []
    for part in PARTS:
        src = os.path.join(SRC, part)
        if os.path.isfile(src):
            files.append(part)
            continue
        for root, dirs, names in os.walk(src):
            dirs[:] = [d for d in dirs if d != "__pycache__"]
            for n in names:
                if not n.endswith(".pyc"):
                    files.append(os.path.relpath(os.path.join(root, n), SRC))
    if a.dry_run:
        print(json.dumps({"ok": True, "would_install": out, "files": len(files)}, indent=1))
        return 0
    if os.path.exists(out):
        if not a.force:
            print(json.dumps({"ok": False, "error": f"{out} exists (use --force to replace)"}))
            return 2
        shutil.rmtree(out)
    for f in files:
        dst = os.path.join(out, f)
        os.makedirs(os.path.dirname(dst), exist_ok=True)
        shutil.copy2(os.path.join(SRC, f), dst)
    print(json.dumps({"ok": True, "installed": out, "files": len(files),
                      "verify": f"python {os.path.join(out, 'scripts', 'vehicle_gen.py')} doctor"}, indent=1))
    return 0


if __name__ == "__main__":
    sys.exit(main())
