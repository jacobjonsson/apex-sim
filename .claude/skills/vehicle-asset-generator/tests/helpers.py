"""Shared test helpers: run the CLI as an agent would (subprocess, JSON
out, exit code) and find Blender."""

import json
import os
import subprocess
import sys
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
SKILL = os.path.dirname(HERE)
SCRIPTS = os.path.join(SKILL, "scripts")
CLI = os.path.join(SCRIPTS, "vehicle_gen.py")
EXAMPLE = os.path.join(SKILL, "assets", "examples", "gt3_fictional", "vehicle.json")
sys.path.insert(0, SCRIPTS)

from vgen import blender, spec  # noqa: E402


def run(*args, timeout=1800):
    """Run vehicle-gen; returns (exit code, parsed JSON, stderr)."""
    p = subprocess.run([sys.executable, CLI, *map(str, args)], capture_output=True, text=True, timeout=timeout,
                       env=dict(os.environ, PYTHONUTF8="1"))
    try:
        out = json.loads(p.stdout)
    except json.JSONDecodeError:
        out = {"raw_stdout": p.stdout}
    return p.returncode, out, p.stderr


def have_blender():
    try:
        blender.find()
        return True
    except blender.BlenderMissing:
        return False


def tmpdir(prefix):
    base = os.environ.get("VEHICLE_GEN_TEST_DIR") or tempfile.gettempdir()
    os.makedirs(base, exist_ok=True)
    return tempfile.mkdtemp(prefix=prefix, dir=base)


def write_spec(path, data):
    with open(path, "w", encoding="utf-8") as f:
        json.dump(data, f, indent=1)
    return path


def example_full():
    """The example merged over its template (every field present)."""
    return spec.merged(spec.load_file(EXAMPLE))
