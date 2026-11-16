"""Shared test helpers: run the CLI as an agent would (subprocess, JSON
out, exit code), temporary work directories, and what is installed."""

import json
import os
import shutil
import subprocess
import sys
import tempfile
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
SKILL = os.path.dirname(HERE)
SCRIPTS = os.path.join(SKILL, "scripts")
CLI = os.path.join(SCRIPTS, "track_gen.py")
EXAMPLE = os.path.join(SKILL, "assets", "examples", "fictional_gp", "track.json")
sys.path.insert(0, SCRIPTS)

try:
    import numpy  # noqa: F401
    HAVE_NUMPY = True
except ImportError:
    HAVE_NUMPY = False

from tgen import runtime  # noqa: E402


def needs_numpy(cls):
    return unittest.skipUnless(HAVE_NUMPY, "run under numpy: `track_gen.py test`")(cls)


def run(*args, timeout=3600):
    """Run track-gen; returns (exit code, parsed JSON, stderr)."""
    p = subprocess.run([sys.executable, CLI, *map(str, args)], capture_output=True, text=True, timeout=timeout,
                       env=dict(os.environ, PYTHONUTF8="1"))
    try:
        out = json.loads(p.stdout)
    except json.JSONDecodeError:
        out = {"raw_stdout": p.stdout[-2000:]}
    return p.returncode, out, p.stderr


def tmpdir(prefix):
    base = os.environ.get("TRACK_GEN_TEST_DIR") or tempfile.gettempdir()
    os.makedirs(base, exist_ok=True)
    return tempfile.mkdtemp(prefix=prefix, dir=base)


def cleanup(path):
    if not os.environ.get("TRACK_GEN_TEST_DIR"):
        shutil.rmtree(path, ignore_errors=True)


def have_cargo():
    return bool(runtime.cargo() and runtime.repo_root())


def spa_raw():
    root = runtime.repo_root()
    if not root:
        return None
    main = runtime.main_checkout(root)
    d = os.path.join(main, "data", "raw", "spa")
    return d if os.path.isfile(os.path.join(d, "dtm_2m.tif")) else None
