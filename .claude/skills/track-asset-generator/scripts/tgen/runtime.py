"""Where things are: the skill, the repository, a Python with numpy,
Blender, cargo. Standard library only (imported before numpy is known
to exist)."""

import glob
import os
import shutil
import subprocess
import sys

SKILL_DIR = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
SCRIPTS_DIR = os.path.join(SKILL_DIR, "scripts")
ASSETS_DIR = os.path.join(SKILL_DIR, "assets")
SCHEMA_DIR = os.path.join(ASSETS_DIR, "schema")
VERSION = "0.1.0"
PACKAGE_SCHEMA_VERSION = "1.0"
SPEC_VERSION = "1.0"


def repo_root(start=None):
    """The apex-sim checkout this skill lives in (or runs from): the first
    parent with Cargo.toml and data/tracks. None outside one."""
    for base in [start or os.getcwd(), SKILL_DIR]:
        d = os.path.abspath(base)
        while True:
            if os.path.isfile(os.path.join(d, "Cargo.toml")) and os.path.isdir(os.path.join(d, "data", "tracks")):
                return d
            parent = os.path.dirname(d)
            if parent == d:
                break
            d = parent
    return None


def main_checkout(root):
    """The main checkout of a git worktree (where the git-ignored data/raw
    usually lives), or root itself."""
    if not root:
        return None
    try:
        out = subprocess.run(["git", "rev-parse", "--path-format=absolute", "--git-common-dir"], cwd=root,
                             capture_output=True, text=True, timeout=20).stdout.strip()
        if out:
            return os.path.dirname(out)
    except (OSError, subprocess.SubprocessError):
        pass
    return root


def default_out(*parts):
    root = repo_root()
    base = os.path.join(root, "out", "track-gen") if root else os.path.join(os.getcwd(), "track-gen-out")
    return os.path.join(base, *parts)


def cache_dir():
    d = os.environ.get("TRACK_GEN_CACHE")
    if not d:
        root = repo_root()
        d = os.path.join(root, "out", "track-gen", "_cache") if root else os.path.join(os.path.expanduser("~"), ".cache", "track-gen")
    os.makedirs(d, exist_ok=True)
    return d


def blender_candidates():
    for env in ("TRACK_GEN_BLENDER", "VEHICLE_GEN_BLENDER", "BLENDER"):
        if os.environ.get(env):
            yield os.environ[env]
    w = shutil.which("blender")
    if w:
        yield w
    if sys.platform == "win32":
        pats = [r"C:\Program Files\Blender Foundation\Blender *\blender.exe",
                os.path.expandvars(r"%LOCALAPPDATA%\Programs\Blender Foundation\Blender *\blender.exe")]
    elif sys.platform == "darwin":
        pats = ["/Applications/Blender.app/Contents/MacOS/Blender"]
    else:
        pats = ["/usr/bin/blender", "/snap/bin/blender", os.path.expanduser("~/blender*/blender")]
    found = []
    for p in pats:
        found += glob.glob(p)
    yield from sorted(found, reverse=True)


def blender():
    for c in blender_candidates():
        if c and os.path.isfile(c):
            return c
    return None


def numpy_python():
    """An interpreter that imports numpy: $TRACK_GEN_PYTHON, or Blender's
    bundled Python."""
    env = os.environ.get("TRACK_GEN_PYTHON")
    if env and os.path.isfile(env):
        return env
    exe = blender()
    if not exe:
        return None
    base = os.path.dirname(exe)
    if sys.platform == "darwin":
        base = os.path.join(os.path.dirname(base), "Resources")
    pat = os.path.join(base, "*", "python", "bin", "python*.exe" if sys.platform == "win32" else "python3*")
    for p in sorted(glob.glob(pat), reverse=True):
        name = os.path.basename(p)
        if os.path.isfile(p) and not name.endswith((".dll", ".so", "-config")) and (sys.platform == "win32" or os.access(p, os.X_OK)):
            return p
    return None


def cargo():
    return shutil.which("cargo")
