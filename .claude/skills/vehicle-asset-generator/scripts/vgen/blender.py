"""Find Blender and run a job in it headless.

Every Blender-side operation goes through scripts/bl/job.py: the CLI
writes a request JSON, Blender runs `job.py -- <request>` with
--factory-startup (no user add-ons or preferences), and the job writes a
result JSON. Blender's stdout and stderr go to a log file per job.
"""

import glob
import json
import os
import shutil
import subprocess
import sys
import time

from .spec import SKILL_DIR

JOB = os.path.join(SKILL_DIR, "scripts", "bl", "job.py")
MIN_VERSION = (4, 2)


class BlenderMissing(Exception):
    pass


class BlenderFailed(Exception):
    def __init__(self, msg, log=None, tail=""):
        super().__init__(msg)
        self.log = log
        self.tail = tail


def candidates():
    env = os.environ.get("VEHICLE_GEN_BLENDER") or os.environ.get("BLENDER")
    if env:
        yield env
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

    def ver(p):
        import re
        m = re.search(r"(\d+)\.(\d+)", p)
        return (int(m.group(1)), int(m.group(2))) if m else (0, 0)

    yield from sorted(found, key=ver, reverse=True)


def find():
    for c in candidates():
        if c and os.path.isfile(c):
            return c
    raise BlenderMissing("Blender not found. Install Blender >= 4.2 or set VEHICLE_GEN_BLENDER to its executable.")


def version(exe):
    out = subprocess.run([exe, "--version"], capture_output=True, text=True, timeout=60).stdout
    for line in out.splitlines():
        if line.startswith("Blender "):
            parts = line.split()[1].split(".")
            return tuple(int(p) for p in parts[:2]), line.strip()
    return (0, 0), out.strip()[:80]


def run(command, args, workdir, log_name=None, timeout=1800):
    """Run `command` in Blender with `args` (JSON-able). Returns the job's
    result dict. Raises BlenderFailed with the log's tail on failure."""
    exe = find()
    os.makedirs(os.path.join(workdir, "logs"), exist_ok=True)
    stamp = time.strftime("%Y%m%d-%H%M%S")
    name = log_name or command
    req = os.path.join(workdir, "logs", f"{name}.request.json")
    res = os.path.join(workdir, "logs", f"{name}.result.json")
    log = os.path.join(workdir, "logs", f"{name}.log")
    if os.path.exists(res):
        os.remove(res)
    with open(req, "w", encoding="utf-8") as f:
        json.dump({"command": command, "args": args, "result": res, "workdir": os.path.abspath(workdir)}, f, indent=1)
    cmd = [exe, "-b", "--factory-startup", "--python-exit-code", "3", "--python", JOB, "--", req]
    env = dict(os.environ, PYTHONUTF8="1", PYTHONIOENCODING="utf-8")
    t0 = time.time()
    with open(log, "w", encoding="utf-8", errors="replace") as lf:
        lf.write(f"# {stamp} {' '.join(cmd)}\n")
        lf.flush()
        try:
            p = subprocess.run(cmd, stdout=lf, stderr=subprocess.STDOUT, timeout=timeout, env=env)
        except subprocess.TimeoutExpired:
            raise BlenderFailed(f"Blender job {command} timed out after {timeout} s", log, _tail(log))
    dt = time.time() - t0
    if not os.path.exists(res):
        raise BlenderFailed(f"Blender job {command} exited {p.returncode} without a result", log, _tail(log))
    with open(res, encoding="utf-8") as f:
        out = json.load(f)
    out.setdefault("seconds", round(dt, 2))
    out["log"] = log
    if not out.get("ok", False):
        raise BlenderFailed(f"Blender job {command} failed: {out.get('error', '?')}", log, out.get("traceback", _tail(log)))
    return out


def _tail(path, n=40):
    try:
        with open(path, encoding="utf-8", errors="replace") as f:
            return "".join(f.readlines()[-n:])
    except OSError:
        return ""
