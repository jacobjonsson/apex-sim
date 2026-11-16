"""apex-sim on the exported track: its own loader (`track-info`), robot
laps with the real vehicle dynamics (`drive lap`), and optionally
`drive preview` screenshots. All device-free modes: nothing here opens
the wheel or runs force feedback (CLAUDE.md).

`install` copies the sim files into data/tracks/ and can add a library
entry (after the robot lap window is known).
"""

import json
import os
import re
import shutil
import subprocess

from . import export_sim, runtime


def _cargo(root, profile, package, args, log, timeout=1800):
    cmd = ["cargo", "run", "--quiet", "--profile", profile, "-p", package, "--", *args]
    with open(log, "w", encoding="utf-8") as f:
        p = subprocess.run(cmd, cwd=root, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, timeout=timeout,
                           env=dict(os.environ, APEX_GPU_LOCK_TIMEOUT=os.environ.get("APEX_GPU_LOCK_TIMEOUT", "900")))
        f.write(p.stdout)
    return p.returncode, p.stdout


def run(w, laps=2, preview=0.0, profile="fast-release"):
    root = runtime.repo_root()
    if not root or not runtime.cargo():
        return {"ok": False, "_code": 3, "error": "sim-check needs the apex-sim repository and cargo"}
    m, _ = w.load()
    toml = w.p("sim", f"{m.info['id']}.toml")
    if not os.path.isfile(toml):
        return {"ok": False, "_code": 5, "error": f"{toml} missing: run export first"}
    out = {"workdir": w.dir, "track_file": toml}
    code, text = _cargo(root, profile, "apex-track-info", [toml], w.p("logs", "sim_track_info.log"))
    out["track_info"] = {"exit": code, "lines": [ln for ln in text.splitlines() if re.match(r"^(\S.*: \d|elevation|sectors|terrain|surface)", ln)][:8]}
    if code != 0:
        out.update(ok=False, _code=4, error="apex-sim could not load the track (see logs/sim_track_info.log)", tail=text[-1500:])
        return out
    summ = w.p("logs", "sim_lap_summary.json")
    code, text = _cargo(root, profile, "apex-drive", ["lap", str(laps), "--track", toml, "--summary", summ], w.p("logs", "sim_lap.log"))
    laps_found = re.findall(r"lap\s+(\d+)[^\n]*?(\d+:\d+\.\d+)", text)
    out["robot_laps"] = {"exit": code, "laps": laps_found[:10], "summary": summ if os.path.exists(summ) else None,
                         "tail": text.strip().splitlines()[-8:]}
    if os.path.exists(summ):
        try:
            with open(summ, encoding="utf-8") as f:
                out["robot_laps"]["summary_json"] = json.load(f)
        except json.JSONDecodeError:
            pass
    ok = code == 0
    if preview > 0:
        shots = w.p("renders", "sim_preview")
        os.makedirs(shots, exist_ok=True)
        c2, t2 = _cargo(root, profile, "apex-drive", ["preview", f"{preview:g}", "--track", toml, "--shots", shots],
                        w.p("logs", "sim_preview.log"))
        out["preview"] = {"exit": c2, "shots": sorted(os.listdir(shots)), "tail": t2.strip().splitlines()[-4:]}
        ok = ok and c2 == 0
    out["ok"] = ok
    st = w.state()
    st["stages"]["sim-check"] = {"key": "manual", "result": {k: v for k, v in out.items() if k in ("track_info", "robot_laps", "preview")}}
    w.save_state(st)
    if not ok:
        out["_code"] = 1
    return out


def install(w, track_id=None, write_library=False):
    root = runtime.repo_root()
    if not root:
        return {"ok": False, "error": "not inside the apex-sim repository"}
    m, _ = w.load()
    tid = track_id or m.info["id"]
    dest = os.path.join(root, "data", "tracks")
    copied = []
    for ext in (".toml", ".height", ".scenery.toml"):
        src = w.p("sim", m.info["id"] + ext)
        if os.path.exists(src):
            dst = os.path.join(dest, tid + ext)
            text = None
            if ext == ".toml":
                with open(src, encoding="utf-8") as f:
                    text = f.read().replace(f'file = "{m.info["id"]}.height"', f'file = "{tid}.height"')
                with open(dst, "w", encoding="utf-8", newline="\n") as f:
                    f.write(text)
            else:
                shutil.copyfile(src, dst)
            copied.append(dst)
    out = {"ok": True, "copied": copied}
    entry = export_sim.library_entry(m, f"tracks/{tid}.toml")
    out["library_entry"] = entry
    if write_library:
        lib = os.path.join(root, "data", "tracks", "library.toml")
        with open(lib, encoding="utf-8") as f:
            text = f.read()
        if f'id = "{tid}"' in text:
            out["library"] = "already listed; left unchanged"
        else:
            with open(lib, "a", encoding="utf-8", newline="\n") as f:
                f.write("\n" + entry.replace(f'id = "{m.info["id"]}"', f'id = "{tid}"'))
            out["library"] = "added without robot_lap: run `drive lap 3 --track ID` and add its window (cargo test checks it)"
    return out
