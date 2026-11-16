#!/usr/bin/env python3
"""track-gen entry point: `python scripts/track_gen.py <command> ...`.

The command line itself needs only the standard library, but the
geometry needs numpy. When the interpreter running this file has no
numpy, it re-runs itself under one that does: $TRACK_GEN_PYTHON, else
Blender's bundled Python (found as the vehicle skill finds Blender), so a
machine with Blender installed needs no pip installs at all.
"""

import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)


def _has_numpy():
    try:
        import numpy  # noqa: F401
        return True
    except ImportError:
        return False


if __name__ == "__main__":
    if not _has_numpy() and not os.environ.get("TRACK_GEN_REEXEC"):
        from tgen import runtime
        py = runtime.numpy_python()
        if py is None:
            import json
            print(json.dumps({"ok": False, "exit_code": 3, "error": "no Python with numpy found: install Blender >= 4.2 "
                              "(its bundled Python has numpy), `pip install numpy`, or set TRACK_GEN_PYTHON"}))
            sys.exit(3)
        env = dict(os.environ, TRACK_GEN_REEXEC="1", PYTHONUTF8="1", PYTHONIOENCODING="utf-8")
        import subprocess
        sys.exit(subprocess.call([py, os.path.abspath(__file__), *sys.argv[1:]], env=env))
    from tgen.cli import main
    sys.exit(main())
