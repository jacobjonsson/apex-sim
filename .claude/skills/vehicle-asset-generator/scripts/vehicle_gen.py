#!/usr/bin/env python3
"""vehicle-gen entry point: `python scripts/vehicle_gen.py <command> ...`.
Standard library only; needs Blender >= 4.2 for geometry (see `doctor`)."""

import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from vgen.cli import main  # noqa: E402

if __name__ == "__main__":
    sys.exit(main())
