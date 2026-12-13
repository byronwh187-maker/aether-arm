"""`aether` command line. Sprint 0 commands: build, check, render."""
from __future__ import annotations

import runpy
import sys

from .config import ROOT

COMMANDS = {"build": "tools/build.py", "check": "tools/check.py", "render": "tools/render.py"}


def main() -> None:
    if len(sys.argv) < 2 or sys.argv[1] not in COMMANDS:
        print("usage: aether {" + ",".join(COMMANDS) + "}")
        raise SystemExit(2)
    sys.argv = sys.argv[1:]
    runpy.run_path(str(ROOT / COMMANDS[sys.argv[0]]), run_name="__main__")
