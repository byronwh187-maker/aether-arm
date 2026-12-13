import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]


def test_design_checks_pass():
    r = subprocess.run([sys.executable, str(ROOT / "tools/check.py")], capture_output=True, text=True, check=False)
    assert r.returncode == 0, r.stdout + r.stderr
