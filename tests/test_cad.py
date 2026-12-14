import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]


def test_design_checks_pass():
    r = subprocess.run([sys.executable, str(ROOT / "tools/check.py")], capture_output=True, text=True, check=False)
    assert r.returncode == 0, r.stdout + r.stderr


def test_arm_assembles_and_fits_beds():
    sys.path.insert(0, str(ROOT))
    from cad import arm
    from cad.params import P

    parts = arm.all_parts()
    assert len(parts) >= 19
    bed = min(P.printers.p2s.bed[0], P.printers.x2d.bed[0])
    for name, part in parts.items():
        bb = part.bounding_box()
        size = sorted([bb.max.X - bb.min.X, bb.max.Y - bb.min.Y, bb.max.Z - bb.min.Z])
        assert size[1] < bed, name
    assert len(arm.assembly()) > 30
