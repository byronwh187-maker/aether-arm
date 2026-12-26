"""Rung 3: the simulation model loads, holds still, and its statics agree with the hand calculation."""
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
mujoco = pytest.importorskip("mujoco")
MODEL = ROOT / "out/sim/aether.xml"


@pytest.mark.skipif(not MODEL.exists(), reason="run `aether sim-model` first")
def test_model_loads_and_rests_without_contact():
    m = mujoco.MjModel.from_xml_path(str(MODEL))
    d = mujoco.MjData(m)
    assert m.njnt == 7 and m.nu == 6 and m.neq == 1      # 6 driven joints + the second jaw, tied to the first (ADR-030)
    mujoco.mj_forward(m, d)
    assert not any(c.dist < -0.001 for c in d.contact[: d.ncon]), "parts overlap at the zero pose"


@pytest.mark.skipif(not MODEL.exists(), reason="run `aether sim-model` first")
def test_statics_match_hand_calc():
    sys.path.insert(0, str(ROOT))
    sys.path.insert(0, str(ROOT / "tools"))
    import sim_report as S

    s = S.statics()["spring"]
    a = S.analytic()
    for j in ("shoulder", "elbow"):
        assert abs(abs(s[j]) - a[j]) / a[j] < 0.15, j
