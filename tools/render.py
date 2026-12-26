"""aether render: shaded PNG previews of assemblies and parts (no GPU needed)."""
from __future__ import annotations

import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from mpl_toolkits.mplot3d.art3d import Poly3DCollection

from cad import arm, coupons, rig

COLORS = {  # brass, aluminum, servo black, printed purple/bronze
    "pinion40": "#C9A23A", "wheel80": "#B8BEC6", "servo": "#2B2B2B", "bearing": "#8C9198",
    "hub": "#7A5BC7", "clamp_ring": "#7A5BC7", "sled": "#9C6B3C", "base_plate": "#5E4A2F",
    "housing": "#3B3F46", "deck": "#9C6B3C", "platter": "#C9A23A", "upright": "#3B3F46",
    "upper_arm": "#3B3F46", "forearm": "#3B3F46", "forearm_hatch": "#C9A23A", "upper_arm_eyelet": "#C9A23A",
    "guard": "#B8862F", "medallion": "#D4AF37", "spring_mast": "#3B3F46", "coupler": "#9C6B3C", "rack": "#C9A23A",
    "pod_shell": "#3B3F46", "pod_lid": "#3B3F46", "pod_crown": "#C9A23A", "pod_duct": "#4A4F57", "pod_fan": "#1D2026", "pi_stack": "#2E7D4F", "battery": "#3A6EA5", "buck": "#4A4A4A",
    "inlet": "#B8BEC6", "estop": "#C0392B", "ina219": "#2B5FA8",
}


def color_for(name: str) -> str:
    """Match the longest key that the part name ends with (arm parts carry a joint prefix)."""
    hits = [k for k in COLORS if name == k or name.endswith(k) or name.startswith(k)]
    return COLORS[max(hits, key=len)] if hits else "#7A5BC7"
LIGHT = np.array([0.4, -0.5, 0.75]) / np.linalg.norm([0.4, -0.5, 0.75])


def tris(part, tol=0.1):
    verts, faces = part.tessellate(tol, 0.3)
    v = np.array([[p.X, p.Y, p.Z] for p in verts])
    return v[np.array(faces)]


def shaded(part, color, tol=0.1):
    t = tris(part, tol)
    n = np.cross(t[:, 1] - t[:, 0], t[:, 2] - t[:, 0])
    n /= np.linalg.norm(n, axis=1, keepdims=True) + 1e-12
    shade = 0.35 + 0.65 * np.abs(n @ LIGHT)
    rgb = np.array(matplotlib.colors.to_rgb(color))
    return t, np.clip(rgb[None, :] * shade[:, None], 0, 1)


def render(parts: dict, path: Path, title: str, elev=32, azim=-120, tol=0.1):
    fig = plt.figure(figsize=(9, 7), dpi=120)
    ax = fig.add_subplot(projection="3d")
    ts, fcs = zip(*(shaded(p, color_for(n), tol) for n, p in parts.items()))
    t, fc = np.concatenate(ts), np.concatenate(fcs)
    ax.add_collection3d(Poly3DCollection(t, facecolors=fc, edgecolors="none"))  # one collection = depth-sorted together
    pts = t.reshape(-1, 3)
    lo, hi = pts.min(0), pts.max(0)
    c, r = (lo + hi) / 2, (hi - lo).max() / 2
    ax.set_xlim(c[0] - r, c[0] + r); ax.set_ylim(c[1] - r, c[1] + r); ax.set_zlim(c[2] - r, c[2] + r)
    ax.set_box_aspect((1, 1, 1)); ax.view_init(elev, azim); ax.set_axis_off()
    ax.set_title(title, fontsize=12)
    fig.savefig(path, bbox_inches="tight"); plt.close(fig)


def main():
    out = ROOT / "out" / "renders"
    out.mkdir(parents=True, exist_ok=True)
    render(rig.assembly(), out / "gear_rig_assembly.png", "Gear test rig: STS3215 + brass 40T driving aluminum 80T (2:1)")
    render(coupons.all_parts() | {}, out / "coupons_overlay.png", "Day-1 coupons (overlaid)")
    asm = arm.assembly()
    render(asm, out / "arm_v0_assembly.png", "Aether Arm v0: geared base, shoulder and elbow, wrist, rack gripper",
           elev=22, azim=-60, tol=0.4)
    render(asm, out / "arm_v0_side.png", "Arm v0 side view", elev=4, azim=-90, tol=0.4)
    for name in ("upper_arm", "forearm", "gripper_base", "shoulder_upright", "gear_guard", "medallion", "spring_mast"):
        part = getattr(arm, name)()
        render({name: part}, out / f"part_{name}.png", name.replace("_", " "), elev=55, azim=-70, tol=0.25)
    print("renders written to", out)


if __name__ == "__main__":
    main()
