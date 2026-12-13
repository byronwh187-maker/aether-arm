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

from cad import coupons, rig

COLORS = {  # brass, aluminum, servo black, printed purple/bronze
    "pinion40": "#C9A23A", "wheel80": "#B8BEC6", "servo": "#2B2B2B", "bearing": "#8C9198",
    "hub": "#7A5BC7", "clamp_ring": "#7A5BC7", "sled": "#9C6B3C", "base_plate": "#5E4A2F",
}
LIGHT = np.array([0.4, -0.5, 0.75]) / np.linalg.norm([0.4, -0.5, 0.75])


def tris(part, tol=0.1):
    verts, faces = part.tessellate(tol, 0.3)
    v = np.array([[p.X, p.Y, p.Z] for p in verts])
    return v[np.array(faces)]


def shaded(part, color):
    t = tris(part)
    n = np.cross(t[:, 1] - t[:, 0], t[:, 2] - t[:, 0])
    n /= np.linalg.norm(n, axis=1, keepdims=True) + 1e-12
    shade = 0.35 + 0.65 * np.abs(n @ LIGHT)
    rgb = np.array(matplotlib.colors.to_rgb(color))
    return t, np.clip(rgb[None, :] * shade[:, None], 0, 1)


def render(parts: dict, path: Path, title: str, elev=32, azim=-120):
    fig = plt.figure(figsize=(9, 7), dpi=120)
    ax = fig.add_subplot(projection="3d")
    ts, fcs = zip(*(shaded(p, COLORS.get(n, "#7A5BC7")) for n, p in parts.items()))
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
    print("renders written to", out)


if __name__ == "__main__":
    main()
