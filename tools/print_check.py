"""Layer-by-layer print check on a final mesh: what starts in mid-air, and how wide is every bridge? No supports assumed.
usage: python tools/print_check.py part.stl [layer]"""
from __future__ import annotations

import sys

import numpy as np
import shapely
import trimesh
from shapely.ops import unary_union

REACH = 0.36            # mm a 0.42 mm line can lean out per 0.2 mm layer (about 30 deg from flat)


def layers(mesh, lay=0.2):
    z = mesh.bounds[0][2] + lay / 2
    while z < mesh.bounds[1][2]:
        s = mesh.section([0, 0, 1], [0, 0, z])
        if s is not None:
            t = trimesh.geometry.plane_transform([0, 0, z], [0, 0, 1])
            yield z, unary_union([g.buffer(0) for g in s.to_2D(to_2D=np.linalg.inv(np.linalg.inv(t)))[0].polygons_full])
        z += lay


def check(mesh, lay=0.2):
    """(z, kind, width, x, y) for each unsupported patch: 'bridge' touches solid on opposite sides, 'edge' hangs from one side,
    'island' touches nothing."""
    out, prev = [], None
    for z, p in layers(mesh, lay):
        if prev is not None:
            hang = p.difference(prev.buffer(REACH)).buffer(-0.05).buffer(0.05)
            for g in getattr(hang, "geoms", [hang]):
                if g.is_empty or g.area < 0.3:
                    continue
                w = 2 * shapely.maximum_inscribed_circle(g).length
                held = g.buffer(REACH + 0.1).intersection(prev)
                parts = [h for h in getattr(held, "geoms", [held]) if h.area > 0.01]
                c = g.representative_point()
                if not parts:
                    kind = "island"
                else:
                    hull = unary_union(parts).convex_hull
                    kind = "bridge" if hull.intersection(g).area > 0.9 * g.area else "edge"
                out.append((round(z, 2), kind, round(w, 2), round(c.x, 1), round(c.y, 1)))
        prev = p
    return out


if __name__ == "__main__":
    r = check(trimesh.load(sys.argv[1]), float(sys.argv[2]) if len(sys.argv) > 2 else 0.2)
    for kind in ("island", "edge", "bridge"):
        k = sorted((q for q in r if q[1] == kind), key=lambda q: -q[2])
        print(f"{kind}: {len(k)}" + (f", widest {k[0][2]} mm; top: {k[:6]}" if k else ""))
