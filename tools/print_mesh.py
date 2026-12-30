"""Final printable meshes that the CAD kernel can't make itself: the forearm with its sloped internal ceilings (ADR-034).
usage: python tools/print_mesh.py      -> out/stl/forearm.stl and out/plates/x2d_forearm.3mf"""
from __future__ import annotations

import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

import manifold3d as mf
import numpy as np
import trimesh
from shapely.geometry.polygon import orient

from cad import arm

OUT = ROOT / "out"


def tri(part, tol=0.03) -> trimesh.Trimesh:
    for t in (tol, 0.05, 0.02, 0.08):
        try:
            v, f = part.tessellate(t, 0.15)
        except AttributeError:
            continue
        m = trimesh.Trimesh([(q.X, q.Y, q.Z) for q in v], f)
        m.merge_vertices()
        if m.is_watertight:
            return m
    raise RuntimeError("part does not mesh to a closed solid")


def forearm(finished=None) -> trimesh.Trimesh:
    """finished: the part after edge finishing (same frame); default is the raw CAD part."""
    m = tri(finished if finished is not None else arm.forearm())
    solids = [mf.Manifold(mf.Mesh(np.asarray(m.vertices, np.float32), np.asarray(m.faces, np.uint32)))]
    for a, b, g in arm.forearm_ceilings():
        g = g.buffer(0.12).simplify(0.01)                     # bites into the walls so the union is one solid
        for h in getattr(g, "geoms", [g]):
            if h.area < 0.05:
                continue
            h = orient(h)
            cs = mf.CrossSection([np.array(r.coords)[:-1].tolist() for r in (h.exterior, *h.interiors)])
            solids.append(mf.Manifold.extrude(cs, b - a + (0.02 if b < 14.3 else 0.1)).translate([0, 0, a]))
    o = mf.Manifold.batch_boolean(solids, mf.OpType.Add).to_mesh()
    r = trimesh.Trimesh(o.vert_properties[:, :3], o.tri_verts)
    r.merge_vertices()
    if not r.is_watertight:
        raise RuntimeError("forearm: merged mesh is not closed")
    return r


def write_forearm(finished=None) -> trimesh.Trimesh:
    m = forearm(finished)
    for sub in ("stl", "plates"):
        (OUT / sub).mkdir(parents=True, exist_ok=True)
    m.export(OUT / "stl" / "forearm.stl")
    c = m.copy()
    c.apply_translation([*(-c.bounds.mean(0)[:2]), -c.bounds[0][2]])
    s = trimesh.Scene()
    s.add_geometry(c, geom_name="forearm", node_name="forearm")
    s.export(OUT / "plates" / "x2d_forearm.3mf")
    return m


if __name__ == "__main__":
    m = write_forearm()                    # the forearm carries its own edge chamfers, no finishing pass needed
    print("forearm:", "closed", m.is_watertight, "|", round(m.volume / 1000, 1), "cm3 | size", m.extents.round(1))
