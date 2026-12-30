"""Foam travel insert (ADR-033): 7 waterjet-cut layers around the folded arm, for a soft duffel.
The arm lies on its side. Each lower layer is opened for everything at or below it and each upper layer for everything at
or above it, so the arm drops straight in and the cap drops straight on. Writes DXFs (inches) and Carry_foam.pdf to out/carry/."""
from __future__ import annotations

import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

import ezdxf
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import shapely
import shapely.plotting as sp
import trimesh
from matplotlib.backends.backend_pdf import PdfPages
from shapely.geometry import Polygon, box
from shapely.ops import unary_union

from cad import arm

IN = 25.4
POSE = {"base_pan": 0, "shoulder": 90, "elbow": 90, "wrist_pitch": 90, "wrist_roll": 0}        # collision-checked and inside every joint limit
SIZE = (17.0 * IN, 10.25 * IN)
LAYERS = [("1_floor", 0.875, "plain"), ("2_tray_low", 0.875, "low"), ("3_tray_mid", 0.875, "low"), ("4_tray_top", 0.875, "low"),
          ("5_cap_deep", 2.25, "up"), ("6_cap_top", 1.125, "up"), ("7_lid", 0.875, "plain")]       # stocked SendCutSend thicknesses
CLEAR, STEP, FILLET, WEB = 3.0, 2.0, 5.0, 12.0
POCKET = (36.0, 108.0)                  # cable / battery pocket in the two upper tray layers
CHAIN = ["base", "pan", "upper", "fore", "wrist", "hand"]
JOINTS = ["base_pan", "shoulder", "elbow", "wrist_pitch", "wrist_roll"]
OUT = ROOT / "out" / "carry"


def folded() -> list[tuple[str, np.ndarray, np.ndarray]]:
    from tools.render_joints import mesh
    asm, joints = arm.assembly(), arm.kinematics()["joints"]
    tf, m = {"base": np.eye(4)}, np.eye(4)
    for link, j in zip(CHAIN[1:], JOINTS, strict=True):
        m = m @ trimesh.transformations.rotation_matrix(np.radians(POSE[j]), joints[j][2], joints[j][1])
        tf[link] = m
    link_of = {p: ("hand" if k in ("rack", "jaw_a", "jaw_b") else k) for k, ps in arm.LINKS.items() for p in ps}
    out = []
    for n, p in asm.items():
        k = link_of.get(n, "pan" if n == "shoulder_pinion40" else "upper" if n == "elbow_pinion40" else "base")
        q = mesh(p, 0.2)
        v = trimesh.transform_points(np.asarray(q.points), tf[k if k in tf else "hand"])
        v[:, 1] *= -1                   # packed spring-mast side up: "up" here is world -y. Through-cut sheets can be
        out.append((n, v, q.faces.reshape(-1, 4)[:, 1:]))      # flipped over, so the mirrored outline costs nothing
    return out


def shadows(parts, y0, y1):
    """Union of material shadows on the foam plane (world x, z) in STEP-thick slabs over height (world y)."""
    ys, shapes = np.arange(y0, y1, STEP), []
    for h in ys:
        polys = []
        for _, v, f in parts:
            if v[:, 1].min() > h + STEP or v[:, 1].max() < h:
                continue
            m = trimesh.Trimesh(v, f, process=False).slice_plane([0, h, 0], [0, 1, 0])
            m = m.slice_plane([0, h + STEP, 0], [0, -1, 0]) if len(m.faces) else m
            if len(m.faces):
                t = shapely.polygons(m.triangles[:, :, [0, 2]])
                polys += list(shapely.set_precision(t[shapely.area(t) > 1e-3], 0.02))
            s = trimesh.Trimesh(v, f, process=False).section([0, 1, 0], [0, h + STEP / 2, 0])
            if s is not None:
                polys += [Polygon(loop[:, [0, 2]]).buffer(0) for loop in s.discrete if len(loop) > 3]
        shapes.append(unary_union(polys).buffer(0.3))
    return ys, shapes


def opening(p):
    p = p.buffer(CLEAR).buffer(WEB / 2).buffer(-WEB / 2)
    p = p.buffer(-FILLET).buffer(2 * FILLET).buffer(-FILLET)
    keep = [Polygon(g.exterior, [i for i in g.interiors if Polygon(i).area > 1200]) for g in getattr(p, "geoms", [p]) if g.area > 250]
    return unary_union(keep).simplify(0.1)


def design():
    parts = folded()
    pts = np.vstack([v for _, v, _ in parts])
    lo, hi = pts.min(0), pts.max(0)
    base = np.vstack([v for n, v, _ in parts if n.startswith("base_housing")])[:, 1].min()
    ys, sh = shadows(parts, lo[1], hi[1])
    edges = [base - LAYERS[0][1] * IN]
    for _, t, _ in LAYERS:
        edges.append(edges[-1] + t * IN)
    cx, cz = (lo[0] + hi[0]) / 2, (lo[2] + hi[2]) / 2
    blank = box(cx - SIZE[0] / 2, cz - SIZE[1] / 2, cx + SIZE[0] / 2, cz + SIZE[1] / 2).buffer(-12).buffer(12, quad_segs=16)
    cuts = []
    for i, (_, _, kind) in enumerate(LAYERS):
        if kind == "plain":
            cuts.append(Polygon())
            continue
        near = (lambda h, i=i: h < edges[i + 1]) if kind == "low" else (lambda h, i=i: h + STEP > edges[i])
        cuts.append(opening(unary_union([s for h, s in zip(ys, sh, strict=True) if near(h)])))
    best = None                         # the roomiest spot for the pocket in the free bay
    for gx in np.arange(blank.bounds[0] + 30, blank.bounds[2] - 30, 2):
        for gz in np.arange(blank.bounds[1] + 40, blank.bounds[3] - 40, 2):
            c = box(gx - POCKET[0] / 2, gz - POCKET[1] / 2, gx + POCKET[0] / 2, gz + POCKET[1] / 2)
            d = min(cuts[2].distance(c), cuts[3].distance(c), blank.exterior.distance(c) - 8)
            if blank.contains(c) and (best is None or d > best[0]):
                best = (d, c)
    print(f"pocket walls {best[0]:.1f} mm")
    pocket = best[1].buffer(-6).buffer(6)
    for i in (2, 3):
        assert cuts[i].distance(pocket) > 6.4, "pocket wall under 1/4 in"
        cuts[i] = cuts[i].union(pocket)
    return parts, edges, blank, cuts, (lo, hi)


def verify(parts, edges, blank, cuts):
    """Independent of how the cuts were made: every mesh vertex must sit in a hole at its own height and all the way along
    its insertion path. Also webs, piece count and support."""
    ok = True
    v = np.vstack([p[1] for p in parts])
    lid = 0.0
    for i, (name, _, kind) in enumerate(LAYERS):
        if kind == "plain":
            over = max(0.0, edges[1] - v[:, 1].min()) if i == 0 else max(0.0, v[:, 1].max() - edges[i])
            lid = max(lid, over)
            continue
        sel = v[v[:, 1] < edges[i + 1] - 0.01] if kind == "low" else v[v[:, 1] > edges[i] + 0.01]
        inside = shapely.contains_xy(cuts[i].buffer(-1.5), sel[:, 0], sel[:, 2])
        foam = blank.difference(cuts[i])
        pieces = len(getattr(foam, "geoms", [foam]))
        thin = foam.buffer(-3.3)
        one = len(getattr(thin, "geoms", [thin])) == 1
        wall = blank.exterior.distance(cuts[i])
        good = inside.all() and pieces == 1 and one and wall > 15
        ok &= good
        print(f"{name:12s} clears {inside.mean():.2%} of points, pieces {pieces}, webs over 1/4 in: {one}, outer wall {wall:.1f} mm {'ok' if good else 'FAIL'}")
    print(f"plain sheets are pressed in by {lid:.1f} mm at most")
    groups = {"base": ("base", "pod"), "upper arm": ("upper_arm",), "forearm": ("forearm",), "gripper": ("gripper",)}
    for g, k in groups.items():
        lo = min(p[1][:, 1].min() for p in parts if p[0].startswith(k))
        below = [e for e in edges[1:5] if e <= lo + 2.5]
        print(f"  {g}: lowest point is {lo - below[-1]:+.1f} mm from the foam step below it")
    return ok


def dxf(path, blank, cut):
    doc = ezdxf.new("R2010")
    doc.units = ezdxf.units.IN
    msp = doc.modelspace()
    ox, oy = blank.bounds[:2]
    rings = [blank.exterior] + [r for g in getattr(cut, "geoms", [cut]) if not g.is_empty for r in (g.exterior, *g.interiors)]
    for r in rings:
        msp.add_lwpolyline([((x - ox) / IN, (y - oy) / IN) for x, y in list(r.simplify(0.05).coords)[:-1]], close=True)
    doc.saveas(path)
    back = ezdxf.readfile(path)
    es = list(back.modelspace())
    assert all(e.closed for e in es)
    xs = np.array([p[:2] for e in es for p in e.get_points()])
    return len(es), (xs.max(0) - xs.min(0)).round(3)


def sheet(parts, edges, blank, cuts):
    """One-page guide: exploded stack, cut list, packing steps."""
    import pyvista as pv
    colour = {"base": "#6f7782", "pan": "#9aa0a8", "upper": "#7A5BC7", "fore": "#3F9A6E", "wrist": "#D98B3A", "hand": "#C9A23A"}
    link_of = {p: ("hand" if k in ("rack", "jaw_a", "jaw_b") else k) for k, ps in arm.LINKS.items() for p in ps}
    pl = pv.Plotter(off_screen=True, window_size=(1300, 1700))
    pl.set_background("white")
    for i, c in enumerate(cuts):
        from build123d import Pos, extrude

        from cad.organic import arc_faces
        up = edges[i] + (i - 4) * 55 + (200 if i > 3 else 0)
        for f in arc_faces(blank.difference(c)):
            body = extrude(f, amount=(edges[i + 1] - edges[i]) * (1 if f.normal_at().Z > 0 else -1))
            v, t = (Pos(0, 0, up) * body).tessellate(0.2)
            m = pv.PolyData(np.array([(q.X, q.Y, q.Z) for q in v]), np.hstack([[3, *k] for k in t]))
            pl.add_mesh(m, color="#5a6472" if i < 4 else "#8b96a5")
            pl.add_mesh(m.extract_feature_edges(30), color="#1d2228", line_width=1.5)
    for n, v, f in parts:
        w = v[:, [0, 2, 1]] + [0, 0, 75]
        pl.add_mesh(pv.PolyData(w, np.hstack([np.full((len(f), 1), 3), f]).ravel()), color=colour.get(link_of.get(n, "base"), "#C9A23A"))
    pl.camera_position = [(700, -1500, 1150), (-114, 100, 90), (0, 0, 1)]
    pl.reset_camera()
    pl.camera.zoom(1.25)
    img = pl.screenshot(return_img=True)
    with PdfPages(OUT / "Carry_foam.pdf") as pdf:
        fig = plt.figure(figsize=(14, 10))
        ax = fig.add_axes([0.0, 0.02, 0.52, 0.9])
        ax.imshow(img)
        ax.axis("off")
        fig.text(0.03, 0.95, "AETHER ARM CARRY FOAM - 7 layers for a soft duffel", fontsize=16, weight="bold")
        fig.text(0.54, 0.90, TEXT, fontsize=10.2, va="top", linespacing=1.42)
        pdf.savefig(fig)
        fig, axs = plt.subplots(2, 3, figsize=(14, 8))
        for a, (name, t, _), c in zip(axs.flat, LAYERS, cuts, strict=False):
            sp.plot_polygon(blank.difference(c), ax=a, add_points=False, facecolor="#8b96a5", edgecolor="#1d2228")
            a.set_title(f"{name}   {t} in" + ("   (cut 2: floor and lid)" if name == "1_floor" else ""), fontsize=11)
            a.set_aspect("equal")
            a.axis("off")
        fig.suptitle("Cut shapes. Every sheet is 17.00 x 10.25 in. White = cut away", fontsize=13)
        pdf.savefig(fig)


TEXT = """CUT LIST (black polyethylene foam, waterjet)
  1  foam_1_floor         0.875 in    qty 2   (floor and lid)
  2  foam_2_tray_low     0.875 in    qty 1
  3  foam_3_tray_mid     0.875 in    qty 1
  4  foam_4_tray_top     0.875 in    qty 1
  5  foam_5_cap_deep     2.25 in      qty 1
  6  foam_6_cap_top      1.125 in    qty 1
Files are in INCHES. Finished block: 17.0 x 10.25 x 7.75 in.

GLUE INTO TWO HALVES (adult, outdoors, contact spray for PE foam)
  Tray: floor + 2 + 3 + 4        Cap: 5 + 6 + lid
  Dry-stack with the arm inside first. Keep outer edges flush.
  Through-cut sheets can be flipped: if a hole looks mirrored, turn the sheet over.

PACK
  1. Power off. Unplug the 12 V brick. Close the gripper.
  2. Adult: unhook the spring cord. It is under tension.
  3. Turn the base to 0 deg. Lean the arm fully back until level.
  4. Fold the elbow 90 deg and the wrist 90 deg, so the gripper hangs
      beside the base. Move the joints slowly by hand. Elbow = pinch point.
  5. Lay the arm on its side in the tray with the spring mast on TOP.
  6. Unplug the battery and tape over its connector. Battery and small
      cables go in the long pocket. Power brick: outside the foam.
  7. Cap on, one Velcro strap round each end, then into the bag.

FLY
  Keep it in the cabin: this protects from knocks, not from crushing.
  If it is gate-checked, take the battery out and keep it with you.

BEFORE ORDERING: fold the finished arm and measure it.
  It must fit 14.9 x 8.2 x 6.1 in (378 x 207 x 155 mm), cables included."""


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    parts, edges, blank, cuts, (lo, hi) = design()
    if not verify(parts, edges, blank, cuts):
        return 1
    print("folded arm", (hi - lo).round(1), "mm; foam", [round(s / IN, 2) for s in SIZE], "x", round((edges[-1] - edges[0]) / IN, 2), "in")
    for (name, t, kind), c in zip(LAYERS, cuts, strict=True):
        if name != "7_lid":
            f = OUT / f"foam_{name}_{str(t).replace('.', 'p')}in.dxf"
            print(f.name, *dxf(f, blank, c))
    sheet(parts, edges, blank, cuts)
    return 0


if __name__ == "__main__":
    sys.exit(main())
