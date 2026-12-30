"""Engineering drawing set (A3 PDF) for every printed part and the main assemblies.

Part sheets: third-angle front / top / right hidden-line views at a standard scale, overall dimensions, a hole
table (diameters recognised against aether.yaml: M3 clearance, insert, M2 tap, bearing pockets...), a shaded
iso, and a title block (material, printer/plate, qty, volume, revision). Assembly sheets: shaded iso, the joint
renders and a parts list.

    python tools/drawings.py            # -> out/drawings/Aether_Arm_drawings.pdf
    python tools/drawings.py part NAME  # one sheet, for checking
"""
from __future__ import annotations

import datetime as dt
import math
import subprocess
import sys
from collections import Counter
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.backends.backend_pdf import PdfPages
from matplotlib.patches import Rectangle

from cad import arm, rig
from cad.params import P
from tools.build import PLATES

OUT = ROOT / "out" / "drawings"
A3 = (420.0, 297.0)
SCALES = [(2, 1), (3, 2), (1, 1), (2, 3), (1, 2), (2, 5), (1, 3), (1, 4), (1, 5)]
REV = subprocess.run(["git", "-C", str(ROOT), "rev-parse", "--short", "HEAD"], capture_output=True, text=True).stdout.strip()
TODAY = dt.date.today().isoformat()

MATERIAL = {}
for plate, names in PLATES.items():
    for n in names:
        printer = "X2D" if plate.startswith("x2d") else "P2S"
        MATERIAL[n] = (printer, plate)
MAT_TEXT = {"x2d": "PETG-CF, black", "brass": "PLA, brass", "deck": "PLA, bronze", "feet": "TPU (or PETG)",
            "gripper": "PETG, black", "pod_lid": "PLA, brass", "coupons": "PLA"}
DENSITY = {"PETG-CF, black": 1.30, "PLA, brass": 1.24, "PLA, bronze": 1.24, "TPU (or PETG)": 1.21, "PETG, black": 1.27, "PLA": 1.24}


def material_of(name: str) -> str:
    printer, plate = MATERIAL.get(name, ("X2D", ""))
    if "brass_trim" in plate:
        return "PLA, brass"
    if "base_deck" in plate:
        return "PLA, bronze"
    if "feet" in plate:
        return "TPU (or PETG)"
    if "gripper" in plate:
        return "PETG, black"
    if "pod_" in plate or "fan_gauge" in plate:
        return "PLA, brass"
    if "day1" in plate:
        return "PLA"
    return "PETG-CF, black"


def hole_name(d: float) -> str:
    F, T = P.fasteners, P.tolerances
    known = [(F.m3_clearance, "M3 clearance"), (F.m3_insert_hole, "M3 heat-set insert"), (F.m2_tap, "M2 tap"),
             (P.guard.post.screw_pilot, "M3 thread-in pilot"), (P.sled.servo_screw.clearance, "PA3.0 clearance"),
             (P.sled.servo_screw.head, "screw head counterbore"), (2.75, "M2.5 tap"),
             (22 + T.bearing_pocket, "608 bearing pocket"), (42 + T.bearing_pocket, "6806 bearing pocket"),
             (P.gears.wheel.bore - 0.2, "80T bore boss"), (P.hub.wire_bore, "wire bore"), (P.fasteners.m3_clearance + 2.8, "M3 head counterbore"), (8 + T.axle_on_bearing, "608 axle"), (30 + T.axle_on_bearing, "6806 axle")]
    best = min(known, key=lambda k: abs(k[0] - d))
    return best[1] if abs(best[0] - d) < 0.06 else ""


def hole_table(part) -> list[tuple[str, int, str]]:
    """Internal cylindrical faces (holes and bores) grouped by diameter."""
    from build123d import GeomType
    seen = Counter()
    for f in part.faces():
        if f.geom_type != GeomType.CYLINDER:
            continue
        try:
            r = f.radius
            c = f.center()
            n = f.normal_at(c)
            ax = f.axis_of_rotation
            # vector from the axis to the face point; an inward-facing normal means a hole
            p = np.array([c.X, c.Y, c.Z]); o = np.array([ax.position.X, ax.position.Y, ax.position.Z])
            d = np.array([ax.direction.X, ax.direction.Y, ax.direction.Z])
            radial = (p - o) - d * ((p - o) @ d)
            if np.linalg.norm(radial) < 1e-6 or np.dot(radial, [n.X, n.Y, n.Z]) > 0:
                continue
            if r > 30 or r < 0.6:
                continue
            seen[round(2 * r, 2)] += 1
        except Exception:  # noqa: BLE001
            continue
    rows = [(f"Ø{d:g}", n, hole_name(d)) for d, n in sorted(seen.items())]
    return rows[:16]


def views(part):
    """Hidden-line projections: dict view -> (visible polylines, hidden polylines) in view (u, v) mm."""
    from build123d import Edge
    bb = part.bounding_box()
    c = bb.center()
    big = 4 * max(bb.size.X, bb.size.Y, bb.size.Z) + 100
    cams = {"front": ((c.X, c.Y - big, c.Z), (0, 0, 1)),
            "top": ((c.X, c.Y, c.Z + big), (0, 1, 0)),
            "right": ((c.X + big, c.Y, c.Z), (0, 0, 1))}
    out = {}
    for name, (pos, up) in cams.items():
        vis, hid = part.project_to_viewport(pos, up, look_at=(c.X, c.Y, c.Z))
        out[name] = (_lines(vis), _lines(hid))
    return out


def _lines(edges):
    lines = []
    for e in edges:
        try:
            n = 2 if e.geom_type.name == "LINE" else max(24, int(e.length / 0.8))
            pts = [e.position_at(t) for t in np.linspace(0, 1, n)]
            lines.append(np.array([[p.X, p.Y] for p in pts]))
        except Exception:  # noqa: BLE001
            continue
    return lines


def _extent(vh):
    pts = np.concatenate([l for l in vh[0] + vh[1]]) if (vh[0] or vh[1]) else np.zeros((1, 2))
    return pts.min(0), pts.max(0)


def iso_image(parts: list, path: Path, size=(900, 700), colors=None):
    import pyvista as pv
    from tools.render_joints import mesh
    p = pv.Plotter(off_screen=True, window_size=size)
    p.set_background("white")
    for i, part in enumerate(parts):
        col = (colors or {}).get(i, "#B8BCC2")
        p.add_mesh(mesh(part, 0.08), color=col, specular=0.25, ambient=0.3, diffuse=0.75)
    p.camera_position = "iso"
    p.reset_camera(); p.camera.zoom(1.25)
    p.screenshot(str(path)); p.close()


def frame(ax, title: str, number: str, rows: list[tuple[str, str]], scale: str):
    W, H = A3
    ax.add_patch(Rectangle((8, 8), W - 16, H - 16, fill=False, lw=1.2))
    # title block, bottom right
    x0, y0, w, h = W - 8 - 170, 8, 170, 52
    ax.add_patch(Rectangle((x0, y0), w, h, fill=False, lw=1.0))
    ax.text(x0 + 4, y0 + h - 8, "AETHER ARM", fontsize=12, weight="bold")
    ax.text(x0 + 4, y0 + h - 17, title, fontsize=10.5, weight="bold")
    ax.text(x0 + w - 4, y0 + h - 8, number, fontsize=11, ha="right", weight="bold")
    yy = y0 + h - 25
    for k, v in rows:
        ax.text(x0 + 4, yy, k, fontsize=6.8, color="#444")
        ax.text(x0 + 40, yy, v, fontsize=6.8)
        yy -= 5.2
    ax.text(x0 + w - 4, y0 + 4, f"Scale {scale}   Units mm   Third angle   Rev {REV}   {TODAY}", fontsize=6.2, ha="right")
    ax.text(12, 12, "Reference drawing. The code CAD (aether.yaml + cad/*.py) is master; tolerances are those in "
            "aether.yaml (slip fit, bearing pocket, insert hole...). Break all sharp edges.", fontsize=6.2, color="#444")


def dim(ax, p0, p1, offset, text, vertical=False):
    (x0, y0), (x1, y1) = p0, p1
    if vertical:
        xo = x0 + offset
        ax.plot([x0, xo + np.sign(offset) * 1.5], [y0, y0], lw=0.35, color="#1f4e9c")
        ax.plot([x1, xo + np.sign(offset) * 1.5], [y1, y1], lw=0.35, color="#1f4e9c")
        ax.annotate("", (xo, y0), (xo, y1), arrowprops=dict(arrowstyle="<|-|>", lw=0.5, color="#1f4e9c", shrinkA=0, shrinkB=0, mutation_scale=5))
        ax.text(xo + np.sign(offset) * 1.5, (y0 + y1) / 2, text, fontsize=7, color="#1f4e9c", rotation=90,
                ha="center", va="bottom" if offset < 0 else "top")
    else:
        yo = y0 + offset
        ax.plot([x0, x0], [y0, yo + np.sign(offset) * 1.5], lw=0.35, color="#1f4e9c")
        ax.plot([x1, x1], [y1, yo + np.sign(offset) * 1.5], lw=0.35, color="#1f4e9c")
        ax.annotate("", (x0, yo), (x1, yo), arrowprops=dict(arrowstyle="<|-|>", lw=0.5, color="#1f4e9c", shrinkA=0, shrinkB=0, mutation_scale=5))
        ax.text((x0 + x1) / 2, yo + np.sign(offset) * 1.2, text, fontsize=7, color="#1f4e9c", ha="center",
                va="bottom" if offset > 0 else "top")


def part_sheet(pdf, name: str, part, number: str, qty: int, key: str | None = None):
    key = key or name
    W, H = A3
    fig = plt.figure(figsize=(W / 25.4, H / 25.4))
    ax = fig.add_axes([0, 0, 1, 1]); ax.set_xlim(0, W); ax.set_ylim(0, H); ax.set_aspect("equal"); ax.axis("off")
    bb = part.bounding_box()
    sx, sy, sz = bb.size.X, bb.size.Y, bb.size.Z
    # layout: front at lower left, top above it, right beside it; iso top right; tables bottom
    avail_w, avail_h = 250.0, 205.0
    gap = 22.0
    scale = next(((a, b) for a, b in SCALES if (sx + sy) * a / b + gap <= avail_w and (sz + sy) * a / b + gap <= avail_h), SCALES[-1])
    k = scale[0] / scale[1]
    try:
        vw = views(part)
        ok = True
    except Exception as e:  # noqa: BLE001
        vw, ok = {}, False
        ax.text(30, 150, f"Projection failed: {e}", fontsize=8, color="red")
    fx, fy = 30.0, 72.0                       # front view lower-left corner on the sheet
    places = {"front": (fx, fy), "top": (fx, fy + sz * k + gap), "right": (fx + sx * k + gap, fy)}
    boxes = {}
    if ok:
        for vname, (vis, hid) in vw.items():
            lo, hi = _extent((vis, hid))
            ox, oy = places[vname]
            T = lambda pts: np.column_stack([ox + (pts[:, 0] - lo[0]) * k, oy + (pts[:, 1] - lo[1]) * k])  # noqa: E731
            for l in hid:
                q = T(l); ax.plot(q[:, 0], q[:, 1], lw=0.3, color="#888", ls=(0, (2.5, 1.5)))
            for l in vis:
                q = T(l); ax.plot(q[:, 0], q[:, 1], lw=0.55, color="black")
            w_, h_ = (hi - lo) * k
            boxes[vname] = (ox, oy, w_, h_)
            ax.text(ox, oy + h_ + 3, vname.upper(), fontsize=7, color="#444")
        fx0, fy0, fw, fh = boxes["front"]
        dim(ax, (fx0, fy0), (fx0 + fw, fy0), -7, f"{sx:.1f}")
        dim(ax, (fx0, fy0), (fx0, fy0 + fh), -7, f"{sz:.1f}", vertical=True)
        tx0, ty0, tw, th = boxes["top"]
        dim(ax, (tx0, ty0), (tx0, ty0 + th), -7, f"{sy:.1f}", vertical=True)
    # iso
    img = OUT / "tmp" / f"{name}.png"
    img.parent.mkdir(parents=True, exist_ok=True)
    try:
        iso_image([part], img)
        im = plt.imread(img)
        ax.imshow(im, extent=(W - 8 - 150, W - 12, H - 12 - 116, H - 12), zorder=0)
    except Exception:  # noqa: BLE001
        pass
    # hole table
    rows = hole_table(part)
    x0, y0 = 290.0, 66.0
    ax.text(x0, y0 + 6 + 4.6 * min(len(rows), 16), "HOLES AND BORES", fontsize=7.5, weight="bold")
    for i, (d, n, what) in enumerate(rows):
        y = y0 + 4.6 * (len(rows) - 1 - i) + 2
        ax.text(x0, y, f"{n} x {d}", fontsize=6.8); ax.text(x0 + 30, y, what, fontsize=6.8, color="#333")
    mat = material_of(key)
    printer, plate = MATERIAL.get(key, ("", ""))
    vol = part.volume / 1000.0
    frame(ax, name, number, [("Material", mat), ("Printer / plate", f"{printer}  {plate}"), ("Quantity", str(qty)),
                             ("Size (x y z)", f"{sx:.1f} x {sy:.1f} x {sz:.1f}"),
                             ("Solid volume", f"{vol:.1f} cm3 (about {vol * DENSITY.get(mat, 1.25):.0f} g if solid)")],
          f"{scale[0]}:{scale[1]}")
    pdf.savefig(fig); plt.close(fig)


ASSEMBLIES = [
    ("A-01", "Base and turntable", ("base_", "pod_", "platter", "spring_mast"), ("base",)),
    ("A-02", "Shoulder joint", ("shoulder_",), ("shoulder",)),
    ("A-03", "Elbow joint and upper arm", ("elbow_", "upper_arm"), ("elbow",)),
    ("A-04", "Forearm and wrist", ("forearm", "wrist_"), ("wrist", "roll")),
    ("A-05", "Gripper", ("gripper_",), ("gripper",)),
]


def assembly_sheet(pdf, number, title, prefixes, joint_imgs, asm, pn_of):
    W, H = A3
    fig = plt.figure(figsize=(W / 25.4, H / 25.4))
    ax = fig.add_axes([0, 0, 1, 1]); ax.set_xlim(0, W); ax.set_ylim(0, H); ax.set_aspect("equal"); ax.axis("off")
    keys = [k for k in asm if k.startswith(prefixes)]
    img = OUT / "tmp" / f"{number}.png"
    printed = {k for k in keys if pn_of(k)}
    iso_image([asm[k] for k in keys], img, size=(1200, 900),
              colors={i: ("#3A3D42" if pn_of(k) else "#C9A23A") for i, k in enumerate(keys)})
    ax.imshow(plt.imread(img), extent=(14, 214, 64, 214))
    ax.text(14, 218, "ASSEMBLED (dark: printed parts, gold: bought parts)", fontsize=7, color="#444")
    x = 220
    for j, jn in enumerate(joint_imgs[:2]):
        for view in ("exploded", "section"):
            pth = ROOT / "out" / "renders" / f"joint_{jn}_{view}.png"
            if pth.exists():
                im = plt.imread(pth)
                h = 92 * im.shape[0] / im.shape[1]
                y = 196 - (0 if view == "exploded" else 100) - j * 0
                if j == 0:
                    ax.imshow(im, extent=(x, x + 92, y, y + h)) if view == "exploded" else ax.imshow(im, extent=(x + 96, x + 188, 196 - h + 92 - 92 + 4, 196 - h + 92 + 4 - 92 + h))
    # parts list
    counts = Counter()
    for k in keys:
        pn = pn_of(k)
        label = pn[1] if pn else k.split("_", 1)[1] if "_" in k else k
        counts[(pn[0] if pn else "bought", label)] += 1
    y = 58
    ax.text(14, y, "PARTS LIST", fontsize=7.5, weight="bold")
    col = 0
    for i, ((pn, label), n) in enumerate(sorted(counts.items(), key=lambda t: (t[0][0] == "bought", t[0]))):
        cx = 14 + 66 * (i // 9); cy = y - 5 - 4.6 * (i % 9)
        ax.text(cx, cy, f"{pn:<8} {n} x {label}", fontsize=6.3, family="monospace")
    frame(ax, title, number, [("Contents", f"{len(printed)} printed parts, {len(keys) - len(printed)} bought or vitamin"),
                              ("Guide", "docs/guides/arm-v0-assembly.md"), ("Renders", "tools/render_joints.py")], "NTS")
    pdf.savefig(fig); plt.close(fig)


def main(argv):
    OUT.mkdir(parents=True, exist_ok=True)
    parts = {}
    parts.update(rig.all_parts())
    parts.update(arm.all_parts())
    order = []
    for plate, names in PLATES.items():
        if plate.startswith("p2s_day1"):
            continue
        for n in names:
            if n not in order:
                order.append(n)
    if argv[:1] == ["part"]:
        with PdfPages(OUT / f"{argv[1]}.pdf") as pdf:
            part_sheet(pdf, argv[1], parts[argv[1]], "AA-TEST", 1)
        print("wrote", OUT / f"{argv[1]}.pdf"); return
    # feet: one sheet, qty 6
    names = [n for n in order if not n.startswith("foot_")]
    names.insert(names.index("base_deck") + 1 if "base_deck" in names else 0, "foot_1")
    pn = {}
    for i, n in enumerate(names, 1):
        pn[n] = (f"AA-{i:02d}", "foot" if n == "foot_1" else n)
    asm = arm.assembly()
    ASM_KEY = {"sled": "sled_", "hub": "hub_", "coupler": "joint_coupler_", "guard": "guard_", "medallion": "medallion_"}

    def pn_of(key):
        if key in pn:
            return pn[key]
        for n in pn:
            if key == n or key.replace("base_coupler", "base_coupler_tube") == n:
                return pn[n]
        parts_ = key.split("_", 1)
        if len(parts_) == 2:
            j, role = parts_
            for cand in (f"{role}_{j}", f"joint_{role}_{j}", key):
                if cand in pn:
                    return pn[cand]
            if key.startswith("base_foot"):
                return pn["foot_1"]
        return None

    with PdfPages(OUT / "Aether_Arm_drawings.pdf") as pdf:
        # cover / index
        W, H = A3
        fig = plt.figure(figsize=(W / 25.4, H / 25.4)); ax = fig.add_axes([0, 0, 1, 1]); ax.set_xlim(0, W); ax.set_ylim(0, H); ax.axis("off")
        ax.text(20, 270, "AETHER ARM  -  drawing set", fontsize=22, weight="bold")
        ax.text(20, 258, f"Rev {REV}   {TODAY}   Printed parts and assemblies. Code CAD is master.", fontsize=10, color="#444")
        lines = [f"{a}   {t}" for a, t, _, _ in ASSEMBLIES] + [""] + [f"{pn[n][0]}   {pn[n][1]}" + ("  (x6)" if n == "foot_1" else "") for n in names]
        for i, l in enumerate(lines):
            ax.text(20 + 130 * (i // 30), 240 - 7 * (i % 30), l, fontsize=8.5, family="monospace")
        pdf.savefig(fig); plt.close(fig)
        for a, t, pre, jimgs in ASSEMBLIES:
            assembly_sheet(pdf, a, t, pre, jimgs, asm, pn_of)
            print("sheet", a, flush=True)
        for n in names:
            try:
                part_sheet(pdf, pn[n][1], parts[n], pn[n][0], 6 if n == "foot_1" else 1, key=n)
            except Exception as e:  # noqa: BLE001
                print("FAILED", n, e, flush=True); continue
            print("sheet", pn[n][0], n, flush=True)
    print("wrote", OUT / "Aether_Arm_drawings.pdf")


if __name__ == "__main__":
    main(sys.argv[1:])
