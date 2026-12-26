"""Shoulder attachment instructions: the whole arm with its sub-assemblies named, then exploded views with hardware
callouts for (1) the upright onto the platter and mast, (2) guard, medallion and upper arm onto the shoulder, and a
step-by-step page. Writes out/drawings/Shoulder_assembly.pdf.

Fastener positions come from the hole faces of the real parts, so the pictures follow the CAD.
"""
from __future__ import annotations

import sys
import textwrap
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import pyvista as pv
from build123d import Align, Cylinder, GeomType, Pos, Rot
from matplotlib.backends.backend_pdf import PdfPages

from cad import arm
from cad.params import P
from tools.hub_instructions import to_display
from tools.render_joints import mesh

OUT = ROOT / "out" / "drawings"
BOT = (Align.CENTER, Align.CENTER, Align.MIN)
F = P.fasteners

GROUPS = {
    "Base and electronics bay": ["base_housing", "base_deck", "pod_lid", "base_foot_1", "base_foot_2", "base_foot_3",
                                 "base_foot_4", "base_foot_5", "base_foot_6", "base_coupler"],
    "Platter and spring mast": ["platter", "spring_mast", "spring_cover"],
    "Shoulder (upright + joint)": ["shoulder_upright", "shoulder_bearing", "shoulder_hub", "shoulder_wheel80",
                                   "shoulder_coupler", "shoulder_sled", "shoulder_servo", "shoulder_rexshaft",
                                   "shoulder_pinion40", "shoulder_guard", "shoulder_guard_lid", "shoulder_medallion", "shoulder_med_spacers"],
    "Upper arm + elbow joint": ["upper_arm", "upper_arm_eyelet", "elbow_bearing", "elbow_hub", "elbow_wheel80",
                                "elbow_coupler", "elbow_sled", "elbow_servo", "elbow_rexshaft", "elbow_pinion40",
                                "elbow_guard", "elbow_guard_lid", "elbow_medallion", "elbow_med_spacers"],
    "Forearm and wrist": ["forearm", "forearm_hatch", "wrist_bracket", "wrist_pitch_servo", "wrist_roll_servo"],
    "Gripper": ["gripper_base", "gripper_servo", "gripper_deck", "gripper_pinion", "gripper_cover", "gripper_rack_a", "gripper_rack_b",
                "gripper_finger_a", "gripper_finger_b"],
}
GCOL = ["#3A3D42", "#6B4F2E", "#C9A23A", "#7A5BC7", "#2E7D6B", "#B0413E"]


def holes(part, r, tol=0.06):
    out = []
    for f in part.faces():
        try:
            if f.geom_type != GeomType.CYLINDER or f.radius is None or abs(f.radius - r) > tol:
                continue
            c = f.bounding_box().center()
        except Exception:  # noqa: BLE001
            continue
        out.append((round(c.X, 2), round(c.Y, 2), round(c.Z, 2)))
    return sorted(set(out))


def screw(length, head=(0, 0, 0), into="-z", csk=False):
    """M3 screw: head at `head`, shank pointing along `into`."""
    s = Pos(0, 0, -3.0) * Cylinder(2.75, 3.0, align=BOT) if not csk else \
        Pos(0, 0, -1.7) * Cylinder(2.9, 1.7, align=BOT)
    s += Cylinder(1.5, length, align=BOT)
    rot = {"+z": Rot(0, 0, 0), "-z": Rot(180, 0, 0), "+y": Rot(-90, 0, 0), "-y": Rot(90, 0, 0)}[into]
    return Pos(*head) * rot * s


def fasteners(a):
    """Hardware sets: name -> (list of screws, text)."""
    up = a["shoulder_upright"].bounding_box()
    cp = a["shoulder_coupler"].bounding_box()
    pl = a["platter"].bounding_box()
    md = a["shoulder_medallion"].bounding_box()
    t = P.links.skin
    sets = {}
    sets["foot"] = [screw(12, (x, y, pl.max.Z + P.base.upright_foot.thickness), "-z") for x, y, _ in holes(a["platter"], F.m3_insert_hole / 2)]
    sets["mast"] = [screw(8, (x, y, pl.min.Z + 2.5), "+z") for x, y, _ in holes(a["spring_mast"], F.m3_insert_hole / 2)]
    sets["upper"] = [screw(10, (x, cp.min.Y - t, z), "+y") for x, _, z in holes(a["shoulder_coupler"], F.m3_insert_hole / 2)]
    sets["guard"] = [screw(12, (x, up.max.Y, z), "-y") for x, y, z in holes(a["shoulder_guard"], P.guard.post.screw_pilot / 2) if y > 0]
    ld = a["shoulder_guard_lid"].bounding_box()
    sets["lid"] = [screw(10, (x, ld.min.Y, z), "+y") for x, _, z in holes(a["shoulder_guard_lid"], F.m3_clearance / 2)]
    sets["medallion"] = [screw(10, (x, md.max.Y, z), "-y", csk=True) for x, _, z in holes(a["shoulder_medallion"], F.m3_clearance / 2)]
    return sets


def plot(meshes, path, direction, up=(0, 0, 1), size=(1600, 1300), zoom=1.0, focus=None):
    p = pv.Plotter(off_screen=True, window_size=size)
    p.set_background("white")
    for m, col, op in meshes:
        p.add_mesh(m, color=col, specular=0.25, ambient=0.3, diffuse=0.75, opacity=op)
    pts = np.concatenate([m.points for m, _, _ in meshes])
    c = (pts.min(0) + pts.max(0)) / 2 if focus is None else np.asarray(focus)
    p.camera.focal_point = c
    p.camera.position = c + np.asarray(direction, float) * 1500
    p.camera.up = up
    p.reset_camera(); p.camera.zoom(zoom); p.render()
    p.screenshot(str(path))
    return p


def sheet(title):
    fig = plt.figure(figsize=(16.54, 11.69))
    ax = fig.add_axes([0, 0, 1, 1]); ax.set_xlim(0, 1.414); ax.set_ylim(0, 1); ax.axis("off")
    ax.text(0.03, 0.965, title, fontsize=15, weight="bold")
    return fig, ax


def place_image(ax, img, x0, y0, w, size):
    h = w * size[1] / size[0]
    ax.imshow(plt.imread(img), extent=(x0, x0 + w, y0, y0 + h))
    return lambda u, v: (x0 + u * w, y0 + v * h)


def callouts(ax, items, lx, color="#b03030", wrap=46, spacing=0.07):
    items = sorted(items, key=lambda t: t[1])
    prev = -1
    for (x, y), n, text in [(xy, n, t) for xy, n, t in [(i[0], i[2], i[3]) for i in items]]:
        pass
    prev = -1
    for (xy, yv, n, text) in items:
        x, y = xy
        ly = max(y, prev + spacing); prev = ly
        ax.annotate("", (x, y), (lx - 0.016, ly), arrowprops=dict(arrowstyle="-|>", lw=0.8, color=color, shrinkA=0, shrinkB=2))
        ax.add_patch(plt.Circle((lx, ly), 0.015, color=color, zorder=5))
        ax.text(lx, ly, n, color="white", ha="center", va="center", fontsize=10, weight="bold", zorder=6)
        ax.text(lx + 0.025, ly, textwrap.fill(text, wrap), fontsize=9, va="center")


def page_overview(pdf, a):
    img = OUT / "tmp" / "sh_overview.png"
    size = (1500, 1400)
    ms = []
    for (g, keys), col in zip(GROUPS.items(), GCOL):
        for k in keys:
            if k in a:
                ms.append((mesh(a[k], 0.15), col, 1.0))
    p = plot(ms, img, (1.0, -1.1, 0.55), size=size, zoom=1.1)
    anchors = {}
    for (g, keys), col in zip(GROUPS.items(), GCOL):
        bbs = [a[k].bounding_box() for k in keys if k in a]
        c = np.mean([[b.center().X, b.center().Y, b.center().Z] for b in bbs], axis=0)
        anchors[g] = to_display(p, tuple(c))
    p.close()
    fig, ax = sheet("AETHER ARM - the whole arm and its sub-assemblies")
    T = place_image(ax, img, 0.0, 0.03, 0.86, size)
    items = []
    for i, ((g, _), col) in enumerate(zip(GROUPS.items(), GCOL)):
        xy = T(*anchors[g])
        items.append((xy, xy[1], str(i + 1), g))
    callouts(ax, items, 0.90, wrap=34, spacing=0.09)
    ax.text(0.90, 0.22, "Build order", fontsize=11, weight="bold")
    ax.text(0.90, 0.20, textwrap.fill("1 base (day 4) -> 2 platter + mast -> 3 shoulder onto the platter -> 4 upper arm onto the "
                                      "shoulder -> spring -> 5 forearm and wrist -> 6 gripper (day 6).", 40), fontsize=9, va="top")
    pdf.savefig(fig); plt.close(fig)


def exploded_page(pdf, a, title, moves, sets, calls, direction, img_name, notes, zoom=1.0, context=()):
    size = (1500, 1400)
    ms, anchors = [], {}
    for k in context:
        ms.append((mesh(a[k], 0.2), "#C9CDD2", 0.35))
    for key, (keys, off, col) in moves.items():
        for k in keys:
            ms.append((mesh(Pos(*off) * a[k], 0.12), col, 1.0))
    for name, (off, col) in sets.items():
        for s in SETS[name]:
            ms.append((mesh(Pos(*off) * s, 0.05), col, 1.0))
    img = OUT / "tmp" / img_name
    p = plot(ms, img, direction, size=size, zoom=zoom)
    for n, (what, ref) in calls.items():
        if what == "part":
            keys, off, _ = moves[ref[0]]
            b = a[ref[1]].bounding_box()
            c = np.array([b.center().X, b.center().Y, b.center().Z]) + np.array(off)
        else:
            off, _ = sets[ref]
            b = SETS[ref][0].bounding_box()
            c = np.array([b.center().X, b.center().Y, b.center().Z]) + np.array(off)
        anchors[n] = to_display(p, tuple(c))
    p.close()
    fig, ax = sheet(title)
    T = place_image(ax, img, 0.0, 0.03, 0.80, size)
    items = []
    for n, (what, ref) in calls.items():
        xy = T(*anchors[n])
        items.append((xy, xy[1], n, CALLTEXT[n]))
    callouts(ax, items, 0.80, wrap=40, spacing=0.075)
    ax.text(1.12, 0.93, "NOTES", fontsize=11, weight="bold")
    yy = 0.90
    for t in notes:
        tt = textwrap.fill(t, 34)
        ax.text(1.12, yy, "- " + tt, fontsize=9, va="top", color="#333")
        yy -= 0.0135 * len(tt.splitlines()) + 0.016
    pdf.savefig(fig); plt.close(fig)


SETS: dict = {}
CALLTEXT: dict = {}


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    (OUT / "tmp").mkdir(exist_ok=True)
    a = arm.assembly()
    SETS.update(fasteners(a))
    shoulder = GROUPS["Shoulder (upright + joint)"]
    sh_body = [k for k in shoulder if k not in ("shoulder_guard_lid", "shoulder_medallion", "shoulder_med_spacers")]
    upper = GROUPS["Upper arm + elbow joint"]
    base_ctx = [k for k in GROUPS["Base and electronics bay"]]
    with PdfPages(OUT / "Shoulder_assembly.pdf") as pdf:
        page_overview(pdf, a)
        # (1) upright onto the platter, mast under it
        CALLTEXT.update({
            "1": "Platter (on the lazy-Susan bearing, bolted to the coupler tube). 4 M3 inserts in its top for the upright foot (adult sets them)",
            "2": "Spring mast: sits on the platter, behind the shoulder",
            "3": "2 x M3 x 8 UP from under the platter into the mast's inserts (fit before the platter goes on)",
            "4": "Shoulder upright with its joint already built (hub, gear, coupler, sled, servo, pinion)",
            "5": "4 x M3 x 12 DOWN through the 8 mm foot lugs (outside the gussets) into the platter inserts",
        })
        exploded_page(pdf, a, "STEP A - shoulder upright onto the platter",
                      {"plat": (["platter"], (0, 0, 0), "#6B4F2E"), "mast": (["spring_mast"], (0, 0, 0), "#8A6A40"),
                       "up": (sh_body, (0, 0, 110), "#C9A23A")},
                      {"foot": ((0, 0, 124), "#151515"), "mast": ((0, 0, -35), "#151515")},
                      {"1": ("part", ("plat", "platter")), "2": ("part", ("mast", "spring_mast")), "3": ("set", "mast"),
                       "4": ("part", ("up", "shoulder_upright")), "5": ("set", "foot")},
                      (0.55, -1.2, 0.35), "sh_stepA.png",
                      ["Order matters: the platter goes onto the coupler tube FIRST (3 M3 x 8 from the top); the shoulder then hangs over those screws.",
                       "The foot screws sit on lugs outside the upright body, so a hex key reaches them straight down (ADR-025).",
                       "The foot screws are M3 x 12: 8 mm foot + 4 mm into the insert (ADR-026 thickened the foot).",
                       "Mast screws are M3 x 8 (not M3 x 10: a 10 bottoms out in the mast's 5.5 mm insert hole).",
                       "Build the shoulder gear joint into the upright first (Hub_joint_assembly.pdf, shoulder page).",
                       "The servo cable leaves the sled's side exit toward the tower and runs down the upright to the base."],
                      zoom=1.05, context=base_ctx)
        # (2) guard, medallion, upper arm
        CALLTEXT.clear()
        CALLTEXT.update({
            "1": "Shoulder upright on the platter",
            "2": "Brass guard LID over the mesh, after the gear, coupler and mesh are set (the guard RING went on before the gear)",
            "3": "3 x M3 x 10 DOWN through the lid bosses into the ring's buttresses (thread straight in, snug)",
            "4": "Brass medallion on 3 x 3 mm spacers (it stands over the retainer flange), cable notch pointing down",
            "5": "3 x M3 x 10 countersunk through the medallion and spacers into the upright's back inserts",
            "6": "Upper arm (with the elbow joint built in) onto the shoulder coupler face",
            "7": "4 x M3 x 10 down the upper arm's deep wells into the shoulder coupler's 4 inserts (ADR-032)",
        })
        exploded_page(pdf, a, "STEP B - guard, medallion and upper arm onto the shoulder",
                      {"up": (sh_body, (0, 0, 0), "#C9A23A"), "guard": (["shoulder_guard_lid"], (0, -60, 0), "#D8B24A"),
                       "med": (["shoulder_medallion", "shoulder_med_spacers"], (0, 55, 0), "#B8892F"), "ua": (upper, (0, -150, 0), "#7A5BC7")},
                      {"lid": ((0, -85, 0), "#151515"), "medallion": ((0, 85, 0), "#151515"), "upper": ((0, -190, 0), "#151515")},
                      {"1": ("part", ("up", "shoulder_upright")), "2": ("part", ("guard", "shoulder_guard_lid")),
                       "3": ("set", "lid"), "4": ("part", ("med", "shoulder_medallion")), "5": ("set", "medallion"),
                       "6": ("part", ("ua", "upper_arm")), "7": ("set", "upper")},
                      (1.0, -0.55, 0.45), "sh_stepB.png",
                      ["The guard is two parts (ADR-029): the RING (posts + skirt, 3 M3 x 12 from the back) goes on BEFORE the gear, because the gear can't pass a closed lid; the LID goes on last, before the upper arm, which covers it.",
                       "Set the shoulder servo's ID and centre it before fitting the pinion, so the arm's zero pose is upright.",
                       "The upper arm goes on pointing straight up (zero pose).",
                       "Then rig the spring (adult): see Spring_mast_and_retention.pdf (spring 56 mm loop to loop with the arm upright).",
                       "Check: lift the arm level and let go gently; it should sink slowly."],
                      zoom=1.0, context=["platter", "spring_mast"])
        # (3) steps
        steps = [
            (base_ctx + ["platter", "spring_mast"], "1. Base built, deck on, lazy-Susan and platter bolted to the coupler tube; mast screwed to the platter from underneath (2 M3 x 8)."),
            (sh_body, "2. Build the shoulder joint into the upright: bearing, hub, top hat (3 M3 x 8), guard RING (3 M3 x 12 from the back), gear (web down), coupler, 6 M3 x 8; sled + servo; pinion."),
            (base_ctx + ["platter", "spring_mast"] + sh_body, "3. Stand the upright on the platter and bolt the foot down: 4 M3 x 12 into the platter inserts."),
            (base_ctx + ["platter", "spring_mast"] + shoulder, "4. Set the mesh, then fit the guard LID (3 M3 x 10 down into the ring) and the medallion on its 3 spacers (3 M3 x 10 countersunk)."),
            (base_ctx + ["platter", "spring_mast"] + shoulder + upper, "5. Bolt the upper arm to the shoulder coupler, pointing up: 4 M3 x 10. Rig the spring (Spring_mast_and_retention.pdf)."),
            (list(a.keys()), "6. Done with the shoulder: the forearm, wrist and gripper follow on day 6."),
        ]
        fig, ax = sheet("STEP BY STEP - attaching the shoulder")
        for i, (keys, text) in enumerate(steps):
            img = OUT / "tmp" / f"sh_step_{i + 1}.png"
            ms = [(mesh(a[k], 0.2), GCOL[next(j for j, g in enumerate(GROUPS.values()) if k in g)] if any(k in g for g in GROUPS.values()) else "#999999", 1.0) for k in keys]
            pp = plot(ms, img, (1.0, -1.1, 0.55), size=(800, 700), zoom=1.1)
            pp.close()
            col, row = i % 3, i // 3
            x0, y0 = 0.03 + col * 0.46, 0.50 - row * 0.46
            ax.imshow(plt.imread(img), extent=(x0, x0 + 0.42, y0 + 0.075, y0 + 0.075 + 0.42 * 700 / 800 * 0.98))
            ax.text(x0, y0 + 0.07, textwrap.fill(text, 72), fontsize=9, va="top")
        pdf.savefig(fig); plt.close(fig)
    print("wrote", OUT / "Shoulder_assembly.pdf")


if __name__ == "__main__":
    main()
