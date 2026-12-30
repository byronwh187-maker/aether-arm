"""Spring mast region and joint retention detail sheets (ADR-026/027/028).

Pages: (1) the shoulder/mast region with callouts, (2) the mast exploded with every fastener and the spring,
(3) a section through the mast centre plane with the spring, pins and cord rigged, plus the platter lobe from above,
(4) spring install and rigging steps, (5) what holds each joint along its axis: section of the shoulder joint and
the pan joint. Writes out/drawings/Spring_mast_and_retention.pdf. Geometry comes from the CAD.
"""
from __future__ import annotations

import math
import sys
import textwrap
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from build123d import Align, Box, Cylinder, Location, Pos, Rot, Torus
from matplotlib.backends.backend_pdf import PdfPages

from cad import arm
from cad.params import P
from cad.rig import H
from tools.hub_instructions import to_display
from tools.render_joints import mesh
from tools.shoulder_instructions import callouts, place_image, plot, screw, sheet

OUT = ROOT / "out" / "drawings"
BOT = (Align.CENTER, Align.CENTER, Align.MIN)
SP, F = P.spring, P.fasteners
MY = SP.mast_y
Z_PLAT = None            # platter top (world), set in main()

BRASS, BRONZE, BLACK, STEEL, GREY = "#C9A23A", "#8A6A40", "#3A3D42", "#9AA3AD", "#C9CDD2"


def m2(length, head, into):
    s = Pos(0, 0, -1.6) * Cylinder(1.9, 1.6, align=BOT) + Cylinder(1.0, length, align=BOT)
    rot = {"+y": Rot(-90, 0, 0), "-y": Rot(90, 0, 0)}[into]
    return Pos(*head) * rot * s


def nut(center, axis="y"):
    from build123d import RegularPolygon, extrude
    n = extrude(RegularPolygon(3.2, 6), amount=4.0) - Cylinder(1.5, 4, align=BOT)
    return Pos(*center) * Rot(-90, 0, 0) * n


def spring_model(z0, length):
    """Extension spring standing on the lower pin: loop, coil body, loop. z0 = pin centre (world)."""
    od, wire = SP.selected.od, 1.0
    r = od / 2 - wire / 2
    loop_r = r * 0.8
    body0, body1 = z0 + loop_r + 0.5, z0 + length - loop_r - 0.5
    parts = []
    n = max(4, int((body1 - body0) / 1.6))
    for i in range(n):
        parts.append(Pos(0, MY, body0 + (body1 - body0) * (i + 0.5) / n) * Torus(r, wire / 2))
    parts.append(Pos(0, MY, z0) * Rot(90, 0, 0) * Torus(loop_r, wire / 2))
    parts.append(Pos(0, MY, z0 + length) * Rot(90, 0, 0) * Torus(loop_r, wire / 2))
    s = parts[0]
    for p in parts[1:]:
        s = s + p
    return s


def cord(points, r=0.6):
    """Cord as cylinders between successive points."""
    out = None
    for a, b in zip(points[:-1], points[1:]):
        a, b = np.array(a, float), np.array(b, float)
        v = b - a
        L = np.linalg.norm(v)
        c = Cylinder(r, L, align=BOT)
        z = np.array([0, 0, 1.0])
        axis = np.cross(z, v / L)
        ang = math.degrees(math.acos(np.clip(np.dot(z, v / L), -1, 1)))
        if np.linalg.norm(axis) > 1e-9:
            from build123d import Axis
            c = c.rotate(Axis((0, 0, 0), tuple(axis / np.linalg.norm(axis))), ang)
        c = Pos(*a) * c
        out = c if out is None else out + c
    return out


def rig_geometry(a):
    k = arm.kinematics()["cord"]
    guide, eye = k["guide"], k["eyelet"]
    x0 = SP.selected.initial_tension_n / SP.selected.rate_n_mm
    d_min = SP.arm_eyelet - SP.anchor_above_axis
    stretch = d_min - x0
    pin_z = Z_PLAT + min(SP.pin_heights)
    length = SP.selected.free_length + stretch        # loop to loop, arm upright
    mouth = (0.0, MY, Z_PLAT + arm.mast_height())
    return dict(guide=guide, eye=eye, x0=x0, d_min=d_min, stretch=stretch, pin_z=pin_z, length=length, mouth=mouth)


def hardware(a, g):
    sets = {}
    sets["mast"] = [screw(8, (x, MY, Z_PLAT - P.base.platter_thickness - 0.01), "+z") for x in arm.MAST_SCREWS_X]
    hy = MY - SP.mast_thickness / 2
    sets["pin"] = [screw(25, (0, hy, Z_PLAT + min(SP.pin_heights)), "+y")]
    sets["nut"] = [nut((0, MY + SP.mast_thickness / 2, Z_PLAT + min(SP.pin_heights)))]
    sets["cover"] = [m2(8, (x, hy - SP.slot.cover, Z_PLAT + z), "+y") for x, z in arm._mast_cover_screws()]
    sets["spring"] = [spring_model(g["pin_z"], g["length"])]
    sets["cord"] = [cord([(0, MY, g["pin_z"] + g["length"]), g["mouth"], g["eye"]])]
    return sets


def page_overview(pdf, a, g):
    size = (1500, 1400)
    keys = {"platter": BRONZE, "spring_mast": BLACK, "spring_cover": BRASS, "shoulder_upright": "#555a60",
            "upper_arm": "#7A5BC7", "upper_arm_eyelet": "#9C84D8", "shoulder_guard": "#D8B24A", "shoulder_coupler": "#777777"}
    ms = [(mesh(a[k], 0.15), c, 1.0) for k, c in keys.items()]
    ms += [(mesh(a[k], 0.3), GREY, 0.25) for k in ("base_housing", "base_deck", "pod_lid")]
    ms.append((mesh(hardware(a, g)["cord"][0], 0.1), "#B03030", 1.0))
    img = OUT / "tmp" / "sp_overview.png"
    p = plot(ms, img, (0.9, -1.25, 0.45), size=size, zoom=1.6, focus=(0, -30, 140))
    pts = {
        "1": a["platter"].bounding_box().center() + (0, -60, 0),
        "2": (0, MY - 8, Z_PLAT + 4),
        "3": (0, MY - 10, Z_PLAT + 50),
        "4": (0, MY - 10, Z_PLAT + 72),
        "5": g["mouth"],
        "6": g["eye"],
        "7": (-55, 15, Z_PLAT + 8),
        "8": (27, 20, Z_PLAT + 14),
    }
    anchors = {n: to_display(p, tuple(v) if not hasattr(v, "X") else (v.X, v.Y, v.Z)) for n, v in pts.items()}
    p.close()
    fig, ax = sheet("SPRING MAST REGION - what is where (ADR-026, ADR-028)")
    T = place_image(ax, img, 0.0, 0.03, 0.80, size)
    text = {
        "1": "Platter with a lobe under the mast: the whole mast foot now lands on the platter, 4 mm margin all round",
        "2": "Mast foot: rounded (stadium) 56 x 17 mm, 8 mm tall; 2 M3 x 8 up from under the platter at the foot ends",
        "3": "Spring mast: hollow, deepest at the platter (bending root). Spring lives inside",
        "4": "Brass porthole cover over the spring slot, 4 x M2 x 8. Portholes show the spring working",
        "5": f"Cord mouth: the zero-length point, {SP.anchor_above_axis:.1f} mm above the shoulder axis",
        "6": f"Eyelet post on the upper arm, {SP.arm_eyelet:.0f} mm from the shoulder axis. Cord (red) ties off here",
        "7": "Upright foot: 8 mm thick, 6 mm gussets beside the sled, new webs in the plate plane out onto the bolt lugs",
        "8": "4 x M3 x 12 foot bolts on the lugs, in front of the webs: straight down with a hex key",
    }
    callouts(ax, [(T(*anchors[n]), T(*anchors[n])[1], n, text[n]) for n in pts], 0.82, wrap=44, spacing=0.085)
    ax.text(0.03, 0.06, textwrap.fill(
        "The mast sits outboard of the upper arm (centre plane y = -64.5) so the cord runs in the same plane as the eyelet "
        "post. That plane is fixed by the arm, which is why the platter grows a lobe instead of the mast moving inboard.", 120),
        fontsize=9, color="#333")
    pdf.savefig(fig); plt.close(fig)


def page_exploded(pdf, a, g):
    sets = hardware(a, g)
    size = (1500, 1400)
    moves = {"platter": ((0, 0, 0), BRONZE), "spring_mast": ((0, 0, 45), BLACK), "spring_cover": ((0, -80, 45), BRASS)}
    hw = {"mast": ((0, 0, -22), "#151515"), "pin": ((0, -30, 45), "#151515"), "nut": ((0, 22, 45), "#151515"),
          "cover": ((0, -110, 45), "#151515"), "spring": ((0, -45, 45), STEEL)}
    ms = [(mesh(Pos(*o) * a[k], 0.12), c, 1.0) for k, (o, c) in moves.items()]
    for n, (o, c) in hw.items():
        for s in sets[n]:
            ms.append((mesh(Pos(*o) * s, 0.05), c, 1.0))
    img = OUT / "tmp" / "sp_exploded.png"
    p = plot(ms, img, (1.25, -0.75, 0.4), size=size, zoom=1.25)

    def c_of(part, o):
        b = part.bounding_box().center()
        return (b.X + o[0], b.Y + o[1], b.Z + o[2])
    pts = {"1": c_of(a["platter"], (0, -55, 0)), "2": c_of(sets["mast"][0], hw["mast"][0]),
           "3": c_of(a["spring_mast"], moves["spring_mast"][0]), "4": c_of(sets["spring"][0], hw["spring"][0]),
           "5": c_of(sets["pin"][0], hw["pin"][0]), "6": c_of(sets["nut"][0], hw["nut"][0]),
           "7": c_of(a["spring_cover"], moves["spring_cover"][0]), "8": c_of(sets["cover"][0], hw["cover"][0])}
    anchors = {n: to_display(p, v) for n, v in pts.items()}
    p.close()
    fig, ax = sheet("SPRING MAST - exploded, with every fastener")
    T = place_image(ax, img, 0.0, 0.03, 0.80, size)
    text = {
        "1": "Platter (PETG-CF). 2 counterbored holes under the mast foot",
        "2": "2 x M3 x 8 socket head UP through the platter into heat-set inserts in the mast foot (adult sets inserts)",
        "3": "Spring mast (PETG-CF), printed on its side, slot face down. Inserts: 2 x M3 in the foot",
        "4": f"Extension spring {SP.selected.status.split('(')[0].strip()}: {SP.selected.od} OD, {SP.selected.free_length} free, {SP.selected.rate_n_mm} N/mm",
        "5": "Spring pin: M3 x 25 socket head through the mast, through the spring's bottom loop (lower hole, 4 mm up)",
        "6": "M3 nyloc nut on the inboard face. Snug only: the pin must not crush the mast",
        "7": "Porthole cover (brass PLA), 2 mm",
        "8": "4 x M2 x 8 into the mast walls (self-tapping into 1.8 mm pilots)",
    }
    callouts(ax, [(T(*anchors[n]), T(*anchors[n])[1], n, text[n]) for n in pts], 0.82, wrap=44, spacing=0.08)
    pdf.savefig(fig); plt.close(fig)


def page_section(pdf, a, g):
    """Cut everything at the mast centre plane and look from outboard (-y)."""
    sets = hardware(a, g)
    cut = Pos(0, MY - 100, 0) * Box(400, 200, 600)            # keeps y > MY: the half toward the arm
    keys = {"platter": BRONZE, "spring_mast": BLACK, "upper_arm": "#7A5BC7", "shoulder_upright": "#555a60"}
    ms = []
    win = Pos(0, -20, Z_PLAT + 52) * Box(150, 150, 135)
    for k, c in keys.items():
        part = a[k] - cut if k in ("platter", "spring_mast") else a[k] & win
        ms.append((mesh(part, 0.1), c, 1.0 if k in ("platter", "spring_mast") else 0.35))
    for n, c in (("spring", STEEL), ("cord", "#B03030"), ("pin", "#151515"), ("nut", "#151515"), ("mast", "#151515")):
        for s in sets[n]:
            ms.append((mesh(s, 0.05), c, 1.0))
    img = OUT / "tmp" / "sp_section.png"
    size = (1100, 1500)
    p = plot(ms, img, (0, -1, 0), size=size, zoom=1.05)
    pts = {"1": (0, MY, g["pin_z"]), "2": (0, MY, g["pin_z"] + g["length"] / 2), "3": (0, MY, g["pin_z"] + g["length"]),
           "4": g["mouth"], "5": g["eye"], "6": (arm.MAST_SCREWS_X[1], MY, Z_PLAT - 3)}
    anchors = {n: to_display(p, v) for n, v in pts.items()}
    p.close()
    fig, ax = sheet("SPRING MAST - section on the mast centre plane, spring rigged (arm upright)")
    T = place_image(ax, img, 0.0, 0.03, 0.62 * 0.95, size)
    text = {
        "1": "Bottom loop on the M3 pin, 4 mm above the platter (the 11 mm hole is a spare)",
        "2": f"Spring inside the 12 mm bore. Arm upright: stretched {g['stretch']:.0f} mm, {g['length']:.0f} mm loop to loop",
        "3": "Top loop: cord tied on with a palomar knot",
        "4": "Cord up the 4 mm guide and out of the rounded mouth (the zero-length point)",
        "5": "Eyelet post on the upper arm: cord through the 3 mm hole, tied off",
        "6": "M3 x 8 up through the platter into the foot insert (one each end)",
    }
    callouts(ax, [(T(*anchors[n]), T(*anchors[n])[1], n, text[n]) for n in pts], 0.62, wrap=40, spacing=0.09)
    # platter lobe from above (small inset), drawn from the CAD outline
    sub = fig.add_axes([0.70, 0.08, 0.27, 0.36])
    plat = arm.platter()
    for e in plat.edges():
        bb = e.bounding_box()
        if abs(bb.max.Z - P.base.platter_thickness) > 0.01 or abs(bb.min.Z - P.base.platter_thickness) > 0.01:
            continue
        pts2 = np.array([[v.X, v.Y] for v in [e.position_at(t) for t in np.linspace(0, 1, 30)]])
        sub.plot(pts2[:, 0], pts2[:, 1], color="#6B4F2E", lw=0.9)
    from build123d import SlotCenterToCenter
    foot = arm._mast_foot_plan()
    for e in foot.edges():
        pts2 = np.array([[v.X, v.Y + MY] for v in [e.position_at(t) for t in np.linspace(0, 1, 30)]])
        sub.plot(pts2[:, 0], pts2[:, 1], color="#111", lw=1.4)
    th = np.linspace(0, 2 * np.pi, 200)
    sub.plot(65 * np.cos(th), 65 * np.sin(th), ls=":", color="#999999", lw=0.8)
    sub.text(0, 50, "old r65 edge (dotted)", ha="center", fontsize=7, color="#777777")
    sub.text(0, MY - 18, "mast foot on the lobe", ha="center", fontsize=8)
    for x in arm.MAST_SCREWS_X:
        sub.plot([x], [MY], marker="o", ms=4, color="#b03030")
    sub.set_aspect("equal"); sub.set_xlim(-75, 75); sub.set_ylim(-85, 70); sub.axis("off")
    sub.set_title("Platter from above", fontsize=9)
    ax.text(0.99, 0.93, "RIGGING GEOMETRY", fontsize=11, weight="bold")
    lines = [f"Shoulder axis to mouth: a = {SP.anchor_above_axis:.1f} mm",
             f"Shoulder axis to eyelet: b = {SP.arm_eyelet:.0f} mm",
             f"Spring: k = {SP.selected.rate_n_mm} N/mm, initial tension {SP.selected.initial_tension_n} N",
             f"  -> initial tension = {g['x0']:.1f} mm of 'virtual' stretch",
             f"Arm upright: cord out of mouth = b - a = {g['d_min']:.1f} mm",
             f"Tie off so the spring is stretched {g['d_min']:.1f} - {g['x0']:.1f} = {g['stretch']:.1f} mm",
             f"  = {g['length']:.0f} mm loop to loop (free {SP.selected.free_length})",
             f"Arm level: stretch {math.hypot(SP.anchor_above_axis, SP.arm_eyelet) - g['x0']:.0f} mm, ~{SP.selected.rate_n_mm * math.hypot(SP.anchor_above_axis, SP.arm_eyelet):.0f} N in the cord",
             f"Cancels {SP.balance_fraction:.0%} of the arm's own weight at every angle",
             "Cord: the 1.5 mm braided Dyneema you bought (or 0.5 mm PE line, 50 lb+): 5x the peak load"]
    yy = 0.90
    for t in lines:
        ax.text(0.99, yy, t, fontsize=9, va="top", color="#222"); yy -= 0.025
    pdf.savefig(fig); plt.close(fig)


def page_steps(pdf, a, g):
    sets = hardware(a, g)
    fig, ax = sheet("SPRING - install and rigging (adult job)")
    # two pictures: slot open with the spring in, and closed up
    shots = []
    for i, cover in enumerate((False, True)):
        win = Pos(0, -20, Z_PLAT + 52) * Box(150, 150, 135)
        ms = [(mesh(a["platter"], 0.15), BRONZE, 1.0), (mesh(a["spring_mast"], 0.12), BLACK, 1.0),
              (mesh(a["upper_arm"] & win, 0.2), "#7A5BC7", 0.45), (mesh(a["shoulder_upright"] & win, 0.2), "#555a60", 0.4)]
        for n, c in (("spring", STEEL), ("cord", "#B03030"), ("pin", "#151515")):
            for s in sets[n]:
                ms.append((mesh(s, 0.05), c, 1.0))
        if cover:
            ms.append((mesh(a["spring_cover"], 0.1), BRASS, 1.0))
            for s in sets["cover"]:
                ms.append((mesh(s, 0.05), "#151515", 1.0))
        img = OUT / "tmp" / f"sp_step_{i}.png"
        pp = plot(ms, img, (0.35, -1.3, 0.25), size=(800, 1100), zoom=1.7)
        pp.close()
        shots.append(img)
    w = 0.31
    ax.imshow(plt.imread(shots[0]), extent=(0.02, 0.02 + w, 0.07, 0.07 + w * 1100 / 800))
    ax.imshow(plt.imread(shots[1]), extent=(0.34, 0.34 + w, 0.07, 0.07 + w * 1100 / 800))
    ax.text(0.18, 0.04, "Slot open: spring hooked and pinned", ha="center", fontsize=9)
    ax.text(0.50, 0.04, "Cover on: 4 x M2 x 8", ha="center", fontsize=9)
    steps = [
        "Before the platter goes on the tube: adult sets 2 M3 inserts in the mast foot. Screw the mast to the platter "
        "with 2 M3 x 8 from underneath (ADR-028). Then the platter goes onto the coupler tube as before.",
        "Fit the shoulder and the upper arm (Shoulder_assembly.pdf). Leave the spring cover OFF.",
        "Tie about 150 mm of the braided cord to the spring's top loop (palomar knot, tail trimmed to 3 mm, "
        "dab of CA on the knot).",
        "Feed the free end up the mast slot, through the 4 mm guide and out of the mouth. Lower the spring into the "
        "slot, bottom loop first, until the loop sits behind the lower pin hole (look through the hole).",
        "Push the M3 x 25 pin in from the outboard face, through the loop, out of the inboard wall. Nyloc on, snug.",
        f"Stand the arm straight up (zero pose, servos limp). Thread the cord through the eyelet post. Pull until the "
        f"spring is {g['length']:.0f} mm loop to loop (stretched {g['stretch']:.0f} mm: measure through the slot), "
        "and tie off with two half hitches plus a stopper knot. CA on the knot.",
        "Check: tilt the arm level and let go gently. It should sink slowly (70% balance), never spring up. "
        "If it rises, re-tie with less stretch; if it drops fast, add 2 mm.",
        "Fit the porthole cover: 4 x M2 x 8, snug.",
    ]
    yy = 0.93
    ax.text(0.68, yy, "STEPS", fontsize=11, weight="bold"); yy -= 0.03
    for i, t in enumerate(steps):
        tt = textwrap.fill(t, 62)
        ax.text(0.68, yy, f"{i + 1}.", fontsize=9.5, weight="bold", va="top")
        ax.text(0.70, yy, tt, fontsize=9.5, va="top")
        yy -= 0.0165 * len(tt.splitlines()) + 0.012
    yy -= 0.01
    ax.text(0.68, yy, "SAFETY (kids help, adults rig)", fontsize=10.5, weight="bold", color="#b03030"); yy -= 0.028
    for t in ["Pinch point: a stretched spring closes hard. Fingers out of the slot while the arm moves; the cover "
              "stays on whenever the arm is powered.",
              "Wear glasses while tensioning: a slipping knot can whip the cord.",
              "Never let the arm swing down with the cord tied and the servos off: hold it.",
              "Sharp edges: deburr the M3 pin end and any carbon-fibre PETG edges on the slot with a file."]:
        tt = textwrap.fill(t, 64)
        ax.text(0.68, yy, "- " + tt, fontsize=9, va="top", color="#5a1a1a")
        yy -= 0.0155 * len(tt.splitlines()) + 0.008
    pdf.savefig(fig); plt.close(fig)


def joint_section(a, prefix, extra, img, direction, focus, plane_cut, size=(1300, 1200), zoom=1.0, crop=(120, 120, 120)):
    """Cut a joint's parts through its axis plane (CAD cut, so the faces are solid) and render."""
    cols = {"bearing": STEEL, "hub": "#E07B39", "retainer": "#2E9E5B", "wheel80": "#D9D9D9", "coupler": "#4C78A8",
            "pinion40": "#777777", "rexshaft": "#999999"}
    ms = []
    keep = Pos(*focus) * Box(*crop)
    for role, col in cols.items():
        k = f"{prefix}_{role}"
        if k in a:
            q = (a[k] - plane_cut) & keep
            if q.volume > 0.01:
                ms.append((mesh(q, 0.05), col, 1.0))
    for k, col, op in extra:
        q = (a[k] - plane_cut) & keep
        if q.volume > 0.01:
            ms.append((mesh(q, 0.1), col, op))
    p = plot(ms, img, direction, size=size, zoom=zoom, focus=focus)
    return p


def callouts_col(ax, items, lx, y_top, step, wrap=40, color="#b03030"):
    """Labels in a column from y_top down, ordered by anchor height, so two groups never collide."""
    items = sorted(items, key=lambda t: -t[1])
    for i, (xy, _, n, text) in enumerate(items):
        ly = y_top - i * step
        ax.annotate("", xy, (lx - 0.016, ly), arrowprops=dict(arrowstyle="-|>", lw=0.8, color=color, shrinkA=0, shrinkB=2))
        ax.add_patch(plt.Circle((lx, ly), 0.015, color=color, zorder=5))
        ax.text(lx, ly, n, color="white", ha="center", va="center", fontsize=9, weight="bold", zorder=6)
        ax.text(lx + 0.025, ly, textwrap.fill(text, wrap), fontsize=9, va="center")


def page_retention(pdf, a):
    fig, ax = sheet("WHAT HOLDS EACH JOINT TOGETHER ALONG ITS AXIS (ADR-027)")
    # shoulder joint: axis along world -y through (0, ?, 163.47). cut away x > 0
    k = arm.kinematics()["joints"]
    sh = a["shoulder_hub"].bounding_box().center()
    cut = Pos(100, 0, 0) * Box(200, 600, 600)
    img1 = OUT / "tmp" / "ret_shoulder.png"
    p = joint_section(a, "shoulder", [("shoulder_upright", "#555a60", 1.0), ("shoulder_guard", "#D8B24A", 1.0),
                                      ("shoulder_gauge_keeper", "#B8892F", 1.0), ("shoulder_gauge_sun", "#C9A23A", 1.0)],
                      img1, (1, 0, 0), (0, sh.Y + 8, sh.Z + 6), cut, size=(1300, 1100), zoom=1.05, crop=(120, 84, 82))
    rb = a["shoulder_retainer"].bounding_box()
    bb = a["shoulder_bearing"].bounding_box()
    gb = a["shoulder_wheel80"].bounding_box()
    pts1 = {"1": (0, bb.center().Y, bb.max.Z - 1), "2": (0, bb.min.Y - 0.5, sh.Z + 16.0),
            "3": (0, rb.center().Y, sh.Z - 16.0), "4": (0, rb.max.Y - 1.5, sh.Z - 11.25),
            "5": (0, gb.min.Y - 0.4, gb.max.Z - 2), "6": (0, rb.max.Y - 1.0, sh.Z - 17.5)}
    an1 = {n: to_display(p, v) for n, v in pts1.items()}
    p.close()
    T = place_image(ax, img1, 0.02, 0.47, 0.50, (1300, 1100))
    txt1 = {
        "1": "6806 bearing: outer race in the tower pocket (snug), sits on the pocket step",
        "2": "Hub shoulder presses DOWN on the inner race (push-in load path)",
        "3": "NEW top-hat retainer (green): rim presses UP on the inner race only; its tube runs down the bore",
        "4": "3 x M3 x 8 up into NEW inserts in the hub axle end: inner race clamped between shoulder and cup",
        "5": "Gear-guard lid 0.8 mm above the 80T rim: the backstop if the arm is pulled outward",
        "6": "Flange 0.4 mm off the plate's back face: a pull-out load goes hub -> cup -> flange -> PLATE, not into the bearing's fit",
    }
    callouts_col(ax, [(T(*an1[n]), T(*an1[n])[1], n, txt1[n]) for n in pts1], 0.56, 0.89, 0.068)
    ax.text(0.03, 0.93, "Shoulder joint (elbow is the same), cut through the axis", fontsize=10, weight="bold")
    # pan joint: vertical axis at x=y=0. cut away y < 0 and view from -y
    cut2 = Pos(0, -100, 0) * Box(600, 200, 600)
    img2 = OUT / "tmp" / "ret_pan.png"
    hb = a["base_hub"].bounding_box().center()
    p = joint_section(a, "base", [("base_housing", "#555a60", 1.0), ("base_deck", BRASS, 1.0), ("pan_stop", "#C0392B", 1.0),
                                  ("platter", BRONZE, 1.0)],
                      img2, (0, -1, 0), (8, 0, hb.Z + 2), cut2, size=(1300, 1000), zoom=1.05, crop=(110, 120, 100))
    ps = a["pan_stop"].bounding_box()
    wb = a["base_wheel80"].bounding_box()
    rb2 = a["base_retainer"].bounding_box()
    pts2 = {"7": (27, 0, ps.min.Z + 2), "8": (31, 0, wb.max.Z), "9": (35, 0, ps.max.Z - 1.5), "10": (12, 0, rb2.min.Z + 1)}
    an2 = {n: to_display(p, v) for n, v in pts2.items()}
    p.close()
    T2 = place_image(ax, img2, 0.02, 0.03, 0.50, (1300, 1000))
    txt2 = {
        "7": "NEW pan stop ring (red) hangs under the deck",
        "8": "0.8 mm gap over the base 80T rim: lifting the arm pulls the gear onto the ring, not the bearing out",
        "9": "3 x M3 x 6 up through the ring flange into 2.6 mm pilots in the deck underside (drill a printed deck, ring as guide)",
        "10": "Top-hat retainer on the pan hub too: up through the floor hole, flange under the floor",
    }
    callouts_col(ax, [(T2(*an2[n]), T2(*an2[n])[1], n, txt2[n]) for n in pts2], 0.56, 0.36, 0.075)
    ax.text(0.03, 0.43, "Pan joint (base), cut through the axis", fontsize=10, weight="bold")
    ax.text(1.0, 0.93, "LOAD PATHS", fontsize=11, weight="bold")
    notes = [
        "Push in (toward the plate): hub shoulder -> inner race -> balls -> outer race -> pocket step. Was already fine.",
        "Pull out (away from the plate): hub -> 3 screws -> top-hat tube -> flange -> the plate's back face (0.4 mm "
        "float). The bearing's push fit in its pocket carries none of it. Backstops: the guard lids, and at the pan "
        "the stop ring under the deck (0.8 mm). Before ADR-027 the hub could slide out of the inner race, and the pan "
        "rotor could lift 13.5 mm.",
        "Bending (the arm's weight): carried by the 6806 and, at the pan, by the 4 in lazy-Susan under the platter.",
        "No printed plate changes: reprint the 3 hubs (axle-end inserts); print 3 top hats, the ring and 6 medallion spacers (3 mm). Medallion screws become M3 x 10 countersunk.",
        "Top-hat screws are M3 x 8, driven through the tube (2.5 mm key, ~30 mm reach). Before fitting: open the thin skin over the wire hole and the 3 screw holes (knife / screw tip).",
        "Order: bearing in, hub pressed into the bearing from the front, cup and 3 screws from the back, then the gear, "
        "coupler and 6 clamp screws as before. Shoulder and elbow: the medallion goes on after the cup.",
    ]
    yy = 0.90
    for t in notes:
        tt = textwrap.fill(t, 46)
        ax.text(1.0, yy, "- " + tt, fontsize=9, va="top", color="#333")
        yy -= 0.0145 * len(tt.splitlines()) + 0.014
    pdf.savefig(fig); plt.close(fig)


def main():
    global Z_PLAT
    OUT.mkdir(parents=True, exist_ok=True)
    (OUT / "tmp").mkdir(exist_ok=True)
    a = arm.assembly()
    Z_PLAT = a["platter"].bounding_box().max.Z
    g = rig_geometry(a)
    with PdfPages(OUT / "Spring_mast_and_retention.pdf") as pdf:
        page_overview(pdf, a, g)
        page_exploded(pdf, a, g)
        page_section(pdf, a, g)
        page_steps(pdf, a, g)
        page_retention(pdf, a)
    print("wrote", OUT / "Spring_mast_and_retention.pdf")


if __name__ == "__main__":
    main()
