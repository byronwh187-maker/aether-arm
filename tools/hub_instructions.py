"""80T hub joint assembly instructions: exploded view with hardware callouts, a section through a clamp screw,
and step-by-step notes. Writes out/drawings/Hub_joint_assembly.pdf.

The stack is the same at the base, shoulder and elbow: plate tower -> 6806 -> hub (6 inserts) -> 80T gear (web
down) -> coupler (6 counterbored clamp screws down into the hub; 4 inserts on top) -> link plate (4 screws down
into the coupler).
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
from build123d import Align, Box, Cylinder, Location, Pos, Rot
from matplotlib.backends.backend_pdf import PdfPages

from cad import arm
from cad.rig import axle_retainer
from cad.params import P
from cad.rig import hub
from cad.vitamins import bearing, wheel80
from tools.render_joints import mesh

OUT = ROOT / "out" / "drawings"
BOT = (Align.CENTER, Align.CENTER, Align.MIN)
H, F, M = P.hub, P.fasteners, P.module
B6 = P.bearings.b6806 if hasattr(P.bearings, "b6806") else arm.B6
T = M.plate_thickness
INSERT_L, INSERT_OD = 5.0, 4.6


def shcs(length: float):
    """M3 socket-head cap screw, head on top at z = 0, shank downward."""
    s = Pos(0, 0, 0) * Cylinder(2.75, 3.0, align=BOT)
    s -= Pos(0, 0, 1.2) * Cylinder(1.3, 1.8, align=BOT)          # hex socket (round, for the picture)
    s += Pos(0, 0, -length) * Cylinder(1.5, length, align=BOT)
    return s


def insert():
    return Cylinder(INSERT_OD / 2, INSERT_L, align=BOT) - Cylinder(1.5, INSERT_L, align=BOT)


def stack(base: bool = False):
    """Parts in the joint's own frame (z up the joint axis), as assembled."""
    plate = Cylinder(42, T, align=BOT)
    tower = arm.module_features(plate, back_features=False)
    tower &= Cylinder(42, 80, align=BOT)
    hub_z = arm.Z_BEARING_TOP - H.axle_length
    hp = hub()
    hub_top = hub_z + hp.bounding_box().size.Z
    parts = {
        "tower": tower,
        "bearing": Pos(0, 0, arm.Z_BEARING_TOP - B6.width) * bearing(B6),
        "hub": Pos(0, 0, hub_z) * hp,
        "wheel": Pos(0, 0, arm.Z_GEAR) * wheel80(),
        "coupler": Pos(0, 0, arm.Z_COUPLER_BOT) * arm.coupler(arm.BASE_TUBE if base else 0.0),
    }
    r = H.clamp_bolt_circle / 2
    hub_ins, clamp = [], []
    for i in range(H.clamp_bolts):
        loc = Location((0, 0, 0), (0, 0, 360 / H.clamp_bolts * i))
        hub_ins.append(loc * Pos(r, 0, hub_top - INSERT_L) * insert())
        clamp.append(loc * Pos(r, 0, arm.Z_COUPLER_BOT + 2.8 + 3.0) * shcs(8))
    # ADR-027: retainer cup under the bearing, 3 M3 x 8 up into 3 more inserts in the hub's axle end
    rr = H.retainer.screw_r
    ret_ins, ret_scr = [], []
    for a in H.retainer.screw_angles:
        loc = Location((0, 0, 0), (0, 0, a))
        ret_ins.append(loc * Pos(rr, 0, hub_z) * insert())
        ret_scr.append(loc * Pos(rr, 0, arm.Z_RET_FLOOR - 3.0) * Rot(180, 0, 0) * shcs(8))
    parts["retainer"] = Pos(0, 0, arm.Z_RETAINER) * axle_retainer(arm.RET_REACH)
    parts["axle_inserts"] = sum(ret_ins[1:], ret_ins[0])
    parts["retainer_screws"] = sum(ret_scr[1:], ret_scr[0])
    parts["hub_inserts"] = sum(hub_ins[1:], hub_ins[0])
    parts["clamp_screws"] = sum(clamp[1:], clamp[0])
    cins, lscr = [], []
    if base:
        ztop = arm.Z_COUPLER_TOP + arm.BASE_TUBE
        pt = P.base.platter_thickness
        link = Pos(0, 0, ztop) * Cylinder(40, pt, align=BOT) - Pos(0, 0, ztop) * Cylinder(H.wire_bore / 2, pt, align=BOT)
        for a in arm.BASE_PLATTER_SCREWS:
            loc = Location((0, 0, 0), (0, 0, a))
            cins.append(loc * Pos(arm.BASE_PLATTER_R, 0, ztop - INSERT_L) * insert())
            lscr.append(loc * Pos(arm.BASE_PLATTER_R, 0, ztop + pt - 3.3 + 3.0) * shcs(8))
            link -= loc * Pos(arm.BASE_PLATTER_R, 0, ztop) * Cylinder(F.m3_clearance / 2, pt, align=BOT)
            link -= loc * Pos(arm.BASE_PLATTER_R, 0, ztop + pt - 3.3) * Cylinder(3.1, 3.3, align=BOT)
    else:
        rl = M.link_bolt_circle / 2
        link = Pos(0, 0, arm.Z_COUPLER_TOP) * Cylinder(32, T, align=BOT) - Pos(0, 0, arm.Z_COUPLER_TOP) * Cylinder(H.wire_bore / 2, T, align=BOT)
        for i in range(4):
            loc = Location((0, 0, 0), (0, 0, 45 + 90 * i))
            cins.append(loc * Pos(rl, 0, arm.Z_COUPLER_TOP - INSERT_L) * insert())
            lscr.append(loc * Pos(rl, 0, arm.Z_COUPLER_TOP + T + 3.0) * shcs(10))
            link -= loc * Pos(rl, 0, arm.Z_COUPLER_TOP) * Cylinder(F.m3_clearance / 2, T, align=BOT)
    parts["coupler_inserts"] = sum(cins[1:], cins[0])
    parts["link"] = link
    parts["link_screws"] = sum(lscr[1:], lscr[0])
    return parts, hub_top


COL = {"tower": "#3A3D42", "bearing": "#9AA0A6", "hub": "#7A5BC7", "hub_inserts": "#C8A040", "wheel": "#C4CAD1",
       "coupler": "#9C6B3C", "coupler_inserts": "#C8A040", "clamp_screws": "#202020", "link": "#5D6168",
       "link_screws": "#202020", "retainer": "#2E9E5B", "axle_inserts": "#C8A040", "retainer_screws": "#202020"}
EXPLODE = {"tower": 0, "bearing": 34, "hub": 70, "hub_inserts": 92, "wheel": 120, "coupler": 160,
           "coupler_inserts": 182, "clamp_screws": 205, "link": 235, "link_screws": 265,
           "axle_inserts": 50, "retainer": -72, "retainer_screws": -108}
EXPLODE_BASE = {"tower": 0, "bearing": 34, "hub": 70, "hub_inserts": 92, "wheel": 120, "coupler": 160,
                "clamp_screws": 210, "coupler_inserts": 235, "link": 260, "link_screws": 290,
                "axle_inserts": 50, "retainer": -72, "retainer_screws": -108}
CALL_BASE = [("tower", "1", "Housing tower: 6806 pocket on top"),
             ("bearing", "2", "6806 bearing: press into the tower pocket, flush"),
             ("hub", "3", "hub_base (AA-16): axle DOWN into the bearing, flange and boss up"),
             ("hub_inserts", "4", "6 x M3 heat-set inserts: into the hub's TOP face (boss). Adult"),
             ("wheel", "5", "80T gear: FLAT (web) face DOWN on the hub flange"),
             ("coupler", "6", "base_coupler_tube (AA-15): GROOVE-FREE plain bottom DOWN into the gear rim; the tube points up. 6 counterbores run right through the tube"),
             ("clamp_screws", "7", "6 x M3 x 8: drop each down a counterbore through the tube and drive into the hub (long 2.5 mm hex key, about 26 mm reach)"),
             ("coupler_inserts", "8", "3 x M3 heat-set inserts: into the 3 plain holes in the tube top. Adult"),
             ("link", "9", "Platter (AA-13): through the deck, onto the lazy-Susan bearing, 3 counterbored holes over the inserts"),
             ("link_screws", "10", "3 x M3 x 8: down through the platter into the tube inserts; heads sit flush (the upright foot covers one)"),
             ("axle_inserts", "11", "NEW (ADR-027): 3 x M3 heat-set inserts in the hub's axle END (bottom face). Adult"),
             ("retainer", "12", "NEW top-hat retainer (ADR-027): UP through the floor hole, rim on the bearing inner race, flange under the floor"),
             ("retainer_screws", "13", "3 x M3 x 8 UP through the hat's inner floor (key down the tube) into the axle-end inserts. Open the thin skins first")]
CALL = [("tower", "1", "Joint plate tower (part of the housing, upright or upper arm): 6806 pocket on top"),
        ("bearing", "2", "6806 bearing: press into the tower pocket, flush"),
        ("hub", "3", "Hub (AA-16 / 19 / 22): axle DOWN into the bearing, flange and boss up"),
        ("hub_inserts", "4", "6 x M3 heat-set inserts: into the hub's TOP face (boss), flush. Adult, iron ~220 C"),
        ("wheel", "5", "80T gear: FLAT (web) face DOWN on the hub flange; the boss goes up through the bore"),
        ("coupler", "6", "Coupler (AA-15 / 18 / 21): GROOVED face DOWN, drops inside the gear rim onto the web"),
        ("coupler_inserts", "7", "4 x M3 heat-set inserts: into the coupler's TOP face (the 4 plain holes)"),
        ("clamp_screws", "8", "6 x M3 x 8 socket head: DOWN through the 6 counterbored holes into the hub inserts"),
        ("link", "9", "Link plate (upright foot / upper arm / forearm): 4 clearance holes"),
        ("link_screws", "10", "4 x M3 x 10 socket head: DOWN through the link into the coupler inserts"),
             ("axle_inserts", "11", "NEW (ADR-027): 3 x M3 heat-set inserts in the hub's axle END (bottom face). Adult"),
             ("retainer", "12", "NEW top-hat retainer (ADR-027): in from the back face, rim on the inner race, flange on the back face (medallion on 3 mm spacers over it)"),
             ("retainer_screws", "13", "3 x M3 x 8 UP through the hat's inner floor (key down the tube) into the axle-end inserts. Open the thin skins first")]


def to_display(p, xyz):
    ren = p.renderer
    ren.SetWorldPoint(*xyz, 1.0)
    ren.WorldToDisplay()
    x, y, _ = ren.GetDisplayPoint()
    w, h = p.window_size
    return x / w, y / h


def render(parts, offsets, path, direction, up=(0, 0, 1), parallel=False, clip_normal=None, size=(1500, 1500), zoom=1.0):
    p = pv.Plotter(off_screen=True, window_size=size)
    p.set_background("white")
    anchors = {}
    for k, part in parts.items():
        m = mesh(Pos(0, 0, offsets.get(k, 0)) * part, 0.03)
        if clip_normal is not None:
            m = m.clip(normal=clip_normal, origin=(0, 0, 0), invert=False)
            if not m.n_points:
                continue
        p.add_mesh(m, color=COL[k], specular=0.3, ambient=0.3, diffuse=0.75, opacity=0.55 if k == "link" else 1.0)
        if clip_normal is not None:
            p.add_mesh(m.extract_feature_edges(40, boundary_edges=True, manifold_edges=False, non_manifold_edges=False),
                       color="black", line_width=1.5)
        anchors[k] = m
    if parallel:
        p.enable_parallel_projection()
    allpts = np.concatenate([m.points for m in anchors.values()])
    c = (allpts.min(0) + allpts.max(0)) / 2
    p.camera.focal_point = c
    p.camera.position = c + np.asarray(direction, float) * 900
    p.camera.up = up
    p.reset_camera()
    p.camera.zoom(zoom)
    p.render()
    p.screenshot(str(path))
    return p, anchors


def page_exploded(pdf, parts, base: bool = False):
    img = OUT / "tmp" / ("hub_exploded_base.png" if base else "hub_exploded.png")
    img.parent.mkdir(parents=True, exist_ok=True)
    p, anchors = render(parts, EXPLODE_BASE if base else EXPLODE, img, (1.0, -1.25, 0.55), zoom=1.05)
    pts = {}
    for k, m in anchors.items():
        b = m.bounds
        # anchor on the +x side of each part, at its mid height
        pts[k] = to_display(p, (b[1] * 0.9, (b[2] + b[3]) / 2 * 0.2, (b[4] + b[5]) / 2))
    p.close()
    fig = plt.figure(figsize=(16.54, 11.69))
    ax = fig.add_axes([0, 0, 1, 1]); ax.set_xlim(0, 1.414); ax.set_ylim(0, 1); ax.axis("off")
    X0, Y0, S = -0.05, 0.03, 0.93                   # square image, no stretch
    ax.imshow(plt.imread(img), extent=(X0, X0 + S, Y0, Y0 + S))
    ax.text(0.03, 0.965, "PAN (BASE) JOINT - coupler tube and platter" if base else
            "SHOULDER AND ELBOW JOINTS - exploded, with hardware", fontsize=15, weight="bold")
    items = []
    for k, n, text in (CALL_BASE if base else CALL):
        if k in pts:
            u, v = pts[k]
            items.append((Y0 + v * S, X0 + u * S, n, text))
    items.sort()
    ly_prev = -1
    for y, x, n, text in items:
        ly = max(y, ly_prev + 0.062)
        ly_prev = ly
        lx = 0.70
        ax.annotate("", (x, y), (lx - 0.016, ly), arrowprops=dict(arrowstyle="-|>", lw=0.8, color="#b03030", shrinkA=0, shrinkB=2))
        ax.add_patch(plt.Circle((lx, ly), 0.015, color="#b03030", zorder=5))
        ax.text(lx, ly, n, color="white", ha="center", va="center", fontsize=10, weight="bold", zorder=6)
        ax.text(lx + 0.025, ly, textwrap.fill(text, 50), fontsize=9, va="center")
    ax.text(1.08, 0.93, "HARDWARE PER JOINT", fontsize=11, weight="bold")
    rows = ([("1", "6806 bearing (30 x 42 x 7)"), ("12", "M3 heat-set inserts (6 hub top, 3 hub axle end, 3 tube top)"),
             ("12", "M3 x 8 socket head cap screws (6 gear clamp, 3 platter, 3 retainer)"), ("1", "retainer cup (printed, ADR-027)")] if base else
            [("1", "6806 bearing (30 x 42 x 7)"), ("13", "M3 heat-set inserts (6 hub top, 3 hub axle end, 4 coupler)"),
             ("9", "M3 x 8 socket head cap screws (6 gear clamp, 3 retainer)"), ("1", "retainer cup (printed, ADR-027)"), ("4", "M3 x 10 socket head cap screws (link to coupler)")])
    for i, (q, d) in enumerate(rows):
        ax.text(1.08, 0.90 - i * 0.04, textwrap.fill(f"{q} x {d}", 40), fontsize=9, va="top")
    notes = ["Screws go in from the top, heads up, EXCEPT the 3 retainer screws: up from under the base (ADR-027).",
             "Inserts go in the TOP face of the hub (6), the hub's axle END (3, ADR-027) and the TOP of the coupler tube (3).",
             "The 6 counterbores run right through the tube: they are clearance holes, no inserts. Fit the 6 clamp screws BEFORE the platter.",
             "The tube's 3 small plain holes, between the counterbores, take the 3 inserts.",
             "Use M3 x 8 everywhere here. You need a 2.5 mm hex key with about 26 mm reach for the clamp screws.",
             "Order: hub, gear, tube and clamp screws, then the deck over it, then the lazy-Susan bearing and the platter."] if base else [
             "Screws go in from the top, EXCEPT the 3 retainer screws: up from the back face before the medallion (ADR-027).",
             "Shoulder and elbow: screw the brass guard RING on (3 M3 x 12 from the back) BEFORE the gear goes on; its lid goes on after the coupler (ADR-029).",
             "Inserts go in the TOP face of the hub (6), the hub's axle END (3, ADR-027) and the TOP face of the coupler (4).",
             "The coupler's 6 counterbored holes are clearance holes for the clamp screws: no inserts there.",
             "The coupler's 4 small plain holes in its top face take the 4 inserts.",
             "The coupler's underside has a ring groove (it saves weight): that face goes DOWN onto the gear.",
             "Use M3 x 8 for the clamp: an M3 x 10 bottoms out in the hub before it clamps the gear.",
             "You need a 2.5 mm hex key that reaches about 13 mm down into the counterbores."]
    ax.text(1.08, 0.64, "NOTES", fontsize=11, weight="bold")
    yy = 0.61
    for n_ in notes:
        t_ = textwrap.fill(n_, 42)
        ax.text(1.08, yy, "- " + t_, fontsize=9, va="top", color="#333")
        yy -= 0.0135 * len(t_.splitlines()) + 0.014
    pdf.savefig(fig); plt.close(fig)


def page_section(pdf, parts, hub_top, base: bool = False):
    img = OUT / "tmp" / ("hub_section_base.png" if base else "hub_section.png")
    show = {k: v for k, v in parts.items()}
    p, anchors = render(show, {}, img, (0, -1, 0), parallel=True, clip_normal=(0, 1, 0), size=(1700, 1500), zoom=1.15)
    r = H.clamp_bolt_circle / 2
    Zc = arm.Z_COUPLER_BOT
    marks = {
        "head": (r, 0, Zc + 2.8 + 1.5), "floor": (r + 3.1, 0, Zc + 2.8), "web": (25, 0, arm.Z_GEAR + 1.6),
        "gap": (r - 2.4, 0, hub_top + 0.15), "insert": (r + 2.3, 0, hub_top - 2.5), "tip": (r, 0, Zc - 0.3 - 4.9),
        "flange": (21, 0, hub_top - 3.2), "bearing": (19, 0, arm.Z_BEARING_TOP - 3.5), "link_ins": (-18, 0, arm.Z_COUPLER_TOP - 2.5),
        "cplr": (-23, 0, Zc + 6), "axle": (11.0, 0, arm.Z_BEARING_TOP - 10),
    }
    disp = {k: to_display(p, v) for k, v in marks.items()}
    p.close()
    fig = plt.figure(figsize=(16.54, 11.69))
    ax = fig.add_axes([0, 0, 1, 1]); ax.set_xlim(0, 1.414); ax.set_ylim(0, 1); ax.axis("off")
    ax.imshow(plt.imread(img), extent=(0.0, 0.88, 0.0, 0.88 * 1500 / 1700))
    ax.text(0.03, 0.965, ("PAN JOINT " if base else "") + "SECTION THROUGH TWO CLAMP SCREWS - how the gear is clamped", fontsize=15, weight="bold")
    notes = [
        ("head", "M3 x 8 head sits at the bottom of a 6.2 mm counterbore, 2.8 mm above the coupler's underside"),
        ("web", "The gear's 3.2 mm web is squeezed between the hub flange (below) and the coupler (above)"),
        ("gap", "The hub boss is 0.3 mm shorter than the web, so the screws clamp the gear, not the boss"),
        ("insert", "Heat-set insert in the hub top, 5.5 mm deep hole"),
        ("tip", "An M3 x 8 reaches 4.9 mm into the insert. Do not use M3 x 10: it bottoms out before it clamps"),
        ("bearing", "6806 in the tower pocket; the hub axle is a light press fit in its inner ring"),
    ]
    for i, (k, text) in enumerate(notes):
        u, v = disp[k]
        x = 0.0 + u * 0.88; y = 0.0 + v * 0.88 * 1500 / 1700
        lx, ly = 0.90, 0.88 - i * 0.11
        ax.annotate("", (x, y), (lx, ly), arrowprops=dict(arrowstyle="-|>", lw=0.8, color="#1f4e9c", shrinkA=0, shrinkB=1))
        ax.text(lx + 0.005, ly, textwrap.fill(text, 52), fontsize=9.5, va="center", color="#102a55")
    pdf.savefig(fig); plt.close(fig)


def page_steps(pdf, parts):
    order = ["tower", "bearing", "hub", "hub_inserts", "wheel", "coupler", "coupler_inserts", "clamp_screws", "link", "link_screws"]
    steps = [
        (["hub", "hub_inserts"], "1. (Adult) Heat-set 6 inserts into the hub's top face (the boss end, not the axle end). Flush, square."),
        (["coupler", "coupler_inserts"], "2. (Adult) Heat-set 4 inserts into the coupler's top face: the 4 small plain holes, not the 6 counterbored ones."),
        (["tower", "bearing"], "3. (Kids) Press the 6806 bearing into the tower pocket until flush. Thumb pressure or a soft mallet."),
        (["tower", "bearing", "hub"], "4. (Kids) Push the hub's axle down into the bearing until its shoulder sits on the inner ring. Spin it: it should turn freely."),
        (["tower", "bearing", "hub", "wheel"], "5. (Kids) Drop the 80T gear over the hub boss, FLAT face down. The raised toothed rim faces up."),
        (["tower", "bearing", "hub", "wheel", "coupler"], "6. (Kids) Set the coupler in the gear's rim pocket, grooved face down. Turn it until its 6 counterbored holes line up with the hub inserts."),
        (["tower", "bearing", "hub", "wheel", "coupler", "clamp_screws"], "7. (Kids) Drive 6 M3 x 8 down through the counterbores into the hub. Snug them in a star pattern, then tighten. The gear must not slip on the hub."),
        (["tower", "bearing", "hub", "wheel", "coupler", "link", "link_screws"], "8. (Kids) Lay the link plate on the coupler and drive 4 M3 x 10 down into the coupler inserts."),
    ]
    fig = plt.figure(figsize=(16.54, 11.69))
    ax = fig.add_axes([0, 0, 1, 1]); ax.set_xlim(0, 1.414); ax.set_ylim(0, 1); ax.axis("off")
    ax.text(0.03, 0.965, "STEP BY STEP", fontsize=15, weight="bold")
    for i, (keys, text) in enumerate(steps):
        sub = {k: parts[k] for k in keys}
        img = OUT / "tmp" / f"hub_step_{i + 1}.png"
        p, _ = render(sub, {}, img, (1.0, -1.25, 0.8), size=(800, 700), zoom=1.1)
        p.close()
        col, row = i % 4, i // 4
        x0, y0 = 0.03 + col * 0.345, 0.50 - row * 0.46
        ax.imshow(plt.imread(img), extent=(x0, x0 + 0.33, y0 + 0.08, y0 + 0.08 + 0.33 * 700 / 800))
        ax.text(x0, y0 + 0.075, textwrap.fill(text, 58), fontsize=9, va="top")
    ax.text(0.03, 0.012, "Base joint: see the first two pages (coupler tube, 3 platter screws). "
            "Shoulder and elbow: the link is the upper arm (on the shoulder coupler) and the forearm (on the elbow coupler).",
            fontsize=8.5, color="#333")
    pdf.savefig(fig); plt.close(fig)


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    parts, hub_top = stack()
    bparts, _ = stack(base=True)
    with PdfPages(OUT / "Hub_joint_assembly.pdf") as pdf:
        page_exploded(pdf, bparts, base=True)
        page_section(pdf, bparts, hub_top, base=True)
        page_exploded(pdf, parts)
        page_section(pdf, parts, hub_top)
        page_steps(pdf, parts)
    print("wrote", OUT / "Hub_joint_assembly.pdf")


if __name__ == "__main__":
    main()
