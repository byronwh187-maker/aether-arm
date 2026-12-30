"""Upper arm and forearm (ADR-032): what changed, load paths, exploded views with every fastener, cable route and checks.
Writes out/drawings/Arm_links_assembly.pdf. Positions come from the CAD, so the pictures follow it."""
from __future__ import annotations

import sys
import textwrap
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

import matplotlib

matplotlib.use("Agg")
import numpy as np
from build123d import Align, Box, Pos
from matplotlib.backends.backend_pdf import PdfPages

from cad import arm
from cad.params import P
from tools.hub_instructions import to_display
from tools.render_joints import mesh
from tools.shoulder_instructions import callouts, place_image, plot, screw, sheet

OUT = ROOT / "out" / "drawings"
PURPLE, GREEN, STEEL, BRASS, GREY, SCREW = "#7A5BC7", "#3F9A6E", "#4A4F57", "#C9A23A", "#9AA0A8", "#151515"
BX = P.links.box


def notes(ax, x, y, title, lines, width=40, fs=9, step=0.021):
    ax.text(x, y, title, fontsize=10.5, weight="bold", va="top")
    y -= 0.03
    for ln in lines:
        t = textwrap.fill(ln, width, subsequent_indent="   ")
        ax.text(x, y, t, fontsize=fs, va="top")
        y -= step * (t.count("\n") + 1) + 0.008
    return y


def exploded(pdf, title, items, calls, direction, img, side_notes, size=(1500, 1400), zoom=1.05, up=(0, 0, 1)):
    """items: (shape, colour, opacity, offset). calls: (point, number, text)."""
    ms = []
    for s, col, op, off in items:
        m = mesh(s, 0.12).copy()
        m.points = m.points + np.array(off, float)
        ms.append((m, col, op))
    path = OUT / "tmp" / img
    p = plot(ms, path, direction, size=size, zoom=zoom, up=up)
    pts = [to_display(p, tuple(c[0])) for c in calls]
    p.close()
    fig, ax = sheet(title)
    tf = place_image(ax, path, 0.0, 0.03, 0.86, size)
    callouts(ax, [(tf(*q), tf(*q)[1], c[1], c[2]) for q, c in zip(pts, calls, strict=True)], 0.80, wrap=38, spacing=0.078)
    y = 0.93
    for t, ln in side_notes:
        y = notes(ax, 1.13, y, t, ln, width=42) - 0.02
    pdf.savefig(fig)


def cut(part, z):
    return part - Pos(0, 0, z) * Box(700, 700, 200, align=(Align.CENTER, Align.CENTER, Align.MIN))


def main():
    (OUT / "tmp").mkdir(parents=True, exist_ok=True)
    a = arm.assembly()
    k = arm.kinematics()["joints"]
    el, wr = k["elbow"][1], k["wrist_pitch"][1]
    sh = k["shoulder"][1]
    y_out, y_in = el[1], el[1] + BX.depth                     # upper arm outer face, shoulder bolt face
    fy_out = a["forearm"].bounding_box().max.Y                # forearm outer face
    fy_in = fy_out - BX.depth
    c45 = P.module.link_bolt_circle / 2 * 0.70710678
    ua_screws = [(sx * c45, sh[2] + sz * c45) for sx in (-1, 1) for sz in (-1, 1)]
    fa_screws = [(sx * c45, el[2] + sz * c45) for sx in (-1, 1) for sz in (-1, 1)]
    with PdfPages(OUT / "Arm_links_assembly.pdf") as pdf:
        # ---- sheet 1: inside, load paths
        fig, ax = sheet("ARM LINKS 1 - what carries the load (both parts cut open 9 mm above the print bed)")
        for part, col, y0, name, img in ((arm.upper_arm(), PURPLE, 0.50, "Upper arm", "al_ua.png"), (arm.forearm(), GREEN, 0.03, "Forearm", "al_fa.png")):
            path = OUT / "tmp" / img
            size = (1700, 850)
            p = plot([(mesh(cut(part, 9.0), 0.1), col, 1.0)], path, (0, -0.42, 1.0), up=(0, 1, 0), size=size, zoom=1.45)
            p.close()
            place_image(ax, path, 0.02, y0, 0.86, size)
            ax.text(0.03, y0 + 0.40, name, fontsize=12, weight="bold")
        y = notes(ax, 0.92, 0.93, "UPPER ARM", [
            "- One straight box, 16 mm deep, from the shoulder to the elbow. No step in the load path.",
            "- Two spines run from the 4 shoulder screws, through the spring-post inserts, to the corners of the motor bay.",
            "- The motor bay's side walls carry the load on to the flared root of the elbow tower.",
            "- The roof is 6 mm thick under the shoulder coupler and 1.6 mm elsewhere.",
            "- Cables run between the spines, from the shoulder opening to the slot under the elbow motor."], width=88)
        y = notes(ax, 0.92, y - 0.02, "FOREARM", [
            "- The same box. Two closed side cells run from the elbow screws to the wrist motor bay.",
            "- The middle channel (19 mm wide) is open to the outside: wires are laid in, not threaded. One cover closes it (ADR-036).",
            "- The wrist motor faces back toward the centre line: the gripper sits 31 mm off centre (was 164 mm)."], width=88)
        y = notes(ax, 0.92, y - 0.02, "PRINT (X2D, black PETG-CF)", [
            "- As placed on the plate: outer face down. NO supports.",
            "- 0.2 mm layers, 5 walls, 25 % gyroid. Bridges inside are 23 mm at most.",
            "- Walls are 2.0 mm and spines 1.3 mm: use a 0.4 mm nozzle and leave thin-wall detection on.",
            "- Deburr with a file outdoors or under a vacuum: carbon-fibre edges and dust are sharp. Adult job."], width=88)
        notes(ax, 0.92, y - 0.02, "CALCULATED, NOT YET MEASURED (E = 3 GPa assumed)", RESULTS, width=88)
        pdf.savefig(fig)

        # ---- sheet 2: upper arm exploded
        ex = [(0.0 + s * P.spring.eyelet.screw_y, sh[2] + P.spring.arm_eyelet) for s in (-1, 1)]
        sled_z = [el[2] - arm.CD]
        sled_x = [arm.SOFF + arm.BOLT_DY, arm.SOFF - arm.BOLT_DY]
        exploded(pdf, "ARM LINKS 2 - upper arm: every part and screw", [
            (a["upper_arm"], PURPLE, 1.0, (0, 0, 0)), (a["elbow_sled"], STEEL, 1.0, (0, 45, 0)), (a["elbow_servo"], GREY, 1.0, (0, 85, 0)),
            (a["shoulder_coupler"], BRASS, 1.0, (0, 70, 0)), (a["upper_arm_eyelet"], STEEL, 1.0, (0, -30, 0)),
            *[(a[f"elbow_gauge_{q}"], BRASS if q != "keeper" else STEEL, 1.0, (0, -60, 0)) for q in ("keeper", "bezel", "pipe")], (a["elbow_retainer"], "#D98B3A", 1.0, (0, -38, 0)),
            *[(screw(10, (x, y_in - BX.clamp, z), "+y"), SCREW, 1.0, (0, -48, 0)) for x, z in ua_screws],
            *[(screw(10, (x, y_out - P.spring.eyelet.flange, z), "+y"), SCREW, 1.0, (0, -52, 0)) for x, z in ex],
            *[(screw(10, (x, y_out, z), "+y"), SCREW, 1.0, (0, -28, 0)) for x in sled_x for z in sled_z]],
            [((0, y_in, el[2] - 90), "1", "Upper arm. Heat-set 2 M3 inserts for the spring post and 3 for the joint gauge, all in the flat outer face"),
             ((0, a["elbow_sled"].center().Y + 45, sled_z[0]), "2", "Motor sled, dropped into the bay from the inside"),
             ((sled_x[1], y_out - 28, sled_z[0]), "3", "2 x M3 x 10 through the slots into the sled. Leave loose until the gear mesh is set"),
             ((0, a["elbow_servo"].center().Y + 85, sled_z[0]), "4", "Elbow motor (ID 3). Plug both cables in from outside, through the window"),
             ((0, a["shoulder_coupler"].center().Y + 70, sh[2]), "5", "Shoulder coupler (already on the shoulder joint)"),
             ((ua_screws[0][0], y_in - 60, ua_screws[0][1]), "6", "4 x M3 x 10 down the deep wells. Use a hex key with a shaft over 25 mm; the heads sit 10 mm down"),
             ((0, a["upper_arm_eyelet"].center().Y - 30, sh[2] + 40), "7", "NEW spring post, knot hole outward"),
             ((ex[1][0], y_out - 58, ex[1][1]), "8", "2 x M3 x 10 into the post's inserts"),
             ((0, a["elbow_gauge_bezel"].center().Y - 60, el[2]), "9", "Joint gauge over the top hat: see Joint_gauge_assembly.pdf (ADR-037)")],
            (-0.95, -1.0, 0.45), "al_ex_ua.png",
            [("ORDER", ["1. Inserts in first (adult: hot iron).",
                        "2. Build the elbow joint into the tower: Hub_joint_assembly.pdf. All parts are the same as before.",
                        "3. Pull the elbow cable (W3) through the shoulder opening, along the corridor and out of the slot under the motor bay.",
                        "4. Sled, motor, plugs, pinion; set the mesh.",
                        "5. Bolt the arm to the shoulder pointing straight up, then rig the spring (adult)."]),
             ("SAFETY", ["- Pinch points: elbow gear, and the forearm folding past the shoulder.",
                         "- Unplug the 12 V supply before reaching in."])])

        # ---- sheet 3: forearm exploded
        hs = [(x, el[2] + y) for x, y in arm._hatch_screws()]
        exploded(pdf, "ARM LINKS 3 - forearm: every part and screw", [
            (a["forearm"], GREEN, 1.0, (0, 0, 0)), (a["forearm_hatch"], BRASS, 1.0, (0, 30, 0)), (a["elbow_coupler"], BRASS, 1.0, (0, -45, 0)),
            (a["wrist_pitch_servo"], GREY, 1.0, (0, -55, 0)),
            *[(screw(10, (x, fy_in + BX.clamp, z), "-y"), SCREW, 1.0, (0, 45, 0)) for x, z in fa_screws],
            *[(screw(8, (x, fy_out + BX.hatch_t, z), "-y"), SCREW, 1.0, (0, 50, 0)) for x, z in hs],
            *[(screw(5, (wr[0] + sx * hx, fy_out - 2.0, el[2] - arm.SOFF - arm.DSH + hy), "-y"), SCREW, 1.0, (0, 28, 0))
              for hx, hy in P.servo.shape.screw_holes for sx in (-1, 1)]],
            [((60, fy_out, el[2] + 18), "1", "Forearm. No inserts needed"),
             ((0, a["elbow_coupler"].center().Y - 45, el[2]), "2", "Elbow coupler (already on the elbow joint)"),
             ((fa_screws[3][0], fy_in + 58, fa_screws[3][1]), "3", "4 x M3 x 10 down the deep wells into the coupler"),
             ((wr[0], a["wrist_pitch_servo"].center().Y - 55, el[2] - 10), "4", "Wrist-pitch motor (ID 4), dropped in from the inside, output shaft facing the centre line"),
             ((wr[0] + 10.25, fy_out + 26, el[2] - arm.SOFF - arm.DSH + 4), "5", "4 factory PA3 x 5 motor screws, from the outer face"),
             ((62, a["forearm_hatch"].center().Y + 30, el[2] - 3), "6", "Channel cover (brass PLA)"),
             ((hs[1][0], fy_out + 50, hs[1][1]), "7", "4 x M2 x 8 self-tapping. Snug only")],
            (0.55, 1.0, 0.45), "al_ex_fa.png",
            [("ORDER", ["1. Lead W4 out through the window under the elbow motor, up the gauge's steam pipe and through the hollow elbow joint. NOT through the tower slot: the top hat turns there and would trap it.",
                        "2. Pull it out through the forearm's round opening.",
                        "3. Bolt the forearm to the elbow coupler, level (zero pose).",
                        "4. Wrist motor into its bay with NO wires under it, 4 factory screws. Then push both plugs in from outside, through the window. The lead to the roll motor leaves at the tip.",
                        "5. Fold the spare W4 cable into the channel in flat zig-zags. Leave a 40 mm loop at the elbow.",
                        "6. Cover on last, no wire under its edge. Turn the elbow by hand through its range; nothing should tug."]),
             ("REUSE", ["The printed elbow coupler, hub, top hat, guards and gripper parts all still fit.",
                        "Not used any more: upper_arm_cover, forearm_cover and the two medallions."])])

        # ---- sheet 4: limits and checks
        fig, ax = sheet("ARM LINKS 4 - elbow limits, checks before power, and what to measure")
        path = OUT / "tmp" / "al_all.png"
        size = (1400, 1300)
        cols = {"upper_arm": PURPLE, "forearm": GREEN}
        plot([(mesh(s, 0.2), cols.get(n, "#B9BEC6"), 1.0) for n, s in a.items()], path, (-0.35, -1.0, 0.75), size=size, zoom=1.15).close()
        place_image(ax, path, 0.0, 0.10, 0.62, size)
        ys = notes(ax, 0.68, 0.93, "LOWEST SAFE ELBOW ANGLE (software enforces this)", [], width=60)
        ax.text(0.68, ys, "Shoulder lean     Elbow may go down to", fontsize=9, weight="bold", va="top")
        for s, e in P.elbow_floor[:-1]:
            ys -= 0.024
            ax.text(0.68, ys, f"{s:+.0f}°" + (" and further back" if s == -15 else ""), fontsize=9, va="top")
            ax.text(0.85, ys, f"{e:+.0f}°", fontsize=9, va="top")
        ys = notes(ax, 0.68, ys - 0.05, "Minus lean = forward. 0° elbow = forearm at a right angle to the upper arm.", [
            "Mapped with the wrist straight, with at least 5° to spare. A bent wrist can still reach the base or table: move slowly there.",
            "The elbow motor now faces the other way, so its direction is reversed in aether.yaml. Check it on the first power-up."], width=62)
        ys = notes(ax, 0.68, ys - 0.02, "BEFORE POWER", [
            "[  ] Shoulder swings by hand through its full range, clear of the mast and spring",
            "[  ] Elbow folds and straightens by hand, no cable tugging",
            "[  ] Sled bolts tight, gear mesh has a hair of play",
            "[  ] First move: elbow only, +10°, hand on the e-stop. It must RAISE the forearm",
            "[  ] Then -10°. If the direction is wrong, stop and flip 'direction' for the elbow"], width=62)
        notes(ax, 0.68, ys - 0.02, "MEASURE AND LOG", [
            f"[  ] Bare upper arm on a scale: expect about {EXPECT[0]} g",
            f"[  ] Bare forearm: expect about {EXPECT[1]} g",
            "[  ] Shoulder clamped, 500 g hung 100 mm to the side at the elbow: log the twist. The arm itself should add about 0.25°; joint play comes on top"], width=62)
        pdf.savefig(fig)
    print("wrote", OUT / "Arm_links_assembly.pdf")


RESULTS = [
    "- Upper arm twist, 1 N·m: 0.51° (old: 0.85° with a perfectly glued cover, 1.74° with no cover; screws are in between).",
    "- Upper arm twist in normal use, new offset included: 0.12° (old 0.50 to 1.12°).",
    "- Forearm twist, 1 N·m: 0.45° (old: 0.25° glued cover, 3.5° no cover).",
    "- Highest stress in normal use: 1.5 MPa. Printed PETG-CF breaks at roughly 25 MPa across layers.",
]
EXPECT = (115, 70)

if __name__ == "__main__":
    main()
