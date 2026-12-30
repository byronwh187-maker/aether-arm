"""Fan lid (ADR-035): final look, exploded view with every fastener, airflow section, wiring. Writes
out/drawings/Fan_lid_assembly.pdf. Positions come from the CAD, so the pictures follow it."""
from __future__ import annotations

import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

import matplotlib

matplotlib.use("Agg")
from build123d import Align, Box, Cylinder, Pos, Spline, sweep, Circle, Plane  # noqa: I001
from matplotlib.backends.backend_pdf import PdfPages

from cad import arm, pod
from cad.params import P
from tools.arm_links_instructions import exploded, notes
from tools.hub_instructions import to_display
from tools.render_joints import mesh
from tools.shoulder_instructions import callouts, place_image, plot, screw, sheet

OUT = ROOT / "out" / "drawings"
LIDC, BRASS, DUCT, FANC, RED, BOARD, HOUSE, SCREW = "#4A4F57", "#C9A23A", "#4C8FC0", "#222428", "#C0392B", "#2E7D4F", "#8C9198", "#D05A2A"
FX, FY = P.pod.fan.centre


def tube(pts, r=1.0):
    path = Spline(*pts)
    return sweep(Plane(origin=path @ 0, z_dir=path % 0) * Circle(r), path=path)


def main():
    (OUT / "tmp").mkdir(parents=True, exist_ok=True)
    a = arm.assembly()
    zd = P.base.feet_height + P.pod.wall_top                    # lid underside in the assembly
    lt, h = P.pod.lid.thickness, P.pod.crown.height
    names = ["base_housing", "base_deck", "pod_lid", "pod_crown", "pod_estop", "pod_inlet"]
    col = {"base_housing": HOUSE, "base_deck": HOUSE, "pod_lid": LIDC, "pod_crown": BRASS, "pod_estop": RED, "pod_inlet": "#D5D8DC",
           "pod_duct": DUCT, "pod_fan": FANC, "pod_pi_stack": BOARD}
    with PdfPages(OUT / "Fan_lid_assembly.pdf") as pdf:
        # 1 finished product
        fig, ax = sheet("FAN LID 1 - the finished electronics bay")
        size = (1500, 1100)
        path = OUT / "tmp" / "fl_final.png"
        plot([(mesh(a[n], 0.06), col[n], 1.0) for n in names], path, (-0.75, -0.6, 0.75), size=size, zoom=1.08).close()
        place_image(ax, path, 0.0, 0.32, 0.86, size)
        path = OUT / "tmp" / "fl_arm.png"
        s2 = (1000, 1100)
        plot([(mesh(s, 0.2), col.get(n, BRASS if any(k in n for k in ("guard", "medallion", "hatch", "cover")) else "#5A6068"), 1.0)
              for n, s in a.items()], path, (-0.9, -0.8, 0.5), size=s2, zoom=1.15).close()
        place_image(ax, path, 0.86, 0.36, 0.54, s2)
        y = notes(ax, 0.03, 0.31, "WHAT IS NEW", [
            "- Fan under a gear-wheel grille, blowing down. The openings are too small for a small finger, but the fan can start by itself: wait until it stops.",
            "- A duct takes the air down the rear wall and blows it between the HAT and the Pi, across the chip's heat sink.",
            "- Warm air leaves through the low louvres on three sides, away from the intake on top.",
            "- Two round ports let you look down at the HAT's switch and status-light end.",
            f"- The e-stop is in exactly the same place and at the same height. The cover ends {P.pod.crown.box[2] - P.pod.estop.centre[1] - 20:.0f} mm from its red head and stays 3 mm lower."], width=92)
        notes(ax, 0.76, 0.31, "FITS WHAT YOU ALREADY PRINTED", [
            "- Same outline and the same 4 screws as the old lid. The base housing does not change.",
            "- The cover is a separate part, so a different fan or HAT later only needs a new cover.",
            "- The turntable passes 4 mm from the cover: a pinch point. Fingers off while the arm is powered.",
            "- With the wrist straight, the arm cannot touch the lid or the e-stop while the turntable is within 100° of straight ahead. Beyond that it can, as with the old lid."], width=80)
        pdf.savefig(fig)

        # 2 exploded
        up = zd
        cs, ds = pod._crown_screws(), pod._duct_screws()
        bx = [(x, s * pod.BOSS_Y) for x in P.pod.lid_bosses_x for s in (-1, 1)]
        ins = [Pos(x, y, up + lt - 8) * (Cylinder(2.3, 5, align=(Align.CENTER, Align.CENTER, Align.MIN))) for x, y in cs]
        exploded(pdf, "FAN LID 2 - every part and screw (assemble it upside down on the bench, crown roof on the table)", [
            (a["pod_crown"], BRASS, 1.0, (0, 0, 95)), (a["pod_fan"], FANC, 1.0, (0, 0, 55)), (a["pod_duct"], DUCT, 1.0, (0, 0, 25)),
            (a["pod_lid"], LIDC, 1.0, (0, 0, -45)), (a["pod_estop"], RED, 1.0, (0, 0, -5)),
            *[(i, "#E0B050", 1.0, (0, 0, 78)) for i in ins],
            *[(screw(8, (x, y, up + 6.5), "+z"), SCREW, 1.0, (0, 0, 12)) for x, y in ds],
            *[(screw(8, (x, y, up), "+z"), SCREW, 1.0, (0, 0, -62)) for x, y in cs],
            *[(screw(8, (x, y, up + lt), "-z"), SCREW, 1.0, (0, 0, -32)) for x, y in bx]],
            [((P.pod.crown.box[1] - 6, FY - 20, up + lt + 8 + 95), "1", "Cover (brass)"),
             ((cs[2][0], cs[2][1], up + lt - 6 + 78), "2", "4 M3 heat-set inserts, into the cover's corner posts (adult: hot iron)"),
             ((FX + 15, FY - 10, up + lt + h - 8 + 55), "3", "CanaKit fan. Label side DOWN, away from the grille. Pins go in its 4 holes, two arms snap over its edges"),
             ((FX + 18, FY - 18, up + 7 + 25), "4", "Air duct. The leg goes to the rear wall"),
             ((ds[0][0], ds[0][1], up + 5 + 12), "5", "4 x M2 x 8 self-tapping (same as the forearm hatch), up through the duct. Snug only"),
             ((P.pod.estop.centre[0] + 15, P.pod.estop.centre[1] - 13, up + 20 - 5), "6", "E-stop: moved over from the old lid, same position, its own nut"),
             ((bx[2][0], bx[2][1], up + 6 - 32), "7", "4 x M3 x 8 into the housing, as before"),
             ((P.pod.lid.label_xy[0], -40, up + 1.5 - 45), "8", "Lid plate"),
             ((cs[2][0], cs[2][1], up - 3 - 62), "9", "4 x M3 x 8, from below, through the lid into the cover's inserts")],
            (0.75, -1.0, 0.38), "fl_ex.png",
            [("ORDER", ["1. Print the small fan gauge first and snap the fan in. If it is loose or tight, send me the fan's thickness.",
                        "2. Inserts into the cover (adult).",
                        "3. Fan in, label side down. Lead out through the notch in the plenum wall, toward the turntable.",
                        "4. Duct on: 4 M2 x 8.",
                        "5. Lid plate over the duct leg and onto the cover: 4 M3 x 8 from below.",
                        "6. Unplug the 12 V. Move the e-stop across; tag its wires first.",
                        "7. Plug the fan extension in (sheet 4), lower the lid straight down, 4 M3 x 8."]),
             ("SAFETY", ["- Adult: inserts, e-stop wires, anything near the battery cells.",
                         "- Spin the fan by hand after assembly. No wire may touch the blades."])], size=(1500, 1500), zoom=1.12)

        # 3 airflow section
        fig, ax = sheet("FAN LID 3 - where the air goes (cut through the middle of the fan)")
        size = (2000, 1150)
        cutter = Pos(0, FY, 0) * Box(600, 400, 600, align=(Align.CENTER, Align.MAX, Align.CENTER))
        ms = [(mesh(a[n] - cutter, 0.06), col[n], 1.0) for n in ("base_housing", "pod_lid", "pod_crown", "pod_duct", "pod_fan", "pod_pi_stack")]
        path = OUT / "tmp" / "fl_sec.png"
        box = P.base.feet_height
        crop = Pos(-118, FY, 60) * Box(104, 300, 160)
        ms = [(mesh((a[n] - cutter) & crop, 0.06), col[n], 1.0) for n in ("base_housing", "pod_lid", "pod_crown", "pod_duct", "pod_fan", "pod_pi_stack")]
        p = plot(ms, path, (0, -1, 0.0), size=size, zoom=1.25)
        q = lambda x, z: to_display(p, (x, FY, z))
        xl = pod.X_REAR + 3 + 0.4 + 4.3
        pts = {"in": (q(FX, zd + lt + h + 16), q(FX, zd + lt + h + 1)), "fan": (q(FX - 11, zd + 14), q(FX - 24, zd + 12)),
               "down": (q(xl, zd + 6), q(xl, box + 50)), "jet": (q(xl + 2, box + 41.5), q(-118, box + 41.5)),
               "jet2": (q(-116, box + 41.5), q(-99, box + 41.5)), "out": (q(-90, zd - 2), q(-79, zd + 14))}
        lab = {n: q(*v) for n, v in {"1": (FX - 6, zd + lt + h + 13), "2": (FX, zd + 18), "3": (xl, box + 56), "4": (-132, box + 41.5),
                                   "5": (-121, box + 34), "6": (-84, zd + 7)}.items()}
        p.close()
        tf = place_image(ax, path, 0.0, 0.26, 1.02, size)
        for (s, e), c in zip(pts.values(), ["#1E78C8"] * 4 + ["#D0572A"] * 2, strict=True):
            ax.annotate("", tf(*e), tf(*s), arrowprops=dict(arrowstyle="-|>,head_width=0.5,head_length=0.8", lw=4, color=c), zorder=6)
        callouts(ax, [(tf(*lab[n]), tf(*lab[n])[1], n, t) for n, t in {
            "1": "Cool room air in through the grille", "2": "Fan (label down) fills the closed space under it",
            "3": "Down the 8.6 mm duct leg, between the HAT's edge and the rear wall", "4": "Out of the slot between the two boards",
            "5": "Chip and heat sink: the air crosses them first", "6": "Warm air rises past the HAT and out of the low louvres"}.items()],
            1.05, wrap=36, spacing=0.085)
        notes(ax, 0.03, 0.24, "WHY A DUCT", [
            "- The Fusion HAT+ covers the whole Pi, so a fan in the lid alone would only cool the top of the HAT.",
            "- Duct area is about 250 mm² against about 390 mm² at the fan blades. A 30 mm fan will move less than its label says; a rough estimate is 0.5 L/s at the slot, about 2 m/s.",
            "- That carries 8 W away with the air warming about 13 °C. This is a hand calculation, not a measurement."], width=100)
        notes(ax, 0.76, 0.24, "TEST IT", [
            "[  ] A strip of tissue at the louvres blows OUT; at the grille it is pulled IN. If reversed, flip the fan over.",
            "[  ] Run:  vcgencmd measure_temp   at idle and after 10 minutes of vision work. Send me both numbers.",
            "[  ] The Pi slows itself down at 80 °C and above. Aim to stay under 70 °C."], width=78)
        pdf.savefig(fig)

        # 4 wiring from below, plus the board side
        wire = tube([(FX + 14, FY + 12, zd + 14), (-103, FY + 16, zd + 9), (-93, FY + 13, zd + 3), (-82.4, FY + 14, zd - 1), (-82.4, FY, zd - 2.5)], 1.1)
        ext = tube([(-82.4, FY, zd - 2.5), (-82.4, FY - 8, zd - 3.5), (-83, FY + 5, zd - 20), (-85, 48, box + 45), (-91, 54, box + 33)], 1.1)
        plug = Pos(-82.4, 27, zd - 4.2) * Box(5.5, 13, 4)
        fig, ax = sheet("FAN LID 4 - wires: seen from below, lid off")
        size = (1500, 1200)
        path = OUT / "tmp" / "fl_wire.png"
        ms = [(mesh(a[n], 0.06), col[n], 1.0) for n in ("pod_lid", "pod_crown", "pod_fan")] + \
             [(mesh(a["pod_duct"], 0.06), DUCT, 1.0), (mesh(wire, 0.1), RED, 1.0), (mesh(ext, 0.1), "#E0A020", 1.0), (mesh(plug, 0.1), "white", 1.0), (mesh(a["pod_estop"], 0.1), RED, 0.35)]
        p = plot(ms, path, (0.55, 0.15, -1.0), up=(-1, 0, 0), size=size, zoom=1.25)
        ta = P.pod.lid.tie_anchors
        tg = [((-82.4, 27, zd - 6), "1", "Plug dock. The fan plug and the extension meet here; one small zip tie through the notch holds the join, so nothing pulls on the Pi"),
              ((-103, FY + 16, zd + 7), "2", "Fan lead comes out through the notch in the plenum wall, clear of the blades"),
              ((ta[3][0], ta[3][1], zd - 4), "3", "Tie anchor: the extension (yellow) drops from here to the Pi"),
              ((ta[0][0], ta[0][1], zd - 4), "4", "2 tie anchors beside the e-stop: tie its 4 wires here so lifting the lid never pulls on the screws"),
              ((-150, FY + 14, box + 40), "5", "Duct leg. Keep every wire on the turntable side, never in front of the slot")]
        pp = [to_display(p, t[0]) for t in tg]
        p.close()
        tf = place_image(ax, path, 0.0, 0.10, 0.86, size)
        callouts(ax, [(tf(*u), tf(*u)[1], t[1], t[2]) for u, t in zip(pp, tg, strict=True)], 0.80, wrap=36, spacing=0.10)
        y = notes(ax, 1.12, 0.93, "FAN EXTENSION", [
            "- Buy: JST-SH 1.0 mm, 4-pin, male to female, 100 to 150 mm. Often sold as a 'Raspberry Pi 5 fan extension cable'.",
            "- All 4 wires, straight through, same order.",
            "- It plugs into the small 4-pin FAN socket on the Pi 5 itself, at the USB end beside the long pin header. Not into the HAT.",
            "- Pull on the plug body, never the wires. The socket is tiny.",
            "- The Pi sets the fan speed by itself. Nothing to program."], width=42)
        y = notes(ax, 1.12, y - 0.02, "TAKING THE LID OFF", [
            "1. Unplug the 12 V supply. Shut the Pi down first.",
            "2. Four M3 screws.", "3. Lift STRAIGHT up about 40 mm until the duct leg clears the boards, then tip toward the e-stop side.",
            "4. Open the join at the dock."], width=42)
        notes(ax, 1.12, y - 0.02, "MEASURE BEFORE YOU PRINT", [
            f"[  ] Fan 30 x 30, {P.pod.fan.thickness} mm thick or less",
            "[  ] Fan holes 24 mm apart, over 3 mm across",
            f"[  ] Bottom of the HAT is about {P.pod.pi.hat_gap:.0f} mm above the Pi board (11 or more is fine)",
            "[  ] At least 9 mm between the HAT's edge and the rear wall",
            "[  ] Tallest thing on the HAT is under 40 mm above the Pi board"], width=42)
        pdf.savefig(fig)
    print("wrote", OUT / "Fan_lid_assembly.pdf")


if __name__ == "__main__":
    main()
