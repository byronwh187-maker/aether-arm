"""Joint gauge (ADR-037): final look, exploded view with every fastener, section and order of work. Writes
out/drawings/Joint_gauge_assembly.pdf."""
from __future__ import annotations

import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

import matplotlib

matplotlib.use("Agg")
from build123d import Align, Box, Pos, Rot  # noqa: E402
from matplotlib.backends.backend_pdf import PdfPages  # noqa: E402

from cad import arm, gauge  # noqa: E402
from cad.params import P  # noqa: E402
from cad.rig import axle_retainer  # noqa: E402
from tools.arm_links_instructions import exploded, notes  # noqa: E402
from tools.hub_instructions import to_display  # noqa: E402
from tools.render_joints import mesh  # noqa: E402
from tools.shoulder_instructions import callouts, place_image, plot, screw, sheet  # noqa: E402

OUT = ROOT / "out" / "drawings"
GA = P.gauge
COL = {"keeper": "#4A4F57", "sun": "#C9A23A", "pointer": "#C0392B", "bezel": "#C9A23A", "pipe": "#B8733A", "lens": "#A9D5EA", "hat": "#8C9198"}


def colour(n):
    return COL.get(n, "#D9B24A" if n[-1] in "024" else "#B8733A")


def main():
    (OUT / "tmp").mkdir(parents=True, exist_ok=True)
    g = gauge.assembly()
    g["hat"] = Rot(180, 0, 0) * Pos(0, 0, arm.Z_RETAINER) * axle_retainer(arm.RET_REACH)
    lift = {"hat": -10, "keeper": 18, "sun": 78, "pointer": 98, "lens": 110, "bezel": 122, "pipe": 142}
    with PdfPages(OUT / "Joint_gauge_assembly.pdf") as pdf:
        items = [(s, colour(n), 0.4 if n == "lens" else 1.0, (0, 0, lift.get(n, 50))) for n, s in g.items()]
        items += [(screw(10, (*gauge.pol(r, q), 5.4), "-z", csk=True), "#D05A2A", 1.0, (0, 0, 32)) for r, q in gauge.SCREWS]
        items += [(screw(8, (*gauge.pol(GA.lug_r, q), GA.top), "-z"), "#D05A2A", 1.0, (0, 0, 132 if 0 < i < 5 else 156)) for i, q in enumerate(GA.lugs)]
        lx = gauge.pol(GA.lug_r, GA.lugs[2])
        exploded(pdf, "JOINT GAUGE - one for the shoulder, one for the elbow (all parts the same)", items, [
            ((0, -8, 164), "8", "Steam pipe. The joint's cable runs inside it. Points down at the shoulder, toward the motor at the elbow"),
            ((*gauge.pol(GA.lug_r, GA.lugs[4]), GA.top + 132), "7", "6 x M2 x 8 self-tapping, snug: 4 in the dial, 2 in the pipe's feet"),
            ((*gauge.pol(30, 215), GA.top + 122), "6", "Brass dial, recess toward the window"),
            ((*gauge.pol(27, 290), GA.lens[1] + 110), "5", "Clear window: keeps fingers and wires out of the gears"),
            ((*gauge.pol(15, 300), GA.disc[1] + 98), "4", "Red pointer: push into the sun gear, then turn it by hand to 0"),
            ((*gauge.pol(14, 290), GA.gear[1] + 78), "3", "Sun gear: push into the top hat until 3 fingers click into its diamond windows"),
            ((*gauge.pol(GA.orbit, 262), GA.gear[1] + 50), "2", "6 planet gears, dropped on their pins, dot side out"),
            ((*gauge.pol(21.5, 300), 5.4 + 32), "1b", "3 x M3 x 10 countersunk, the medallion's old screws and inserts"),
            ((*lx, 8 + 18), "1", "Black frame, over the top hat's flange. The old spacers are not used"),
            ((0, -16, -25), "0", "Top hat, already on the arm")],
            (-0.35, -1.0, 0.33), "gauge_ex.png",
            [("ORDER", ["1. Joint in its zero pose, power off. Take off the old medallion and spacers.",
                        "2. Unplug the cable where it leaves the joint. As you add each part, pass the plug through its centre hole.",
                        "3. Frame on with 3 screws. Drop on the 6 planets.",
                        "4. Click the sun gear in, wiggling it so the teeth find each other.",
                        "5. Turn the joint by hand. All six planets must spin freely.",
                        "6. Pointer in, set to 0. Window, dial, pipe."]),
             ("ELBOW CABLE", ["The top hat turns inside the tower slot, so a wire through that slot would be trapped. Bring W4 out through the window under the elbow motor and into the pipe instead."]),
             ("SAFETY", ["- Kids can do this one, with the power off.",
                         "- Never run the arm with the window off: small gears pinch.",
                         "- Leave a 40 mm loop of cable outside the pipe."])], size=(1500, 1500), zoom=1.0)
        fig, ax = sheet("JOINT GAUGE - cut through the middle")
        size = (1700, 1150)
        cutter = Box(300, 300, 300, align=(Align.CENTER, Align.MAX, Align.CENTER))
        path = OUT / "tmp" / "gauge_sec.png"
        p = plot([(mesh(s - cutter, 0.05), colour(n), 1.0) for n, s in g.items() if (s - cutter).solids()], path, (0, -1, 0), size=size, zoom=1.05)
        pts = {"1": (22, 0, 13.6), "2": (25, 0, 11.5), "3": (15, 0, 9.6), "4": (12, 0, 6.5), "5": (-28.9, 0, 4), "6": (14.3, 0, -4), "7": (0, 0, 11)}
        pp = {n: to_display(p, q) for n, q in pts.items()}
        p.close()
        tf = place_image(ax, path, 0.0, 0.24, 0.95, size)
        txt = {"1": "Pipe: 11 mm wide, the 3-pin plug passes", "2": "Window, also the floor under the wires", "3": "Pointer disc keeps the planets on their pins",
               "4": "Sun gear, turns with the joint", "5": "Frame, fixed to the plate", "6": "Fingers clicked into the top hat", "7": "Open bore for the cable (14 mm)"}
        callouts(ax, [(tf(*pp[n]), tf(*pp[n])[1], n, txt[n]) for n in pts], 0.98, wrap=48, spacing=0.05)
        notes(ax, 0.03, 0.22, "HOW IT WORKS", [
            "- The top hat turns with the joint; the frame does not. The sun gear has 28 teeth and each planet 12, so planets spin 2.3 times for each turn of the joint, the other way.",
            "- The pointer turns with the joint, so the dial shows its real angle, even with the power off.",
            "- Nothing electrical. It adds about 19 g per joint."], width=100)
        notes(ax, 0.86, 0.22, "PRINT (P2S)", ["- All parts as placed, supports OFF, 3 walls, 20 %. Gears at 0.12 to 0.16 mm.",
                                            "- Window: clear PETG, 100 % infill. Or cut it from clear packaging: 58 mm circle with a 19 mm hole."], width=70)
        pdf.savefig(fig)
    print("wrote", OUT / "Joint_gauge_assembly.pdf")


if __name__ == "__main__":
    main()
