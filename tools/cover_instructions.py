"""Joint covers (ADR-038): one sheet per joint, cover lifted off with its screws, plugs in view. Writes
out/drawings/Joint_cover_assembly.pdf."""
from __future__ import annotations

import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

import matplotlib

matplotlib.use("Agg")
from build123d import Align, Box, Pos, Rot  # noqa: E402
from matplotlib.backends.backend_pdf import PdfPages  # noqa: E402

from cad import arm, cover  # noqa: E402
from cad.rig import axle_retainer  # noqa: E402
from tools.arm_links_instructions import exploded  # noqa: E402
from tools.shoulder_instructions import screw  # noqa: E402

OUT = ROOT / "out" / "drawings"


def main():
    (OUT / "tmp").mkdir(parents=True, exist_ok=True)
    flip = Rot(180, 0, 0)
    hat = flip * Pos(0, 0, arm.Z_RETAINER) * axle_retainer(arm.RET_REACH)
    turn = Rot(0, 0, -90)                                       # joint at the top of the page
    crop = Pos(20, 0, 0) * Box(150, 140, 200)
    plates = {"shoulder": arm.shoulder_upright(), "elbow": arm.upper_arm()}
    text = {
        "shoulder": ["1. Bolt the motor sled on first.", "2. Push W2 (from the base motor) into the shoulder motor through the opening.",
                     "3. W3 comes up from the turntable, in under the cover, and through the middle of the joint.",
                     "4. Leave a small loop round the joint, clear of the turning top hat. Move the joint by hand, end to end.",
                     "5. Cover on: 3 screws, snug. The notch at the bottom is for the wires."],
        "elbow": ["1. Bolt the motor sled on first.", "2. W3 comes up the arm to the opening. Push it into the elbow motor.",
                  "3. Push W4 into the motor's other socket, then through the middle of the joint to the forearm. Never through the slot in the tower: the top hat would trap it.",
                  "4. Leave a small loop round the joint. Move the joint by hand, end to end.", "5. Cover on: 3 screws, snug."]}
    with PdfPages(OUT / "Joint_cover_assembly.pdf") as pdf:
        for n, plate in plates.items():
            y = -(arm.SS.connectors_y - arm.DSH - arm.SOFF)
            plugs = [Pos(arm.CD + sx, y, -6) * Box(4, 8.9, 10, align=(Align.CENTER, Align.CENTER, Align.MIN)) for sx in (-4, 4)]
            items = [((flip * plate) & crop, "#5A6068", 1.0, (0, 0, 0)), (hat & Pos(0, 0, 0) * Box(80, 80, 12), "#A9AEB6", 1.0, (0, 0, 0)),
                     *[(q, "#F2C14E", 1.0, (0, 0, 12)) for q in plugs], (cover.cover(n), "#2FA84F", 1.0, (0, 0, 60)),
                     *[(screw(10, (*cover._xy(r, a), 5.4), "-z", csk=True), "#D05A2A", 1.0, (0, 0, 92)) for r, a in cover.SCREWS]]
            sx, sy = cover._xy(*cover.SCREWS[0])
            rot = lambda p: (p[1], -p[0], p[2])  # noqa: E731
            exploded(pdf, f"{n.upper()} COVER - three screws, and the plugs are in reach",
                     [(turn * s, c, o, off) for s, c, o, off in items],
                     [(rot((sx, sy, 96)), "1", "3 x M3 x 10 countersunk, the old medallion's screws and inserts"),
                      (rot((30, 15, 69)), "2", "One-piece cover, open at the back, so wires can stay plugged in"),
                      (rot((arm.CD + 4, y, 16)), "3", "The motor's two plugs, through the opening" + (" (new upright only)" if n == "shoulder" else "")),
                      (rot((-12, 13, 2.4)), "4", "Top hat. It turns with the joint: keep wires off its rim")],
                     (-0.35, -0.75, 0.7), f"cover_{n}.png",
                     [("ORDER", text[n]), ("SAFETY", ["- 12 V off before touching any plug.", "- Fingers clear of the gears when you move the joint."])], size=(1400, 1500), zoom=1.1)
    print("wrote", OUT / "Joint_cover_assembly.pdf")


if __name__ == "__main__":
    main()
