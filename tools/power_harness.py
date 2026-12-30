"""Power harness drawing set (ADR-015, ADR-017, ADR-031): wall outlet to every component.

Sheets: 1 schematic, 2 wire cut list, 3 terminations, 4 layout and routes, 5 parts, build order and power-up tests.
Servo cable lengths and currents come from tools/harness.py; pod wire lengths are routed here between CAD positions.
Writes out/drawings/Power_harness.pdf."""
from __future__ import annotations

import contextlib
import io
import math
import sys
import textwrap
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "tools"))

import matplotlib

matplotlib.use("Agg")
import harness as HN
import matplotlib.pyplot as plt
from matplotlib.backends.backend_pdf import PdfPages
from matplotlib.patches import Circle, FancyBboxPatch, Rectangle

from cad import arm
from cad.params import P

OUT = ROOT / "out" / "drawings"
E, PD = P.electrical, P.pod
RED, BLK, WHT, GRN, BLU, YEL, GRY = "#c62828", "#202020", "#9a9a9a", "#2e7d32", "#1565c0", "#c79a00", "#777777"
N = 5

# ---------------- pod wire lengths: straight runs between CAD positions (world mm), x1.2 routing + ends ----------------
x_rear = -P.base.footprint / 2 - PD.depth
FZ = 8.0                                             # base feet lift the housing in the assembly frame
Q = {"inlet": (x_rear + 25, PD.inlet.centre_yz[0], PD.inlet.centre_yz[1] + FZ), "j": (-84, -30, 20), "f1": (-84, -62, 18), "f2": (-100, -26, 16),
     "estop": (PD.estop.centre[0], PD.estop.centre[1], 38), "hole": (-75, 0, 25), "board": (-55, -10, 24),
     "buck": (PD.buck.centre[0] + 28, PD.buck.centre[1], 18), "usbc": (-120, -22, 52), "hat": (-120, 0, 66),
     "ina_a": (-65, -PD.ina219.centre_y, 40), "ina_b": (-65, PD.ina219.centre_y, 40)}
LID = 150                                            # e-stop wires: the lid must lift off and lie beside the pod


def cut(*pts, extra=0, ends=30):
    path = sum(math.dist(Q[a], Q[b]) for a, b in zip(pts, pts[1:], strict=False))
    return int(math.ceil((path * 1.2 + ends + extra) / 10) * 10)


LEN = {"P3": max(cut("inlet", "j"), cut("inlet", "j")), "P5": cut("j", "f1"), "P6": cut("f1", "estop", extra=LID),
       "P7": cut("estop", "j", "hole", "board", extra=LID), "P8": cut("j", "hole", "board"), "P9": cut("j", "f2"),
       "P10": cut("f2", "buck"), "P11": cut("j", "buck"), "S1": cut("estop", "hat", extra=LID),
       "D1": cut("hat", "hole", "ina_a"), "D2": cut("ina_a", "ina_b"), "RA": 90, "RB": 90}
LEN["P4"] = LEN["P3"]
for _k in ("P5", "P8", "P9", "P10", "P11"):
    LEN[_k] = max(120, LEN[_k])             # shorter than this is too fiddly to strip, land and tie down


def sheet(num, title):
    fig = plt.figure(figsize=(16.54, 11.69))
    ax = fig.add_axes([0, 0, 1, 1]); ax.set_xlim(0, 420); ax.set_ylim(0, 297); ax.axis("off")
    ax.add_patch(Rectangle((6, 6), 408, 285, fill=False, lw=1.2))
    ax.text(12, 281, title, fontsize=17, weight="bold", va="center")
    ax.text(408, 281, f"AETHER ARM  |  AE-01 Power harness  |  Sheet {num} of {N}  |  Rev A  2026-12-24", fontsize=8.5, ha="right", va="center", color="#444")
    ax.plot([6, 414], [274, 274], color="k", lw=0.8)
    return fig, ax


def box(ax, x, y, w, h, title, sub="", fc="#f4f6f8", ec="#333", fs=9):
    ax.add_patch(FancyBboxPatch((x, y), w, h, boxstyle="round,pad=0,rounding_size=1.5", fc=fc, ec=ec, lw=1.1, zorder=3))
    ax.text(x + w / 2, y + h - 3.2, title, fontsize=fs, weight="bold", ha="center", va="top", zorder=5, linespacing=1.15)
    if sub:
        ax.text(x + w / 2, y + 2.4, sub, fontsize=7.4, ha="center", va="bottom", zorder=5, color="#444", linespacing=1.2)


def wire(ax, pts, col, tag=None, at=None, lw=2.0, ls="-"):
    ax.plot([p[0] for p in pts], [p[1] for p in pts], color=col, lw=lw, ls=ls, solid_joinstyle="round", zorder=2)
    if tag:
        ax.text(*at, tag, fontsize=8.2, weight="bold", ha="center", va="center", zorder=8, color="#111",
                bbox=dict(boxstyle="round,pad=0.22", fc="white", ec=col, lw=1.1))


def pin(ax, x, y, name, side="l"):
    ax.add_patch(Circle((x, y), 0.9, fc="white", ec="#333", lw=0.9, zorder=6))
    ax.text(x + (1.8 if side == "l" else -1.8), y, name, fontsize=6.8, ha="left" if side == "l" else "right", va="center", zorder=6)


def s1(pdf, amps, cables):
    fig, ax = sheet(1, "POWER HARNESS SCHEMATIC: wall outlet to every component")
    c = {r["name"]: r for r in cables}
    # left column: mains to inlet
    box(ax, 12, 249, 46, 18, "WALL OUTLET", "120 V AC, NEMA 5-15R", fc="#fff3e0")
    box(ax, 12, 208, 46, 24, "12 V SUPPLY", "100-240 V AC in\n12 V DC, 10 A out (120 W)", fc="#fff3e0")
    box(ax, 12, 170, 46, 22, "BARREL TO GX16\nADAPTER", "5.5 x 2.1 mm, centre +")
    box(ax, 12, 126, 46, 26, "INLET  GX16-2", "pod rear wall\nmale pins, 7 A")
    wire(ax, [(35, 249), (35, 232)], GRY, "P0", (35, 240.5), lw=3)
    wire(ax, [(33.5, 208), (33.5, 192)], RED); wire(ax, [(36.5, 208), (36.5, 192)], BLK, "P1", (35, 200))
    wire(ax, [(33.5, 170), (33.5, 152)], RED); wire(ax, [(36.5, 170), (36.5, 152)], BLK, "P2", (35, 161))
    pin(ax, 58, 141, "1  +12", "r"); pin(ax, 58, 134, "2  GND", "r")
    # splices
    box(ax, 78, 150, 17, 17, "J1\n+12 V", "", fc="#fdecea"); box(ax, 78, 112, 17, 17, "J2\nGND", "", fc="#eceff1")
    ax.text(84.5, 109.5, "3-way\nlever nuts", fontsize=6.8, ha="right", va="top", color="#444")
    wire(ax, [(58, 141), (68, 141), (68, 158), (78, 158)], RED, "P3", (68, 150))
    wire(ax, [(58, 134), (68, 134), (68, 120), (78, 120)], BLK, "P4", (68, 127))
    # servo branch
    box(ax, 98, 208, 24, 20, f"F1  {E.fuse_amps:.0f} A", "ATC, inline", fc="#fffde7")
    wire(ax, [(83, 167), (83, 218), (98, 218)], RED, "P5", (83, 190))
    box(ax, 138, 196, 40, 42, "E-STOP", "latching, on pod lid", fc="#fdecea", ec=RED)
    pin(ax, 138, 218, "NC 11"); pin(ax, 178, 218, "NC 12", "r"); pin(ax, 146, 206.5, "NO 13"); pin(ax, 162, 206.5, "NO 14")
    wire(ax, [(122, 218), (138, 218)], RED, "P6", (130, 218))
    box(ax, 200, 160, 42, 88, "SERVO BOARD\nWaveshare Bus\nServo Adapter (A)", f"max {E.board.max_amps:.0f} A\njumper on B", fc="#e8eaf6")
    pin(ax, 200, 218, "screw +"); pin(ax, 200, 200, "screw -")
    pin(ax, 242, 226, "P1", "r"); pin(ax, 242, 184, "P2", "r"); pin(ax, 221, 160, ""); ax.text(224, 163.0, "", fontsize=6)
    wire(ax, [(178, 218), (200, 218)], RED, "P7", (189, 218))
    wire(ax, [(95, 124), (188, 124), (188, 200), (200, 200)], BLK, "P8", (188, 150))
    # Pi branch
    box(ax, 98, 72, 24, 20, f"F2  {E.pi_fuse_amps:.0f} A", "ATC, inline", fc="#fffde7")
    wire(ax, [(91, 150), (91, 140), (103, 140), (103, 92)], RED, "P9", (103, 104))
    box(ax, 138, 64, 36, 36, "BUCK", "12 V to 5 V, 5 A\nUSB-C out")
    pin(ax, 138, 84, "IN +"); pin(ax, 138, 76, "IN -")
    wire(ax, [(122, 84), (138, 84)], RED, "P10", (130, 86.5))
    wire(ax, [(86.5, 112), (86.5, 62), (130, 62), (130, 76), (138, 76)], BLK, "P11", (108, 62))
    box(ax, 200, 34, 46, 80, "FUSION HAT+\non RASPBERRY PI 5", "5 V to the Pi through\nthe 40-pin header\n2 x 18650 battery (XH2.54)", fc="#e8f5e9")
    pin(ax, 200, 80, "USB-C 5 V in"); pin(ax, 200, 94, "GPIO17 + GND"); pin(ax, 246, 72, "I2C 4-pin", "r"); pin(ax, 221, 114, "")
    ax.text(224, 116.6, "Pi USB-A", fontsize=6.8)
    wire(ax, [(174, 80), (200, 80)], GRY, "P12", (187, 80), lw=3)
    wire(ax, [(221, 114), (221, 160)], GRY, "U1", (221, 138), lw=3); ax.text(224, 156.4, "USB-C (data)", fontsize=6.8)
    wire(ax, [(146, 206.5), (146, 186), (154, 186)], GRN); wire(ax, [(162, 206.5), (162, 186), (154, 186)], GRN)
    wire(ax, [(154, 186), (154, 108), (190, 108), (190, 94), (200, 94)], GRN, "S1", (154, 168), lw=1.6)
    # chains
    names = {"base_pan": "BASE PAN", "shoulder": "SHOULDER", "elbow": "ELBOW", "wrist_pitch": "WRIST\nPITCH", "wrist_roll": "WRIST\nROLL", "gripper": "GRIPPER"}
    chain_a, chain_b = E.chains.A, E.chains.B
    sid = {j: i + 1 for i, j in enumerate(names)}
    for y, chain, joints, ina, addr in ((226, "A", chain_a, "INA219 A", "0x40"), (184, "B", chain_b, "INA219 B", "0x41")):
        box(ax, 258, y - 10, 21, 20, ina, f"I2C {addr}", fc="#e3f2fd", fs=7.6)
        cols = [c[k] for k in (("W1", "W2") if chain == "A" else ("W3", "W4", "W5", "W6"))]
        xs = [292 + 31 * i for i in range(len(joints))]
        ends = [(242, 258)] + [(279, xs[0])] + [(xs[i] + 21, xs[i + 1]) for i in range(len(joints) - 1)]
        for i, (a, b) in enumerate(ends):
            for dy, col in ((1.7, BLK), (0, RED), (-1.7, WHT)):
                wire(ax, [(a, y + dy), (b, y + dy)], col, lw=1.9)
            if i >= 1:
                r = cols[i - 1]
                ax.text((a + b) / 2, y + 14.5, f"{r['name']}\n{r['stock']}", fontsize=8, weight="bold", ha="center", va="center",
                        bbox=dict(boxstyle="round,pad=0.2", fc="white", ec="#555", lw=0.9), zorder=8)
        for x, j in zip(xs, joints, strict=True):
            box(ax, x, y - 10, 21, 20, names[j], f"ID {sid[j]}   {amps[j]:.2f} A", fs=7.4)
        tot = sum(amps[j] for j in joints)
        ax.text(290, y - 14.5, f"CHAIN {chain}: {tot:.2f} A estimated peak, limit {E.connector_amps:.0f} A per 5264 contact", fontsize=7.8, color="#333")
    wire(ax, [(246, 72), (268, 72), (268, 166)], BLU, "D1", (268, 128), lw=1.6); wire(ax, [(268, 166), (268, 174)], BLU, lw=1.6)
    wire(ax, [(268, 194), (268, 216)], BLU, "D2", (268, 205), lw=1.6)
    # legend + notes
    ax.add_patch(Rectangle((282, 12), 126, 142, fc="#fafafa", ec="#999", lw=0.8))
    ax.text(286, 149, "HOW TO READ THIS", fontsize=10, weight="bold", va="top")
    y = 141
    for col, t in ((RED, "+12 V"), (BLK, "Ground"), (WHT, "Servo data (white)"), (GRY, "Bought cable: AC cord or USB"), (GRN, "E-stop signal to the Pi"), (BLU, "I2C, 3.3 V, 4 wires")):
        ax.plot([286, 297], [y, y], color=col, lw=2.6); ax.text(300, y, t, fontsize=8.6, va="center"); y -= 5.2
    total = sum(amps.values()); pi = E.pi_branch_watts / E.buck_efficiency / E.supply.volts
    notes = ["Tags (P3, W1 ...) match the cut list on sheet 2. W numbers show the stock length in mm.",
             "The e-stop cuts ONLY the servo +12 V. The Pi stays on and sees the button through S1.",
             "All grounds meet at J2. Never switch or fuse a ground wire.",
             f"Estimated peak: servos {total:.2f} A + Pi {pi:.2f} A = {total + pi:.2f} A from the 10 A supply.",
             "Use the board's screw terminal OR its barrel jack, never both.",
             "Never plug in the Pi's own USB-C supply while this harness feeds the HAT."]
    y -= 1
    for t in notes:
        tt = textwrap.fill(t, 66); ax.text(286, y, tt, fontsize=8.6, va="top"); y -= 4.4 * len(tt.splitlines()) + 2.2
    ax.text(286, 22, textwrap.fill("120 V SIDE: use the supply's own cord, unmodified. Never open the supply. Adult only.", 58), fontsize=9.2, weight="bold", color=RED, va="center")
    pdf.savefig(fig); plt.close(fig)


def wires(cables):
    c = {r["name"]: r for r in cables}
    f = "ferrule 8 mm"
    lev = "bare 11 mm, lever nut"
    rows = [
        ("P0", "Wall outlet", "12 V supply", "Supplied AC cord", "as supplied", "NEMA plug", "supply's own inlet", "Do not cut or splice"),
        ("P1", "12 V supply", "Adapter socket", "Supplied DC lead", "as supplied", "moulded", "5.5 x 2.1 mm tip", "NOT the 5.5 x 2.5 tip: it fits loosely"),
        ("P2", "Adapter socket", "GX16 cable plug (female)", "18 AWG red + black", "150", "pigtail or solder", "solder cup + heat shrink", "Pin 1 red, pin 2 black"),
        ("P3", "Inlet pin 1", "J1", "18 AWG red", LEN["P3"], "solder cup + heat shrink", lev, "Pass through panel nut first"),
        ("P4", "Inlet pin 2", "J2", "18 AWG black", LEN["P4"], "solder cup + heat shrink", lev, ""),
        ("P5", "J1", "F1 (5 A) in", "Fuse holder lead, 18 AWG or thicker", LEN["P5"], lev, "holder's own lead", "Trim the holder's lead to length"),
        ("P6", "F1 out", "E-stop NC 11", "Fuse holder lead or 18 AWG red", LEN["P6"], "holder's own lead", f + ", screw", f"Includes {LID} mm to lift the lid"),
        ("P7", "E-stop NC 12", "Board screw +", "18 AWG red", LEN["P7"], f + ", screw", f + ", screw", f"Includes {LID} mm to lift the lid"),
        ("P8", "J2", "Board screw -", "18 AWG black", LEN["P8"], lev, f + ", screw", "Through the bulkhead opening"),
        ("P9", "J1", "F2 (2 A) in", "Fuse holder lead", LEN["P9"], lev, "holder's own lead", ""),
        ("P10", "F2 out", "Buck IN +", "Fuse holder lead or 20 AWG red", LEN["P10"], "holder's own lead", f + " or crimp splice", "To suit your buck"),
        ("P11", "J2", "Buck IN -", "20 AWG black", LEN["P11"], lev, f + " or crimp splice", ""),
        ("P12", "Buck USB-C out", "Fusion HAT+ USB-C", "USB-C cable, 5 A or 3 A", "150", "on the buck", "USB-C plug", "5 V, 3 A"),
        ("S1", "E-stop NO 13 / 14", "HAT GPIO17 / GND", "24-26 AWG pair", LEN["S1"], f + ", screw", "2.54 mm female Dupont", "Leave the middle (power) pin empty"),
        ("D1", "HAT I2C 4-pin", "INA219 A", "4 Dupont wires", max(200, LEN["D1"]), "2.54 mm female", "2.54 mm female", "3V3, GND, SDA, SCL: match labels"),
        ("D2", "INA219 A", "INA219 B", "4 Dupont wires", max(200, LEN["D2"]), "2.54 mm female", "2.54 mm female", "Joined label to label"),
        ("U1", "Board USB-C", "Pi USB-A", "USB-A to USB-C data cable", "300-500", "USB-C", "USB-A", "Must carry data, not charge-only"),
    ]
    where = {"W1": "One red cut, INA219 A", "W2": "Up the pan bore. Tight fit", "W3": "One red cut, INA219 B. Pan + shoulder bores",
             "W4": "Coil the spare in the forearm", "W5": "The servo's own cable", "W6": "Loop for the wrist roll"}
    nm = {"board P1": "Board port P1", "board P2": "Board port P2"}
    for k in ("W1", "W2", "W3", "W4", "W5", "W6"):
        r = c[k]
        t = lambda s: nm.get(s, s.replace("_", " ").capitalize() + " servo")
        rows.append((k, t(r["from"]), t(r["to"]), "5264 3-pin servo cable", f"{r['stock']}  (needs {r['need']:.0f})", "5264 3-pin", "5264 3-pin", where[k]))
    return rows


def s2(pdf, cables):
    fig, ax = sheet(2, "WIRE CUT LIST: every wire, length and end")
    cols = [("TAG", 12), ("FROM", 27), ("TO", 72), ("WIRE OR CABLE", 122), ("LENGTH mm", 183), ("END 1", 217), ("END 2", 269), ("NOTE", 322)]
    y = 266
    ax.add_patch(Rectangle((10, y - 5), 400, 8.5, fc="#37474f", ec="none"))
    for n, x in cols:
        ax.text(x, y - 0.8, n, fontsize=9, weight="bold", color="white", va="center")
    y -= 10
    for i, r in enumerate(wires(cables)):
        if i % 2 == 0:
            ax.add_patch(Rectangle((10, y - 4.1), 400, 8.6, fc="#f1f4f6", ec="none", zorder=0))
        for (n, x), v in zip(cols, r, strict=True):
            ax.text(x, y, str(v), fontsize=8.4, va="center", weight="bold" if n in ("TAG", "LENGTH mm") else "normal")
        y -= 8.6
    y -= 3
    for t in [f"P lengths are cut lengths: the straight run between parts in the CAD x 1.2, plus the ends, rounded up. Wires to the lid add {LID} mm. Dry-fit before you cut.",
              "Fuse holders come with their own leads: trim them to these lengths rather than splicing extra wire on.",
              f"W1 and W3: cut ONLY the red wire, {LEN['RA']} mm (W1) and {LEN['RB']} mm (W3) from the board-end plug. See detail E on sheet 3.",
              "Stranded copper only. Assumed gauge of the bought servo cables: 22 AWG. Check the marking on yours.",
              "Label both ends of every wire with its tag (masking tape works) before it goes in the pod."]:
        ax.text(12, y, "-  " + t, fontsize=9, va="top"); y -= 5.6
    pdf.savefig(fig); plt.close(fig)


def s3(pdf):
    fig, ax = sheet(3, "TERMINATIONS: how each end is made")
    cells = [(10 + 101 * (i % 4), 144 - 132 * (i // 4)) for i in range(8)]
    W_, H_ = 98, 127
    titles = ["A  Barrel and GX16 (P1, P2)", "B  Inlet and lever nuts (P3, P4, J1, J2)", "C  E-stop (P6, P7, S1)", "D  Servo board (P7, P8, W1, W3, U1)",
              "E  Current sensor in the red wire (W1, W3)", "F  Servo plug 5264 (W1-W6)", "G  Fuses and buck (P5, P6, P9-P12)", "H  Pi side (P12, S1, D1, D2)"]
    notes = [
        ["Meter the barrel BEFORE soldering: centre pin must read +12 V.", "The live side (this cable) gets FEMALE contacts, so nothing exposed is live.",
         "Pin numbers are moulded beside the solder cups. Pin 1 red, pin 2 black.", "Barrel socket: buy one rated 8 A or more. Many are only 5 A."],
        ["Slide heat shrink on first. Tin the wire, fill the cup, no whiskers.", "Strip 11 mm, open lever, push to the stop, close, tug.",
         "J1: P3, P5, P9 (all red). J2: P4, P8, P11 (all black).", "Tie J1 and J2 to the pod floor anchor."],
        ["NC = closed until pressed: carries servo +12 V.", "NO = open until pressed: tells the Pi only.",
         "Confirm with a meter: 11-12 beeps when released, 13-14 beeps when pressed. Numbers vary by brand.", "Contact must be rated for 5 A or more at 12 V DC."],
        ["Read + and - printed at the green terminal. Do not trust the drawing's left/right.", "Ferrule on each wire (1.0 mm2 for 18 AWG). Nothing in the barrel jack.",
         "Jumper cap on B (USB control).", "Port pins are printed D V G. The plug only goes in one way: don't force it."],
        ["Black and white pass by UNCUT.", "Red from the BOARD goes to VIN+. Red to the SERVO goes to VIN-.",
         "Sensor B: bridge the A0 pads for address 0x41. Leave sensor A as is (0x40).", "Reversed red wires only make the reading negative."],
        ["Datasheet: pin 1 GND, pin 2 VCC, pin 3 signal.", "Meter one cable first: some sellers swap wire colours.",
         "Both sockets on a servo are the same bus. The last servo has one empty.", "Unplug 12 V before moving any servo plug."],
        ["Fuse goes within a hand's width of J1.", "F1 = 5 A tan blade. F2 = 2 A grey blade. Never fit bigger ones.",
         "Set or check the buck at 5.0-5.2 V with a meter BEFORE plugging in the HAT.", "Buck input polarity: read its label."],
        ["HAT I2C goes to Pi GPIO2 (SDA) and GPIO3 (SCL).", "Measure the I2C power pin: it must be 3.3 V. If 5 V, stop.",
         "S1: signal pin of digital port 17, and its GND pin. Middle pin empty.", "Software does not read S1 yet; the hard cut works without it."]]
    for (x, y), t, ns in zip(cells, titles, notes, strict=True):
        ax.add_patch(Rectangle((x, y), W_, H_, fc="white", ec="#777", lw=0.9)); ax.text(x + 3, y + H_ - 5, t, fontsize=9.6, weight="bold", va="center")
        yy = y + 47
        for n in ns:
            tt = textwrap.fill(n, 58); ax.text(x + 3, yy, "-", fontsize=8.4, va="top"); ax.text(x + 6, yy, tt, fontsize=8.4, va="top"); yy -= 4.3 * len(tt.splitlines()) + 2
    L = lambda pts, col, lw=3: ax.plot([p[0] for p in pts], [p[1] for p in pts], color=col, lw=lw, zorder=4, solid_capstyle="butt")
    T = lambda x, y, s, **k: ax.text(x, y, s, **{"fontsize": 7.8, "ha": "center", "va": "center", "zorder": 7, **k})
    # A
    x, y = cells[0]; cx, cy = x + 24, y + 85
    ax.add_patch(Circle((cx, cy), 13, fc="#ddd", ec="k")); ax.add_patch(Circle((cx, cy), 8.5, fc="white", ec="k")); ax.add_patch(Circle((cx, cy), 2.6, fc=RED, ec="k"))
    T(cx, cy + 16.5, "Barrel, end on"); T(cx, cy - 17, "centre +12 V,\nsleeve GND", va="top")
    gx = x + 72
    ax.add_patch(Circle((gx, cy), 14, fc="#cfd8dc", ec="k")); ax.add_patch(Circle((gx, cy), 11, fc="#fafafa", ec="k"))
    ax.add_patch(Rectangle((gx - 1.6, cy + 9.8), 3.2, 3, fc="#777"))
    for dx, col, n in ((-4.6, RED, "1"), (4.6, BLK, "2")):
        ax.add_patch(Circle((gx + dx, cy), 2.4, fc=col, ec="k", zorder=5)); T(gx + dx, cy - 5.2, n, weight="bold")
    T(gx, cy + 17.5, "GX16-2, solder side"); T(gx, cy - 17, "check the moulded\nnumbers on yours", va="top")
    # B
    x, y = cells[1]
    ax.add_patch(Rectangle((x + 6, y + 70), 4, 38, fc="#90a4ae", ec="k")); ax.add_patch(Rectangle((x + 10, y + 80), 14, 18, fc="#cfd8dc", ec="k"))
    T(x + 14, y + 112, "pod wall + inlet")
    for yy, col, lab in ((93, RED, "J1"), (85, BLK, "J2")):
        yb = y + (101 if lab == "J1" else 66)
        L([(x + 24, y + yy), (x + 34, y + yy), (x + 42, yb + 7), (x + 50, yb + 7)], col)
        ax.add_patch(Rectangle((x + 50, yb - 3), 17, 20, fc="#fff8e1", ec="k", zorder=5)); T(x + 58.5, yb + 7, lab, weight="bold", fontsize=10)
        for k, (dy, d) in enumerate(((12, "P5" if lab == "J1" else "P8"), (2, "P9" if lab == "J1" else "P11"))):
            L([(x + 67, yb + dy), (x + 82, yb + dy)], col); T(x + 88, yb + dy, d, weight="bold")
    T(x + 58.5, y + 58, "strip 11 mm")
    # C
    x, y = cells[2]
    ax.add_patch(Rectangle((x + 27, y + 104), 44, 9, fc=RED, ec="k")); ax.add_patch(Rectangle((x + 43, y + 98), 12, 6, fc="#bbb", ec="k"))
    ax.add_patch(Rectangle((x + 19, y + 66), 60, 32, fc="#fafafa", ec="k"))
    for yy, a, b, ty in ((89, "11", "12", "NC"), (74, "13", "14", "NO")):
        col = RED if ty == "NC" else GRN
        L([(x + 8, y + yy), (x + 38, y + yy)], col, 2.4); L([(x + 58, y + yy), (x + 90, y + yy)], col, 2.4)
        L([(x + 38, y + yy), (x + 58, y + yy + (0 if ty == "NC" else 5))], "k", 2)
        for xx, n in ((25, a), (73, b)):
            ax.add_patch(Circle((x + xx, y + yy), 2, fc="#eee", ec="k", zorder=5)); T(x + xx, y + yy - 4.8, n)
        T(x + 48, y + yy - 4.8, ty, weight="bold")
    T(x + 9, y + 93, "P6"); T(x + 89, y + 93, "P7"); T(x + 9, y + 78, "S1"); T(x + 89, y + 78, "S1"); T(x + 49, y + 60, "drawn released")
    # D
    x, y = cells[3]
    ax.add_patch(Rectangle((x + 26, y + 60), 46, 50, fc="#c5cae9", ec="k"))
    ax.add_patch(Rectangle((x + 22, y + 86), 11, 20, fc="#66bb6a", ec="k", zorder=5)); T(x + 27.5, y + 101, "+", weight="bold", fontsize=11); T(x + 27.5, y + 91, "-", weight="bold", fontsize=11)
    L([(x + 5, y + 101), (x + 22, y + 101)], RED); L([(x + 5, y + 91), (x + 22, y + 91)], BLK); T(x + 9, y + 105, "P7"); T(x + 9, y + 87, "P8")
    ax.add_patch(Rectangle((x + 22, y + 66), 11, 12, fc="#333", ec="k", zorder=5)); T(x + 13, y + 72, "barrel jack\nleave empty", fontsize=7)
    for yy, n, w in ((97, "P1", "W1"), (77, "P2", "W3")):
        ax.add_patch(Rectangle((x + 63, y + yy - 6), 11, 13, fc="white", ec="k", zorder=5)); T(x + 57, y + yy, n, weight="bold")
        for k, (n2, col) in enumerate((("D", WHT), ("V", RED), ("G", BLK))):
            L([(x + 72, y + yy + 4 - 4 * k), (x + 86, y + yy + 4 - 4 * k)], col, 1.8); T(x + 67.5, y + yy + 4 - 4 * k, n2, fontsize=7)
        T(x + 91, y + yy, w)
    ax.add_patch(Rectangle((x + 43, y + 57), 11, 6, fc="#bbb", ec="k", zorder=5)); T(x + 48.5, y + 53.5, "USB-C (U1)"); T(x + 46, y + 107, "jumper: B", fontsize=7.2)
    # E
    x, y = cells[4]
    ax.add_patch(Rectangle((x + 32, y + 80), 34, 28, fc="#5c6bc0", ec="k", zorder=3)); T(x + 49, y + 103, "INA219", color="white", weight="bold")
    T(x + 49, y + 97, "VCC GND SDA SCL", color="white", fontsize=6.8); T(x + 40, y + 85.5, "VIN+", color="white", weight="bold"); T(x + 58, y + 85.5, "VIN-", color="white", weight="bold")
    L([(x + 6, y + 72), (x + 40, y + 72), (x + 40, y + 82)], RED); L([(x + 58, y + 82), (x + 58, y + 72), (x + 92, y + 72)], RED)
    L([(x + 6, y + 66), (x + 92, y + 66)], BLK); L([(x + 6, y + 61), (x + 92, y + 61)], WHT)
    T(x + 14, y + 77, "from board"); T(x + 83, y + 77, "to servo"); T(x + 49, y + 55, "black and white uncut")
    # F
    x, y = cells[5]
    ax.add_patch(Rectangle((x + 30, y + 72), 38, 26, fc="white", ec="k", lw=1.4))
    for k, (n, col, lab) in enumerate((("1", BLK, "GND"), ("2", RED, "+12 V"), ("3", WHT, "DATA"))):
        xx = x + 37 + 12 * k
        ax.add_patch(Rectangle((xx - 3, y + 80), 6, 9, fc="#eee", ec="k", zorder=5)); T(xx, y + 84.5, n, weight="bold"); L([(xx, y + 72), (xx, y + 60)], col); T(xx, y + 56, lab, fontsize=7.4)
    T(x + 49, y + 104, "pin side of the plug, 3 contacts, 2.5 mm pitch")
    # G
    x, y = cells[6]
    for yy, n, col, a in ((100, "F1  5 A", "#d2b48c", "to e-stop"), (76, "F2  2 A", "#bdbdbd", "to buck IN +")):
        L([(x + 8, y + yy), (x + 34, y + yy)], RED); L([(x + 60, y + yy), (x + 88, y + yy)], RED)
        ax.add_patch(Rectangle((x + 34, y + yy - 6), 26, 12, fc=col, ec="k", zorder=5)); T(x + 47, y + yy, n, weight="bold", fontsize=9); T(x + 17, y + yy + 5, "from J1"); T(x + 76, y + yy + 5, a)
    T(x + 47, y + 59, "tie holders down, caps reachable with the lid off")
    # H
    x, y = cells[7]
    ax.add_patch(Rectangle((x + 20, y + 58), 58, 50, fc="#c8e6c9", ec="k")); T(x + 49, y + 104, "FUSION HAT+", weight="bold")
    ax.add_patch(Rectangle((x + 16, y + 84), 9, 11, fc="#bbb", ec="k", zorder=5)); L([(x + 4, y + 89.5), (x + 16, y + 89.5)], GRY, 5); T(x + 37, y + 89.5, "USB-C  P12")
    for k, (n, col) in enumerate((("3V3", RED), ("GND", BLK), ("SDA", BLU), ("SCL", YEL))):
        L([(x + 74, y + 96 - 4.4 * k), (x + 92, y + 96 - 4.4 * k)], col, 1.8); T(x + 67.5, y + 96 - 4.4 * k, n, fontsize=6.8)
    T(x + 87, y + 101, "D1")
    for k, (n, col) in enumerate((("17", GRN), ("V", None), ("GND", BLK))):
        yy = y + 74 - 5 * k
        ax.add_patch(Circle((x + 28, yy), 1.4, fc="gold", ec="k", zorder=6)); T(x + 36, yy, n, fontsize=7)
        if col: L([(x + 6, yy), (x + 27, yy)], col, 1.8)
        else: T(x + 14, yy, "empty", fontsize=6.8)
    T(x + 10, y + 78.5, "S1")
    pdf.savefig(fig); plt.close(fig)


def s4(pdf, asm, cables):
    fig, ax = sheet(4, "LAYOUT: where each part sits and where the wires run")
    # top view, pod + base
    sc, ox, oy = 1.17, 204, 176
    X, Y = (lambda v: ox + v * sc), (lambda v: oy + v * sc)
    ax.text(12, 267, "BASE FROM ABOVE, deck and lid off (to scale). Rear of the arm is on the left.", fontsize=10.5, weight="bold")
    ax.add_patch(FancyBboxPatch((X(-161), Y(-75)), 236 * sc, 150 * sc, boxstyle="round,pad=0,rounding_size=22", fc="#fbfbfb", ec="k", lw=1.6))
    ax.plot([X(-75)] * 2, [Y(-75), Y(-27)], "k", lw=2.4); ax.plot([X(-75)] * 2, [Y(27), Y(75)], "k", lw=2.4); ax.text(X(-78), Y(-66), "bulkhead", fontsize=7.6, va="center", ha="right", rotation=0)
    parts = {"pod_pi_stack": ("Pi 5 + Fusion HAT+\n(battery underneath)", "#c8e6c9"), "pod_buck": ("BUCK", "#d7ccc8"), "pod_inlet": ("INLET", "#cfd8dc"),
             "base_servo_board": ("SERVO\nBOARD", "#c5cae9"), "base_servo": ("BASE PAN\nservo ID 1", "#e0e0e0")}
    for k, (t, col) in parts.items():
        b = asm[k].bounding_box()
        ax.add_patch(Rectangle((X(b.min.X), Y(b.min.Y)), b.size.X * sc, b.size.Y * sc, fc=col, ec="k", lw=1, zorder=2, alpha=0.95))
        ty = Y(b.max.Y) - 4 if k == "pod_buck" else Y(b.center().Y)
        ax.text(X(b.center().X) + (-8 if k == "pod_buck" else 0), ty, t, fontsize=8, ha="center", va="center", weight="bold", zorder=6)
    for k, n in (("base_ina219_a", "INA219 A"), ("base_ina219_b", "INA219 B")):
        b = asm[k].bounding_box(); ax.add_patch(Rectangle((X(b.min.X), Y(b.min.Y)), 6 * sc, b.size.Y * sc, fc="#5c6bc0", ec="k", zorder=3)); ax.text(X(-60), Y(b.max.Y + 5 if b.center().Y > 0 else b.min.Y - 6), n, fontsize=8, va="center", weight="bold")
    e = Q["estop"]; ax.add_patch(Circle((X(e[0]), Y(e[1])), 11 * sc, fill=False, ec=RED, lw=1.8, ls="--", zorder=5)); ax.text(X(e[0]) - 3, Y(-73), "E-STOP is on the lid, above", fontsize=7.8, color=RED, ha="center")
    ax.add_patch(Circle((X(0), Y(0)), 17 * sc, fill=False, ec="#777", lw=1.2)); ax.text(X(0), Y(20), "pan bore", fontsize=8, ha="center")

    def run(names, col, off=0.0, lw=2.2, tag=None, at=0.5):
        pts = [(X(Q[n][0]) + off, Y(Q[n][1]) + off) for n in names]
        ax.plot([p[0] for p in pts], [p[1] for p in pts], color=col, lw=lw, zorder=7, solid_joinstyle="round")
        if tag:
            i = max(0, int(at * (len(pts) - 1) - 1e-6)); p, q = pts[i], pts[i + 1]; t = at * (len(pts) - 1) - i
            ax.text(p[0] + (q[0] - p[0]) * t, p[1] + (q[1] - p[1]) * t, tag, fontsize=7.8, weight="bold", ha="center", va="center", zorder=9, bbox=dict(boxstyle="round,pad=0.18", fc="white", ec=col, lw=1))
    run(["inlet", "j"], RED, 0.8, tag="P3 P4", at=0.35); run(["inlet", "j"], BLK, -0.8)
    run(["j", "f1"], RED, tag="P5", at=0.5); run(["f1", "estop"], RED, tag="P6", at=0.45); run(["estop", "j", "hole", "board"], RED, 1.6, tag="P7", at=0.62)
    run(["j", "hole", "board"], BLK, -0.6, tag="P8", at=0.85); run(["j", "f2"], RED, tag="P9", at=0.5); run(["f2", "buck"], RED, 0.6); run(["j", "buck"], BLK, tag="P10 P11", at=1.0)
    run(["hat", "hole", "ina_a"], BLU, 1.0, 1.6, tag="D1", at=0.25); run(["ina_a", "ina_b"], BLU, -2.0, 1.6, tag="D2", at=0.72)
    for n, t, col in (("f1", "F1", "#ffe082"), ("f2", "F2", "#ffe082"), ("j", "J1\nJ2", "#fff8e1")):
        ax.text(X(Q[n][0]), Y(Q[n][1]), t, fontsize=8, weight="bold", ha="center", va="center", zorder=10, bbox=dict(boxstyle="round,pad=0.25", fc=col, ec="k", lw=1))
    w1 = [(-40, -8), (-62, -33), (-40, -48), (20, -40), (40, -20)]; w3 = [(-40, 8), (-62, 33), (-40, 45), (-6, 12), (0, 0)]
    for w, t, i in ((w1, "W1", 3), (w3, "W3", 2)):
        ax.plot([X(p[0]) for p in w], [Y(p[1]) for p in w], color="#6d4c41", lw=2.6, zorder=6); ax.text(X(w[i][0]), Y(w[i][1]), t, fontsize=8.5, weight="bold", ha="center", va="center", zorder=9, bbox=dict(boxstyle="round,pad=0.2", fc="white", ec="#6d4c41"))
    ax.plot([X(40), X(20), X(4)], [Y(6), Y(12), Y(2)], color="#6d4c41", lw=2.6, zorder=6); ax.text(X(22), Y(11), "W2", fontsize=8.5, weight="bold", ha="center", va="center", zorder=9, bbox=dict(boxstyle="round,pad=0.2", fc="white", ec="#6d4c41"))
    # side view of the arm's servo cables (stretched pose), from the CAD route points
    ax.text(322, 267, "ARM FROM THE SIDE (to scale)", fontsize=10.5, weight="bold")
    s2_, sx, sy = 0.245, 340, 152
    U, V = (lambda v: sx + v * s2_), (lambda v: sy + v * s2_)
    for k in ("base_housing", "platter", "shoulder_upright", "upper_arm", "forearm", "wrist_bracket", "gripper_base", "gripper_deck", "gripper_finger_a"):
        b = asm[k].bounding_box(); ax.add_patch(Rectangle((U(b.min.X), V(b.min.Z)), b.size.X * s2_, b.size.Z * s2_, fc="#eceff1", ec="#90a4ae", lw=0.8))
    cols = {"W1": "#6d4c41", "W2": "#00897b", "W3": "#8e24aa", "W4": "#ef6c00", "W5": "#1e88e5", "W6": "#d81b60"}
    for r in cables:
        ax.plot([U(p[0]) for p in r["pts"]], [V(p[2]) for p in r["pts"]], color=cols[r["name"]], lw=2.4, zorder=5)
    for j, part in HN.SERVO_PART.items():
        c = HN.centre(asm, part); ax.add_patch(Circle((U(c[0]), V(c[2])), 1.7, fc="k", zorder=6))
    y = 137
    route = {"W1": "board P1, past INA219 A, to base pan", "W2": "base pan, up the pan bore, to shoulder",
             "W3": "board P2, past INA219 B, up the pan bore, out of the shoulder bore at the medallion notch, along the upper arm, to elbow",
             "W4": "elbow, through the elbow bore and forearm shell, to wrist pitch", "W5": "wrist pitch to wrist roll", "W6": "wrist roll, in through the gripper base window, to gripper"}
    for k, t in route.items():
        r = next(q for q in cables if q["name"] == k)
        ax.plot([322, 330], [y - 1.6] * 2, color=cols[k], lw=3); tt = textwrap.fill(f"{k}  {r['stock']} mm: {t}", 47); ax.text(332, y, tt, fontsize=8.2, va="top"); y -= 4.2 * len(tt.splitlines()) + 2.4
    y = 78
    for t in ["Keep all wires clear of the 80T gear and pinion: tie them to the floor anchors.",
              "Turn the pan by hand through its full range with W2 and W3 in place, BEFORE power. They must twist freely in the bore, never pull tight.",
              "J1, J2, F1 and F2 positions are suggestions: they float on their wires and get tied down. S1 runs from the e-stop to the HAT with P7's lid loop (not drawn).",
              "PINCH: close the lid slowly and keep the e-stop loop off the fuse holders. Carbon-fibre edges can cut insulation: file them, and sleeve wires at the bulkhead."]:
        tt = textwrap.fill(t, 180); ax.text(12, y, "-  " + tt, fontsize=9, va="top"); y -= 5.2 * len(tt.splitlines()) + 1.4
    pdf.savefig(fig); plt.close(fig)


def s5(pdf, amps):
    fig, ax = sheet(5, "PARTS, BUILD ORDER AND POWER-UP TESTS")
    ax.text(12, 267, "PARTS  (tick what you have)", fontsize=11, weight="bold")
    parts = [("1", "12 V 10 A supply with 5.5 x 2.1 mm tip", "in the plan's order"), ("1", "Barrel socket pigtail, 5.5 x 2.1 mm, 18 AWG, 8 A or more", "check"),
             ("1", "GX16-2 pair: panel MALE, cable FEMALE, 7 A", "check"), ("2", "Inline ATC fuse holder, 16-18 AWG leads", "check"), ("1 + 1", "ATC fuses: 5 A and 2 A (buy spares)", "check"),
             ("1", "Mushroom e-stop, latching, 22 mm, 1 NC + 1 NO, 5 A or more at 12 V DC", "check"), ("2", "3-way lever connector (WAGO 221-413 or same)", "new on this drawing"),
             ("1", "Buck, 12 V in, 5 V 5 A USB-C out", "check"), ("2", "INA219 module, 0.1 ohm shunt", "check"), ("1", "Waveshare Bus Servo Adapter (A)", "in use"),
             ("3 + 2", "5264 servo cables: 300 mm and 900 mm", "check"), ("1", "USB-A to USB-C data cable, 0.3-0.5 m", "in use for tests"),
             ("1 m each", "18 AWG stranded, red and black", "check"), ("0.5 m", "20 AWG stranded, black (and red)", "check"), ("8", "Dupont wires, female-female, 200 mm", "check"),
             ("kit", "Ferrules + crimper, heat shrink, cable ties, tape labels", "check")]
    y = 259
    for q, t, st in parts:
        ax.add_patch(Rectangle((13, y - 3.2), 3.4, 3.4, fill=False, lw=0.9)); ax.text(19, y - 1.5, q, fontsize=8.6, va="center", weight="bold"); ax.text(38, y - 1.5, t, fontsize=8.6, va="center"); ax.text(162, y - 1.5, st, fontsize=8, va="center", color="#666"); y -= 6.6

    def steps(x, y, title, items, wrap, col="k"):
        ax.text(x, y, title, fontsize=11, weight="bold", color=col); y -= 7
        for i, t in enumerate(items, 1):
            tt = textwrap.fill(t, wrap); ax.text(x, y, f"{i}.", fontsize=9, weight="bold", va="top"); ax.text(x + 6.5, y, tt, fontsize=9, va="top"); y -= 4.6 * len(tt.splitlines()) + 2.4
        return y
    steps(12, 145, "BUILD ORDER  (supply unplugged from the wall)", [
        "Bench: solder P2 to the cable plug, and P3 and P4 to the inlet. Adult job.",
        "Bench: wire the e-stop with P6, P7 and S1 through the lid hole. Leave the nut loose.",
        "Fit the inlet, buck, fuse holders and board in the housing. Fuses OUT.",
        "Make J1 (red) and J2 (black). Tug every wire.",
        "Land P7 and P8 on the board's screw terminal. Check + and - twice.",
        "Slide in both INA219s. Loop the red wires of W1 and W3 through them.",
        "Pull W2 and W3 up the bores before the guard lids and medallions go on.",
        "Plug in D1, D2 and U1. Leave P12, W1 and W3 unplugged until the tests say so.",
        "Tie everything down. (Kids: label the wires, check them off, hold the ties.)"], 92)
    x = 215
    y = steps(x, 267, "POWER-UP TESTS  (stop at the first wrong reading)", [
        "UNPLUGGED, fuses out: meter on continuity. J1 to J2 must NOT beep. Board + to - must NOT beep steadily.",
        "UNPLUGGED: F1 out to board +: beeps with the e-stop released, silent when pressed.",
        "Plug the supply into the wall, GX16 still apart. Cable plug pin 1 to pin 2: +12 V (11.4 to 12.6). If it reads minus, stop and swap P2.",
        "Unplug. Join the GX16. Fit F2 only. Plug in. Buck output 5.0 to 5.2 V. Unplug, connect P12, plug in: the HAT's charge light comes on. Its power button starts the Pi.",
        "HAT I2C power pin to GND: 3.3 V. Then run i2cdetect -y 1: 40 and 41 must show up.",
        "Unplug. Fit F1, W1 and W3 still off. Plug in. Board screw terminal: +12 V. Press the e-stop: 0 V within a second or two.",
        "Unplug. Connect W1 with ONLY the base servo. Plug in, scan the bus: ID 1. Then add servos one at a time, unplugging 12 V each time.",
        "All six found: hold the arm, press the e-stop. Every servo goes limp and the Pi stays on. Do this before the first powered move, every session."], 98)
    y -= 6; ax.text(x, y - 3, "CURRENT BUDGET  (estimated from the CAD, not yet measured)", fontsize=11, weight="bold"); y -= 10
    a, b = (sum(amps[j] for j in ch) for ch in (E.chains.A, E.chains.B)); pi = E.pi_branch_watts / E.buck_efficiency / E.supply.volts
    for t in [f"Chain A {a:.2f} A, chain B {b:.2f} A: each under {E.connector_amps:.0f} A per contact. INA219 range is {E.current_sensor.max_amps} A.",
              f"Servo branch {a + b:.2f} A on a {E.fuse_amps:.0f} A fuse. Pi branch {pi:.2f} A on a {E.pi_fuse_amps:.0f} A fuse.",
              f"Inlet {a + b + pi:.2f} A of 7 A. Supply 10 A.",
              f"One servo jammed at 2.7 A with the rest at peak: about {E.servo.stall_amps + a + b - max(amps.values()):.1f} A. F1 blows if that lasts."]:
        ax.text(x, y, "-  " + t, fontsize=9, va="top"); y -= 5.8
    y -= 5
    ax.add_patch(Rectangle((x - 2, y - 52), 197, 54, fc="#fdecea", ec=RED, lw=1)); ax.text(x + 2, y - 5, "SAFETY", fontsize=11, weight="bold", color=RED, va="center"); y -= 11
    for t in ["120 V: adults only. Never open the supply or change its cord. Unplug at the WALL before touching any wire.",
              "The arm drops when the e-stop is pressed: one person holds it during tests, and hands stay out of the joints.",
              "Kids never plug in, unplug or solder. No liquids on the table.",
              "18650 cells can burn if shorted: keep the battery holder clear of loose strands and tools.",
              "A blown fuse means find the fault. Never fit a bigger one."]:
        tt = textwrap.fill(t, 104); ax.text(x + 2, y, "-  " + tt, fontsize=9, va="top"); y -= 4.5 * len(tt.splitlines()) + 1.6
    pdf.savefig(fig); plt.close(fig)


def main():
    asm = arm.assembly()
    with contextlib.redirect_stdout(io.StringIO()):
        amps = HN.currents(HN.joint_torques(asm)); cables = HN.cable_lengths(asm)
    print(LEN)
    OUT.mkdir(parents=True, exist_ok=True)
    with PdfPages(OUT / "Power_harness.pdf") as pdf:
        s1(pdf, amps, cables); s2(pdf, cables); s3(pdf); s4(pdf, asm, cables); s5(pdf, amps)
    print("wrote", OUT / "Power_harness.pdf")


if __name__ == "__main__":
    main()
