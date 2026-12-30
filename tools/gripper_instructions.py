"""Wrist and gripper assembly sheets (ADR-030): how it attaches, exploded wrist, exploded gripper, step pictures.
Writes out/drawings/Gripper_assembly.pdf. All geometry and fastener positions come from cad/gripper.py."""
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
from build123d import Box, Cylinder, Pos, Rot
from matplotlib.backends.backend_pdf import PdfPages

from cad import gripper as G
from cad.params import P
from cad.vitamins import sts3215
from tools.hub_instructions import to_display
from tools.render_joints import mesh
from tools.shoulder_instructions import place_image, plot, sheet

OUT = ROOT / "out" / "drawings"
SO = P.servo.spline_offset_y
COL = {"wrist_bracket": "#7A5BC7", "roll_servo": "#8C96A0", "roll_horn": "#E4E4E4", "pitch_horn": "#E4E4E4", "gripper_base": "#4A4F55",
       "gripper_servo": "#8C96A0", "gripper_horn": "#E4E4E4", "gripper_deck": "#9C84D8", "gripper_pinion": "#D8782A",
       "gripper_cover": "#C9A23A", "gripper_rack_a": "#4C78A8", "gripper_rack_b": "#4C78A8", "gripper_finger_a": "#2E9E5B",
       "gripper_finger_b": "#2E9E5B", "hw": "#151515"}


def xs(length, x, y, z, d=1, dia=3.0, csk=False):
    """Screw along X: head seat at x, shank toward d."""
    s = Cylinder(dia / 2, length, align=G.BOT)
    s += Pos(0, 0, -1.7) * Cylinder(dia * 0.95, 1.7, align=G.BOT) if csk else Pos(0, 0, -2.6) * Cylinder(dia * 0.9, 2.6, align=G.BOT)
    return Pos(x, y, z) * (G.XP if d > 0 else Rot(0, -90, 0)) * s


def parts(opening=50.0):
    """Everything in the gripper frame (x = 0 at the roll horn face)."""
    wb = Pos(-G.ROLL_FACE, 0, -G.WB_ZC)
    d = {"wrist_bracket": wb * G.wrist_bracket(), "pitch_horn": wb * G.servo_horn(),
         "roll_servo": Pos(-P.horn.face, -SO, 0) * G.XP * sts3215(), "roll_horn": G.XP * G.servo_horn(),
         "gripper_base": G.gripper_base(), "gripper_servo": Pos(G.X_RIM, -SO, 0) * G.XP * sts3215(),
         "gripper_horn": Pos(G.X_HORN, 0, 0) * G.XP * G.servo_horn(), "gripper_deck": G.gripper_deck(),
         "gripper_pinion": Rot(G.mesh_angle(opening / 2), 0, 0) * Pos(G.X_HORN, 0, 0) * G.XP * G.gripper_pinion(),
         "gripper_cover": G.gripper_cover()}
    d.update(G.jaw_parts(opening))
    return d


def ring4(r=P.horn.bolt_circle / 2):
    return [(r * math.cos(math.radians(45 + 90 * i)), r * math.sin(math.radians(45 + 90 * i))) for i in range(4)]


def hardware(opening=50.0):
    rot = G.mesh_angle(opening / 2)
    q = opening / 2
    sc, far = P.sled.servo_screw, P.servo.shape.screw_holes[1]
    near = P.servo.shape.screw_holes[0]
    h = {"horn4": [xs(8, G.GR.under_head, y, z, -1) for y, z in ring4()],
         "far2": [xs(5, G.X_RIM - sc.under_head, G.BC + far[1], s * far[0], 1) for s in (1, -1)],
         "deck4": [xs(8, G.X_FLOOR - 0.2, y, z, -1, csk=True) for y, z in G.COLS],
         "pin4": [Rot(rot, 0, 0) * xs(6, G.X_HORN + G.GR.pinion_under_head, y, z, -1) for y, z in ring4()],
         "cover2": [xs(8, G.X_COVER + G.GR.cover_t - 0.2, y, 0, -1, csk=True) for y in (-G.GR.post_y, G.GR.post_y)],
         "roll4": [xs(5, -P.horn.face - sc.under_head, G.BC + hy, s * hx, 1) for hx, hy in (near, far) for s in (1, -1)],
         "pitch4": [Pos(-G.ROLL_FACE, 0, -G.WB_ZC) * Pos(y, z, G.WR.under_head) * Rot(180, 0, 0) *
                    (Cylinder(1.5, 6, align=G.BOT) + Pos(0, 0, -2.6) * Cylinder(2.7, 2.6, align=G.BOT)) for y, z in ring4()]}
    f = [xs(8, G.X_BOSS + 3.2, q + y, G.Z_FS, -1) for y in G.GR.foot_screws]
    h["finger4"] = f + [Rot(180, 0, 0) * s for s in f]
    return h


def scene(d, h, keys, hw, img, direction, size, off=None, zoom=1.0, up=(0, 0, 1), cut=None, faint=()):
    off = off or {}
    ms = []
    for k in keys:
        q = d[k] if cut is None else d[k] - cut
        ms.append((mesh(Pos(*off.get(k, (0, 0, 0))) * q, 0.06), COL[k], 0.25 if k in faint else 1.0))
    for k in hw:
        for s in h[k]:
            ms.append((mesh(Pos(*off.get(k, (0, 0, 0))) * s, 0.05), COL["hw"], 1.0))
    return plot(ms, img, direction, size=size, zoom=zoom, up=up)


def centre(p, off=(0, 0, 0)):
    b = p.bounding_box().center()
    return (b.X + off[0], b.Y + off[1], b.Z + off[2])


def label_row(ax, items, y_text, wrap, below):
    """Labels in a row above or below the picture, ordered left to right by anchor."""
    items = sorted(items, key=lambda t: t[0][0])
    n = len(items)
    for i, (xy, num, text) in enumerate(items):
        lx = 0.05 + (1.33 / n) * (i + 0.12)
        ax.annotate("", xy, (lx, y_text + (0.016 if below else -0.016)), arrowprops=dict(arrowstyle="-|>", lw=0.8, color="#b03030", shrinkA=0, shrinkB=1))
        ax.add_patch(plt.Circle((lx, y_text), 0.015, color="#b03030", zorder=5))
        ax.text(lx, y_text, num, color="white", ha="center", va="center", fontsize=10, weight="bold", zorder=6)
        t = textwrap.fill(text, wrap)
        ax.text(lx - 0.018, y_text + (-0.024 if below else 0.024), t, fontsize=9.2, va="top" if below else "bottom")


def notes(ax, x, y, title, lines, wrap):
    ax.text(x, y, title, fontsize=11, weight="bold"); y -= 0.028
    for t in lines:
        tt = textwrap.fill(t, wrap)
        ax.text(x, y, tt, fontsize=9.5, va="top", color="#222")
        y -= 0.0172 * len(tt.splitlines()) + 0.010


def page_section(pdf, d, h):
    size = (1900, 1080)
    cut = Pos(0, 0, 150) * Box(600, 600, 300)                       # keep z < 0; look down on the cut
    img = OUT / "tmp" / "gr_sec.png"
    keys = ["wrist_bracket", "roll_servo", "roll_horn", "gripper_base", "gripper_servo", "gripper_horn", "gripper_deck",
            "gripper_pinion", "gripper_cover", "gripper_rack_b", "gripper_finger_a", "gripper_finger_b"]
    p = scene(d, h, keys, ["horn4", "pin4", "cover2"], img, (0, 0, 1), size, zoom=1.75, up=(0, 1, 0), cut=cut)
    pts = {"1": (-1.2, 8.5, 0), "2": (4, -4.95, -4.95), "3": (4, 12, 0), "4": (G.X_HORN - 1.2, 8.5, 0), "5": (G.X_HORN + 4, -11, 0),
           "6": (G.X_HORN + 1, 4.95, -4.95), "7": (G.X_COVER + .8, 12, 0), "8": (G.X_TIP - 16, 25, 0)}
    an = {k: to_display(p, v) for k, v in pts.items()}; p.close()
    fig, ax = sheet("HOW THE GRIPPER IS DRIVEN AND HOW IT ATTACHES  (cut through the roll axis, seen from above)")
    T = place_image(ax, img, 0.07, 0.10, 1.26, size)
    text = {"1": "Metal disc horn on the wrist-ROLL servo (25-tooth spline inside)",
            "2": "4 x M3 x 8 through the base into the horn, 4.5 mm of solid plastic under each head",
            "3": "Gripper base: 8 mm solid disc on the horn, walls boxed round the servo",
            "4": "Metal disc horn on the GRIPPER servo: its 25-tooth spline drives the horn",
            "5": "Printed 26-tooth pinion sits on the horn and drives both racks",
            "6": "4 x M3 x 6 (supplied with the servo), heads sunk inside the gear",
            "7": "Brass cover: keeps fingers off the gear and holds the racks down",
            "8": "Jaws close on the roll axis, so the grip stays centred when the wrist rolls"}
    label_row(ax, [(T(*an[k]), k, text[k]) for k in "1467"], 0.875, 40, False)
    label_row(ax, [(T(*an[k]), k, text[k]) for k in "2358"], 0.115, 40, True)
    pdf.savefig(fig); plt.close(fig)


def page_wrist(pdf, d, h):
    size = (1500, 1250)
    off = {"roll_servo": (55, 0, 0), "roll4": (-32, 0, 0), "pitch4": (0, 0, 48), "pitch_horn": (0, 0, -28), "roll_horn": (75, 0, 0)}
    img = OUT / "tmp" / "gr_wrist.png"
    p = scene(d, h, ["wrist_bracket", "roll_servo", "roll_horn", "pitch_horn"], ["roll4", "pitch4"], img, (-0.75, -1, 0.75), size, off, 1.35)
    pts = {"1": centre(d["wrist_bracket"], (4, 0, -8)), "2": centre(d["roll_servo"], off["roll_servo"]), "3": centre(h["roll4"][3], off["roll4"]),
           "4": centre(d["roll_horn"], off["roll_horn"]), "5": centre(h["pitch4"][2], off["pitch4"]), "6": centre(d["pitch_horn"], off["pitch_horn"])}
    an = {k: to_display(p, v) for k, v in pts.items()}; p.close()
    fig, ax = sheet("WRIST BRACKET - exploded")
    T = place_image(ax, img, 0.02, 0.06, 0.92, size)
    text = {"1": "Wrist bracket (reprint): thicker floor, taller side walls, two gussets behind the servo wall",
            "2": "Wrist-ROLL servo, spline pointing out of the open end",
            "3": "4 x PA3.0 x 5 (supplied) from behind, into the servo's own holes",
            "4": "Disc horn and its centre screw: fit after centring the servo",
            "5": "4 x M3 x 6 (supplied) DOWN into the wrist-pitch horn. Do these LAST",
            "6": "Disc horn on the wrist-PITCH servo in the forearm"}
    from tools.spring_instructions import callouts_col
    callouts_col(ax, [(T(*an[k]), T(*an[k])[1], k, text[k]) for k in text], 0.97, 0.86, 0.085, wrap=44)
    notes(ax, 0.96, 0.32, "NOTES", [
        "The old bracket had M2 holes and its wall covered two horn screws. Don't print or use it.",
        "The centre screw's head sits in a pocket under the plate, so the plate rests flat on the metal horn.",
        "Build the wrist and gripper on the bench, then bolt the bracket to the forearm last: the forearm blocks two of the gripper's servo screws.",
        "Carbon-fibre PETG: file sharp edges before the kids handle it."], 52)
    pdf.savefig(fig); plt.close(fig)


def page_exploded(pdf, d, h):
    size = (2300, 1050)
    sx = {"roll_horn": 0, "far2": -14, "gripper_base": 26, "horn4": 88, "gripper_servo": 112, "gripper_horn": 122, "gripper_deck": 150,
          "deck4": 172, "gripper_pinion": 178, "pin4": 194, "gripper_rack_a": 204, "gripper_rack_b": 204, "gripper_cover": 222,
          "cover2": 240, "gripper_finger_a": 246, "gripper_finger_b": 246, "finger4": 296}
    off = {k: (v, 0, 0) for k, v in sx.items()}
    img = OUT / "tmp" / "gr_exp.png"
    keys = ["roll_servo", *[k for k in sx if k in d]]
    hw = [k for k in sx if k in h]
    p = scene(d, h, keys, hw, img, (0.42, -1, 0.5), size, off, 2.0, faint=("roll_servo",))
    who = {"1": ("roll_horn", 0), "2": ("gripper_base", 0), "3": ("horn4", 2), "4": ("far2", 1), "5": ("gripper_servo", 0), "6": ("gripper_deck", 0),
           "7": ("deck4", 1), "8": ("gripper_pinion", 0), "9": ("pin4", 0), "10": ("gripper_rack_a", 0), "11": ("gripper_cover", 0),
           "12": ("cover2", 0), "13": ("gripper_finger_b", 0), "14": ("finger4", 1)}
    an = {}
    for n, (k, i) in who.items():
        o = d[k] if k in d else h[k][i]
        an[n] = to_display(p, centre(o, off[k]))
    p.close()
    fig, ax = sheet("GRIPPER - exploded, with every fastener")
    T = place_image(ax, img, 0.02, 0.19, 1.37, size)
    text = {"1": "Wrist-roll servo and horn", "2": "Gripper base (PETG-CF). 4 M3 inserts in the column tops",
            "3": "4 x M3 x 8 from inside the box into the horn", "4": "2 x PA3.0 x 5 from behind into the servo",
            "5": "Gripper servo + horn, centred first", "6": "Rail deck (PETG-CF)", "7": "4 x M3 x 8 countersunk, flush under the racks",
            "8": "26T pinion", "9": "4 x M3 x 6 supplied horn screws", "10": "2 racks, identical. 2 M3 inserts each",
            "11": "Pinion cover (brass)", "12": "2 x M3 x 8 countersunk into the posts, FLUSH: fingers pass over them", "13": "2 fingers, identical. Swappable",
            "14": "4 x M3 x 8, two per finger"}
    label_row(ax, [(T(*an[k]), k, text[k]) for k in ("1", "3", "5", "7", "9", "11", "14")], 0.865, 23, False)
    label_row(ax, [(T(*an[k]), k, text[k]) for k in ("4", "2", "6", "8", "10", "12", "13")], 0.165, 23, True)
    ax.text(0.05, 0.035, "Hardware: 8 M3 inserts | M3 x 8 socket head: 8 | M3 x 8 countersunk: 6 | M3 x 6 (with servos): 8 incl. wrist | "
                         "PA3.0 x 5 (with servos): 6 incl. wrist", fontsize=9.5, color="#333")
    pdf.savefig(fig); plt.close(fig)


def page_steps(pdf, d, h):
    fig, ax = sheet("GRIPPER - build it in this order (on the bench)")
    size = (900, 640)
    view = (0.8, -1, 0.65)
    B = ["wrist_bracket", "roll_servo", "roll_horn"]
    S = [
        (B + ["gripper_base"], ["horn4"], {"horn4": (62, 0, 0)}, (0.95, -0.7, 0.6),
         "1. Adult: set 4 M3 inserts in the base columns and 2 in each rack. Centre the wrist-roll servo, fit its horn. Bolt the base on "
         "from INSIDE the box: 4 M3 x 8. Feed the servo cable in through the back window."),
        (B + ["gripper_base", "gripper_servo", "gripper_horn"], ["far2"], {"gripper_servo": (42, 0, 0), "gripper_horn": (42, 0, 0), "far2": (-16, 0, 0)}, (0.6, -1, 0.6),
         "2. Centre the gripper servo (position 2048) and fit its horn. Plug in the cable, slide the servo in with its horn end over the solid disc. Turn the "
         "wrist half a turn by hand to reach the 2 PA3.0 x 5 screws from behind."),
        (["gripper_base", "gripper_servo", "gripper_horn", "gripper_deck"], ["deck4"], {"gripper_deck": (16, 0, 0), "deck4": (38, 0, 0)}, view,
         "3. Drop the rail deck over the horn. 4 M3 x 8 countersunk, heads flush: a proud head will scrape the racks."),
        (["gripper_base", "gripper_deck", "gripper_horn", "gripper_rack_a", "gripper_rack_b"], [], {"gripper_rack_a": (0, 34, 0), "gripper_rack_b": (0, -34, 0)}, view,
         "4. (kids) Slide the two racks in from opposite sides, teeth toward the middle. They should glide: file rough spots. Stop when each "
         f"one's thick end sticks out {G.GR.foot_l + 25 - G.GR.rail_len / 2:.0f} mm past the deck. That is 50 mm open."),
        (["gripper_base", "gripper_deck", "gripper_horn", "gripper_rack_a", "gripper_rack_b", "gripper_pinion"], ["pin4"], {"gripper_pinion": (24, 0, 0), "pin4": (40, 0, 0)}, view,
         "5. Drop the pinion between the racks, small hub down. Nudge both racks the same small amount, opposite ways, until its holes line up "
         "with the horn: 4 M3 x 6. Don't force the servo round; software takes up the last millimetre."),
        (["gripper_base", "gripper_deck", "gripper_pinion", "gripper_rack_a", "gripper_rack_b", "gripper_cover", "gripper_finger_a", "gripper_finger_b"],
         ["cover2", "finger4"], {"gripper_cover": (10, 0, 0), "cover2": (20, 0, 0), "gripper_finger_a": (30, 0, 0), "gripper_finger_b": (30, 0, 0), "finger4": (74, 0, 0)}, view,
         "6. Cover: 2 M3 x 8 countersunk, flush (the fingers pass just above). Fingers: 2 M3 x 8 each. Then bolt the wrist bracket to the wrist-pitch horn (4 M3 x 6)."),
    ]
    for i, (keys, hw, off, v, text) in enumerate(S):
        img = OUT / "tmp" / f"gr_step{i}.png"
        scene(d, h, keys, hw, img, v, size, off, 1.3).close()
        x0, y0 = 0.03 + 0.46 * (i % 3), 0.60 - 0.44 * (i // 3)
        place_image(ax, img, x0, y0, 0.44, size)
        ax.text(x0, y0 - 0.008, textwrap.fill(text, 74), fontsize=9, va="top")
    ax.text(0.03, 0.035, "SAFETY: the racks and pinion pinch. Unplug 12 V before hands go near them, and keep the brass cover on whenever it is powered. "
                         "Inserts are set with a hot iron: adult only.", fontsize=9.5, color="#a02020", weight="bold")
    pdf.savefig(fig); plt.close(fig)


def main():
    (OUT / "tmp").mkdir(parents=True, exist_ok=True)
    d, h = parts(), hardware()
    path = OUT / "Gripper_assembly.pdf"
    with PdfPages(path) as pdf:
        page_section(pdf, d, h)
        page_exploded(pdf, d, h)
        page_steps(pdf, d, h)
        page_wrist(pdf, d, h)
    print("wrote", path)


if __name__ == "__main__":
    main()
