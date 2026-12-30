"""Servo-install renders for each joint: assembled, exploded along the servo axis, and a section through the
servo and pinion axes. Off-screen VTK (pyvista). Writes out/renders/joint_<name>_<view>.png.

    python tools/render_joints.py [rig base shoulder elbow wrist gripper]
"""
from __future__ import annotations

import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

import numpy as np
import pyvista as pv
from build123d import Box, Pos

from cad import arm, rig

OUT = ROOT / "out" / "renders"
COL = {"servo": "#262626", "sled": "#B07A3C", "pinion40": "#8A8F96", "rexshaft": "#D9DDE2", "wheel80": "#C4CAD1",
       "hub": "#7A5BC7", "clamp_ring": "#7A5BC7", "coupler": "#9C6B3C", "bearing": "#9AA0A6", "guard": "#C9A23A",
       "host": "#6B7078", "shim": "#E0B43A", "bracket": "#6B7078"}
LABEL = {"sled": "sled (new)", "servo": "STS3215 (datasheet shape)", "rexshaft": "REX shaft, cut", "pinion40": "steel 40T",
         "bearing": "6806", "hub": "hub", "wheel80": "80T (web down)", "clamp_ring": "clamp ring", "coupler": "coupler",
         "guard": "guard", "host": "joint plate", "shim": "pinion shim"}
STACK = ["sled", "servo", "rexshaft", "pinion40", "bearing", "hub", "wheel80", "clamp_ring", "coupler", "guard"]
HOSTS = {"base": "base_housing", "shoulder": "shoulder_upright", "elbow": "upper_arm",
         "wrist": "forearm", "roll": "wrist_bracket", "gripper": "gripper_base"}
ASM: dict = {}


def mesh(part, tol=0.05) -> pv.PolyData:
    for t in (tol, tol * 0.8, tol * 1.3, tol * 0.5, 0.1, 0.3):   # OCCT sometimes leaves a face untriangulated
        try:
            v, f = part.tessellate(t, 0.25)
            break
        except AttributeError:
            continue
    else:
        v, f = part.tessellate(tol, 0.2)
    pts = np.array([[p.X, p.Y, p.Z] for p in v])
    faces = np.hstack([np.full((len(f), 1), 3), np.array(f)]).ravel()
    return pv.PolyData(pts, faces).compute_normals(split_vertices=True, feature_angle=35)


def crop(part, around, pad=14.0):
    bbs = [p.bounding_box() for p in around]
    lo = np.min([[b.min.X, b.min.Y, b.min.Z] for b in bbs], axis=0) - pad
    hi = np.max([[b.max.X, b.max.Y, b.max.Z] for b in bbs], axis=0) + pad
    return part & (Pos(*((lo + hi) / 2)) * Box(*(hi - lo)))


def joint(name: str):
    """Parts keyed by role, plus the servo's spline axis (unit) and the spline point."""
    if name == "rig":
        a = rig.assembly()
        parts = {k: a[k] for k in ("sled", "servo", "rexshaft", "pinion40", "bearing", "hub", "wheel80", "clamp_ring")}
        parts["host"] = a["base_plate"]
    elif name in ("base", "shoulder", "elbow"):
        parts = {r: ASM[f"{name}_{r}"] for r in STACK if f"{name}_{r}" in ASM}
        parts["host"] = crop(ASM[HOSTS[name]], [parts["sled"], parts["wheel80"]])
    elif name == "wrist":
        parts = {"servo": ASM["wrist_pitch_servo"], "bracket": ASM["wrist_bracket"]}
        parts["host"] = crop(ASM["forearm"], [parts["servo"]])
    elif name == "roll":
        parts = {"servo": ASM["wrist_roll_servo"], "host": ASM["wrist_bracket"]}
    else:
        parts = {"servo": ASM["gripper_servo"], "host": ASM["gripper_base"], "pinion40": ASM["gripper_pinion"]}
    sv = parts["servo"]
    sb = sv.bounding_box()
    size = np.array([sb.size.X, sb.size.Y, sb.size.Z])
    # spline axis = the bbox axis the servo is tallest along (35 > 24.8, 45 is the length): pick by elimination
    ax = int(np.argsort(size)[1]) if False else None
    return parts


def axis_of(parts):
    """Servo axis: from the servo's centre toward the pinion (or spline side)."""
    sv = parts["servo"].bounding_box()
    c = np.array([sv.center().X, sv.center().Y, sv.center().Z])
    tgt = parts.get("pinion40") or parts.get("rexshaft")
    if tgt is not None:
        t = tgt.bounding_box().center()
        d = np.array([t.X, t.Y, t.Z]) - c
    else:
        d = np.array([0, 0, 1.0])
    size = np.array([sv.size.X, sv.size.Y, sv.size.Z])
    # the spline axis is the servo's ~35 mm dimension
    k = int(np.argmin(np.abs(size - 36.0)))
    a = np.zeros(3); a[k] = np.sign(d[k]) or 1.0
    return a


def shoot(meshes, path: Path, title: str, view_up, direction, labels=(), section=False):
    p = pv.Plotter(off_screen=True, window_size=(1400, 1100))
    p.set_background("white")
    for role, m in meshes:
        p.add_mesh(m, color=COL.get(role, "#7A5BC7"), smooth_shading=False, specular=0.25, specular_power=20,
                   ambient=0.25, diffuse=0.8, show_edges=False)
        if section:
            p.add_mesh(m.extract_feature_edges(feature_angle=40, boundary_edges=True, non_manifold_edges=False,
                                               manifold_edges=False), color="black", line_width=1)
    for text, xyz in labels:
        p.add_point_labels([xyz], [text], font_size=18, point_size=1, shape_opacity=0.75, always_visible=True,
                           text_color="black", shape_color="white")
    p.add_text(title, position="upper_left", font_size=14, color="black")
    p.enable_parallel_projection() if section else None
    p.camera_position = "iso"
    c = np.mean([m.center for _, m in meshes], axis=0)
    p.camera.focal_point = c
    p.camera.position = c + np.asarray(direction) * 500
    p.camera.up = view_up
    p.reset_camera()
    p.camera.zoom(1.15 if not labels else 1.0)
    p.screenshot(str(path))
    p.close()


def render(name: str):
    parts = joint(name)
    a = axis_of(parts)
    # look from the servo's side of the joint, from above the spline end, a little off its long axis
    sv = parts["servo"].bounding_box(); sc = np.array([sv.center().X, sv.center().Y, sv.center().Z])
    allc = np.mean([[q.bounding_box().center().X, q.bounding_box().center().Y, q.bounding_box().center().Z]
                    for q in parts.values()], axis=0)
    out = sc - allc; out -= a * (out @ a)
    if np.linalg.norm(out) < 1e-3:
        out = np.cross(a, [0.3, 0.5, 0.8])
    out /= np.linalg.norm(out)
    side = np.cross(a, out)
    iso = a * 0.75 + out * 0.75 + side * 0.45
    up = a
    ms = [(r, mesh(p)) for r, p in parts.items() if p is not None and p.volume > 0.5]
    shoot(ms, OUT / f"joint_{name}_assembled.png", f"{name}: servo install, assembled", up, iso)
    # exploded along the servo axis
    order = ["host", "bracket", "sled", "servo", "rexshaft", "pinion40", "bearing", "hub", "wheel80", "clamp_ring", "coupler", "guard"]
    ex, labels = [], []
    k = 0
    for r in order:
        if r not in parts or parts[r].volume < 0.5:
            continue
        d = a * (0 if r in ("host", "bracket") else 26 * k)
        k += 1 if r not in ("host", "bracket") else 0
        m = mesh(Pos(*d) * parts[r])
        ex.append((r, m))
        b = m.bounds
        labels.append((LABEL.get(r, r), (b[1], b[3], b[5])))
    shoot(ex, OUT / f"joint_{name}_exploded.png", f"{name}: exploded along the servo axis", up, iso, labels)
    # section through the servo axis and the length of the servo
    sv = parts["servo"].bounding_box()
    c = np.array([sv.center().X, sv.center().Y, sv.center().Z])
    size = np.array([sv.size.X, sv.size.Y, sv.size.Z])
    longk = int(np.argmax(size))
    normal = np.cross(a, np.eye(3)[longk])
    normal /= np.linalg.norm(normal)
    sec = []
    for r, m in ms:
        cl = m.clip(normal=normal, origin=c, invert=False)
        if cl.n_points:
            sec.append((r, cl.fill_holes(1000) if False else cl))
    shoot(sec, OUT / f"joint_{name}_section.png", f"{name}: section through the servo and spline axes", up, -normal,
          section=True)


def render_sled():
    """The sled alone, from above and from below, with the servo ghosted in the top view."""
    from cad.vitamins import sts3215
    sled = rig.servo_sled()
    servo = Pos(0, 0, rig.SLED_FLOOR) * sts3215()
    for name, direction, up, ghost in (("top", (0, 0, 1), (0, 1, 0), False),
                                       ("bottom", (0, 0, -1), (0, 1, 0), False),
                                       ("iso", (0.55, -0.75, 0.9), (0, 0, 1), False),
                                       ("with_servo", (0.6, -0.8, 0.7), (0, 0, 1), True)):
        ms = [("sled", mesh(sled))] + ([("servo", mesh(servo))] if ghost else [])
        p = pv.Plotter(off_screen=True, window_size=(1300, 1000))
        p.set_background("white")
        for r, m in ms:
            p.add_mesh(m, color=COL[r], specular=0.25, ambient=0.25, diffuse=0.8, opacity=0.35 if r == "servo" else 1.0)
        p.add_text(f"servo sled, {name.replace('_', ' ')}", position="upper_left", font_size=14, color="black")
        c = ms[0][1].center
        p.camera.focal_point = c; p.camera.position = np.asarray(c) + np.asarray(direction) * 400; p.camera.up = up
        if name in ("top", "bottom"):
            p.enable_parallel_projection()
            p.add_text("spline / pinion end  ^" if name == "top" else "spline / pinion end  ^", position="lower_left", font_size=11, color="black")
        p.reset_camera(); p.camera.zoom(1.2)
        p.screenshot(str(OUT / f"sled_{name}.png")); p.close()


if __name__ == "__main__":
    OUT.mkdir(parents=True, exist_ok=True)
    names = sys.argv[1:] or ["rig", "base", "shoulder", "elbow", "wrist", "roll", "gripper"]
    if any(n != "rig" for n in names):
        ASM.update(arm.assembly())
    for n in names:
        if n == "sled":
            continue
        render(n)
        print("rendered", n, flush=True)
    if "sled" in names or len(sys.argv) == 1:
        render_sled()
        print("rendered sled", flush=True)

