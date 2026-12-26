"""aether sim-model: export the arm from the CAD as a MuJoCo model (integration ladder rung 3).

Bodies follow cad.arm.LINKS and kinematics(): one body per moving link, joints at the CAD pivots with the planned
ranges from aether.yaml, every part a mesh geom with its own mass (printed density x fill, or vitamin mass).
Assumptions come from the `physics:` section of aether.yaml (listed in docs/sim/assumptions.md).

Collision bookkeeping: MuJoCo collides convex hulls of the meshes and ignores parent-child pairs. Joint stacks
(hub, gear, coupler) ride on a joint body; the link structure rides on a welded child body, so structure-vs-
structure contacts between neighbouring links (forearm folding past the upper arm, upper arm past the spring mast)
are still checked.
"""
from __future__ import annotations

import sys
from pathlib import Path
from xml.sax.saxutils import quoteattr

import numpy as np
import trimesh
import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from cad import arm
from cad.params import P

PH = P.physics
OUT = ROOT / "out" / "sim"

# body tree: (body, parent, joint name or None, parts). Joint bodies sit at the pivot; welded children hold structure.
STACK = {"upper": ["shoulder_hub", "shoulder_wheel80", "shoulder_coupler"],
         "fore": ["elbow_hub", "elbow_wheel80", "elbow_coupler"]}


def tree():
    L = arm.LINKS
    pan = [p for p in L["pan"] if p != "spring_mast"]
    upper_link = [p for p in L["upper"] if p not in STACK["upper"]] + ["elbow_pinion40"]
    fore_link = [p for p in L["fore"] if p not in STACK["fore"]]
    return [
        ("base", "world", None, L["base"] + ["base_pinion40"]),
        ("pan", "world", "base_pan", pan + ["shoulder_pinion40"]),
        ("mast", "pan", None, ["spring_mast"]),
        ("upper", "pan", "shoulder", STACK["upper"]),
        ("upper_link", "upper", None, upper_link),
        ("fore", "upper_link", "elbow", STACK["fore"]),
        ("fore_link", "fore", None, fore_link),
        ("wrist", "fore_link", "wrist_pitch", L["wrist"]),
        ("hand", "wrist", "wrist_roll", L["hand"]),
        ("rack", "hand", "gripper", L["rack"]),
        ("rack_b", "hand", "gripper_b", L["rack_b"]),
    ]


CONCAVE = {"gripper_finger_a", "gripper_finger_b", "upper_arm", "forearm", "shoulder_upright", "wrist_bracket"}


def convex_pieces(name: str, m: trimesh.Trimesh) -> list[trimesh.Trimesh]:
    """CoACD convex decomposition for concave parts (cached by mesh hash): MuJoCo collides convex hulls, and one
    hull over a C-shaped gripper would fill the gap between its jaws."""
    import hashlib
    import pickle

    import coacd

    key = hashlib.sha1(m.vertices.tobytes() + m.faces.tobytes()).hexdigest()[:16]
    cache = OUT / "cache" / f"{name}_{key}.pkl"
    if cache.exists():
        return pickle.loads(cache.read_bytes())
    coacd.set_log_level("error")
    parts = coacd.run_coacd(coacd.Mesh(m.vertices, m.faces), threshold=0.04, max_convex_hull=24)
    pieces = [trimesh.Trimesh(v, f) for v, f in parts]
    cache.parent.mkdir(parents=True, exist_ok=True)
    cache.write_bytes(pickle.dumps(pieces))
    return pieces


def part_mass_g(name, part) -> float:
    for k, g in vars(PH.vitamin_mass_g).items():
        if name.endswith(k):
            return g * (1 + PH.hardware_allowance)
    return part.volume / 1000 * PH.printed_density_g_cm3 * PH.fill_factor * (1 + PH.hardware_allowance)


def mesh_of(part):
    for tol in (0.5, 0.4, 0.3, 0.2, 0.1):     # OCCT sometimes leaves a face untriangulated at one tolerance
        try:
            v, f = part.tessellate(tol, 0.5)
            break
        except AttributeError:
            continue
    else:
        raise RuntimeError("part does not tessellate")
    m = trimesh.Trimesh(np.array([[p.X, p.Y, p.Z] for p in v]), np.array(f), process=True)
    m.merge_vertices()
    return m


def export() -> Path:
    print('Building the CAD assembly (1-3 min on a laptop)...', flush=True)
    asm = arm.assembly()
    kin = arm.kinematics()
    cfg = yaml.safe_load((ROOT / "aether.yaml").read_text())
    joints = {j["name"]: j for j in cfg["joints"]}
    pivot = {"base": (0, 0, 0), "world": (0, 0, 0)}
    for name, (link, pt, _ax) in kin["joints"].items():
        pivot[{"base_pan": "pan", "shoulder": "upper", "elbow": "fore", "wrist_pitch": "wrist",
               "wrist_roll": "hand"}[name]] = pt
    axis = {name: ax for name, (_l, _p, ax) in kin["joints"].items()}
    pivot["mast"] = pivot["pan"]
    pivot["upper_link"] = pivot["upper"]
    pivot["fore_link"] = pivot["fore"]
    pivot["rack"] = pivot["rack_b"] = pivot["hand"]
    (OUT / "meshes").mkdir(parents=True, exist_ok=True)

    assets, bodies, masses = [], {}, {}
    for body, parent, joint, parts in tree():
        geoms = []
        total = 0.0
        print(f"  {body}: {len(parts)} parts", flush=True)
        for name in parts:
            m = mesh_of(asm[name])
            m.apply_translation(-np.array(pivot[body]))
            m.apply_scale(0.001)                                   # mm -> m
            m.export(OUT / "meshes" / f"{name}.stl")
            g = part_mass_g(name, asm[name])
            total += g
            assets.append(f'<mesh name="{name}" file="meshes/{name}.stl"/>')
            static = body == "base"
            ca = 1 if static else 3
            if name in CONCAVE:   # visual mesh carries the mass; decomposed hulls do the colliding
                geoms.append(f'<geom name="{name}" type="mesh" mesh="{name}" mass="{g / 1000:.5f}" '
                             f'contype="0" conaffinity="0" rgba="{rgba(name)}"/>')
                print(f"    splitting {name} into convex collision pieces (first time up to a few minutes, then cached)...",
                      flush=True)
                for i, piece in enumerate(convex_pieces(name, m)):
                    piece.export(OUT / "meshes" / f"{name}_c{i}.stl")
                    assets.append(f'<mesh name="{name}_c{i}" file="meshes/{name}_c{i}.stl"/>')
                    geoms.append(f'<geom name="{name}_c{i}" type="mesh" mesh="{name}_c{i}" mass="0.00001" '
                                 f'contype="1" conaffinity="{ca}" group="3" rgba="1 0 0 0.2"/>')
            else:
                geoms.append(f'<geom name="{name}" type="mesh" mesh="{name}" mass="{g / 1000:.5f}" '
                             f'contype="1" conaffinity="{ca}" rgba="{rgba(name)}"/>')
        masses[body] = total
        bodies[body] = (parent, joint, geoms)

    def emit(body, indent):
        parent, joint, geoms = bodies[body]
        rel = np.array(pivot[body]) - np.array(pivot[parent if parent != "world" else "world"])
        s = " " * indent
        out = [f'{s}<body name="{body}" pos="{fmt(rel / 1000)}">']
        if joint in ("gripper", "gripper_b"):   # jaw travel from the zero pose (50 mm open); each jaw moves half the opening
            d = np.array(kin["gripper"][1]) * (1 if joint == "gripper" else -1)
            out.append(f'{s}  <joint name="{joint}" type="slide" axis="{fmt(d)}" range="{-0.025:.3f} {0.025:.3f}" '
                       f'damping="5" frictionloss="0.5"/>')
        elif joint:
            j = joints[joint]
            arm_k = PH.armature_kgm2 * j["ratio"] ** 2
            out.append(f'{s}  <joint name="{joint}" type="hinge" axis="{fmt(axis[joint])}" '
                       f'range="{j["min"]} {j["max"]}" armature="{arm_k:.5f}" damping="{PH.joint_damping}" '
                       f'frictionloss="{PH.joint_friction_nm}"/>')
        out += [f"{s}  {g}" for g in geoms]
        for child, (par, _j, _g) in bodies.items():
            if par == body:
                out += emit(child, indent + 2)
        if body == "mast":
            g = np.array(kin["cord"]["guide"]) - np.array(pivot["mast"])
            out.append(f'{s}  <site name="cord_guide" pos="{fmt(g / 1000)}" size="0.002"/>')
        if body == "upper_link":
            e = np.array(kin["cord"]["eyelet"]) - np.array(pivot["upper_link"])
            out.append(f'{s}  <site name="cord_eyelet" pos="{fmt(e / 1000)}" size="0.002"/>')
        if body == "hand":
            t = np.array(kin["tip"]) - np.array(pivot["hand"])
            out.append(f'{s}  <site name="tip" pos="{fmt(t / 1000)}" size="0.003"/>')
        out.append(f"{s}</body>")
        return out

    world = []
    for b, (par, _j, _g) in bodies.items():
        if par == "world":
            world += emit(b, 4)

    act = []
    for j in cfg["joints"]:
        if j["name"] == "gripper":
            act.append(f'<position name="a_gripper" joint="gripper" kp="2000" dampratio="1" '
                       f'forcerange="-{PH.grip_force_n * 2} {PH.grip_force_n * 2}"/>')
            continue
        eff = PH.gear_efficiency if j["ratio"] > 1 else 1.0
        stall = PH.servo_stall_nm * j["ratio"] * eff
        kp = PH.servo_kp_nm_per_rad * j["ratio"] ** 2 * eff
        act.append(f'<position name="a_{j["name"]}" joint="{j["name"]}" kp="{kp:.1f}" dampratio="1" '
                   f'forcerange="{-stall:.3f} {stall:.3f}"/>')
    sp = P.spring.selected
    xml = f"""<mujoco model="aether_arm_v0_1">
  <!-- Generated by tools/export_mjcf.py from the CAD and aether.yaml. Do not edit by hand. -->
  <compiler angle="degree" meshdir="." inertiafromgeom="true"/>
  <option timestep="0.001" gravity="0 0 -9.81" integrator="implicitfast"/>
  <default><geom friction="{PH.grip_friction} 0.01 0.001" condim="4" solref="0.004 1"/></default>
  <asset>
    {chr(10).join("    " + a for a in assets).strip()}
  </asset>
  <worldbody>
    <light pos="0.4 -0.6 1.2" dir="-0.3 0.4 -1"/>
    <geom name="table" type="plane" size="1 1 0.01" contype="2" conaffinity="0" rgba="0.92 0.9 0.86 1"/>
{chr(10).join(world)}
  </worldbody>
  <contact>
    <exclude body1="base" body2="pan"/>
  </contact>
  <equality>
    <joint name="jaws" joint1="gripper_b" joint2="gripper" polycoef="0 1 0 0 0" solref="0.004 1"/>
  </equality>
  <tendon>
    <spatial name="spring" stiffness="{sp.rate_n_mm * 1000:.1f}" springlength="0" width="0.001" rgba="0.75 0.2 0.15 1">
      <site site="cord_guide"/>
      <site site="cord_eyelet"/>
    </spatial>
  </tendon>
  <actuator>
    {chr(10).join("    " + a for a in act).strip()}
  </actuator>
</mujoco>
"""
    path = OUT / "aether.xml"
    path.write_text(xml)
    print(f"sim model: {path}; link masses (g): " + ", ".join(f"{b} {m:.0f}" for b, m in masses.items()))
    # keep a prebuilt copy in the repo, so a fresh install can run `aether servo --sim` without the CAD step
    import shutil
    pub = ROOT / "sim" / "model"
    shutil.rmtree(pub, ignore_errors=True)
    shutil.copytree(OUT / "meshes", pub / "meshes")
    shutil.copy(path, pub / "aether.xml")
    print(f"prebuilt copy: {pub}")
    return path


def fmt(v) -> str:
    return " ".join(f"{x:.6g}" for x in v)


def rgba(name: str) -> str:
    if any(k in name for k in ("guard", "medallion", "cover", "pinion")):
        return "0.78 0.6 0.25 1"
    if "servo" in name:
        return "0.12 0.13 0.15 1"
    if "wheel80" in name or "bearing" in name:
        return "0.72 0.74 0.78 1"
    return "0.17 0.18 0.2 1"


_ = quoteattr

if __name__ == "__main__":
    export()
