"""aether sim: run the rung-3 physics checks on the MuJoCo model exported from the CAD.

T1 statics   joint torques holding the arm stretched level with the 300 g payload (mj_inverse), spring on and off,
             compared with the hand calculation in tools/check.py.
T2 drop      power cut with the arm level: does it sink gently (spring) or fall?
T3 envelope  shoulder x elbow grid (gripper level and gripper down): self-collision and table hits.
T4 pick      dynamic pick-and-place of a 60 x 40 x 40 mm, 300 g box with joint-speed-limited trajectories:
             box lifted and placed, peak actuator torque vs rated and stall, tracking error.
Writes out/sim/report.md, report.json and plots. Exit 1 if a gate fails.
"""
from __future__ import annotations

import json
import math
import re
import sys
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import mujoco
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from cad.params import P

OUT = ROOT / "out" / "sim"
PH = P.physics
G = 9.81
KGCM = 0.0980665                      # N*m per kg*cm
from aether.config import Config  # noqa: E402

CFG = Config.load()          # elbow_floor: the software limit on folding (ADR-032)
JOINTS = ["base_pan", "shoulder", "elbow", "wrist_pitch", "wrist_roll"]
fails: list[str] = []


def load(xml_extra: str = "", payload_on_tip: bool = False, box_at=None, spring=True) -> tuple:
    xml = xml_variant(payload_on_tip, box_at, spring)
    m = mujoco.MjModel.from_xml_string(xml.replace('meshdir="."', f'meshdir="{OUT}"'))
    return m, mujoco.MjData(m)


def xml_variant(payload_on_tip: bool = False, box_at=None, spring=True) -> str:
    """The model XML with optional test payload, box and spring (also baked into the browser viewer, rung 4)."""
    xml = (OUT / "aether.xml").read_text()
    if payload_on_tip:
        xml = xml.replace('<site name="tip"', f'<geom name="payload" type="sphere" size="0.01" '
                          f'mass="{PH.test_payload.mass_g / 1000}" contype="0" conaffinity="0" pos="{_tip_pos(xml)}"/>\n'
                          '      <site name="tip"', 1)
    if box_at is not None:
        (x, y, z), yaw = box_at
        sx, sy, sz = (s / 2000 for s in PH.test_payload.size_mm)
        xml = xml.replace("  </worldbody>", f'    <body name="box" pos="{x} {y} {z}" euler="0 0 {yaw}"><freejoint/>'
                          f'<geom type="box" size="{sx} {sy} {sz}" mass="{PH.test_payload.mass_g / 1000}" '
                          f'rgba="0.3 0.55 0.8 1" contype="1" conaffinity="3"/></body>\n  </worldbody>', 1)
    if not spring:
        xml = re.sub(r'stiffness="[\d.]+" springlength', 'stiffness="0" springlength', xml)
    return xml


def _tip_pos(xml: str) -> str:
    return re.search(r'<site name="tip" pos="([^"]+)"', xml).group(1)


def qadr(m, name):
    return m.jnt_qposadr[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, name)]


def dadr(m, name):
    return m.jnt_dofadr[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, name)]


def set_pose(m, d, pose: dict):
    for k, v in pose.items():
        if k == "gripper":      # opening - 50 mm; each jaw moves half of it (ADR-030)
            d.qpos[qadr(m, k)] = d.qpos[qadr(m, "gripper_b")] = v / 2000
        else:
            d.qpos[qadr(m, k)] = math.radians(v)


STRETCH = {"shoulder": -90, "elbow": 90, "wrist_pitch": 0}


# ---------------- T1 statics ----------------
def statics() -> dict:
    res = {}
    for spring in (True, False):
        m, d = load(payload_on_tip=True, spring=spring)
        set_pose(m, d, STRETCH)
        mujoco.mj_forward(m, d)
        d.qacc[:] = 0
        mujoco.mj_inverse(m, d)
        res["spring" if spring else "no_spring"] = {j: float(d.qfrc_inverse[dadr(m, j)] / KGCM) for j in JOINTS}
    return res


# ---------------- T2 power-off drop ----------------
DROP_POSE = {"shoulder": -60, "elbow": 60, "wrist_pitch": 0}    # forearm level, mid reach, away from joint limits


def drop() -> dict:
    """Power cut. (a) shoulder servo only (the others hold): isolates the spring balance.
    (b) every servo unpowered and free-wheeling: worst case (a real STS3215 gearbox resists back-driving)."""
    res = {}
    for case in ("shoulder_only", "all_servos"):
        for spring in (True, False):
            m, d = load(spring=spring)
            for i in range(m.nu):
                name = mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_ACTUATOR, i)
                if case == "all_servos" or name == "a_shoulder":
                    m.actuator_gainprm[i, 0] = 0
                    m.actuator_biasprm[i, :] = 0
            set_pose(m, d, DROP_POSE)
            for j, v in DROP_POSE.items():
                d.ctrl[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_ACTUATOR, "a_" + j)] = math.radians(v)
            a0 = d.qpos[qadr(m, "shoulder")]
            t_30, peak_w, rise = None, 0.0, 0.0
            while d.time < 3.0:
                mujoco.mj_step(m, d)
                da = d.qpos[qadr(m, "shoulder")] - a0
                peak_w = max(peak_w, abs(d.qvel[dadr(m, "shoulder")]))
                rise = max(rise, math.degrees(da))               # + = toward upright (spring wins)
                if t_30 is None and abs(da) > math.radians(30):
                    t_30 = d.time
            res[f"{case}{'' if spring else '_no_spring'}"] = {
                "time_to_move_30deg_s": t_30, "peak_speed_deg_s": math.degrees(peak_w),
                "final_shoulder_deg": math.degrees(d.qpos[qadr(m, "shoulder")]), "max_rise_deg": rise}
    return res


# ---------------- T3 envelope ----------------
def envelope() -> dict:
    m, d = load()
    table = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_GEOM, "table")
    sh = np.arange(-90, 91, 5)
    el = np.arange(-135, 136, 5)
    maps = {}
    for label, wrist in (("gripper_level", lambda s, e: 0.0), ("gripper_down", lambda s, e: -90 - s - e)):
        grid = np.zeros((len(el), len(sh)), int)        # 0 free, 1 table, 2 self
        for i, e in enumerate(el):
            for k, s in enumerate(sh):
                w = wrist(s, e)
                if not -100 <= w <= 100:
                    grid[i, k] = -1
                    continue
                d.qpos[:] = 0
                set_pose(m, d, {"shoulder": s, "elbow": e, "wrist_pitch": w})
                mujoco.mj_kinematics(m, d)
                mujoco.mj_collision(m, d)
                hits = [c for c in d.contact[:d.ncon] if c.dist < -0.0005]
                if any(table in (c.geom1, c.geom2) for c in hits):
                    grid[i, k] = 1
                elif hits:
                    grid[i, k] = 2
        maps[label] = grid
    fig, axs = plt.subplots(1, 2, figsize=(11, 4.6), dpi=110, sharey=True)
    cmap = matplotlib.colors.ListedColormap(["#e7e3da", "#4f9d69", "#d9a23a", "#c0392b"])
    for ax, (label, grid) in zip(axs, maps.items(), strict=True):
        ax.imshow(grid + 1, origin="lower", cmap=cmap, vmin=0, vmax=3, aspect="auto",
                  extent=[sh[0] - 2.5, sh[-1] + 2.5, el[0] - 2.5, el[-1] + 2.5])
        ax.set_title(label.replace("_", " "), fontsize=11)
        ax.set_xlabel("shoulder (deg)")
        ax.axvline(-90, color="k", lw=.5, ls=":")
        ax.axhline(90, color="k", lw=.3, ls=":")
        ax.axhline(-90, color="k", lw=.3, ls=":")
    axs[0].set_ylabel("elbow (deg)")
    handles = [matplotlib.patches.Patch(color=c, label=t) for c, t in
               zip(["#4f9d69", "#d9a23a", "#c0392b", "#e7e3da"], ["free", "hits table", "self-collision", "wrist out of range"], strict=True)]
    fig.legend(handles=handles, loc="lower center", ncol=4, frameon=False, fontsize=9)
    fig.suptitle("Collision map (base pan 0, dotted lines: single-turn bring-up range of the geared joints)", fontsize=11)
    fig.tight_layout(rect=(0, 0.07, 1, 1))
    fig.savefig(OUT / "envelope.png")
    plt.close(fig)
    out = {}
    for label, grid in maps.items():
        valid = grid >= 0
        out[label] = {"free_pct": float((grid == 0).sum() / valid.sum() * 100),
                      "table_pct": float((grid == 1).sum() / valid.sum() * 100),
                      "self_pct": float((grid == 2).sum() / valid.sum() * 100)}
    return out


# ---------------- T4 pick and place ----------------
def ik_down(m, d, pan, target_r, target_z, open_mm):
    """Shoulder/elbow for the gripper pointing straight down with the tip at (radius, height)."""
    tip = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_SITE, "tip")
    best = None
    for s in np.arange(-80, 40, 0.5):
        for e in np.arange(-90, 90, 0.5):
            w = -90 - s - e
            if not -100 <= w <= 100 or e < CFG.elbow_min(float(s)):
                continue
            d.qpos[:] = 0
            set_pose(m, d, {"base_pan": 0, "shoulder": s, "elbow": e, "wrist_pitch": w, "gripper": open_mm - 50})
            mujoco.mj_kinematics(m, d)
            p = d.site_xpos[tip] * 1000
            err = abs(math.hypot(p[0], p[1]) - target_r) + abs(p[2] - target_z)
            if best is None or err < best[0]:
                best = (err, s, e, w)
    return {"base_pan": pan, "shoulder": best[1], "elbow": best[2], "wrist_pitch": best[3]}


def pick_scenario() -> tuple:
    """Box pose and the waypoint sequence of T4 (shared with the browser viewer's physics demo)."""
    m0, d0 = load()
    grasp_z, lift_z, r = 12.0, 90.0, 240.0
    pick = ik_down(m0, d0, 0, r, grasp_z, 90)
    place = ik_down(m0, d0, 0, r, grasp_z + 3, 90)              # set the box down without pressing into the table
    above = ik_down(m0, d0, 0, r, lift_z, 90)
    # box pose: where the jaws' centre line sits at the pick pose with the pan applied
    def jaw_centre(pan_deg):
        d0.qpos[:] = 0
        set_pose(m0, d0, {**pick, "base_pan": pan_deg, "gripper": 90 - 50})
        mujoco.mj_kinematics(m0, d0)
        hand = mujoco.mj_name2id(m0, mujoco.mjtObj.mjOBJ_BODY, "hand")
        R = d0.xmat[hand].reshape(3, 3)
        tip = d0.site_xpos[mujoco.mj_name2id(m0, mujoco.mjtObj.mjOBJ_SITE, "tip")]
        gy = R @ np.array([0.0, 1.0, 0.0])
        centre = tip.copy()                                       # both jaws close on the roll axis (ADR-030)
        yaw = math.degrees(math.atan2(gy[1], gy[0])) - 90
        return centre, yaw
    c_pick, yaw = jaw_centre(-30)
    box_z = PH.test_payload.size_mm[2] / 2000
    seq = [  # (pose, gripper mm, hold s)
        ({**above, "base_pan": -30}, 90, 0.2), ({**pick, "base_pan": -30}, 90, 0.3), ({**pick, "base_pan": -30}, 25, 0.6),
        ({**above, "base_pan": -30}, 25, 0.2), ({**above, "base_pan": 35}, 25, 0.2), ({**place, "base_pan": 35}, 25, 0.3),
        ({**place, "base_pan": 35}, 90, 0.5), ({**above, "base_pan": 35}, 90, 0.2), ({}, 50, 0.3)]
    c_place, _ = jaw_centre(35)
    return ((float(c_pick[0]), float(c_pick[1]), box_z), float(yaw)), seq, c_place


MIN_MOVE_S = 0.6        # shortest arm move: a 78 mm lift in 0.34 s pushed the shoulder past its rating for 0.1 s (ADR-032)
VMAX = {"base_pan": 60, "shoulder": 45, "elbow": 45, "wrist_pitch": 90, "wrist_roll": 90}


def pick_place() -> dict:
    box_at, seq, c_place = pick_scenario()
    box_z = box_at[0][2]
    above, pick = seq[0][0], seq[1][0]
    m, d = load(box_at=box_at)
    box = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "box")
    vmax = VMAX
    act = {mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_ACTUATOR, i)[2:]: i for i in range(m.nu)}
    set_pose(m, d, {"gripper": 0})
    cur = {j: 0.0 for j in JOINTS} | {"gripper": 50.0}
    log = {"t": [], "box_z": [], **{j: [] for j in JOINTS}, **{f"err_{j}": [] for j in JOINTS}}
    for pose, grip, hold in seq:
        tgt = {j: pose.get(j, 0.0) for j in JOINTS} | {"gripper": grip}
        dur = max(MIN_MOVE_S, max(abs(tgt[j] - cur[j]) / vmax[j] for j in JOINTS) + 0.05)
        start = dict(cur)
        t0 = d.time
        while d.time - t0 < dur + hold:
            s = min(1.0, (d.time - t0) / dur)
            s = 10 * s**3 - 15 * s**4 + 6 * s**5               # minimum-jerk blend
            for j in [*JOINTS, "gripper"]:
                v = start[j] + (tgt[j] - start[j]) * s
                d.ctrl[act[j]] = (v - 50) / 2000 if j == "gripper" else math.radians(v)
            mujoco.mj_step(m, d)
            if int(d.time * 1000) % 10 == 0:
                log["t"].append(d.time)
                log["box_z"].append(d.xpos[box][2] * 1000)
                for j in JOINTS:
                    log[j].append(d.actuator_force[act[j]] / KGCM)
                    log[f"err_{j}"].append(math.degrees(d.ctrl[act[j]] - d.qpos[qadr(m, j)]))
        cur = tgt
    end = d.xpos[box].copy() * 1000
    placed_err = float(np.linalg.norm(end[:2] - c_place[:2] * 1000))
    rated = {j: PH.servo_rated_nm * (2 * PH.gear_efficiency if j in ("base_pan", "shoulder", "elbow") else 1) / KGCM
             for j in JOINTS}
    peak = {j: float(np.max(np.abs(log[j]))) for j in JOINTS}
    win = 5                                                       # log is every 10 ms: 50 ms moving average
    sustained = {j: float(np.max(np.convolve(np.abs(log[j]), np.ones(win) / win, mode="valid"))) for j in JOINTS}
    err = {j: float(np.max(np.abs(log[f"err_{j}"]))) for j in JOINTS}
    fig, axs = plt.subplots(2, 1, figsize=(10, 6), dpi=110, sharex=True)
    for j in JOINTS:
        axs[0].plot(log["t"], np.abs(log[j]), lw=1.2, label=f"{j} (rated {rated[j]:.0f})")
    axs[0].set_ylabel("|torque| (kg*cm)")
    axs[0].legend(fontsize=8, ncol=3)
    axs[1].plot(log["t"], log["box_z"], color="#2e86de")
    axs[1].set_ylabel("box height (mm)")
    axs[1].set_xlabel("time (s)")
    fig.suptitle("Pick-and-place: 300 g box, joint torques and box height", fontsize=11)
    fig.tight_layout()
    fig.savefig(OUT / "pick_place.png")
    plt.close(fig)
    return {"lifted": bool(max(log["box_z"]) > box_z * 1000 + 40), "max_box_height_mm": float(max(log["box_z"])),
            "place_error_mm": placed_err, "peak_torque_kgcm": peak, "sustained_torque_kgcm": sustained, "rated_kgcm": rated,
            "max_tracking_error_deg": err, "duration_s": float(d.time), "pick_pose": pick, "above_pose": above}


def analytic() -> dict:
    """The hand calculation for the same pose (tools/check.py and tools/harness.py)."""
    sys.path.insert(0, str(ROOT / "tools"))
    import harness

    from cad import arm

    t = harness.joint_torques(arm.assembly())
    return {k: float(v) for k, v in t.items()}


def main() -> int:
    s = statics()
    a = analytic()
    dr = drop()
    env = envelope()
    pp = pick_place()
    rep = {"statics_kgcm": s, "analytic_kgcm": a, "drop": dr, "envelope": env, "pick_place": pp}
    (OUT / "report.json").write_text(json.dumps(rep, indent=2, default=float))
    # gates
    for j, want in (("shoulder", a["shoulder"]), ("elbow", a["elbow"])):
        got = abs(s["spring"][j])
        if abs(got - want) / want > 0.15:
            fails.append(f"T1: sim {j} torque {got:.1f} kg*cm differs from the hand calculation {want:.1f} by >15%")
    a_s, a_n = dr["shoulder_only"], dr["shoulder_only_no_spring"]
    if a_s["max_rise_deg"] > 5:
        fails.append("T2: with the shoulder unpowered, the spring lifts the arm (over-balanced)")
    if a_n["time_to_move_30deg_s"] and a_s["time_to_move_30deg_s"] and a_s["time_to_move_30deg_s"] < a_n["time_to_move_30deg_s"]:
        fails.append("T2: the spring does not slow the fall")
    if not pp["lifted"]:
        fails.append("T4: the box was not lifted")
    if pp["place_error_mm"] > 25:
        fails.append(f"T4: box placed {pp['place_error_mm']:.0f} mm from target")
    for j in JOINTS:   # gate on 50 ms sustained torque; contact impacts last a few ms and are absorbed by backlash
        if pp["sustained_torque_kgcm"][j] > pp["rated_kgcm"][j]:
            fails.append(f"T4: {j} sustained {pp['sustained_torque_kgcm'][j]:.1f} kg*cm is over rated")
    write_md(rep)
    print((OUT / "report.md").read_text())
    if fails:
        print("FAIL\n  " + "\n  ".join(fails))
        return 1
    print("All simulation gates passed")
    return 0


def write_md(r: dict) -> None:
    s, a, dr, env, pp = r["statics_kgcm"], r["analytic_kgcm"], r["drop"], r["envelope"], r["pick_place"]
    lines = ["# Simulation report (rung 3)", "", "Generated by `aether sim` from the CAD. Assumptions: docs/sim/assumptions.md.", "",
             "## T1 Holding torque, arm stretched level, 300 g payload (kg·cm)", "",
             "| Joint | Sim, spring | Sim, no spring | Hand calc (check.py, spring) |", "| --- | --- | --- | --- |"]
    for j in ("shoulder", "elbow", "wrist_pitch"):
        lines.append(f"| {j} | {abs(s['spring'][j]):.1f} | {abs(s['no_spring'][j]):.1f} | {a.get(j, float('nan')):.1f} |")
    lines += ["", "## T2 Power cut from mid reach (shoulder -60°, elbow 60°)", "",
              "| Case | Shoulder moves 30° in | Peak shoulder speed | Final shoulder | Max rise toward upright |",
              "| --- | --- | --- | --- | --- |"]
    for k, v in dr.items():
        t = "does not" if v["time_to_move_30deg_s"] is None else f"{v['time_to_move_30deg_s']:.2f} s"
        lines.append(f"| {k.replace('_', ' ')} | {t} | {v['peak_speed_deg_s']:.0f} °/s | {v['final_shoulder_deg']:.0f}° | {v['max_rise_deg']:.0f}° |")
    lines += ["", "## T3 Collision map (shoulder × elbow, pan 0)", "", "| Gripper | Free | Hits table | Self-collision |", "| --- | --- | --- | --- |"]
    for k, v in env.items():
        lines.append(f"| {k.replace('_', ' ')} | {v['free_pct']:.0f}% | {v['table_pct']:.0f}% | {v['self_pct']:.0f}% |")
    lines += ["", "![envelope](envelope.png)", "", "## T4 Pick-and-place, 300 g box", "",
              (f"Box lifted: **{'yes' if pp['lifted'] else 'no'}** (max height {pp['max_box_height_mm']:.0f} mm); "
               f"placed {pp['place_error_mm']:.0f} mm from the target; cycle {pp['duration_s']:.1f} s."), "",
              "| Joint | Sustained torque, 50 ms (kg·cm) | Instant peak (kg·cm) | Rated (kg·cm) | Max tracking error (°) |",
              "| --- | --- | --- | --- | --- |"]
    for j in JOINTS:
        lines.append(f"| {j} | {pp['sustained_torque_kgcm'][j]:.1f} | {pp['peak_torque_kgcm'][j]:.1f} | "
                     f"{pp['rated_kgcm'][j]:.0f} | {pp['max_tracking_error_deg'][j]:.1f} |")
    lines += ["", "![pick and place](pick_place.png)", ""]
    (OUT / "report.md").write_text("\n".join(lines))


if __name__ == "__main__":
    raise SystemExit(main())
