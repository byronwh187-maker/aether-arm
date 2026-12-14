"""aether harness: servo power budget, cable lengths routed from the CAD, and the wiring diagram (ADR-015).

1. Peak current per servo from the joint torques (the same CAD-mass torque check as tools/check.py), through each
   joint's gear ratio and the servo's torque constant, plus no-load current, times a dynamic factor.
2. Chain, board, fuse and supply checks against aether.yaml electrical limits.
3. Cable lengths along waypoints taken from the CAD (through the hollow joints), plus a service loop for each
   joint the cable crosses; the shortest stock cable that fits.
4. A WireViz harness diagram and cable BOM in out/electrical/.
Exit code 1 if any electrical check fails.
"""
from __future__ import annotations

import contextlib
import io
import math
import subprocess
import sys
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "tools"))

import check

from cad import arm
from cad.params import P

E = P.electrical
fails: list[str] = []
SERVO_PART = {"base_pan": "base_servo", "shoulder": "shoulder_servo", "elbow": "elbow_servo",
              "wrist_pitch": "wrist_pitch_servo", "wrist_roll": "wrist_roll_servo", "gripper": "gripper_servo"}


def centre(asm, name):
    c = asm[name].center()
    return (c.X, c.Y, c.Z)


def joint_torques(asm) -> dict[str, float]:
    """Worst static joint torque, kg*cm (arm stretched level, 300 g payload)."""
    with contextlib.redirect_stdout(io.StringIO()):
        t = check.check_torque(asm)
    k = arm.kinematics()
    px = k["joints"]["wrist_pitch"][1][0]
    tip_x = k["tip"][0]
    wrist = sum(check._mass_g(n, asm[n]) * (asm[n].center().X - px)
                for n in arm.LINKS["wrist"] + arm.LINKS["hand"] + arm.LINKS["rack"])
    t["wrist_pitch"] = (wrist + P.arm.payload_g * (tip_x - px)) / 10000
    t["wrist_roll"] = 1.0            # payload off the roll axis by a few mm
    t["gripper"] = 15 * 10 / 98.1    # 15 N grip on a 10 mm pinion radius
    t["base_pan"] = 1.5              # bearing friction and acceleration of the arm's inertia
    return t


def currents(torques: dict[str, float]) -> dict[str, float]:
    ratio = {j["name"]: j["ratio"] for j in yaml.safe_load((ROOT / "aether.yaml").read_text())["joints"]}
    out = {}
    for name, tq in torques.items():
        eff = 0.9 if ratio[name] > 1 else 1.0
        servo_t = tq / (ratio[name] * eff)
        out[name] = (servo_t / E.servo.kt_kgcm_per_amp + E.servo.no_load_amps) * E.dynamic_factor
    return out


def power_report(amps: dict[str, float]) -> None:
    print("Peak current per servo (A, with dynamic factor):")
    for n, a in amps.items():
        print(f"  {n:12s} {a:4.2f}")
    total = 0.0
    for chain, joints in vars(E.chains).items():
        a = sum(amps[j] for j in joints)
        total += a
        print(f"chain {chain} ({', '.join(joints)}): {a:.2f} A (connector limit {E.connector_amps} A)")
        if a > E.connector_amps:
            fails.append(f"chain {chain} draws {a:.2f} A, over the {E.connector_amps} A connector rating")
    print(f"total {total:.2f} A; board max {E.board.max_amps} A; fuse {E.fuse_amps} A; supply {E.supply.amps} A")
    worst_stall = E.servo.stall_amps + total - max(amps.values())
    print(f"one servo stalled + the rest at peak: {worst_stall:.2f} A (the servo's own overload protection cuts in)")
    if total > E.fuse_amps * 0.9:
        fails.append(f"normal peak {total:.2f} A is within 10% of the {E.fuse_amps} A fuse: nuisance trips")
    if E.fuse_amps > E.board.max_amps:
        fails.append(f"fuse {E.fuse_amps} A is above the board's {E.board.max_amps} A limit")
    if E.supply.amps < E.fuse_amps:
        fails.append("supply is smaller than the fuse")


def routes(asm) -> list[dict]:
    """Each cable: from, to, waypoints (world mm, from the CAD), joints it crosses."""
    k = arm.kinematics()
    j = {n: v[1] for n, v in k["joints"].items()}
    board = tuple(E.board_position)
    sh, el = j["shoulder"], j["elbow"]
    z_floor, z_plat = 10.0, k["platter_top"]
    up_back = (0.0, sh[1] + 6, sh[2])                          # shoulder bore exit on the upright's back (medallion notch)
    sh_front = (0.0, sh[1] - 58.5, sh[2])                      # into the upper arm shell
    el_window = (0.0, sh_front[1] - 6, el[2] - 21)             # elbow tower cable window
    el_front = (0.0, el[1] - 60, el[2])                        # through the elbow bore into the forearm shell
    cradle = (j["wrist_pitch"][0] - 15, el_front[1], el[2])
    c = {n: centre(asm, p) for n, p in SERVO_PART.items()}
    return [
        {"name": "W1", "chain": "A", "from": "board P1", "to": "base_pan", "pts": [board, c["base_pan"]], "cross": []},
        {"name": "W2", "chain": "A", "from": "base_pan", "to": "shoulder",
         "pts": [c["base_pan"], (0, 0, z_floor), (0, 0, z_plat), c["shoulder"]], "cross": ["base_pan"]},
        {"name": "W3", "chain": "B", "from": "board P2", "to": "elbow",
         "pts": [board, (0, 0, z_floor), (0, 0, z_plat), (0, up_back[1], z_plat + 5), up_back, sh_front, el_window,
                 c["elbow"]], "cross": ["base_pan", "shoulder"]},
        {"name": "W4", "chain": "B", "from": "elbow", "to": "wrist_pitch",
         "pts": [c["elbow"], el_window, el_front, cradle, c["wrist_pitch"]], "cross": ["elbow"]},
        {"name": "W5", "chain": "B", "from": "wrist_pitch", "to": "wrist_roll",
         "pts": [c["wrist_pitch"], c["wrist_roll"]], "cross": ["wrist_pitch"]},
        {"name": "W6", "chain": "B", "from": "wrist_roll", "to": "gripper",
         "pts": [c["wrist_roll"], c["gripper"]], "cross": ["wrist_roll"]},
    ]


def cable_lengths(asm) -> list[dict]:
    out = []
    for r in routes(asm):
        path = sum(math.dist(a, b) for a, b in zip(r["pts"], r["pts"][1:], strict=False))
        need = path * 1.15 + sum(getattr(E.service_loop_mm, j) for j in r["cross"]) + 40   # routing slack + plug ends
        stock = next((s for s in E.stock_cables_mm if s >= need), None)
        if stock is None:
            fails.append(f"{r['name']} needs {need:.0f} mm, longer than any stock cable")
        out.append({**r, "path": path, "need": need, "stock": stock})
    print("Cables (routed through the hollow joints):")
    for r in out:
        print(f"  {r['name']} chain {r['chain']}: {r['from']} -> {r['to']}: path {r['path']:.0f} mm, "
              f"needs {r['need']:.0f} mm -> {r['stock']} mm cable")
    return out


def wireviz_yaml(cables: list[dict]) -> str:
    servo_pins = ["GND", "VCC", "SIG", "GND", "VCC", "SIG"]
    conns = {
        "PSU": {"type": "12 V 10 A desktop supply", "subtype": "5.5 x 2.1 mm plug", "pinlabels": ["+12V", "GND"]},
        "FUSE": {"type": f"Inline ATC fuse holder, {E.fuse_amps:.0f} A", "pinlabels": ["IN", "OUT"]},
        "ESTOP": {"type": "Latching mushroom e-stop (NC, 10 A DC)", "pinlabels": ["IN", "OUT"]},
        "BOARD": {"type": "Bus Servo Adapter (A)", "subtype": f"max {E.board.max_amps:.0f} A, jumper B for USB",
                  "pinlabels": ["DC +12V", "DC GND", "P1 GND", "P1 VCC", "P1 SIG", "P2 GND", "P2 VCC", "P2 SIG", "USB-C"]},
        "PI": {"type": "Raspberry Pi 5", "subtype": "USB (CH343 serial)", "pinlabels": ["USB"]},
    }
    ids = {r["to"]: r["to"].upper() for r in cables}
    for name in ids.values():
        conns[name] = {"type": "STS3215 12 V servo", "subtype": "two linked 5264 ports", "pinlabels": servo_pins}
    cab = {
        "PWR1": {"wirecount": 1, "gauge": "18 AWG", "length": 0.3, "colors": ["RD"], "notes": "+12 V only: switched"},
        "PWR2": {"wirecount": 1, "gauge": "18 AWG", "length": 0.3, "colors": ["RD"]},
        "PWR3": {"wirecount": 2, "gauge": "18 AWG", "length": 0.3, "colors": ["RD", "BK"]},
        "USB": {"wirecount": 1, "length": 0.5, "colors": ["GY"], "type": "USB-C cable"},
    }
    conn = [
        [{"PSU": [1]}, {"PWR1": [1]}, {"FUSE": [1]}],
        [{"FUSE": [2]}, {"PWR2": [1]}, {"ESTOP": [1]}],
        [{"ESTOP": [2]}, {"PWR3": [1]}, {"BOARD": [1]}],
        [{"PSU": [2]}, {"PWR3": [2]}, {"BOARD": [2]}],          # ground returns directly; the e-stop breaks +12 V
        [{"BOARD": [9]}, {"USB": [1]}, {"PI": [1]}],
    ]
    for r in cables:
        cab[r["name"]] = {"wirecount": 3, "length": r["stock"] / 1000, "colors": ["BK", "RD", "WH"],
                          "type": "5264 3-pin servo cable", "notes": f"chain {r['chain']}, needs {r['need']:.0f} mm"}
        if r["from"].startswith("board"):
            port = 3 if r["from"].endswith("P1") else 6
            src = {"BOARD": [port, port + 1, port + 2]}
        else:
            src = {ids[r["from"]]: [4, 5, 6]}
        conn.append([src, {r["name"]: [1, 2, 3]}, {ids[r["to"]]: [1, 2, 3]}])
    return yaml.safe_dump({"connectors": conns, "cables": cab, "connections": conn}, sort_keys=False)


def main() -> int:
    asm = arm.assembly()
    amps = currents(joint_torques(asm))
    power_report(amps)
    cables = cable_lengths(asm)
    out = ROOT / "out" / "electrical"
    out.mkdir(parents=True, exist_ok=True)
    yml = out / "harness.yml"
    yml.write_text(wireviz_yaml(cables))
    r = subprocess.run(["wireviz", str(yml)], capture_output=True, text=True, check=False)
    print("diagram:", "out/electrical/harness.svg" if r.returncode == 0 else f"wireviz failed: {r.stderr[-400:]}")
    if fails:
        print("FAIL\n  " + "\n  ".join(fails))
        return 1
    print("All electrical checks passed")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
