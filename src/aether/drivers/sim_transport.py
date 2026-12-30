"""Software in the loop (integration rung 5, ADR-020): the Feetech bus, answered by the MuJoCo arm.

SimTransport is a drop-in for the serial port. FeetechBus and ArmBus run unchanged; six simulated STS3215 servos
answer the real packet protocol, and their registers are tied to the physics model from `aether sim-model`:

- goal_position, goal_speed, torque_limit and torque_enable (0 limp, 1 hold, 128 "this position is 2048") drive the
  simulated servos: a speed-limited set-point feeding the position actuators, force-limited to the torque limit;
- present_position, present_speed, present_load, present_current and moving are read back from the physics.

The servo shaft is the joint angle times the gear ratio (2:1 at base, shoulder and elbow); the gripper's shaft
drives the rack through a 10 mm pitch-radius pinion. Each servo powers up at a random zero, like a fresh STS3215,
so the bring-up `center` step matters here too.

Limits of the model (docs/sim/assumptions.md): an unpowered servo free-wheels (the real gearbox resists), no
thermal model, voltage fixed at 12.0 V.
"""
from __future__ import annotations

import json
import math
import random
import time
from pathlib import Path

import yaml

from .feetech import CENTER, REG, TICKS_PER_TURN, MockServo, MockTransport

ROOT = Path(__file__).resolve().parents[3]
_BUILT, _PREBUILT = ROOT / "out" / "sim" / "aether.xml", ROOT / "sim" / "model" / "aether.xml"
MODEL = _BUILT if _BUILT.exists() else _PREBUILT      # your own `aether sim-model` build, else the one in the repo
STATE = ROOT / "out" / "sim" / "sil_state.json"
RAD_PER_TICK = 2 * math.pi / TICKS_PER_TURN
MA_PER_UNIT = 6.5


class SimTransport(MockTransport):
    def __init__(self, realtime: bool = False, state_file: Path | None = None, seed: int | None = None):
        import mujoco

        if not MODEL.exists():
            raise FileNotFoundError("no simulation model: run `aether sim-model` (or `git pull` for the prebuilt one)")
        STATE.parent.mkdir(parents=True, exist_ok=True)
        cfg = yaml.safe_load((ROOT / "aether.yaml").read_text())
        self.mj = mujoco
        xml = MODEL.read_text().replace('meshdir="."', f'meshdir="{MODEL.parent}"')
        self.m = mujoco.MjModel.from_xml_string(xml)
        self.d = mujoco.MjData(self.m)
        ph, el = cfg["physics"], cfg["electrical"]
        self.eff, self.kt, self.no_load = ph["gear_efficiency"], el["servo"]["kt_kgcm_per_amp"], el["servo"]["no_load_amps"]
        self.stall_nm, self.no_load_rad_s = ph["servo_stall_nm"], ph["servo_no_load_rad_s"]
        self.backdrive_nm = ph["backdrive_kgcm"] * 9.80665 / 100
        self.friction_on = ph["joint_friction_nm"]
        self.grip_r = cfg["gripper"]["pinion_module"] * cfg["gripper"]["pinion_teeth"] / 2000   # m
        self.joints = {j["servo_id"]: j for j in cfg["joints"]}
        self.act, self.qadr, self.dadr = {}, {}, {}
        for sid, j in self.joints.items():
            name = j["name"]
            self.act[sid] = mujoco.mj_name2id(self.m, mujoco.mjtObj.mjOBJ_ACTUATOR, "a_" + name)
            jid = mujoco.mj_name2id(self.m, mujoco.mjtObj.mjOBJ_JOINT, name)
            self.qadr[sid], self.dadr[sid] = self.m.jnt_qposadr[jid], self.m.jnt_dofadr[jid]
        self.gain0 = self.m.actuator_gainprm.copy()
        self.bias0 = self.m.actuator_biasprm.copy()
        self.frange0 = self.m.actuator_forcerange.copy()
        super().__init__(ids=list(self.joints))
        rng = random.Random(seed)
        self.offset = {sid: rng.randrange(-1500, 1500) for sid in self.joints}   # fresh servos: arbitrary zero
        self.setpoint = {sid: self._shaft_ticks(sid) for sid in self.joints}      # sim-frame ticks
        self.realtime, self.state_file = realtime, state_file
        self._wall = time.monotonic()
        for sid in self.joints:
            self.servos[sid].put("torque_enable", 0)
        self._limp_all()
        if state_file and state_file.exists():
            self._load_state(state_file)
        self._sync_all()

    # ---------------- unit conversions ----------------
    def _ratio(self, sid: int) -> float:
        return self.joints[sid]["ratio"]

    def _dir(self, sid: int) -> int:
        return self.joints[sid].get("direction", 1)          # -1: the servo faces the other way (elbow, ADR-032)

    def _shaft_ticks(self, sid: int) -> float:
        """Servo shaft angle in ticks, sim frame (no offset), from the joint position."""
        q = self.d.qpos[self.qadr[sid]]
        shaft = q / self.grip_r if self.joints[sid]["name"] == "gripper" else q * self._ratio(sid)
        return CENTER + self._dir(sid) * shaft / RAD_PER_TICK

    def _joint_from_ticks(self, sid: int, ticks: float) -> float:
        shaft = self._dir(sid) * (ticks - CENTER) * RAD_PER_TICK
        return shaft * self.grip_r if self.joints[sid]["name"] == "gripper" else shaft / self._ratio(sid)

    def _servo_torque_nm(self, sid: int) -> float:
        f = self.d.actuator_force[self.act[sid]]
        if self.joints[sid]["name"] == "gripper":
            return f * self.grip_r
        r = self._ratio(sid)
        return f / (r * (self.eff if r > 1 else 1.0))

    # ---------------- servo behaviour ----------------
    def _limp_all(self):
        for sid in self.joints:
            self._torque(sid, False)

    def _torque(self, sid: int, on: bool):
        a = self.act[sid]
        self.m.actuator_gainprm[a] = self.gain0[a] if on else 0
        self.m.actuator_biasprm[a] = self.bias0[a] if on else 0
        # an unpowered servo's gearbox resists back-driving (assumed torque, see physics.backdrive_kgcm)
        if self.joints[sid]["name"] == "gripper":
            held = self.backdrive_nm / self.grip_r
        else:
            held = self.backdrive_nm * self._ratio(sid)
        self.m.dof_frictionloss[self.dadr[sid]] = self.friction_on if on else held

    def _apply_torque_limit(self, sid: int):
        frac = max(0, min(1000, self.servos[sid].get("torque_limit"))) / 1000
        self.m.actuator_forcerange[self.act[sid]] = self.frange0[self.act[sid]] * frac

    def advance(self, seconds: float) -> None:
        """Run the physics for `seconds`, moving each powered servo's set-point toward its goal at its speed limit."""
        dt = self.m.opt.timestep
        for _ in range(max(0, round(float(seconds / dt)))):
            for sid, s in self.servos.items():
                if s.get("torque_enable") != 1:
                    self.setpoint[sid] = self._shaft_ticks(sid)
                    continue
                goal = s.get("goal_position") - self.offset[sid]
                speed = s.get("goal_speed")
                vmax = abs(speed) if speed else self.no_load_rad_s / RAD_PER_TICK     # ticks/s; 0 = full speed
                vmax = min(vmax, self.no_load_rad_s / RAD_PER_TICK)
                err = goal - self.setpoint[sid]
                self.setpoint[sid] += max(-vmax * dt, min(vmax * dt, err))
                self.d.ctrl[self.act[sid]] = self._joint_from_ticks(sid, self.setpoint[sid])
            self.mj.mj_step(self.m, self.d)

    def _sync(self, sid: int) -> None:
        s = self.servos[sid]
        s.put("present_position", round(float(self._shaft_ticks(sid) + self.offset[sid])) % TICKS_PER_TURN)
        qd = self.d.qvel[self.dadr[sid]]
        shaft_speed = qd / self.grip_r if self.joints[sid]["name"] == "gripper" else qd * self._ratio(sid)
        shaft_speed *= self._dir(sid)
        s.put("present_speed", round(float(shaft_speed / RAD_PER_TICK)))
        tq = self._servo_torque_nm(sid) if s.get("torque_enable") == 1 else 0.0
        s.put("present_load", round(float(max(-1000, min(1000, self._dir(sid) * tq / self.stall_nm * 1000)))))
        amps = (self.no_load + abs(tq) * 100 / 9.80665 / self.kt) if s.get("torque_enable") == 1 else 0.02
        s.put("present_current", round(float(amps * 1000 / MA_PER_UNIT)))
        goal = s.get("goal_position") - self.offset[sid]
        # like the real servo: moving until the shaft itself is within a few ticks of the goal (or still turning)
        moving = abs(shaft_speed) > 0.05 or (s.get("torque_enable") == 1 and abs(goal - self._shaft_ticks(sid)) > 8)
        s.put("moving", int(moving))
        s.put("present_voltage", 120)
        s.put("present_temperature", 25)

    def _sync_all(self) -> None:
        for sid in self.servos:
            self._sync(sid)

    # ---------------- transport ----------------
    def write(self, data: bytes) -> int:
        if self.realtime:
            now = time.monotonic()
            self.advance(min(0.5, now - self._wall))
            self._wall = now
        self._sync_all()
        before = set(self.servos)
        n = super().write(data)
        if set(self.servos) != before:                    # set-id: carry the servo's physics binding to its new ID
            old, new = (before - set(self.servos)).pop(), (set(self.servos) - before).pop()
            for table in (self.joints, self.act, self.qadr, self.dadr, self.offset, self.setpoint):
                table[new] = table.pop(old)
        if self.state_file:
            self._save_state(self.state_file)
        return n

    def _poke(self, s: MockServo, addr: int, value: bytes) -> None:
        sid = next(k for k, v in self.servos.items() if v is s)
        if addr == REG["torque_enable"][0] and value[0] == 128:            # this position is now 2048
            self.offset[sid] = CENTER - round(float(self._shaft_ticks(sid)))
            s.put("goal_position", CENTER)
            self._sync(sid)
            return
        s.mem[addr:addr + len(value)] = value
        if addr == REG["torque_enable"][0]:
            on = value[0] == 1
            if on:
                self.setpoint[sid] = self._shaft_ticks(sid)
            self._torque(sid, on)
        elif addr == REG["torque_limit"][0]:
            self._apply_torque_limit(sid)
        elif addr == REG["goal_position"][0]:
            lo, hi = s.get("min_angle"), s.get("max_angle")
            s.put("goal_position", min(max(s.get("goal_position"), lo), hi))

    # ---------------- persistence between CLI calls ----------------
    def _save_state(self, path: Path) -> None:
        path.write_text(json.dumps({
            "qpos": self.d.qpos.tolist(), "qvel": self.d.qvel.tolist(), "time": self.d.time,
            "mem": {str(k): bytes(v.mem).hex() for k, v in self.servos.items()},
            "offset": {str(k): v for k, v in self.offset.items()},
            "setpoint": {str(k): v for k, v in self.setpoint.items()}, "wall": time.time()}))

    def _load_state(self, path: Path) -> None:
        st = json.loads(path.read_text())
        self.d.qpos[:] = st["qpos"]
        self.d.qvel[:] = st["qvel"]
        self.d.time = st["time"]
        self.servos = {}
        for k, hexmem in st["mem"].items():
            s = MockServo()
            s.mem[:] = bytes.fromhex(hexmem)
            self.servos[int(k)] = s
        self.offset = {int(k): v for k, v in st["offset"].items()}
        self.setpoint = {int(k): v for k, v in st["setpoint"].items()}
        self.mj.mj_forward(self.m, self.d)
        for sid, s in self.servos.items():
            self._torque(sid, s.get("torque_enable") == 1)
            self._apply_torque_limit(sid)
        self.advance(min(5.0, max(0.0, time.time() - st["wall"])))       # the arm kept moving while you typed
