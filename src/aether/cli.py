"""`aether` command line.

  aether build | check | render | viewer | harness   CAD and electrical pipeline (tools/*.py)
  aether servo [--port P | --mock | --sim] ...   servo bring-up (see `aether servo -h`); --sim = the MuJoCo arm
"""
from __future__ import annotations

import argparse
import runpy
import sys
import time

from .config import ROOT

COMMANDS = {"build": "tools/build.py", "check": "tools/check.py", "render": "tools/render.py",
            "viewer": "tools/export_viewer.py", "harness": "tools/harness.py",
            "sim-model": "tools/export_mjcf.py", "sim": "tools/sim_report.py"}


def _bus(args):
    from .drivers.feetech import FeetechBus, MockTransport

    if args.mock:
        return FeetechBus(MockTransport(ids=range(1, 7)))
    if args.sim:   # software in the loop (rung 5): the physics arm answers the bus, and keeps its state between commands
        from .drivers.sim_transport import STATE, SimTransport

        if args.sim_reset and STATE.exists():
            STATE.unlink()
        return FeetechBus(SimTransport(realtime=True, state_file=STATE))
    import serial  # pyserial, from the [pi] extra

    return FeetechBus(serial.Serial(args.port, 1_000_000, timeout=0.05))


def _hands_clear(args) -> None:
    if args.mock or args.sim or args.now:
        return
    print("Torque on in 3 s: hands clear of the arm, kids step back. Ctrl-C to stop.")
    time.sleep(3)


def servo_main(argv: list[str]) -> int:
    from .drivers.arm_bus import ArmBus

    p = argparse.ArgumentParser(prog="aether servo", description="Bring up STS3215 servos safely (ADR-014).")
    p.add_argument("--port", default="/dev/ttyACM0", help="bus adapter serial port (jumper on B for USB)")
    p.add_argument("--mock", action="store_true", help="simulated servos 1-6, no hardware needed")
    p.add_argument("--sim", action="store_true", help="practise on the physics arm (MuJoCo): gravity, spring, real timing")
    p.add_argument("--sim-reset", action="store_true", help="with --sim: start from a fresh, unpowered, uncalibrated arm")
    p.add_argument("--now", action="store_true", help="skip the 3 s hands-clear countdown")
    sub = p.add_subparsers(dest="cmd", required=True)
    sub.add_parser("scan", help="list servo IDs that answer (1-20)")
    s = sub.add_parser("status", help="position, load, voltage, temperature")
    s.add_argument("ids", type=int, nargs="*")
    s = sub.add_parser("set-id", help="change a servo's ID (only that servo on the bus!)")
    s.add_argument("old", type=int)
    s.add_argument("new", type=int)
    s.add_argument("--yes", action="store_true")
    s = sub.add_parser("center", help="move a bare servo to its center (2048) before fitting a pinion")
    s.add_argument("id", type=int)
    s = sub.add_parser("zero", help="make the current position the center (EEPROM; arm upright first)")
    s.add_argument("id", type=int)
    s.add_argument("--yes", action="store_true")
    s = sub.add_parser("move", help="move a joint to an angle in degrees (gentle limits)")
    s.add_argument("joint")
    s.add_argument("deg", type=float)
    s = sub.add_parser("jog", help="move a joint by a few degrees from where it is")
    s.add_argument("joint")
    s.add_argument("delta", type=float)
    s = sub.add_parser("limits", help="store a joint's angle limits in its servo")
    s.add_argument("joint")
    s = sub.add_parser("regs", help="dump a servo's key registers (for diagnosing a servo that won't move)")
    s.add_argument("id", type=int)
    s = sub.add_parser("relax", help="torque off (all joints if none named)")
    s.add_argument("joints", nargs="*")
    args = p.parse_args(argv)

    bus = _bus(args)
    arm = ArmBus(bus)
    try:
        if args.cmd == "scan":
            print("found:", bus.scan() or "none (check 12 V power, wiring and the jumper on B)")
        elif args.cmd == "status":
            for sid in args.ids or bus.scan():
                print(sid, {k: round(v, 2) for k, v in bus.status(sid).items()})
        elif args.cmd == "regs":
            from .drivers.feetech import REG
            for name in REG:
                try:
                    print(f"  {name:20s} {bus.read(args.id, name)}")
                except Exception as e:  # noqa: BLE001 - show every register we can, keep going
                    print(f"  {name:20s} error: {e}")
        elif args.cmd == "set-id":
            if not args.yes:
                print("Only the servo being renamed may be on the bus. Re-run with --yes.")
                return 1
            bus.write_eeprom(args.old, "id", args.new)
            print(f"servo {args.old} is now {args.new}", "(answers)" if bus.ping(args.new) else "(no reply!)")
        elif args.cmd == "center":
            _hands_clear(args)
            arm._prepare(args.id)
            bus.write(args.id, "goal_position", 2048)
            print(f"servo {args.id} -> 2048; fit the pinion now with the joint in its zero pose")
        elif args.cmd == "zero":
            if not args.yes:
                print("Put the joint in its zero pose (arm upright), then re-run with --yes.")
                return 1
            bus.write(args.id, "lock", 0)
            bus.write(args.id, "torque_enable", 128)
            bus.write(args.id, "lock", 1)
            print(f"servo {args.id}: current position is now 2048")
        elif args.cmd in ("move", "jog"):
            target = args.deg if args.cmd == "move" else arm.read(args.joint) + args.delta
            arm.ticks(args.joint, target)                  # validate before the countdown
            _hands_clear(args)
            arm.move(args.joint, target)
            if not args.mock:                              # real servos and the sim take time: wait for the move
                sid = arm.joint(args.joint).servo_id
                t_end = time.monotonic() + 10
                while time.monotonic() < t_end and bus.read(sid, "moving"):
                    time.sleep(0.05)
            print(f"{args.joint} -> {target:.1f} deg; now reads {arm.read(args.joint):.1f} deg")
        elif args.cmd == "limits":
            lo, hi = arm.write_limits(args.joint)
            print(f"{args.joint}: servo limits {lo}..{hi} ticks stored")
        elif args.cmd == "relax":
            done = arm.relax(args.joints or None)
            print("torque off:", ", ".join(done) if done else "no servo answered")
    except ValueError as e:
        print("refused:", e)
        return 2
    return 0


def main(argv: list[str] | None = None) -> int:
    argv = sys.argv[1:] if argv is None else argv
    if argv and argv[0] == "servo":
        return servo_main(argv[1:])
    if not argv or argv[0] not in COMMANDS:
        print("usage: aether {" + ",".join([*COMMANDS, "servo"]) + "}")
        return 2
    sys.argv = argv
    try:
        runpy.run_path(str(ROOT / COMMANDS[argv[0]]), run_name="__main__")
    except SystemExit as e:
        return int(e.code or 0)
    return 0
