"""Feetech STS-series bus servo driver (STS3215), pure Python, no vendor SDK.

Protocol: half-duplex TTL bus, 1 Mbps default. Packet = FF FF id len instr params... checksum, where
len = len(params) + 2 and checksum = ~(id + len + instr + sum(params)) & 0xFF. Replies carry an error byte in
place of instr. Multi-byte registers are little-endian; position and speed use bit 15 as the sign.
Register addresses: Waveshare ST servo memory table (docs/adr/014-servo-driver.md cites it).

Works against any transport with write(bytes), read(n) -> bytes and reset_input_buffer(): pyserial's Serial on
the Pi, or MockTransport here for tests and for trying the CLI with no hardware.
"""
from __future__ import annotations

from dataclasses import dataclass, field
from typing import Protocol

BROADCAST = 0xFE

# Instructions
PING, READ, WRITE, REG_WRITE, ACTION, SYNC_READ, SYNC_WRITE = 0x01, 0x02, 0x03, 0x04, 0x05, 0x82, 0x83

# Registers: (address, size in bytes)
REG = {
    "id": (5, 1),
    "baud": (6, 1),
    "min_angle": (9, 2),
    "max_angle": (11, 2),
    "offset": (31, 2),
    "mode": (33, 1),            # 0 position, 1 wheel (speed), 2 open-loop, 3 step (multi-turn)
    "torque_enable": (40, 1),   # 0 off, 1 on, 2 damping, 128 = set current position as 2048
    "acceleration": (41, 1),    # 0 = max
    "goal_position": (42, 2),
    "goal_speed": (46, 2),      # steps/s
    "torque_limit": (48, 2),    # 0..1000 = 0..100% of stall torque
    "lock": (55, 1),            # 0 unlocked: EEPROM writes persist; 1 locked
    "present_position": (56, 2),
    "present_speed": (58, 2),
    "present_load": (60, 2),
    "present_voltage": (62, 1),  # 0.1 V
    "present_temperature": (63, 1),  # deg C
    "moving": (66, 1),
    "present_current": (69, 2),  # 6.5 mA per unit
}
SIGNED = {"goal_position", "goal_speed", "present_position", "present_speed", "present_load"}
TICKS_PER_TURN = 4096
CENTER = 2048


class Transport(Protocol):
    def write(self, data: bytes) -> int: ...
    def read(self, n: int) -> bytes: ...
    def reset_input_buffer(self) -> None: ...


class ServoError(RuntimeError):
    pass


def checksum(body: bytes) -> int:
    return (~sum(body)) & 0xFF


def packet(servo_id: int, instr: int, params: bytes = b"") -> bytes:
    body = bytes([servo_id, len(params) + 2, instr]) + params
    return b"\xff\xff" + body + bytes([checksum(body)])


def encode(name: str, value: int) -> bytes:
    _, size = REG[name]
    if name in SIGNED and value < 0:
        value = (-value) | 0x8000                 # sign-magnitude, bit 15
    return int(value).to_bytes(size, "little")


def decode(name: str, data: bytes) -> int:
    v = int.from_bytes(data, "little")
    if name in SIGNED and v & 0x8000:
        v = -(v & 0x7FFF)
    return v


class FeetechBus:
    """Register-level access to one bus of STS servos."""

    def __init__(self, transport: Transport, retries: int = 2):
        self.t = transport
        self.retries = retries

    # ---- packets ----
    def _transact(self, servo_id: int, instr: int, params: bytes = b"", reply: bool = True) -> bytes:
        last: Exception | None = None
        for _ in range(self.retries + 1):
            self.t.reset_input_buffer()
            self.t.write(packet(servo_id, instr, params))
            if not reply or servo_id == BROADCAST:
                return b""
            try:
                return self._status(servo_id)
            except ServoError as e:
                last = e
        raise ServoError(f"servo {servo_id}: {last}")

    def _status(self, servo_id: int) -> bytes:
        head = self.t.read(4)
        if len(head) < 4 or head[:2] != b"\xff\xff":
            raise ServoError("no reply (check power, wiring, ID and the board's jumper)")
        sid, length = head[2], head[3]
        rest = self.t.read(length)
        if len(rest) < length:
            raise ServoError("short reply")
        err, params, chk = rest[0], rest[1:-1], rest[-1]
        if checksum(bytes([sid, length, err]) + params) != chk:
            raise ServoError("bad checksum")
        if sid != servo_id:
            raise ServoError(f"reply from id {sid}")
        if err:
            raise ServoError(f"servo error flags 0x{err:02x} (bit0 voltage, bit2 temperature, bit5 overload)")
        return params

    # ---- basic ops ----
    def ping(self, servo_id: int) -> bool:
        try:
            self._transact(servo_id, PING)
            return True
        except ServoError:
            return False

    def scan(self, ids=range(1, 21)) -> list[int]:
        old, self.retries = self.retries, 0
        try:
            return [i for i in ids if self.ping(i)]
        finally:
            self.retries = old

    def read(self, servo_id: int, name: str) -> int:
        addr, size = REG[name]
        return decode(name, self._transact(servo_id, READ, bytes([addr, size])))

    def write(self, servo_id: int, name: str, value: int) -> None:
        addr, _ = REG[name]
        self._transact(servo_id, WRITE, bytes([addr]) + encode(name, value))

    def write_eeprom(self, servo_id: int, name: str, value: int) -> None:
        """Persistent write: unlock, write, relock (on the new ID if the ID itself changed)."""
        self.write(servo_id, "lock", 0)
        if name == "id":
            # Firmware may answer from the old or the new ID: don't wait for a reply, confirm with a ping instead.
            addr, _ = REG["id"]
            self._transact(servo_id, WRITE, bytes([addr]) + encode("id", value), reply=False)
            if not self.ping(value):
                raise ServoError(f"servo {servo_id} did not answer on its new ID {value}")
            self.write(value, "lock", 1)
            return
        self.write(servo_id, name, value)
        self.write(servo_id, "lock", 1)

    def sync_write(self, name: str, values: dict[int, int]) -> None:
        """One packet, many servos: they all start moving together."""
        addr, size = REG[name]
        params = bytes([addr, size])
        for sid, v in values.items():
            params += bytes([sid]) + encode(name, v)
        self._transact(BROADCAST, SYNC_WRITE, params, reply=False)

    def status(self, servo_id: int) -> dict[str, float]:
        return {
            "position": self.read(servo_id, "present_position"),
            "speed": self.read(servo_id, "present_speed"),
            "load": self.read(servo_id, "present_load") / 10,           # % of max
            "voltage": self.read(servo_id, "present_voltage") / 10,     # V
            "temperature": self.read(servo_id, "present_temperature"),  # C
            "current_ma": self.read(servo_id, "present_current") * 6.5,
            "moving": self.read(servo_id, "moving"),
        }


# ---------------- mock bus for tests and no-hardware practice ----------------
@dataclass
class MockServo:
    mem: bytearray = field(default_factory=lambda: bytearray(80))

    def __post_init__(self):
        self.put("present_position", CENTER)
        self.put("goal_position", CENTER)
        self.put("max_angle", 4095)
        self.put("torque_limit", 1000)
        self.put("lock", 1)
        self.put("present_voltage", 120)
        self.put("present_temperature", 25)

    def put(self, name: str, value: int) -> None:
        addr, size = REG[name]
        self.mem[addr:addr + size] = encode(name, value)

    def get(self, name: str) -> int:
        addr, size = REG[name]
        return decode(name, bytes(self.mem[addr:addr + size]))


class MockTransport:
    """In-memory bus: servos answer packets like real STS3215s; moves complete instantly while torque is on."""

    def __init__(self, ids=(1,)):
        self.servos = {i: MockServo() for i in ids}
        for i, s in self.servos.items():
            s.put("id", i)
        self._out = bytearray()
        self.log: list[bytes] = []

    def reset_input_buffer(self) -> None:
        self._out.clear()

    def read(self, n: int) -> bytes:
        data, self._out = bytes(self._out[:n]), self._out[n:]
        return data

    def write(self, data: bytes) -> int:
        self.log.append(bytes(data))
        sid, length, instr = data[2], data[3], data[4]
        params = data[5:4 + length - 1]
        if checksum(data[2:-1]) != data[-1]:
            return len(data)                              # real servos ignore corrupt packets
        if instr == SYNC_WRITE:
            addr, size = params[0], params[1]
            for k in range(2, len(params), size + 1):
                s = self.servos.get(params[k])
                if s:
                    self._poke(s, addr, params[k + 1:k + 1 + size])
            return len(data)
        s = self.servos.get(sid)
        if s is None:
            return len(data)
        reply = b""
        if instr == READ:
            addr, size = params[0], params[1]
            reply = bytes(s.mem[addr:addr + size])
        elif instr == WRITE:
            self._poke(s, params[0], params[1:])
            if params[0] == REG["id"][0]:                 # servo now answers on its new ID
                self.servos[params[1]] = self.servos.pop(sid)
                sid = params[1]
        body = bytes([sid, len(reply) + 2, 0]) + reply
        self._out += b"\xff\xff" + body + bytes([checksum(body)])
        return len(data)

    @staticmethod
    def _poke(s: MockServo, addr: int, value: bytes) -> None:
        if addr == REG["torque_enable"][0] and value[0] == 128:
            s.put("present_position", CENTER)            # 'calibrate current position to 2048'
            s.put("goal_position", CENTER)
            return
        s.mem[addr:addr + len(value)] = value
        if addr == REG["goal_position"][0] and s.get("torque_enable") == 1:
            goal = s.get("goal_position")
            lo, hi = s.get("min_angle"), s.get("max_angle")
            s.put("present_position", min(max(goal, lo), hi))
