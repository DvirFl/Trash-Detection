"""Packets of the Feetech STS servo bus (ST3215, STS3250). Registers follow Feetech's STS manual as listed in lerobot 0.3.3.

Not tried on a real servo yet, only against `fake.py`.
"""
from __future__ import annotations

from typing import Protocol

READ, WRITE, SYNC_WRITE = 2, 3, 0x83
BROADCAST = 0xFE
# name: (address, bytes, sign bit or None)
REGISTERS = {
    "id": (5, 1, None), "dead_cw": (26, 1, None), "dead_ccw": (27, 1, None), "torque_on": (40, 1, None), "acceleration": (41, 1, None),
    "goal": (42, 2, 15), "goal_speed": (46, 2, 15), "torque_limit": (48, 2, None), "lock": (55, 1, None),
    "position": (56, 2, 15), "speed": (58, 2, 15), "load": (60, 2, 10), "voltage": (62, 1, None), "temperature": (63, 1, None)}
STATE = (56, 8)                          # position to temperature, in one read


class BusError(Exception):
    """No answer, a damaged answer, or an error flag from the servo."""


class Port(Protocol):
    """A pyserial port, or the fake one."""
    def write(self, data: bytes) -> int: ...
    def read(self, size: int) -> bytes: ...
    def reset_input_buffer(self) -> None: ...


def packet(servo: int, body: bytes) -> bytes:
    """body: instruction and its parameters, or error flags and data."""
    core = bytes([servo, len(body) + 1]) + body
    return b"\xff\xff" + core + bytes([~sum(core) & 0xFF])


def encode(name: str, value: int) -> bytes:
    _, size, sign = REGISTERS[name]
    limit = 1 << (sign if sign is not None else 8 * size)
    if not (-limit < value < limit if sign is not None else 0 <= value < limit):
        raise ValueError(f"{name} can't hold {value}")
    return (abs(value) | (1 << sign if value < 0 else 0)).to_bytes(size, "little")


def decode(name: str, data: bytes) -> int:
    sign, v = REGISTERS[name][2], int.from_bytes(data, "little")
    if sign is None:
        return v
    size = v & ((1 << sign) - 1)
    return -size if v >> sign & 1 else size


class Bus:
    def __init__(self, port: Port, tries: int = 3):
        self.port, self.tries = port, tries

    def _ask(self, servo: int, body: bytes, size: int) -> bytes:
        for k in range(self.tries):
            self.port.reset_input_buffer()
            self.port.write(packet(servo, body))
            try:
                return self._answer(servo, size)
            except BusError:
                if k == self.tries - 1:
                    raise
        raise BusError("no tries")

    def _answer(self, servo: int, size: int) -> bytes:
        raw = self.port.read(size + 6)
        if len(raw) < size + 6:
            raise BusError(f"servo {servo}: no or short answer ({len(raw)} bytes)")
        if raw != packet(servo, raw[4:-1]) or raw[3] != size + 2:
            raise BusError(f"servo {servo}: damaged answer {raw.hex()}")
        if raw[4]:
            raise BusError(f"servo {servo}: error flags {raw[4]:08b}")
        return raw[5:-1]

    def read_raw(self, servo: int, address: int, size: int) -> bytes:
        return self._ask(servo, bytes([READ, address, size]), size)

    def read(self, servo: int, name: str) -> int:
        address, size, _ = REGISTERS[name]
        return decode(name, self.read_raw(servo, address, size))

    def write(self, servo: int, name: str, value: int) -> None:
        self._ask(servo, bytes([WRITE, REGISTERS[name][0]]) + encode(name, value), 0)

    def write_all(self, name: str, values: dict[int, int]) -> None:
        """One packet for several servos, so that they start together. Servos don't answer it."""
        address, size, _ = REGISTERS[name]
        data = b"".join(bytes([i]) + encode(name, v) for i, v in values.items())
        self.port.write(packet(BROADCAST, bytes([SYNC_WRITE, address, size]) + data))

    def state(self, servo: int) -> dict[str, int]:
        raw, start = self.read_raw(servo, *STATE), STATE[0]
        return {n: decode(n, raw[a - start:a - start + s]) for n, (a, s, _) in REGISTERS.items() if start <= a < start + STATE[1]}


def open_port(name: str, baud: int = 1_000_000, timeout: float = .01):
    """`fake` gives a simulated servo with id 1."""
    if name == "fake":
        from .fake import FakePort
        return FakePort([1])
    import serial
    return serial.Serial(name, baud, timeout=timeout)
