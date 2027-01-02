"""A serial port with simulated servos behind it, for tests without hardware. Crude: constant speed, a dead band, heat from load."""
from __future__ import annotations

import time
from typing import Callable

from .bus import READ, REGISTERS, SYNC_WRITE, WRITE, encode, decode, packet

SPEED = 2000                             # sensor steps per second
DEAD = 9                                 # steps, 0.8 deg: fitted to two published load points


class FakePort:
    def __init__(self, ids, clock: Callable[[], float] = time.monotonic):
        self.clock, self.memory, self.out = clock, {i: bytearray(128) for i in ids}, b""
        self.pos = {i: 2048.0 for i in ids}
        self.load = {i: 0 for i in ids}                  # tenths of a percent, set by tests
        self.heat = {i: 30.0 for i in ids}
        self.hunts_below = 0                             # with a smaller dead band than this it swings to and fro
        self.lag = 0.0                                   # s, how late it follows a moving target
        self.broken = 0                                  # so many answers will be damaged
        self.last = clock()
        for i in ids:
            self._set(i, "goal", 2048)
            self._set(i, "voltage", 120)
            self._set(i, "dead_cw", DEAD)
            self._set(i, "dead_ccw", DEAD)

    def _set(self, i, name, value):
        a, n, _ = REGISTERS[name]
        self.memory[i][a:a + n] = encode(name, value)

    def get(self, i, name) -> int:
        a, n, _ = REGISTERS[name]
        return decode(name, bytes(self.memory[i][a:a + n]))

    def _move(self):
        now = self.clock()
        dt, self.last = now - self.last, now
        for i in self.memory:
            off = self.get(i, "goal") - self.pos[i]
            if self.get(i, "torque_on") and abs(off) > self.get(i, "dead_cw"):
                part = min(dt / self.lag, 1) if self.lag else 1
                self.pos[i] += max(-SPEED * dt, min(SPEED * dt, off * part))
            if self.get(i, "torque_on") and self.get(i, "dead_cw") < self.hunts_below:
                self.pos[i] = self.get(i, "goal") + (4 if int(now / .04) % 2 else -4)
            self.heat[i] += dt * abs(self.load[i]) / 1000 * .5
            for name, v in (("position", round(self.pos[i])), ("load", self.load[i]), ("temperature", int(self.heat[i]))):
                self._set(i, name, v)

    def write(self, data: bytes) -> int:
        self._move()
        servo, body = data[2], data[4:-1]
        assert data == packet(servo, body), "the code sent a damaged packet"
        if body[0] == SYNC_WRITE:
            a, n, rest = body[1], body[2], body[3:]
            for k in range(0, len(rest), n + 1):
                if rest[k] in self.memory:
                    self.memory[rest[k]][a:a + n] = rest[k + 1:k + 1 + n]
        elif servo in self.memory:
            m = self.memory[servo]
            if body[0] == WRITE:
                m[body[1]:body[1] + len(body) - 2] = body[2:]
            answer = bytes(m[body[1]:body[1] + body[2]]) if body[0] == READ else b""
            self.out += packet(servo, b"\x00" + answer)
            if self.broken:
                self.broken -= 1
                self.out = self.out[:-1] + bytes([self.out[-1] ^ 1])
        return len(data)

    def read(self, size: int) -> bytes:
        out, self.out = self.out[:size], self.out[size:]
        return out

    def reset_input_buffer(self) -> None:
        self.out = b""
