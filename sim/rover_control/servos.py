"""`Servos`: read joint angles, write joint targets. One version for the bus and one for MuJoCo, so that the same pick code runs on both.

Limits are checked at every read and write. When one trips, the arm holds where it is, and refuses to move until `reset`.
"""
from __future__ import annotations

import time
from dataclasses import dataclass
from typing import Callable, Protocol

import numpy as np

from .bus import Bus

TICK = 2 * np.pi / 4096                  # rad per step of the servo's sensor
MIDDLE = 2048


class Servos(Protocol):
    """Radians, joints in the order turret, upper, fore, wrist, roll."""
    def read(self) -> np.ndarray: ...
    def write(self, q: np.ndarray) -> None: ...
    def stop(self) -> None: ...


class Tripped(Exception):
    """A limit was passed. The arm holds its position."""


@dataclass(frozen=True)
class Motor:
    id: int
    joint: int                           # index into q
    sign: int = 1                        # -1: turns against the joint
    zero: int = MIDDLE                   # sensor reading at q = 0
    push: float = 0.0                    # rad ahead of the target. Opposite values on the two servos of a pair close their play


@dataclass(frozen=True)
class Limits:
    low: np.ndarray                      # rad, per joint
    high: np.ndarray
    speed: float = 2.5                   # rad/s, for the targets. Above Settings.speed, because Follower leads the servo's lag
    load: float = .35                    # share of the stall torque: 10 of 30 kg.cm is the ST3215's rating
    load_time: float = .5                # s above `load` before it counts
    temperature: int = 65                # deg C, from arms/TEST_PLAN.md


class BusServos:
    def __init__(self, bus: Bus, motors: list[Motor], limits: Limits, clock: Callable[[], float] = time.monotonic):
        self.bus, self.motors, self.limits, self.clock = bus, motors, limits, clock
        self.tripped = ""
        self.over: dict[int, float] = {}                 # servo id -> since when its load is too high
        self.states: dict[int, dict[str, int]] = {}
        self.target = self.read()
        self.wrote = clock()

    def start(self) -> None:
        """Torque on, with the present position as target, so that nothing jumps."""
        self._check()
        self.target, self.wrote = self.read(), self.clock()
        self._send()
        for m in self.motors:
            self.bus.write(m.id, "torque_on", 1)

    def read(self) -> np.ndarray:
        """Joint angles. Two servos on one joint are averaged."""
        self.states = {m.id: self.bus.state(m.id) for m in self.motors}
        q = np.zeros(len(self.limits.low))
        for j in range(len(q)):
            on = [m for m in self.motors if m.joint == j]
            q[j] = np.mean([m.sign * (self.states[m.id]["position"] - m.zero) * TICK for m in on]) if on else 0.0
        if not self.tripped:
            self._watch(q)
        return q

    def write(self, q) -> None:
        """Move the targets towards q, no faster than the speed limit."""
        self._check()
        q, now = np.asarray(q, float), self.clock()
        if q.shape != self.target.shape or not np.isfinite(q).all():
            raise ValueError(f"bad joint target {q}")
        if (q < self.limits.low).any() or (q > self.limits.high).any():
            raise ValueError(f"outside the joint limits: {np.degrees(q).round(1)} deg")
        most = self.limits.speed * min(now - self.wrote, .04)      # after a pause the target must not jump
        self.target, self.wrote = self.target + np.clip(q - self.target, -most, most), now
        self._send()

    def stop(self, why: str = "stopped") -> None:
        """Hold the present position. Torque stays on, or the arm would fall."""
        self.tripped = self.tripped or why
        self.bus.write_all("goal", {i: s["position"] for i, s in self.states.items()})

    def reset(self) -> None:
        """Allow motion again, from where the arm now is."""
        self.tripped, self.over = "", {}
        self.target, self.wrote = self.read(), self.clock()

    def _send(self) -> None:
        self.bus.write_all("goal", {m.id: round(m.zero + m.sign * self.target[m.joint] / TICK + m.push / TICK) for m in self.motors})

    def _check(self) -> None:
        if self.tripped:
            raise Tripped(self.tripped)

    def _watch(self, q) -> None:
        now = self.clock()
        for i, s in self.states.items():
            if s["temperature"] >= self.limits.temperature:
                return self._trip(f"servo {i} is at {s['temperature']} deg C")
            if abs(s["load"]) / 1000 > self.limits.load:
                if now - self.over.setdefault(i, now) > self.limits.load_time:
                    return self._trip(f"servo {i} is overloaded: {abs(s['load']) / 10:.0f}% of stall")
            else:
                self.over.pop(i, None)
        slack = np.radians(3)                             # play and sag may carry a joint a little past its limit
        if (q < self.limits.low - slack).any() or (q > self.limits.high + slack).any():
            self._trip(f"a joint is outside its limits: {np.degrees(q).round(1)} deg")

    def _trip(self, why: str) -> None:
        self.stop(why)
        raise Tripped(why)


class SimServos:
    """The same for an arm in MuJoCo."""

    def __init__(self, model, data, arm: str, joints=("turret", "upper", "fore", "wrist", "roll")):
        self.data, self.names = data, [f"{arm}_{j}" for j in joints]
        self.qpos = [model.joint(n).qposadr[0] for n in self.names]
        self.act = [model.actuator(n).id for n in self.names]

    def read(self) -> np.ndarray:
        return self.data.qpos[self.qpos].copy()

    def write(self, q) -> None:
        self.data.ctrl[self.act] = q

    def stop(self) -> None:
        self.write(self.read())
