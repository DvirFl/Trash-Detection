"""The hand: foot sensor, tweezer or needles, and the lock that keeps the needles in."""
from __future__ import annotations

from dataclasses import dataclass
from typing import Protocol

import numpy as np


class Foot(Protocol):
    def travel(self) -> float:
        """How far the ground has pushed the hand's slide in [m]. NaN if the sensor gives no sensible reading."""


class Jaw(Protocol):
    """The hand's own motor. 0 = jaws closed or needles in, 1 = jaws open or needles out."""
    def write(self, share: float) -> None: ...


class BusJaw:
    """The hand's servo on the bus. zero, one: its goal for 0 and for 1, both measured on the finished hand."""

    def __init__(self, bus, servo: int, zero: int, one: int):
        self.bus, self.id, self.zero, self.one = bus, servo, zero, one

    def write(self, share: float) -> None:
        if not 0 <= share <= 1:
            raise ValueError(f"jaw share {share}")
        self.bus.write(self.id, "goal", round(self.zero + share * (self.one - self.zero)))


class HallFoot:
    """Travel from a 49E Hall sensor. table: volts measured at 0, 2, 7 and 14 mm, see arms-field/BUILD.md."""

    def __init__(self, volts, table: dict[float, float], spare: float = .15):
        """volts: function that reads the sensor. spare: volts outside the table that still count as its end."""
        pairs = sorted((v, mm / 1000) for mm, v in table.items())
        self.volts, self.v, self.m, self.spare = volts, np.array([p[0] for p in pairs]), np.array([p[1] for p in pairs]), spare
        way = np.diff(self.m)
        if len(pairs) < 3 or (np.diff(self.v) < .02).any() or not ((way > 0).all() or (way < 0).all()):
            raise ValueError("the foot sensor's table must rise or fall all the way, by 0.02 V or more per step")

    def travel(self) -> float:
        v = self.volts()
        if v is None or not self.v[0] - self.spare <= v <= self.v[-1] + self.spare:
            return float("nan")                          # broken wire, or no magnet
        return float(np.interp(v, self.v, self.m))


class Locked(Exception):
    """The needles were refused."""


@dataclass
class NeedleLock:
    """Passes `out` on only while the foot is pressed, after the foot has read "up" in the air.

    Runs on the main computer, so it is for the table test with the cap on only. In public the same rules must run on the
    separate board (D19), because a crash here would leave the needles as they are.
    """
    jaw: Jaw
    foot: Foot
    pressed: float = .002                # m, and no more than `deep`, near the end of the slide
    deep: float = .012
    up: float = .001                     # m
    seen_up: bool = False
    out: bool = False

    def check_up(self) -> None:
        """Call with the hand in the air, before every try."""
        t = self.foot.travel()
        self.seen_up = bool(t <= self.up)                # False for NaN
        if not self.seen_up:
            self.pull_in()
            raise Locked(f"the foot sensor does not read 'up' in the air ({1000 * t:.1f} mm): magnet, sensor or wire")

    def push_out(self) -> None:
        t = self.foot.travel()
        if not self.seen_up:
            raise Locked("the foot sensor has not been checked in the air")
        if not self.pressed <= t <= self.deep:
            raise Locked(f"the foot is not pressed as it should be ({1000 * t:.1f} mm)")
        self.jaw.write(1.0)
        self.out, self.seen_up = True, False             # one push per check

    def pull_in(self) -> None:
        self.jaw.write(0.0)
        self.out = False


class Tweezer:
    """grab and let_go for the tweezer. wide: how far it opens for a butt, as a share. span: m between the tips when fully open.
    blade: m, thickness of one blade with its rubber. spare: m left between each blade and the wall of a crack,
    less if it would then open by less than `least`, what a butt needs."""
    feels, foot = True, 0.0

    def __init__(self, jaw: Jaw, wide: float = 1.0, span: float = .030, blade: float = .0014, spare: float = .0025, least: float = .010):
        self.jaw, self.wide, self.full, self.span, self.blade, self.spare, self.least = jaw, wide, wide, span, blade, spare, least

    def fit(self, gap: float | None) -> None:
        """Open only so far that the blades go into a crack `gap` wide. None: as wide as usual."""
        self.wide = self.full if gap is None else float(np.clip((max(gap - 2 * (self.blade + self.spare), min(self.least, gap - 2 * self.blade - .0008))) / self.span, .1, self.full))

    def ready(self) -> None:
        self.jaw.write(self.wide)

    def grab(self) -> None:
        self.jaw.write(0.0)

    def let_go(self) -> None:
        self.jaw.write(self.wide)

    safe = ready


class Rake:
    """Two rakes that close under a can, cup, bottle or bag. No foot sensor: it goes down to a height and closes from there.

    below(share): how far the wires reach down beyond their place when open [m]. They swing down while they close, so the arm must
    rise by as much. height: of the open wires against the expected ground. shut_time: s."""
    feels = False

    def __init__(self, jaw: Jaw, below, height: float = 0.0, shut_time: float = 1.0):
        self.jaw, self.below, self.height, self.shut_time = jaw, below, height, shut_time

    def fit(self, gap: float | None) -> None:
        """Not meant for cracks."""

    def ready(self) -> None:
        self.jaw.write(1.0)

    def grab(self, share: float = 0.0) -> None:
        self.jaw.write(share)

    def let_go(self) -> None:
        self.jaw.write(1.0)

    def safe(self) -> None:
        """Stays as it is: opening would drop the item."""


class Needles:
    """foot: m, how far the foot with its V guide stands below the height that the kinematics give for the tips. Measure it on the real hand."""
    feels = True

    def fit(self, gap: float | None) -> None:
        """The needles can't be made narrower."""

    def __init__(self, lock: NeedleLock, foot: float = .0065):
        self.lock, self.foot = lock, foot

    def ready(self) -> None:
        self.lock.pull_in()
        self.lock.check_up()

    def grab(self) -> None:
        self.lock.push_out()

    def let_go(self) -> None:
        self.lock.pull_in()

    safe = let_go
