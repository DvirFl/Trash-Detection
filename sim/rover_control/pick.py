"""Picks up one butt: approach, aim, down until the foot feels the ground, grab, lift, check, drop. Tries again from another side.

Knows nothing about the servo bus, the camera or the simulation. They come in through `Arm`.
"""
from __future__ import annotations

from dataclasses import dataclass, field
from typing import Callable, Protocol

import numpy as np

from .follow import Follower
from .hand import Foot, Locked
from .servos import Tripped


class Kinematics(Protocol):
    """The same as in rover_vision.pick. Tool straight down, x and y in the arm's ground frame."""
    def solve(self, x: float, y: float, height: float, yaw: float) -> np.ndarray: ...


@dataclass
class Arm:
    follow: Follower
    kinematics: Kinematics
    hand: object                                          # Tweezer or Needles
    foot: Foot
    aim: Callable[[float, float, float], tuple | None]    # commanded x, y, yaw at aiming height -> better ones, or None: not seen
    holds: Callable[[], bool | None]                      # does the tip camera see a butt in the hand? None: can't tell
    drop: list                                            # joint poses: on the way, then over the tin
    home: np.ndarray


@dataclass(frozen=True)
class Settings:
    above: float = .10                   # m, height of the way to and from the butt
    aim_at: float = .025                 # m, where the tip camera looks
    aims: int = 5                        # looks at most
    close: float = .002                  # m, good enough
    speed: float = .6                    # rad/s, mean of the fastest joint
    down: float = .04                    # m/s
    deepest: float = -.020               # m: below the expected ground, the search for the ground ends
    touch: float = .002                  # m of slide travel that counts as on the ground
    press: float = .003                  # m of travel to stand on while grabbing. More than NeedleLock.pressed
    grab_time: float = .6                # s
    tries: int = 3
    turns: tuple = (0., np.pi / 9, -np.pi / 9)           # heading added in each try


@dataclass
class Report:
    picked: bool = False
    tries: int = 0
    reasons: list[str] = field(default_factory=list)      # why each try failed
    stopped: str = ""                                     # not empty: a limit or the needle lock stopped the arm


class Failed(Exception):
    """This try failed. Another may work."""


class Lost(Exception):
    """The butt fell on the way, so it is no longer where it was. The body camera must look again."""


def pick(arm: Arm, x: float, y: float, yaw: float, set: Settings = Settings()) -> Report:
    """x, y, yaw: where the body camera saw the butt."""
    out = Report()
    try:
        for turn in set.turns[:set.tries]:
            out.tries += 1
            try:
                _try(arm, x, y, yaw + turn, turn, set)
                out.picked = True
                break
            except Lost as e:
                out.reasons.append(str(e))
                break
            except Failed as e:
                out.reasons.append(str(e))
                _retreat(arm, set)
        arm.follow.go(arm.home, set.speed)
    except (Tripped, Locked) as e:
        out.stopped = str(e)
        arm.hand.safe()                                   # needles in first, then hold still
        arm.follow.servos.stop()
    except BaseException:                                 # a fault in the program, or Ctrl+C
        arm.hand.safe()
        arm.follow.servos.stop()
        raise
    return out


def _solve(arm: Arm, *at) -> np.ndarray:
    try:
        return np.asarray(arm.kinematics.solve(*at), float)
    except ValueError as e:
        raise Failed(f"out of reach: {e}") from None


def _try(arm: Arm, x, y, yaw, turn, set: Settings) -> None:
    f = arm.follow
    f.go(_solve(arm, x, y, set.above, yaw), set.speed)
    arm.hand.ready()                                      # needles: in, and the foot sensor must read "up"
    _line(arm, x, y, yaw, set.above, set.aim_at, 3 * set.down, set)
    x, y, yaw = _aim(arm, x, y, yaw, turn, set)
    height = _down(arm, x, y, yaw, set)
    arm.hand.grab()
    f.hold(set.grab_time, freeze=True)
    _line(arm, x, y, yaw, height, set.above, 3 * set.down, set)
    if arm.holds() is False:
        raise Failed("nothing in the hand")
    for q in arm.drop:
        f.go(q, set.speed)
    f.arrive()
    lost = arm.holds() is False
    arm.hand.let_go()
    f.hold(set.grab_time)
    for q in arm.drop[-2::-1]:
        f.go(q, set.speed)
    if lost:
        raise Lost("butt lost on the way to the tin")


def _aim(arm: Arm, x, y, yaw, turn, set: Settings):
    for _ in range(set.aims):
        arm.follow.arrive()
        better = arm.aim(x, y, yaw)
        if better is None:
            raise Failed("butt not seen from above")
        bx, by, byaw = better
        byaw = yaw + (byaw + turn - yaw + np.pi / 2) % np.pi - np.pi / 2      # the butt looks the same after half a turn
        if np.hypot(bx - x, by - y) < set.close:
            return x, y, yaw
        x, y, yaw = bx, by, byaw
        arm.follow.go(_solve(arm, x, y, set.aim_at, yaw), set.speed / 2)
    arm.follow.arrive()
    return x, y, yaw


def _down(arm: Arm, x, y, yaw, set: Settings) -> float:
    """Straight down until the foot stands on the ground. Nothing moves sideways after the first touch."""
    f, h = arm.follow, set.aim_at
    while not (t := arm.foot.travel()) >= set.press:
        if np.isnan(t):
            raise Locked("the foot sensor gives no reading")
        if h <= set.deepest:
            raise Failed("no ground felt")
        touching = t >= set.touch
        h -= (set.down / 4 if h < .005 or touching else set.down) * f.dt       # slowly where the ground is expected
        f.step(_solve(arm, x, y, h, yaw), freeze=touching)
    return h


def _line(arm: Arm, x, y, yaw, start, end, speed, set: Settings) -> None:
    n = max(int(abs(end - start) / speed / arm.follow.dt), 1)
    for h in np.linspace(start, end, n + 1)[1:]:
        arm.follow.step(_solve(arm, x, y, h, yaw))


def _retreat(arm: Arm, set: Settings) -> None:
    """Needles in, then up and away."""
    arm.hand.safe()
    arm.follow.hold(.3, freeze=True)
    arm.follow.go(arm.drop[0], set.speed)
