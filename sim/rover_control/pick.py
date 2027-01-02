"""Picks up one butt: approach, aim, down until the foot feels the ground, grab, lift, check, drop. Tries again from another side.

Knows nothing about the servo bus, the camera or the simulation. They come in through `Arm`.
"""
from __future__ import annotations

from dataclasses import dataclass, field, replace
from typing import Callable, Protocol

import numpy as np

from .follow import Follower
from .ground import Ground, Raised
from .hand import Foot, Locked
from .servos import Tripped


class Kinematics(Protocol):
    """The same as in rover_vision.pick. Tool straight down, x and y in the arm's ground frame."""
    def solve(self, x: float, y: float, height: float, yaw: float) -> np.ndarray: ...
    def forward(self, q: np.ndarray) -> tuple[float, float, float, float]: ...


@dataclass
class Arm:
    follow: Follower
    kinematics: Kinematics
    hand: object                                          # Tweezer or Needles
    foot: Foot
    aim: Callable[[float, float, float], tuple | None]    # commanded x, y, yaw at aiming height -> better ones, or None: not seen
    holds: Callable[[], bool | None]                      # does the tip camera see a butt in the hand? None: can't tell
    drop: list                                            # joint poses: on the way, then over the tin
    home: np.ndarray | None = None                        # None: stay at drop[0], ready for the next butt
    ground: Ground | None = None                          # remembers felt heights from pick to pick. Use one, and share it with TipEye
    by_joints: bool = False                               # True: aim already goes by the joint readings, as TipEye does
    begin: Callable[[], None] | None = None               # called before each try: what aim knew about the butt no longer counts
    again: Callable[[float, float, float], None] | None = None      # second look after Unsure, from x, y and roll angle. Raises NotAButt


@dataclass(frozen=True)
class Settings:
    above: float = .06                   # m, height of the way to and from the butt
    lift: float = .05                    # m, where to check that the hand holds something
    aim_at: float = .025                 # m, where the tip camera looks
    aims: int = 5                        # looks at most
    close: float = .0015                 # m, good enough
    still: float = np.radians(.5)        # most movement in 0.1 s while the camera looks
    skew: float = np.inf                 # rad: turn and look again if the heading is off by more. Only over cracks
    trust: float = .004                  # m: after a smaller correction, go down without another look
    speed: float = 1.2                   # rad/s, limit of every joint. BusServos must allow it
    hand_speed: float = .25              # m/s. Slow, for the first runs on real hardware. FAST lifts it
    hurry: float = 6.0                   # rad/s2
    gentle: float = 3.0                  # rad/s2, while it carries something
    down: float = .08                    # m/s
    pause: float = .014                  # m: settle here before touching. On the way down the elbow crosses its dead band, 5-10 mm at the tip
    firm: float = .2                     # Follower's gain on the way down
    feel: float = .02                    # m/s, where the ground is expected
    up: float = .15                      # m/s
    deepest: float = -.020               # m: below the expected ground, the search for the ground ends
    near: float = .010                   # m, height of the last look over a crack
    creep: float = .008                  # m/s, from there into the crack. Faster, the joints lag and the tip swings out by 5 mm
    fine: float = .0006                  # m, good enough there
    asides: tuple = (0., .002, -.002)  # m off the crack's middle in each try: a blade may have stood on the butt
    shifts: tuple = (.0015, -.0015, .003, -.003, .0045, -.0045)      # m across the crack, tried in turn when a blade stands on its edge
    hop: float = .005                    # m up before each shift. More than `touch`, for the slide must come free
    slide: float = .02                   # m/s sideways
    edge: float = .012                   # m: ground felt this much higher than a crack's floor, or half its depth, is its edge
    touch: float = .002                  # m of slide travel that counts as on the ground
    press: float = .003                  # m of travel to stand on while grabbing. More than NeedleLock.pressed
    grab_time: float = .5                # s
    open_time: float = .3                # s
    tries: int = 3
    roll: float = np.radians(145)        # the roll joint turns this far either way: for looking from the other side
    turns: tuple = (0., np.pi / 9, -np.pi / 9)           # heading added in each try


FAST = Settings(hand_speed=np.inf)       # only the joint limits count: the hand moves at up to about 0.6 m/s


@dataclass
class Report:
    picked: bool = False
    tries: int = 0
    reasons: list[str] = field(default_factory=list)      # why each try failed
    stopped: str = ""                                     # not empty: a limit or the needle lock stopped the arm
    seconds: dict[str, float] = field(default_factory=dict)        # in each phase, all tries together


class Failed(Exception):
    """This try failed. Another may work."""


class NotAButt(Exception):
    """The tip camera says so. Leave it."""


class Unsure(Exception):
    """`Arm.aim` can't tell whether it is a butt and wants to see it from the other side, with `Arm.again`."""


class Lost(Exception):
    """The butt fell on the way, so it is no longer where it was. The body camera must look again."""


def pick(arm: Arm, x: float, y: float, yaw: float, set: Settings = Settings(), low: float = 0.0, gap: float | None = None) -> Report:
    """x, y, yaw: where the body camera saw the butt. low: how high it lies against the ground [m], negative in a crack.
    gap: width of the crack it lies in [m], along yaw."""
    out = Report(seconds=arm.follow.spent)
    arm.follow.spent.clear()
    known = arm.ground.at(x, y) if arm.ground else 0.0
    arm = replace(arm, kinematics=Raised(arm.kinematics, known))
    try:
        arm.hand.fit(gap)
        for turn, aside in [(t, 0.0) for t in set.turns[:set.tries]] if gap is None else [(0.0, a) for a in set.asides[:set.tries]]:
            out.tries += 1
            try:
                _try(arm, x, y, yaw + turn, turn, set, low, None if gap is None else aside)
                out.picked = True
                break
            except Lost as e:
                out.reasons.append(str(e))
                break
            except NotAButt as e:
                out.reasons.append(str(e))
                _retreat(arm, set)
                break
            except Failed as e:
                out.reasons.append(str(e))
                _retreat(arm, set)
        arm.follow.phase = "home"
        if arm.home is not None:
            arm.follow.go(arm.home, **_pace(arm, set))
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


def _pace(arm: Arm, set: Settings) -> dict:
    return dict(speed=set.speed, hurry=set.hurry, hand=lambda q: np.array(arm.kinematics.forward(q)[:3]), hand_speed=set.hand_speed)


def _try(arm: Arm, x, y, yaw, turn, set: Settings, low: float, aside: float | None) -> None:
    f = arm.follow
    f.phase = "go there"
    arm.hand.ready()                                      # needles: in, and the foot sensor must read "up"
    f.go(_solve(arm, x, y, set.above, yaw), _solve(arm, x, y, set.aim_at, yaw), **_pace(arm, set))
    f.phase = "aim"
    if arm.begin:
        arm.begin()
    x, y, yaw = _aim(arm, x, y, yaw, turn, set)
    if aside is not None:                                 # over a crack: look again from close above, for less than a millimetre
        _line(arm, x, y, yaw, set.aim_at, set.near, set.down, set)
        set = replace(set, aim_at=set.near, skew=np.radians(4), trust=set.fine, close=set.fine, aims=8, pause=set.near, down=set.creep, feel=set.creep)
        x, y, yaw = _aim(arm, x, y, yaw, turn, set)
        x, y = x - aside * np.sin(yaw), y + aside * np.cos(yaw)
    f.phase = "feel for the ground"
    height = _down(arm, x, y, yaw, set, low) if arm.hand.feels else _lower(arm, x, y, yaw, set)
    felt = arm.kinematics.forward(f.seen)[2] + arm.foot.travel() - arm.hand.foot if arm.hand.feels else None
    f.phase = "grab"
    if arm.hand.feels:
        arm.hand.grab()
        f.hold(set.grab_time, freeze=True)
    else:
        height = _gather(arm, x, y, yaw, height)
    f.phase = "lift"
    _line(arm, x, y, yaw, height, set.lift, set.up, set)
    if arm.holds() is False:
        raise Failed("nothing in the hand")
    if arm.ground is not None and felt is not None and not low:       # only now: the foot may have stood on the butt
        arm.ground.felt(x, y, felt + arm.kinematics.height)
    f.phase = "carry"
    f.go(_solve(arm, x, y, set.above, yaw), *arm.drop, **_pace(arm, set) | dict(hurry=set.gentle))
    f.arrive(within=np.radians(3), still=np.radians(1), most=1.0)
    lost = arm.holds() is False
    f.phase = "let go"
    arm.hand.let_go()
    f.hold(set.open_time)
    f.phase = "home"
    f.go(*arm.drop[-2::-1], **_pace(arm, set))
    if lost:
        raise Lost("butt lost on the way to the tin")


def _aim(arm: Arm, x, y, yaw, turn, set: Settings):
    """Look, correct, and look again until the correction is small enough to trust. The arm need not have arrived for a look, only be
    slow: the joint readings tell how far it still has to go."""
    f = arm.follow
    for _ in range(set.aims):
        f.arrive(within=np.radians(4), still=set.still)
        better = _look(arm, x, y, yaw, set)
        if better is None:
            raise Failed("butt not seen from above")
        bx, by, byaw = better
        dx, dy, dyaw = (0, 0, 0) if arm.by_joints else _ahead(arm, x, y, yaw, set.aim_at)
        bx, by, byaw = bx - dx, by - dy, byaw - dyaw
        byaw = yaw + (byaw + turn - yaw + np.pi / 2) % np.pi - np.pi / 2      # the butt looks the same after half a turn
        step = np.hypot(bx - x, by - y)
        skew = abs(byaw - yaw) > set.skew
        if step > set.close or skew:
            x, y, yaw = bx, by, byaw
            f.go(_solve(arm, x, y, set.aim_at, yaw), **_pace(arm, set))
        if step < set.trust and not skew:
            break
    f.arrive()
    return x, y, yaw


def _look(arm: Arm, x, y, yaw, set: Settings):
    """One look, and if need be a second one from the other side, as far as the roll joint turns, to be sure that it is a butt."""
    try:
        return arm.aim(x, y, yaw)
    except Unsure:
        f, here = arm.follow, _solve(arm, x, y, set.aim_at, yaw)
        other = here.copy()
        other[-1] -= np.copysign(min(np.pi, set.roll + abs(here[-1])), here[-1])
        f.go(other, **_pace(arm, set))
        f.arrive(within=np.radians(4), still=set.still)
        arm.again(x, y, other[-1])
        f.go(here, **_pace(arm, set))
        f.arrive(within=np.radians(4), still=set.still)
        return arm.aim(x, y, yaw)


def _ahead(arm: Arm, x, y, yaw, height) -> np.ndarray:
    """x, y, yaw still to go from where the joints are now, to first order."""
    at, d = np.array([x, y, yaw]), .005
    q = _solve(arm, x, y, height, yaw)
    slope = np.array([(_solve(arm, *(at + s)[:2], height, at[2] + s[2]) - q) / d for s in np.eye(3) * d]).T
    lift = (_solve(arm, x, y, height + d, yaw) - q) / d
    return np.linalg.lstsq(np.column_stack([slope, lift]), q - arm.follow.seen, rcond=None)[0][:3]


def _down(arm: Arm, x, y, yaw, set: Settings, low: float | None = 0.0) -> float:
    """Straight down until the foot stands on the ground. Nothing moves sideways after the first touch, except over a crack: if a blade
    stands on its edge, lift a little, shift across the crack and feel again. low: see pick."""
    f, crack = arm.follow, low is not None and low < 0
    _line(arm, x, y, yaw, set.aim_at, set.pause, set.down, set)
    f.arrive(most=.6)
    h, low = set.pause, low or 0.0
    edge = low + min(set.edge, max(-low / 2, .004))       # ground felt above this is not where the butt lies
    shifts = list(set.shifts) if crack else []
    at = x, y
    tip = lambda: arm.kinematics.forward(f.seen)[2] + arm.foot.travel()  # noqa: E731   where the blades really are: the joints lag behind h
    while not (t := arm.foot.travel()) >= set.press:
        if np.isnan(t):
            raise Locked("the foot sensor gives no reading")
        if h <= low + set.deepest:
            raise Failed("no ground felt")
        touching = t >= set.touch
        if touching and crack and tip() > edge:
            if not shifts:
                raise Failed("stands on the edge of the crack")
            d = shifts.pop(0)
            h += set.hop
            for _ in range(round(.1 / f.dt)):             # off the edge
                f.step(_solve(arm, *at, h, yaw), freeze=True)
            to = x - d * np.sin(yaw), y + d * np.cos(yaw)
            n = max(round(np.hypot(to[0] - at[0], to[1] - at[1]) / set.slide / f.dt), 5)
            for k in range(1, n + 1):
                f.step(_solve(arm, at[0] + (to[0] - at[0]) * k / n, at[1] + (to[1] - at[1]) * k / n, h, yaw), gain=set.firm)
            f.arrive(most=.3)
            at = to
            continue
        h -= (set.feel if h < low + .005 or touching else set.down) * f.dt       # slowly where the ground is expected
        f.step(_solve(arm, *at, h, yaw), freeze=touching, gain=set.firm)
    if crack and tip() > edge:
        raise Failed("stands on the edge of the crack")
    return h


def _lower(arm: Arm, x, y, yaw, set: Settings) -> float:
    """Straight down to the height the hand asks for, without feeling the ground."""
    _line(arm, x, y, yaw, set.aim_at, set.pause, set.down, set)
    arm.follow.arrive(most=.6)
    _line(arm, x, y, yaw, set.pause, arm.hand.height, set.feel * 2, set)
    return arm.hand.height


def _gather(arm: Arm, x, y, yaw, height) -> float:
    """Close the rakes under the item and rise as their wires swing down."""
    f, hand = arm.follow, arm.hand
    n = round(hand.shut_time / f.dt)
    for share in np.linspace(1, 0, n + 1)[1:]:
        hand.grab(share)
        h = height + hand.below(share) - hand.below(1.0)
        f.step(_solve(arm, x, y, h, yaw), freeze=True)
    f.hold(.2, freeze=True)
    return h


def _line(arm: Arm, x, y, yaw, start, end, speed, set: Settings) -> None:
    n = max(int(abs(end - start) / speed / arm.follow.dt), 1)
    for h in np.linspace(start, end, n + 1)[1:]:
        arm.follow.step(_solve(arm, x, y, h, yaw))


def _retreat(arm: Arm, set: Settings) -> None:
    """Needles in, then up and away."""
    arm.follow.phase = "retreat"
    arm.hand.safe()
    arm.follow.hold(.3, freeze=True)
    arm.follow.go(arm.drop[0], **_pace(arm, set))
