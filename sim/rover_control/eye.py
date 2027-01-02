"""The tip camera as `Arm.aim`: the vision thread's picker in its one-look mode, which averages a few pictures and says where the butt is.

Needs the package `rover_vision` with `pick.py`. Nothing here moves the arm: the pick sequence does that.
"""
from __future__ import annotations

import time
from dataclasses import replace
from typing import Callable

import numpy as np

from .follow import Follower
from .ground import Ground
from .pick import NotAButt, Settings, Unsure

LOOK, SEARCH = .040, .020      # m: look height and how far off the butt may be; best of 25 to 80 mm and 15 to 25 mm in rendered pictures


def looking(settings: Settings, height: float = LOOK) -> Settings:
    """The pick settings for a real tip camera: look from `height` and come in 20 mm above it."""
    return replace(settings, aim_at=height, above=max(settings.above, height + .02))


class _Side:
    """Kinematics that choose, of the two ways to lay the hand along a heading, the one nearer to this roll angle."""

    def __init__(self, kinematics, roll: float):
        self.inner, self.roll, self.forward = kinematics, roll, kinematics.forward

    def solve(self, *at):
        q = np.array(self.inner.solve(*at), float)
        q[-1] += np.pi * np.round((self.roll - q[-1]) / np.pi)
        return q


class TipEye:
    """Use its `aim` as Arm.aim, with Arm.by_joints=True.

    camera: rover_vision.servo.HandCamera, calibrated. kinematics: with solve and forward, as rover_vision.pick.ArmKinematics.
    take() -> newest picture and when it was taken, by `clock`, without waiting for a new one.
    """

    def __init__(self, camera, kinematics, take: Callable[[], tuple[np.ndarray, float]], follow: Follower, looks: int = 3,
                 clock: Callable[[], float] = time.monotonic, patience: float = 2.0, height: float = LOOK, search: float = SEARCH, ground: Ground | None = None,
                 check: Callable | None = None, **settings):
        """patience: s without a usable picture before it gives up. height: the same as the pick's Settings.aim_at.
        ground: the same as Arm.ground, so that it looks from the height felt before. check: a rover_vision.butt_check.ButtCheck. Then use
        `begin` and `again` as Arm.begin and Arm.again. settings: for rover_vision.pick.Settings."""
        from rover_vision.pick import Picker, State
        from rover_vision.pick import Settings as Looks
        self.take, self.follow, self.clock, self.patience, self.arm = take, follow, clock, patience, kinematics
        self.gave_up, self.set = State.GAVE_UP, Looks(looks=looks, height=height, search=search, controller=True, **settings)
        self.picker = lambda start, arm=kinematics, **how: Picker(camera, arm, start, self.set, **how)
        self.check, self.sure, self.score = check, False, None
        self.ground = ground
        self.why = ""                                     # why the last look found nothing

    def begin(self) -> None:
        self.sure = False

    def aim(self, x: float, y: float, yaw: float) -> tuple[float, float, float] | None:
        got = self._run(self.picker((x, y, yaw), check=None if self.sure else self.check), x, y)
        if got is not None:
            self.sure = True
        return got

    def again(self, x: float, y: float, roll: float) -> None:
        side = _Side(self.arm, roll)
        yaw = self.arm.forward([*side.solve(x, y, self.set.height, 0.0)[:-1], roll])[3]
        if self._run(self.picker((x, y, yaw), side, check=self.check, before=self.score), x, y) is None:
            raise NotAButt("not a butt")                  # not found from the other side
        self.sure = True

    def _run(self, picker, x: float, y: float) -> tuple[float, float, float] | None:
        begin, last, joints = self.clock(), -np.inf, []
        if self.ground:
            picker.floor = self.ground.at(x, y)
        while (now := self.clock()) - begin < self.patience:
            self.follow.hold(self.follow.dt)              # the arm keeps correcting itself meanwhile
            joints.append((now, self.follow.seen))        # read at the start of that step
            image, taken = self.take()
            if taken <= last or taken < begin:            # the same picture again, or one from before the arm came to rest
                continue
            last = taken
            step = picker.step(image, min(joints, key=lambda j: abs(j[0] - taken))[1], taken, self.clock())
            if step.state == self.gave_up:
                self.why, self.score = step.reason, picker.score
                if step.reason == "not a butt":
                    raise NotAButt(step.reason)
                if step.reason == "not sure that it is a butt":
                    raise Unsure(step.reason)
                return None
            if picker.goal is not None:
                gx, gy, _, head = self.arm.forward(picker.goal)
                return float(gx), float(gy), float(head)
        self.why = "no usable picture in time"
        return None
