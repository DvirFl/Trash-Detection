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
from .pick import Settings

LOOK, SEARCH = .040, .020      # m: look height and how far off the butt may be; best of 25 to 80 mm and 15 to 25 mm in rendered pictures


def looking(settings: Settings, height: float = LOOK) -> Settings:
    """The pick settings for a real tip camera: look from `height` and come in 20 mm above it."""
    return replace(settings, aim_at=height, above=max(settings.above, height + .02))


class TipEye:
    """Use its `aim` as Arm.aim, with Arm.by_joints=True.

    camera: rover_vision.servo.HandCamera, calibrated. kinematics: with solve and forward, as rover_vision.pick.ArmKinematics.
    take() -> newest picture and when it was taken, by `clock`, without waiting for a new one.
    """

    def __init__(self, camera, kinematics, take: Callable[[], tuple[np.ndarray, float]], follow: Follower, looks: int = 3,
                 clock: Callable[[], float] = time.monotonic, patience: float = 2.0, height: float = LOOK, search: float = SEARCH, ground: Ground | None = None, **settings):
        """patience: s without a usable picture before it gives up. height: the same as the pick's Settings.aim_at.
        ground: the same as Arm.ground, so that it looks from the height felt before. settings: for rover_vision.pick.Settings."""
        from rover_vision.pick import Picker, State
        from rover_vision.pick import Settings as Looks
        self.take, self.follow, self.clock, self.patience, self.arm = take, follow, clock, patience, kinematics
        self.gave_up, self.set = State.GAVE_UP, Looks(looks=looks, height=height, search=search, controller=True, **settings)
        self.picker = lambda start: Picker(camera, kinematics, start, self.set)
        self.ground = ground
        self.why = ""                                     # why the last look found nothing

    def aim(self, x: float, y: float, yaw: float) -> tuple[float, float, float] | None:
        picker, begin, last, joints = self.picker((x, y, yaw)), self.clock(), -np.inf, []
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
                self.why = step.reason
                return None
            if picker.goal is not None:
                gx, gy, _, head = self.arm.forward(picker.goal)
                return float(gx), float(gy), float(head)
        self.why = "no usable picture in time"
        return None
