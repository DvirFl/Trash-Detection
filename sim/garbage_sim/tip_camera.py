"""Renders what the tip camera sees, so that rover_control.eye can be tried with the vision thread's code. Not photorealistic."""
from __future__ import annotations

from collections import deque

import mujoco
import numpy as np

NAME = "tip_eye"
WIDTH, HEIGHT, F = 960, 540, 739.0       # px: half the resolution of the 1920 x 1080 camera in rover_vision's figures
LENS, TILT = np.array([-.045, 0, .100]), np.radians(24)        # from the closed tips, in the hand's frame: ahead, left, up the tool


def add(spec: mujoco.MjSpec) -> None:
    spec.worldbody.add_camera(name=NAME, fovy=float(np.degrees(2 * np.arctan(HEIGHT / 2 / F))))
    spec.visual.global_.offwidth, spec.visual.global_.offheight = max(WIDTH, 1280), max(HEIGHT, 960)


class TipCamera:
    """fps and delay as of a USB camera. off: how far the real mounting is from what the software believes (m, rad)."""

    def __init__(self, sim, fps: float = 15., delay: float = .1, off: tuple[float, float] = (.0005, np.radians(.3))):
        self.sim, self.every, self.delay = sim, 1 / fps, delay
        p = sim.p
        self.r, self.id = mujoco.Renderer(p.m, HEIGHT, WIDTH), p.m.camera(NAME).id
        s, c = np.sin(TILT), np.cos(TILT)
        axes = np.array([[0, -c, s], [-1, 0, 0], [0, -s, -c]])                    # right, down, forward, as in HandCamera
        small = p.rng.normal(0, off[1], 3)
        turn = np.zeros(9)
        mujoco.mju_quat2Mat(turn, np.array([1, *small / 2]) / np.linalg.norm([1, *small / 2]))
        self.axes = turn.reshape(3, 3) @ axes @ np.diag([1, -1, -1])              # MuJoCo looks along -z, with y up
        self.lens = LENS + p.rng.normal(0, off[0], 3)
        self.roll = p.d.body(p.m.body(p.m.body(p.m.site(p.tool.site).bodyid[0]).parentid[0]).name)      # does not slide with the tips
        site = p.d.site(p.tool.site)
        self.grip = self.roll.xmat.reshape(3, 3).T @ (site.xpos - self.roll.xpos)
        self.site = self.roll.xmat.reshape(3, 3).T @ site.xmat.reshape(3, 3)
        self.look = mujoco.MjvOption()
        self.look.sitegroup[:] = 0                                                # no markers in the picture
        self.old, self.next = deque(maxlen=20), 0.0

    def shoot(self) -> np.ndarray:
        p, R = self.sim.p, self.roll.xmat.reshape(3, 3)
        tips, down = self.roll.xpos + R @ self.grip, (R @ self.site)[:, 0]
        yaw = self.sim.forward(self.sim.joints())[3]
        ahead = np.array([np.cos(yaw), np.sin(yaw), 0])
        ahead = ahead - ahead @ down * down
        ahead /= np.linalg.norm(ahead)
        hand = np.column_stack([ahead, np.cross(-down, ahead), -down])
        p.d.cam_xpos[self.id], p.d.cam_xmat[self.id] = tips + hand @ self.lens, (hand @ self.axes).ravel()
        self.r.update_scene(p.d, NAME, self.look)
        return self.r.render()[..., ::-1].copy()                                  # BGR, as OpenCV has it

    def close(self) -> None:
        """Frees most of the graphics memory. Use `max_tasks_per_child` in a pool all the same: some of it stays."""
        self.r.close()

    def take(self) -> tuple[np.ndarray, float]:
        """The newest picture that has arrived by now."""
        now = self.sim.p.d.time
        if now >= self.next:
            self.old.append((self.shoot(), now))
            self.next = now + self.every
        ready = [o for o in self.old if o[1] <= now - self.delay]
        return ready[-1] if ready else (self.old[0][0], -np.inf)
