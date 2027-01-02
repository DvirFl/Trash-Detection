"""Runs rover_control's pick sequence on the simulated arm, with all its errors. The same code is to drive the real arm."""
from __future__ import annotations

from dataclasses import replace
from types import SimpleNamespace

import mujoco
import numpy as np

from rover_control.follow import Follower
from rover_control.hand import NeedleLock, Needles, Tweezer
from rover_control.pick import Arm, Report, Settings, pick

from . import needle, scenes
from .control import Noise
from .planner import ARMS
from .real_arm import Effects, RealPicker, soften
from .rover import design, ik


AHEAD = np.array([.12, 0, .02])          # m, from the drop point over the tin to the pose in front of it


class SimArm:
    """Servos, foot, jaw and tip camera of one simulated arm."""

    def __init__(self, picker: RealPicker):
        self.p, self.arm = picker, ARMS[picker.arm]
        self.slide = picker.d.joint(f"{picker.tool.name}_float")
        self.needles = isinstance(picker, needle.NeedlePicker)
        self.goal = picker.q.copy()
        self.job = None                                       # what the jaw is doing
        self.looks = 0
        self.bias = picker.rng.normal(0, [.001, .00085])      # the detector's own error, the same in every picture

    # Servos
    def read(self) -> np.ndarray:
        p = self.p
        return p.d.qpos[p.adr] - np.radians(p.fx.read) * np.sin(p.q + p.phase)

    def write(self, q) -> None:
        self.goal = np.array(q, float)

    def stop(self) -> None:
        self.write(self.read())

    def wait(self, seconds: float) -> None:
        """The servos glide from one target to the next, as their own speed setting makes them do."""
        p = self.p
        n = round(seconds / p.m.opt.timestep)
        step = (self.goal - p.q) / n
        for _ in range(n):
            p.q = p.q + step
            if self.job and next(self.job, self) is self:
                self.job = None
            p.apply()
            mujoco.mj_step(p.m, p.d)
            if p.on_step:
                p.on_step(p.d)

    # Foot
    def travel(self) -> float:
        return float(self.slide.qpos[0])

    # Jaw
    def jaw(self, share: float) -> None:
        p, g = self.p, self.p.tool.gripper
        if self.needles and share:
            self.job = p.close(SimpleNamespace(jaw=g.open_cmd))
        elif share:
            p._grip_inertia(False)
            p.d.ctrl[p.jaw] = g.open_cmd
        elif self.needles:
            p.d.ctrl[p.jaw] = g.open_cmd                      # "open" is in
        else:
            self.job = self._shut()

    def _shut(self):
        p = self.p
        p._grip_inertia(True)
        cmd, end = p.d.ctrl[p.jaw], p.tool.gripper.close_cmd       # all the way: the blades bend around the butt
        while cmd > end:
            cmd = max(cmd - .03 * p.m.opt.timestep, end)
            p.d.ctrl[p.jaw] = cmd
            yield

    # Kinematics, with the arm's wrong idea of where things are
    def solve(self, x, y, height, yaw) -> np.ndarray:
        p, a = self.p, self.arm
        turret = np.arctan2(y - a.mount[1], x - a.mount[0])
        z = height - design.BASE_Z + p.plane + p.tool.extension(p.tool.gripper.open_cmd)
        q = ik.solve(a, np.array([x, y, z]), np.pi / 2, (turret - yaw + np.pi / 2) % np.pi - np.pi / 2, p.tool.gripper)
        return np.array([q[n] for n in p.names])

    def spot(self) -> tuple[np.ndarray, float]:
        """Where to grab the butt, and its heading."""
        pos, yaw = self.p.item_pose()[:2]
        if not self.needles:
            return pos[:2], yaw
        x, y = needle.filter_spot(self.p.item)
        c, s = np.cos(yaw), np.sin(yaw)
        return pos[:2] + [c * x - s * y, s * x + c * y], yaw

    # Tip camera
    def aim(self, x, y, yaw):
        p = self.p
        self.looks += 1
        site = p.d.site(p.tool.site)
        way = site.xmat.reshape(3, 3)[:, 0]
        tip = site.xpos + way * (site.xpos[2] - .004) / -way[2]           # where the tool will land if it goes on like this
        at, true = self.spot()
        c, s = np.cos(true), np.sin(true)
        off = at - tip[:2] + [c * self.bias[0] - s * self.bias[1], s * self.bias[0] + c * self.bias[1]] + p.rng.normal(0, .0003, 2)
        return x + off[0], y + off[1], true + p.rng.normal(0, np.radians(3))

    def holds(self):
        """Is the butt between the tips? Stands in for the tip camera."""
        p = self.p
        return bool(np.linalg.norm(p.d.body(p.body).xpos - p.d.site(p.tool.site).xpos) < p.item.length / 2 + .005)


def run(seed: int, scene: str, fx: Effects, tool: str = "tweezer", noise: Noise = Noise(), settings: Settings = Settings(), on_step=None,
        series: bool = True, **params) -> tuple[Report, SimArm]:
    """series: start and end in front of the tin, as between two butts, instead of in the parked pose.
    fx.add_up and the fixes that control the way down are not used: that is rover_control's part."""
    def modify(spec):
        soften(spec, fx)
        if tool == "needles":
            needle.prepare(spec)
    s = scenes.make(scene, seed, stand=True, modify=modify, **(dict(tool=needle.GRIPPER) if tool == "needles" else {}), **params)
    fx = replace(fx, add_up=False)
    p = needle.NeedlePicker(s, fx, noise, on_step=on_step) if tool == "needles" else RealPicker(s, fx, noise, on_step)
    sim = SimArm(p)
    jaw = SimpleNamespace(write=sim.jaw)
    hand = Needles(NeedleLock(jaw, sim)) if tool == "needles" else Tweezer(jaw)
    tips = np.array(design.drop(sim.arm, p.bin))
    over = ik.solve(sim.arm, tips, tool=p.tool.gripper)
    front = ik.solve(sim.arm, tips + AHEAD, tool=p.tool.gripper)          # clear of the tin's front wall
    pose = lambda d: np.array([d[n] for n in p.names])  # noqa: E731
    arm = Arm(Follower(sim, sim.wait), sim, hand, sim, sim.aim, sim.holds, [pose(front), pose(over)], None if series else p.q.copy())
    if series:
        arm.follow.go(arm.drop[0])
    at, yaw = sim.spot()
    at = at + p.calib + p.rng.normal(0, noise.xy, 2)
    return pick(arm, *at, yaw + p.rng.normal(0, noise.yaw), settings), sim


def _case(a):
    from . import budget
    from .origin import origin
    tool, arm, seed = a
    r, sim = run(seed, "pavers", budget.CASES[arm], tool, budget.MAST)
    return dict(tool=tool, arm=arm, seed=seed, binned=bool(sim.p.in_bin()), time=round(sum(r.seconds.values()), 1), **(vars(r) | dict(seconds={k: round(v, 2) for k, v in r.seconds.items()})),
                **origin(budget.CASES[arm], "pavers"))


CASES = ("field arm", "no cords, one elbow", "no cords, one elbow, shoulder play open")


def main(n=100, first=5000, out="results/real_arm_code.jsonl"):
    """The real arm's code on n butts, with both tools, on the full and the cheaper arm."""
    import json
    import os
    if os.environ.get("ROVER_ARM") != "field":
        raise SystemExit("Set ROVER_ARM=field. Without it the stronger v1.1 arm is simulated, not the printed one")
    from concurrent.futures import ProcessPoolExecutor
    todo = [(t, c, k) for t in ("tweezer", "needles") for c in CASES for k in range(first, first + n)]
    with ProcessPoolExecutor() as pool:
        rows = list(pool.map(_case, todo))
    with open(out, "w") as f:
        f.writelines(json.dumps(r) + "\n" for r in rows)
    for t, c, _ in todo[::n]:
        x = [r for r in rows if (r["tool"], r["arm"]) == (t, c)]
        print(f"{t}, {c}: first try {sum(r['binned'] and r['tries'] == 1 for r in x)}, within 3 {sum(r['binned'] for r in x)} of {n}, "
              f"wrong reports {sum(r['binned'] != r['picked'] for r in x)}, mean {np.mean([r['time'] for r in x]):.1f} s")


if __name__ == "__main__":
    main()
