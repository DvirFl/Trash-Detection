"""Runs rover_control's pick sequence on the simulated arm, with all its errors. The same code is to drive the real arm."""
from __future__ import annotations

from functools import cache
from dataclasses import replace
from types import SimpleNamespace

import mujoco
import numpy as np

from rover_control.follow import Follower
from rover_control.hand import NeedleLock, Needles, Tweezer
from rover_control.eye import TipEye
from rover_control.ground import Ground
from rover_control.pick import FAST, Arm, Report, Settings, pick

from . import needle, scenes, tip_camera
from .control import Noise
from .planner import ARMS
from .real_arm import Effects, RealPicker, soften
from .rover import design, ik


CRACK = {                                # m, error of a crack's measured depth (shift, standard deviation) and width. The vision thread's estimates, untested
    "two looks": (0.0, .0015, .001),     # the tip camera looks from two places 20 mm apart
    "body camera": (.003, .005, .001),   # blends the ground around it, so it sees cracks too shallow. Too good for cracks under 20 mm
    "unknown": (None, None, .001),       # only the width is known
}
AHEAD = np.array([.12, 0, .02])          # m, from the drop point over the tin to the pose in front of it


class SimArm:
    """Servos, foot, jaw and tip camera of one simulated arm."""

    def __init__(self, picker: RealPicker):
        self.p, self.arm = picker, ARMS[picker.arm]
        self.turn = np.pi / 2 - picker.tool.heading_offset     # the rake closes along its heading, the other hands across it
        self.needles = isinstance(picker, needle.NeedlePicker)
        self.goal = picker.q.copy()
        self.job = None                                       # what the jaw is doing
        self.looks = 0
        self.sent = ""                                        # kind of the look-alike that the arm was sent to
        self.debris = {}                                      # body name -> what looks like trash but isn't
        self.crack = self.gap = None                          # set for a butt in a crack
        self.bias = picker.rng.normal(0, [.001, .00085])      # the detector's own error, the same in every picture

    def wrong(self) -> list[str]:
        """What lies in the tin and isn't trash."""
        return [t.kind for name, t in self.debris.items() if self.p.in_bin(name)]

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
        return float(self.p.d.joint(f"{self.p.tool.name}_float").qpos[0])

    # Jaw
    def jaw(self, share: float) -> None:
        p, g = self.p, self.p.tool.gripper
        if self.needles and share:
            self.job = p.close(SimpleNamespace(jaw=g.open_cmd))
        elif share:
            p._grip_inertia(False)
            p.d.ctrl[p.jaw] = share * g.open_cmd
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
        q = ik.solve(a, np.array([x, y, z]), np.pi / 2, (turret - yaw + self.turn + np.pi / 2) % np.pi - np.pi / 2, p.tool.gripper)
        return np.array([q[n] for n in p.names])

    def joints(self) -> np.ndarray:
        """Where the joints really are."""
        return self.p.d.qpos[self.p.adr]

    def forward(self, q) -> tuple[float, float, float, float]:
        """The opposite of solve. For a tool that points straight down the height is that of the tips."""
        p, a, g = self.p, self.arm, self.p.tool.gripper
        t, u, f, w, roll = q
        r = a.upper * np.cos(u) + a.fore * np.cos(u + f) + a.tool(g) * np.cos(u + f + w)
        z = a.mount[2] + a.h_shoulder - a.upper * np.sin(u) - a.fore * np.sin(u + f) - a.tool(g) * np.sin(u + f + w)
        return a.mount[0] + r * np.cos(t), a.mount[1] + r * np.sin(t), z + design.BASE_Z - p.plane - p.tool.extension(g.open_cmd), t - roll + self.turn

    def spot(self) -> tuple[np.ndarray, float]:
        """Where to grab the butt, and its heading."""
        pos, yaw = self.p.item_pose()[:2]
        if self.crack:                                        # the middle of the crack beside the butt: the jaws sweep it from wall to wall
            c, s = np.cos(self.crack.angle), np.sin(self.crack.angle)
            d = pos[:2] - self.crack.origin
            u, e = float(c * d[0] + s * d[1]), self.p.item.length / 2
            (v0, _, _), (v, self.gap, _), (v1, _, _) = self.crack.at(u - e), self.crack.at(u), self.crack.at(u + e)
            return self.crack.to_world(u, v), self.crack.angle + np.arctan2(v1 - v0, 2 * e)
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
        """Is anything between the tips? Stands in for the tip camera, which here can't tell a butt from a look-alike."""
        p = self.p
        tip = p.d.site(p.tool.site).xpos
        return any(np.linalg.norm(p.d.body(b).xpos - tip) < size / 2 + .005
                   for b, size in [(p.body, p.item.length), *((n, t.size[0]) for n, t in self.debris.items())])


def run(seed: int, scene: str, fx: Effects, tool: str = "tweezer", noise: Noise = Noise(), settings: Settings = FAST, on_step=None,
        series: bool = True, rendered: bool = False, mount: tip_camera.Mount = tip_camera.Mount(), on_eye=None,
        eye: dict | None = None, depth: str = "two looks", who: int | None = None, ground: Ground | None = None, decoy: str | None = None,
        height: float | None = None, visits: int = 1, check: bool = False, **params) -> tuple[Report, SimArm]:
    """series: start and end in front of the tin, as between two butts, instead of in the parked pose.
    rendered: look with rover_control.eye at rendered pictures, instead of with a made-up camera error. Needs rover_vision.
    eye: settings for that camera code, such as search. depth: how a crack's depth was measured, a key of CRACK.
    who: number of the arm, for several butts with the same one. ground: what that arm remembers from earlier butts.
    decoy: the body camera mistakes a look-alike of this kind, or "nothing", for a butt and sends the arm there. Street only.
    height: m, how wrong this arm is about the ground here. visits: how often the body camera sends the arm, each time for up to three tries.
    check: the tip camera also checks that the thing is a butt, with rover_vision.butt_check.
    fx.add_up and the fixes that control the way down are not used: that is rover_control's part."""
    def modify(spec):
        soften(spec, fx)
        if tool == "needles":
            needle.prepare(spec)
        if rendered:
            tip_camera.add(spec, tool == "needles", mount)
    s = scenes.make(scene, seed, stand=True, modify=modify, **(dict(tool=needle.GRIPPER) if tool == "needles" else {}), **({"decoy": decoy} if decoy else {}), **params)
    fx = replace(fx, add_up=False)
    p = needle.NeedlePicker(s, fx, noise, on_step=on_step, who=who) if tool == "needles" else RealPicker(s, fx, noise, on_step, who)
    if height is not None:
        p.plane = height
    sim = SimArm(p)
    sim.crack, sim.info, sim.debris = None if tool == "needles" else s.crack, s.info, s.debris
    jaw = SimpleNamespace(write=sim.jaw)
    hand = Needles(NeedleLock(jaw, sim)) if tool == "needles" else Tweezer(jaw)
    tips = np.array(design.drop(sim.arm, p.bin))
    over = ik.solve(sim.arm, tips, tool=p.tool.gripper)
    front = ik.solve(sim.arm, tips + AHEAD, tool=p.tool.gripper)          # clear of the tin's front wall
    pose = lambda d: np.array([d[n] for n in p.names])  # noqa: E731
    arm = Arm(Follower(sim, sim.wait), sim, hand, sim, sim.aim, sim.holds, [pose(front), pose(over)], None if series else p.q.copy(), ground=ground)
    if rendered:
        camera = tip_camera.TipCamera(sim, mount)
        sim.eye = TipEye(mount.nominal(tool == "needles"), sim, camera.take, arm.follow, clock=lambda: p.d.time, height=settings.aim_at, ground=ground,
                         check=_butt_check() if check else None,
                         **{"part": "filter" if tool == "needles" else "middle"} | (eye or {}))
        if on_eye:
            on_eye(sim.eye)
        arm.aim, arm.by_joints, arm.begin, arm.again = sim.eye.aim, True, sim.eye.begin, sim.eye.again
    if series:
        arm.follow.go(arm.drop[0])
    at, yaw = sim.spot()
    if decoy:
        sim.sent, at, yaw = decoy, np.array(s.info["spot"]), 0.0
        if decoy != "nothing":
            at, yaw = p.d.body("debris_0").xpos[:2].copy(), float(np.arctan2(*p.d.body("debris_0").xmat[[3, 0]]))
    at = at + p.calib + p.rng.normal(0, noise.xy, 2)
    try:
        low, gap = 0.0, None
        if "crack_depth" in s.info:                           # what the cameras measure of the crack
            shift, sd, wide = CRACK[depth]
            low = -.015 if sd is None else float(np.clip(-s.info["crack_depth"] + p.rng.normal(shift, sd), -.045, -.003))
            gap = float((sim.gap or s.info["crack_width"]) + p.rng.normal(0, wide))
            if rendered:
                sim.eye.floor = low
        r = pick(arm, *at, yaw + p.rng.normal(0, noise.yaw), settings, low, gap)
        for _ in range(visits - 1):
            if r.picked or r.stopped or decoy or r.reasons[-1:] == ["not a butt"]:
                break
            spent, (at, yaw) = dict(r.seconds), sim.spot()    # the body camera looks where the butt lies now
            more = pick(arm, *(at + p.calib + p.rng.normal(0, noise.xy, 2)), yaw + p.rng.normal(0, noise.yaw), settings, low, gap)
            more.seconds = {k: spent.get(k, 0) + more.seconds.get(k, 0) for k in {**spent, **more.seconds}}
            more.tries, more.reasons, r = r.tries + more.tries, r.reasons + more.reasons, more
        return r, sim
    finally:
        if rendered:
            camera.close()


@cache
def _butt_check():
    from rover_vision.butt_check import ButtCheck
    return ButtCheck()


def _case(a) -> dict:
    from . import budget
    from .origin import origin
    tool, arm, seed, ground, eye, pace = a
    r, sim = run(seed, ground, budget.CASES[arm], tool, budget.MAST, FAST if pace == "fast" else Settings(), rendered=eye == "rendered")
    return dict(tool=tool, arm=arm, seed=seed, eye=eye, pace=pace, binned=bool(sim.p.in_bin()), time=round(sum(r.seconds.values()), 1),
                **(vars(r) | dict(seconds={k: round(v, 2) for k, v in r.seconds.items()})), **origin(budget.CASES[arm], ground))


CHEAP = "no cords, one elbow"
STUDIES = {                              # name of the result file: butts, (arm, ground, eye, pace) cases
    "real_arm_code": (100, [(a, "pavers", "made up", "fast") for a in ("field arm", CHEAP, CHEAP + ", shoulder play open")]),
    "slow_mode": (50, [(CHEAP, "pavers", "made up", "slow")]),
}


def main(name: str, first: int = 5000) -> None:
    """The real arm's code with both hands. With the camera in the loop: see camera_loop.py."""
    import json
    import os
    from concurrent.futures import ProcessPoolExecutor
    if os.environ.get("ROVER_ARM") != "field":
        raise SystemExit("Set ROVER_ARM=field. Without it the stronger v1.1 arm is simulated, not the printed one")
    n, cases = STUDIES[name]
    todo = [(t, arm, k, *rest) for t in ("tweezer", "needles") for arm, *rest in cases for k in range(first, first + n)]
    with ProcessPoolExecutor(4) as pool, open(f"results/{name}.jsonl", "w") as f:
        for r in pool.map(_case, todo):
            f.write(json.dumps(r) + "\n")
            f.flush()


if __name__ == "__main__":
    import sys
    for study in sys.argv[1:] or ["real_arm_code"]:
        main(study)
