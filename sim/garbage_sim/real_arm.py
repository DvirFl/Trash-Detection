"""One arm as it would be built: play, bending, servos that give way, wrong joint readings and wrong calibration.

Every error is fixed for a trial, as it is for a real arm on one day, and the controller does not know it.
"""
from __future__ import annotations

import csv
import os
from concurrent.futures import ProcessPoolExecutor
from dataclasses import dataclass, replace
from math import inf, radians
from pathlib import Path

import mujoco
import numpy as np

from . import scenes
from .control import HOVER, Noise, Picker
from .planner import Planner, joints
from .rover import arms_version, design
from .trials import wilson

AXES = {"turret": (0, 0, 1), "upper": (0, 1, 0), "fore": (0, 1, 0), "wrist": (0, 1, 0), "roll": (1, 0, 0)}


@dataclass(frozen=True)
class Effects:
    play: float = 0.0          # deg of free movement after the gears of each joint, which its sensor does not see
    bend: float = inf          # N m/rad: stiffness of the structure at each joint
    servo: float = inf         # N m/rad per servo: how stiffly it holds its position. inf: weight fully compensated
    read: float = 0.0          # deg: amplitude of each joint's reading error, which varies once per turn
    calib: float = 0.0         # m: horizontal error between camera and arm, direction random
    plane: float = 0.0         # m: height error of the flat ground plane, up or down. > 0: the planner sees no stones
    tip_camera: bool = False   # measure and correct the aim HOVER above the item
    press: float = 0.0         # m: aim this much lower than planned; the tweezer's spring takes up to 12 mm
    tip_error: float = .001    # m: standard deviation of that measurement per axis


def soften(spec: mujoco.MjSpec, fx: Effects, arm: str = "fl") -> None:
    """Extra passive joints behind each servo for play and bending."""
    for j, axis in AXES.items():
        body = spec.body(f"{arm}_{j}")
        if fx.play:
            half = radians(fx.play) / 2
            body.add_joint(name=f"{arm}_{j}_play", axis=axis, range=[-half, half], limited=True, armature=.003,
                           damping=.05, frictionloss=.02, solref_limit=[.004, 1])
        if fx.bend < inf:
            body.add_joint(name=f"{arm}_{j}_bend", axis=axis, stiffness=fx.bend, armature=.003, damping=.002 * fx.bend)


class FlatPlanner(Planner):
    """Sees only a flat plane: nothing on the ground can change its choice of grasp."""

    def _penetration(self, arm, tool) -> float:
        return 0.0


class RealPicker(Picker):
    def __init__(self, scene, fx: Effects, noise: Noise = Noise(), on_step=None):
        super().__init__(scene, replace(noise, z=0.0), None, on_step=on_step)
        rng = np.random.default_rng([scene.seed, 99])
        self.fx = fx
        self.phase = rng.uniform(0, 2 * np.pi, len(self.names))
        a = rng.uniform(0, 2 * np.pi)
        self.calib = fx.calib * np.array([np.cos(a), np.sin(a)])
        self.plane = fx.plane * rng.choice([-1, 1])
        if fx.plane:
            self.planner = FlatPlanner(scene.model)
        if fx.servo < inf:
            count = [l.servo.count for l in design.BY_NAME[self.arm].links]
            self.kp = self.kp * 0 + fx.servo * np.array(count)
            self.m.actuator_gainprm[self.act, 0], self.m.actuator_biasprm[self.act, 1] = self.kp, -self.kp
        self.aim: list[float] = []              # m, sideways error of the tip, predicted from the last stop
        self.high: list[float] = []             # m, how much higher than planned the tip will stop

    def apply(self) -> None:
        if self.fx.servo == inf:
            super().apply()
        else:
            self.d.ctrl[self.act] = self.q
        self.d.ctrl[self.act] += radians(self.fx.read) * np.sin(self.q + self.phase)

    def perceive(self, noise: Noise):
        pos, yaw, pos_b, yaw_b = super().perceive(noise)
        pos[:2] += self.calib
        pos_b = pos_b + [*self.calib, 0]
        if self.fx.plane:
            pos_b[2] = -self.d.body("base_link").xpos[2] + self.plane
        return pos, yaw, pos_b, yaw_b

    def _miss(self, g, rel, back: float) -> np.ndarray:
        """Where the tip will touch down, minus where it should, if it goes straight on from `back`."""
        site, tool = self.d.site(self.tool.site), self.tool
        touch = site.xpos + site.xmat.reshape(3, 3)[:, 0] * (tool.extension(g.jaw) - tool.press + back)
        pos = self.item_pose()[0]
        bottom = pos[2] - self.item.height / 2
        return np.array([*((touch - pos)[:2] - rel), touch[2] - (bottom - tool.press)])

    def refine(self, g, pos_b, yaw_b):
        rel = (g.pos - pos_b)[:2]
        g = replace(g, pos=g.pos - [0, 0, self.fx.press])
        if self.fx.tip_camera:
            turn = self.item_pose()[1] + self.rng.normal(0, radians(3)) - yaw_b
            turn = (turn + np.pi / 2) % np.pi - np.pi / 2
            c, s = np.cos(turn), np.sin(turn)
            rel = np.array([[c, -s], [s, c]]) @ rel
            g = replace(g, heading=g.heading + turn)
            for _ in range(2):
                yield from self.hold(.2)
                e = self._miss(g, rel, HOVER)[:2] + self.rng.normal(0, self.fx.tip_error, 2)
                g = replace(g, pos=g.pos - [*e, 0])
                yield from self.move(joints(g, HOVER), speed=.3)
        yield from self.hold(.15)
        x, y, z = self._miss(g, rel, HOVER)
        self.aim.append(float(np.hypot(x, y)))
        self.high.append(float(z))
        return g


def trial(seed: int, scene: str, fx: Effects, attempts: int = 3, **params) -> dict:
    s = scenes.make(scene, seed, stand=True, modify=lambda spec: soften(spec, fx), **params)
    p = RealPicker(s, fx)
    r = p.run(attempts)
    bad = bool(s.data.warning[mujoco.mjtWarning.mjWARN_BADQACC].number)
    return dict(scene=scene, seed=seed, kind=s.item.kind, success=r.success, attempts=r.attempts, reason=r.reason,
                time=round(r.time, 2), aim_mm=round(1000 * p.aim[0], 2) if p.aim else None,
                high_mm=round(1000 * p.high[0], 2) if p.high else None, diverged=bad, **s.info)


# My guess of a hobby-servo arm as first built, until the bench test gives real figures.
LIKELY = Effects(play=.5, bend=500., servo=300., read=.25, calib=.004, plane=.004)
LEVELS = {"play": (.3, .5, 1.0), "bend": (1000., 500., 250.), "servo": (600., 300., 150.), "read": (.1, .25, .5),
          "calib": (.002, .004, .006), "plane": (.003, .005)}


def scaled(k: float, fx: Effects = LIKELY) -> Effects:
    """All errors k times as large, so stiffness k times lower."""
    return replace(fx, play=fx.play * k, read=fx.read * k, calib=fx.calib * k, plane=fx.plane * k, bend=fx.bend / k,
                   servo=fx.servo / k)


def cases() -> dict[str, Effects]:
    fixes = {"": {}, " +tip": dict(tip_camera=True), " +press": dict(press=.006), " +tip+press": dict(tip_camera=True, press=.006)}
    out = {"none": Effects()}
    out |= {f"{k} {v:g}": Effects(**{k: v}) for k, levels in LEVELS.items() for v in levels}
    out |= {f"without {k}{f}": replace(LIKELY, **{k: getattr(Effects(), k)}, **o) for k in LEVELS for f, o in fixes.items()}
    out |= {f"all x{k:g}{f}": replace(scaled(k), **o) for k in (.25, .5, .75, 1, 1.5, 2) for f, o in fixes.items()}
    out |= {f"{k} {v:g} +tip": Effects(**{k: v}, tip_camera=True) for k, levels in LEVELS.items() for v in levels}
    return out


def _job(a) -> dict:
    case, scene, seed = a
    return dict(case=case, **trial(seed, scene, cases()[case]), arms=arms_version())


def run(n: int, out: Path, scenes_=("sidewalk", "pavers"), first_seed: int = 0) -> list[dict]:
    """n seeds per case and scene, the same seeds for every case."""
    os.environ["OPENBLAS_NUM_THREADS"] = "1"
    jobs = [(c, s, k) for c in cases() for s in scenes_ for k in range(first_seed, first_seed + n)]
    with ProcessPoolExecutor() as pool:
        rows = list(pool.map(_job, jobs, chunksize=8))
    out.parent.mkdir(parents=True, exist_ok=True)
    with out.open("w", newline="") as f:
        w = csv.DictWriter(f, list(dict.fromkeys(k for r in rows for k in r)))
        w.writeheader()
        w.writerows(rows)
    return rows


def show(rows: list[dict]) -> None:
    print(f"{'case':<26}{'scene':<10}{'first try':>18}{'after 3':>9}{'aim mm':>8}{'high mm':>9}")
    for c, s in dict.fromkeys((r["case"], r["scene"]) for r in rows):
        x = [r for r in rows if (r["case"], r["scene"]) == (c, s)]
        k = sum(r["success"] and r["attempts"] == 1 for r in x)
        lo, hi = wilson(k, len(x))
        aim, high = (np.median([r[q] for r in x if r[q] is not None]) for q in ("aim_mm", "high_mm"))
        print(f"{c:<26}{s:<10}{k / len(x):>6.0%} [{lo:>3.0%}, {hi:>4.0%}]{np.mean([r['success'] for r in x]):>8.0%}{aim:>8.1f}{high:>9.1f}")
