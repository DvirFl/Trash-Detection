"""Stabbing a butt with two crossed needles instead of gripping it.

MuJoCo has rigid bodies, so nothing is pierced. Real here: where the foot lands, whether the butt rolls or slides away
from it, where each needle ends, and needles that hit the ground. Assumed: a needle goes into the filter without
pushing the butt away, and the butt then stays on if enough of the needles is inside the filter. A hand test with real
butts has to confirm both, and the push and pull forces.
"""
from __future__ import annotations

from dataclasses import dataclass
from math import cos, pi, radians, sin

import mujoco
import numpy as np

from . import needle_hand, scenes
from .control import STANDOFF, Noise
from .litter import FILTER
from .planner import ARMS, Grasp, Planner, joints
from .real_arm import Effects, RealPicker, report, soften
from .rover import design, ik

GRIPPER, WELD = "needle_v", "stabbed"


@dataclass(frozen=True)
class Hold:
    """The butt is held if at least `needles` needles have `inside` metres of their length in the filter, until it is
    pulled with more than `force`."""
    inside: float = .003
    needles: int = 2
    force: float = .2          # N, a guess until real butts are tested


STRICT, LOOSE = Hold(), Hold(needles=1)


def prepare(spec: mujoco.MjSpec, guide: bool | float = True) -> None:
    """Fit the V guide (a number sets how far each flank runs out sideways [m]). Let the needles enter the butt, and add the joint that stands for a butt stuck on them."""
    if guide:
        needle_hand.add_guide(spec, GRIPPER, design, needle_hand.GUIDE_H if guide is True else guide)
    for side in "ab":
        spec.add_exclude(bodyname1=f"{GRIPPER}_jaw_{side}", bodyname2="target")
    spec.add_equality(name=WELD, type=mujoco.mjtEq.mjEQ_WELD, objtype=mujoco.mjtObj.mjOBJ_BODY, name1=f"{GRIPPER}_float",
                      name2="target", active=False, solref=[.004, 1])


class NeedlePlanner(Planner):
    """Foot on top of the filter, needles in the plane of the butt's long axis, as upright as the ground allows."""
    blind = False

    def __init__(self, model):
        super().__init__(model)
        guide = np.array([model.geom(i).name.startswith(f"{GRIPPER}_guide_") for i in range(model.ngeom)])
        self.tool_geoms[GRIPPER] = self.tool_geoms[GRIPPER] & ~guide        # sprung, so it may land on a stone

    def _penetration(self, arm, tool) -> float:
        return 0.0 if self.blind else super()._penetration(arm, tool)

    def plan(self, data, arm, tool, pos_b, yaw_b, item, item_pos_w, item_yaw_w, name="target"):
        self.aim_at(name)
        self.d.qpos[:] = data.qpos
        free = self.d.joint(f"{name}_free")
        free.qpos[:3], a = item.body_pose(item_pos_w, item_yaw_w)
        free.qpos[3:] = [cos(a / 2), 0, 0, sin(a / 2)]
        x, y = filter_spot(item)
        c, s = cos(yaw_b), sin(yaw_b)
        at, best = pos_b + np.array([c * x - s * y, s * x + c * y, item.height]), None
        for p in (90, 75, 60):
            g = Grasp(arm, tool, at, radians(p), yaw_b + pi / 2, tool.gripper.open_cmd, item.width, .004 * (90 - p) / 15)
            try:
                poses = [joints(g, back) for back in (STANDOFF, .07, .025, 0.0)]
            except ik.Unreachable:
                continue
            for q in poses:
                for n, v in q.items():
                    self.d.joint(n).qpos[0] = v
                for j in tool.mates:
                    self.d.joint(j).qpos[0] = g.jaw
                self.d.joint(f"{tool.name}_float").qpos[0] = tool.press if q is poses[-1] else 0.0
                g.cost += 20 * self._penetration(arm, tool)
            if best is None or g.cost < best.cost:
                best = g
        return best


def filter_spot(item) -> tuple[float, float]:
    """Middle of the filter in the footprint frame. Assumes vision can tell the filter from the paper by its colour."""
    if item.legs:
        return item.legs[0][:2]
    p = next(p for p in item.parts if p["rgba"] == FILTER)
    return p["pos"][0], 0.0


class NeedlePicker(RealPicker):
    def __init__(self, scene, fx: Effects = Effects(), noise: Noise = Noise(), rule: Hold = STRICT, on_step=None, who: int | None = None):
        super().__init__(scene, fx, noise, on_step, who)
        self.rule, self.planner = rule, NeedlePlanner(scene.model)
        self.planner.blind = fx.plane > 0
        self.weld = self.m.equality(WELD).id
        self.filters = [i for i in range(self.m.ngeom) if self.m.geom_bodyid[i] == self.m.body("target").id
                        and np.allclose(self.m.geom_rgba[i], FILTER)]
        self.strain = self.torn = 0
        self.pull = self.most = 0.0
        self.drop: list[float] = []                       # m, how far the guide's feet are below the paving's surface
        self.hit: list[bool] = []                         # did a needle touch the ground or a stone
        self.guide = [i for i in range(self.m.ngeom) if self.m.geom(i).name.startswith(f"{GRIPPER}_guide_")]
        self.hand_bodies = {self.m.body(f"{GRIPPER}_{x}").id for x in ("float", "jaw_a", "jaw_b")}
        self.needles = [self.m.body(f"{GRIPPER}_jaw_{s}").id for s in "ab"]
        self.inside: list[tuple[float, float]] = []      # m of each needle in the filter, per try

    def apply(self) -> None:
        super().apply()
        if self.d.eq_active[self.weld] and self.d.ctrl[self.jaw] == self.tool.gripper.open_cmd:
            self.d.eq_active[self.weld] = 0                # the needles pull back through the foot
        if self.d.eq_active[self.weld]:
            self.pull = self._pull()
            self.most = max(self.most, self.pull)
            self.strain = self.strain + 1 if self.pull > self.rule.force else 0
            if self.strain >= 5:                           # ms, so that a single step of solver noise does not count
                self.d.eq_active[self.weld] = 0
                self.torn += 1

    def _pull(self) -> float:
        """Force that pulls the stuck butt off the needles, along the tool, from its weight and what it touches [N]."""
        d, me = self.d, self.m.body("target").id
        total, f = np.array([0, 0, -9.81 * self.item.mass]), np.zeros(6)
        for k in range(d.ncon):
            c = d.contact[k]
            b1, b2 = self.m.geom_bodyid[c.geom]
            if me in (b1, b2) and (b1 if b2 == me else b2) not in self.hand_bodies:
                mujoco.mj_contactForce(self.m, d, k, f)
                total = total + c.frame.reshape(3, 3).T @ f[:3] * (1 if b2 == me else -1)
        out = d.site(self.tool.site).xmat.reshape(3, 3)[:, 0]
        return float(max(total @ out, 0.0))

    def _needle_hits(self) -> bool:
        bodies = self.m.geom_bodyid[self.d.contact.geom]
        return bool((np.isin(bodies, self.needles).any(1) & (self.d.contact.dist < 0)).any())

    def depth(self) -> list[float]:
        """Length of each needle inside the filter."""
        out = []
        for side in "ab":
            b = self.m.body(f"{GRIPPER}_jaw_{side}")
            g = b.geomadr[0]
            r, half = self.m.geom_size[g][:2]
            s = np.linspace(-half - r, half + r, 201)
            p = self.d.geom_xpos[g] + s[:, None] * self.d.geom_xmat[g].reshape(3, 3)[:, 2]
            out.append(float(np.any([self._in(i, p) for i in self.filters], axis=0).sum() * (s[1] - s[0])))
        return out

    def _in(self, geom: int, p: np.ndarray) -> np.ndarray:
        q, size = np.abs((p - self.d.geom_xpos[geom]) @ self.d.geom_xmat[geom].reshape(3, 3)), self.m.geom_size[geom]
        if self.m.geom_type[geom] == mujoco.mjtGeom.mjGEOM_BOX:
            return (q < size).all(1)
        radial = np.hypot(q[:, 0], q[:, 1])
        if self.m.geom_type[geom] == mujoco.mjtGeom.mjGEOM_CAPSULE:
            return np.hypot(radial, np.maximum(q[:, 2] - size[1], 0)) < size[0]
        return (radial < size[0]) & (q[:, 2] < size[1])

    def close(self, g):
        """Push the needles out, and hold the butt if they went in."""
        cmd, end = g.jaw, self.tool.gripper.close_cmd
        hit = False
        while cmd < end:
            hit |= self._needle_hits()
            cmd = min(cmd + .04 * self.m.opt.timestep, end)
            self.d.ctrl[self.jaw] = cmd
            yield
        for _ in range(int(.15 / self.m.opt.timestep)):
            hit |= self._needle_hits()
            yield
        self.hit.append(hit)
        if self.guide:
            low = [self.d.geom_xpos[i][2] - np.abs(self.d.geom_xmat[i].reshape(3, 3)[2]) @ self.m.geom_size[i] for i in self.guide]
            self.drop.append(max(-float(min(low)), 0.0))
        deep = self.depth()
        self.inside.append(tuple(deep))
        if sum(x >= self.rule.inside for x in deep) >= self.rule.needles:
            hand, butt = self.d.body(f"{GRIPPER}_float"), self.d.body("target")
            data, inv, rel = self.m.eq_data[self.weld], np.zeros(4), np.zeros(4)
            mujoco.mju_negQuat(inv, hand.xquat)
            mujoco.mju_mulQuat(rel, inv, butt.xquat)
            data[:3], data[3:6], data[6:10] = 0, hand.xmat.reshape(3, 3).T @ (butt.xpos - hand.xpos), rel
            self.d.eq_active[self.weld] = 1

    def holding(self) -> bool:
        return bool(self.d.eq_active[self.weld])


def trial(seed: int, scene: str, fx: Effects = Effects(), rule: Hold = STRICT, attempts: int = 3, noise: Noise = Noise(),
          on_step=None, guide: bool | float = True, **params) -> dict:
    def modify(spec):
        soften(spec, fx)
        prepare(spec, guide)
    s = scenes.make(scene, seed, stand=True, modify=modify, tool=GRIPPER, **params)
    p = NeedlePicker(s, fx, noise, rule, on_step)
    r = report(s, p, attempts)
    a, b = p.inside[0] if p.inside else (0.0, 0.0)
    return r | dict(needle_a_mm=round(1000 * a, 1), needle_b_mm=round(1000 * b, 1), torn=p.torn, pull_N=round(p.most, 3),
                    tip_hit=bool(p.hit and p.hit[0]), guide_drop_mm=round(1000 * p.drop[0], 1) if p.drop else None)
