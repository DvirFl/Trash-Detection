import os
import subprocess
import sys

import mujoco
import numpy as np
import pytest

from garbage_sim import field, reach
from garbage_sim.control import Arm
from garbage_sim.guard import Cloud, Guard, arm_points, body, item_points
from garbage_sim.rover import design


RACKS = {"tweezer_fl": "slot_1", "tines_fl": "slot_2"}


class Pair:
    """Two or more arms on one rover, sharing the space through a Guard."""

    def __init__(self, loadout, **kw):
        f = field.make(0, "general", 12., (.6, .6), loadout=loadout, **kw)
        self.m, self.d, self.guard, self.arms = f.model, f.data, Guard(f.model.opt.timestep), {}
        for g, a in loadout.items():
            if a in design.BY_NAME:
                arm = self.arms[a] = Arm(self.m, self.d, a, g, np.random.default_rng(0))
                arm.guard = self.guard
                self.guard.place(arm)

    def base(self):
        b = self.d.body("base_link")
        return b.xpos, b.xmat.reshape(3, 3)

    def run(self, gen):
        for _ in gen:
            for a in self.arms.values():
                a.apply()
            mujoco.mj_step(self.m, self.d)


def test_guard_points_follow_the_model():
    c = Pair({"tweezer_fl": "fl", "tines_fr": "fr", "tines_rl": "rl", "tweezer_rr": "rr"}, arms=list(design.BY_NAME))
    for a in c.arms.values():
        base, R = c.base()
        site = c.d.site(a.tool.site)
        tip = arm_points(a.arm, a.q, a.hand)[0, 17]                     # last point of the hand
        at = R.T @ (site.xpos - base)
        assert np.linalg.norm(tip - at) < a.tool.gripper.tip - a.tool.gripper.reach + .03
        item = item_points(a.arm, a.q, a.hand, a.tool.kind, .2)[0]
        along = R.T @ site.xmat.reshape(3, 3)[:, 2 if a.tool.kind == "tweezer" else 1]
        assert abs((item[-1] - item[0]) @ along) == pytest.approx(.2, abs=.01)


def test_clouds():
    a = arm_points("fl", np.zeros(5), .2)
    assert not Cloud(a).clear(Cloud(a))
    assert Cloud(a).clear(Cloud(a + [0, 0, .5]))


def test_swap_there_and_back():
    if os.environ.get("ROVER_ARM") == "field":            # the shorter printed arm can't reach the rack: run it with the arms package's own arm
        me = [sys.executable, "-m", "pytest", "-q", f"{__file__}::test_swap_there_and_back"]
        done = subprocess.run(me, env=os.environ | {"ROVER_ARM": ""}, capture_output=True, text=True)
        assert done.returncode == 0, done.stdout
        return
    c = Pair({"tines_fl": "fl", "tines_fr": "fr", "tweezer_fl": "slot_1"}, arms=["fl", "fr"], swappable=True)
    a = c.arms["fl"]
    for new, old in (("tweezer_fl", "tines_fl"), ("tines_fl", "tweezer_fl")):
        c.run(a.swap(new, RACKS))
        c.run(a.hold(.5))
        assert a.tool.name == new
        p, R = c.base()
        on, off = (c.d.body(f"{g}_base").xpos for g in (new, old))
        assert np.linalg.norm(on - c.d.site("fl_face").xpos) < .004
        assert np.linalg.norm(R.T @ (off - p) - design.SLOTS[RACKS[old]][0]) < .004


def test_reach(monkeypatch):
    assert reach.can("fl", "tweezer", [[.45, .2]])[0] and not reach.can("fl", "tweezer", [[.45, -.45]])[0]
    real, area = reach.area("rl", "tines").sum(), reach._erode
    load = reach.load_rover

    def without_bin(loadout):
        spec = load(loadout)
        for g in spec.geoms:
            if g.name.startswith("main_bin"):
                g.contype = g.conaffinity = 0
        return spec
    monkeypatch.setattr(reach, "load_rover", without_bin)
    free = area(reach._scan("rl", "tines_rl")).sum()
    assert .5 * free < real < free                   # the bin behind a rear arm may cost it some reach, but not most of it


def test_guard_tells_who_is_in_the_way():
    c = Pair({"tweezer_fl": "fl", "tweezer_fr": "fr"}, arms=["fl", "fr"])
    a, b = c.arms["fl"], c.arms["fr"]
    assert c.guard.blockers("fl", body("fl", a.q, a.hand)) == []
    b.q = np.radians([35, -20, 40, 70, 0])           # both reach towards the middle
    c.guard.place(b)
    assert c.guard.blockers("fl", body("fl", b.q * [-1, 1, 1, 1, 1], a.hand)) == ["fr"]
