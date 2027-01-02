import mujoco
import numpy as np
import pytest

from garbage_sim import field, reach
from garbage_sim.collect import RACKS, SETUPS, Crew
from garbage_sim.guard import Cloud, arm_points, item_points
from garbage_sim.rover import design
from garbage_sim.throughput import make_crew


def crew(setup: str, mix="general", seed=0, size=(.6, .6), density=12., swappable=True) -> Crew:
    s = SETUPS[setup]
    return make_crew(field.make(seed, mix, density, size, loadout=s.loadout, swappable=swappable, arms=s.arms), s)


def run(c: Crew, gen) -> None:
    for _ in gen:
        for a in c.arms.values():
            a.apply()
        mujoco.mj_step(c.m, c.d)


def test_guard_points_follow_the_model():
    c = crew("four_mixed")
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
    c = crew("two_passes")
    a = c.arms["fl"]
    for new, old in (("tweezer_fl", "tines_fl"), ("tines_fl", "tweezer_fl")):
        run(c, a.swap(new, RACKS))
        run(c, a.hold(.5))
        assert a.tool.name == new
        p, R = c.base()
        on, off = (c.d.body(f"{g}_base").xpos for g in (new, old))
        assert np.linalg.norm(on - c.d.site("fl_face").xpos) < .004
        assert np.linalg.norm(R.T @ (off - p) - design.SLOTS[RACKS[old]][0]) < .004


def test_reach():
    assert reach.can("fl", "tweezer", [[.45, .2]])[0] and not reach.can("fl", "tweezer", [[.45, -.45]])[0]
    assert reach.area("rl", "tines").sum() * reach.CELL ** 2 > .4


@pytest.mark.parametrize("setup", ["two_tweezers", "four_tweezers"])
def test_crews_collect_without_touching(setup):
    c = crew(setup, "butts", size=(.6, 2.4), density=5., swappable=False)
    r = c.run()
    assert r.binned >= .7 * r.items and r.touches == 0
