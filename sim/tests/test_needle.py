import numpy as np

from garbage_sim import needle, scenes, tools_study
from garbage_sim.real_arm import Effects


def test_needles_stab_butts_on_bricks():
    r = [needle.trial(k, "pavers", attempts=1) for k in range(4)]
    assert sum(x["success"] for x in r) >= 3
    assert all(min(x["needle_a_mm"], x["needle_b_mm"]) >= 3 for x in r if x["success"])


def test_nothing_is_held_when_the_needles_miss():
    r = needle.trial(0, "pavers", Effects(across=.010), attempts=1, noise=tools_study.STILL)
    assert not r["success"] and min(r["needle_a_mm"], r["needle_b_mm"]) < 3


def test_a_weak_hold_tears():
    assert needle.trial(0, "pavers", rule=needle.Hold(force=.0001), attempts=1)["torn"]


def test_butts_can_lie_in_a_joint():
    off = [scenes.make("pavers", k, stand=True, on_joint="along").info["off_joint_mm"] for k in range(8)]
    assert np.median(off) < 4
