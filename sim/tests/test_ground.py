import numpy as np
import pytest

from garbage_sim import budget, real_run
from rover_control.ground import Ground

ARM = budget.CASES["no cords, one elbow"]


def test_counts_only_nearby_touches_and_forgets_after_a_jump():
    g = Ground(near=.2, jump=.006)
    assert g.at(.4, 0) == 0
    g.felt(.4, 0, .004)
    g.felt(.45, 0, .005)
    assert g.at(.4, .05) == pytest.approx(.0045) and g.at(.4, .5) == 0
    g.felt(.4, 0, .015)
    assert g.at(.4, 0) == 0
    g.felt(.4, 0, .015)
    assert g.at(.4, 0) == .015
    g.moved()
    assert g.at(.4, 0) == 0


@pytest.mark.parametrize("tool", ["tweezer", "needles"])
def test_finds_how_wrong_the_arm_is_about_the_height(tool):
    ground = Ground()
    for seed in range(6000, 6003):
        _, sim = real_run.run(seed, "sidewalk", ARM, tool, budget.MAST, who=3, ground=ground)
    felt = [h for _, _, h in ground.touches]
    assert len(felt) >= 2 and np.ptp(felt) < .0015
    assert abs(abs(np.mean(felt)) - ARM.plane) < .0025            # the arm is wrong by ARM.plane, and its joint readings add a little
