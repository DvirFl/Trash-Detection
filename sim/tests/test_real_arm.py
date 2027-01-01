import numpy as np
import pytest

from garbage_sim.real_arm import OTHER, Effects, real, trial


def test_perfect_arm_picks_butts():
    assert all(trial(k, s, Effects())["success"] for s in ("sidewalk", "pavers") for k in range(3))


def test_errors_reach_the_tip():
    def aim(fx):
        return np.median([trial(k, "sidewalk", fx, 1)["aim_mm"] or 0 for k in range(6)])
    assert aim(Effects(calib=.006)) > aim(Effects()) + 1
    assert aim(Effects(play=(1.0,) * 5)) > aim(Effects()) + 1


def test_tip_camera_corrects_a_fixed_error():
    fx = Effects(calib=.006, tip_camera=True)
    assert np.median([trial(k, "sidewalk", fx, 1)["aim_mm"] for k in range(6)]) < 3


def test_all_errors_together_hurt():
    assert sum(trial(k, "sidewalk", real("ST3215", **OTHER), 1)["success"] for k in range(8)) < 8
