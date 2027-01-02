import numpy as np
import pytest

from garbage_sim import scenes
from garbage_sim.real_arm import OTHER, Effects, RealPicker, field_arm, real, soften, trial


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


@pytest.mark.parametrize("seed", range(4))
def test_arm_has_stopped_and_arrived_before_it_goes_down(seed):
    """It once started down while its joints still lagged, with the controller's correction at its limit."""
    fx = field_arm()
    s = scenes.make("sidewalk", seed, stand=True, modify=lambda spec: soften(spec, fx))
    p, seen = RealPicker(s, fx), []
    down = p.land

    def land(*a):
        q = p.d.qpos[p.adr].copy()
        yield from p.hold(.1)
        seen.append((np.abs(p.d.qpos[p.adr] - q).max(), np.abs(p.q - q).max(), np.abs(p.extra).max()))
        return (yield from down(*a))
    p.land = land
    p.run(1)
    moving, off, extra = np.degrees(seen[0])
    assert moving < .3 and off < 1.2 and extra < 2.8       # 2.86 is the limit
