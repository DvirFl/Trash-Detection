import sys
from math import pi, radians
from pathlib import Path

import mujoco
import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from rover_arms import ik, trials  # noqa: E402
from rover_arms.analysis import Statics, drop_path  # noqa: E402
from rover_arms.design import ARMS, BASE_Z  # noqa: E402

P, G = ARMS


@pytest.mark.parametrize("f", ["rover_arms_fixed.xml", "rover_arms_free.xml", "rover_arms.urdf"])
def test_models_load(f):
    mujoco.MjModel.from_xml_path(str(ROOT / "models" / f))


@pytest.mark.parametrize("arm,t,pitch", [(P, (.45, .1, -.27), pi / 2), (G, (.7, -.2, -.2), radians(10))])
def test_ik_reaches_target(arm, t, pitch):
    s = Statics()
    s.pose(arm, t, pitch)
    got = s.d.site(f"{arm.name}_grasp").xpos - [0, 0, BASE_Z]
    assert np.allclose(got, t, atol=1e-6)


def test_ik_rejects_far_target():
    with pytest.raises(ik.Unreachable):
        ik.solve(P, (2, 0, 0))


@pytest.mark.parametrize("arm,t,pitch", [(P, (.45, .1, .004 - BASE_Z), pi / 2), (G, (.6, -.1, .03 - BASE_Z), pi / 2)])
def test_path_to_bin_is_clear(arm, t, pitch):
    assert drop_path(arm, t, pitch) == []


def test_loads_within_rating():
    s = Statics()
    for arm, t, kg in ((P, (.48, .05, .004 - BASE_Z), .05), (G, (.45, -.1, .033 - BASE_Z), .5)):
        s.pose(arm, t, pi / 2)
        assert max(r for _, r in s.torques(arm, kg).values()) <= 1


@pytest.mark.parametrize("item", trials.ITEMS, ids=lambda i: i.name)
def test_centred_pickup(item):
    assert trials.run(item)
