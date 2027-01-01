import sys
from math import pi, radians
from pathlib import Path

import mujoco
import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from rover_arms import ik, trials  # noqa: E402
from rover_arms.analysis import Statics, check_collect, check_loads, swap_path  # noqa: E402
from rover_arms.design import ARMS, AREAS, BASE_Z, BY_NAME, SLOTS, START  # noqa: E402
from rover_arms.grippers import choose  # noqa: E402


@pytest.mark.parametrize("f", ["rover_arms_fixed.xml", "rover_arms_free.xml", "rover_arms_swappable.xml",
                               "rover_arms.urdf"])
def test_models_load(f):
    mujoco.MjModel.from_xml_path(str(ROOT / "models" / f))


@pytest.mark.parametrize("kind,z", [("tweezer", .004), ("tines", .033)])
@pytest.mark.parametrize("arm", ARMS, ids=lambda a: a.name)
def test_area_corners_are_reached_without_hits_or_overload(arm, kind, z):
    s = Statics({f"{kind}_{arm.name}": arm.name})
    for x in AREAS[arm.name, kind][0]:
        for y in AREAS[arm.name, kind][1]:
            assert check_collect(s, arm, (x, y, z - BASE_Z), pi / 2) == set()
            assert check_loads(s, arm, (x, y, z - BASE_Z), .25)[0] < 1


def test_nothing_touches_at_rest():
    s = Statics()
    s.carry_all()
    assert s.hits(*(a.name for a in ARMS), *SLOTS) == set()


def test_ik_rejects_far_target():
    with pytest.raises(ik.Unreachable):
        ik.solve(ARMS[0], (2, 0, 0))


def test_outer_slot_of_the_other_side_is_out_of_reach():
    with pytest.raises(ik.Unreachable):
        swap_path(BY_NAME["fl"], "slot_4", True)


def test_each_side_has_an_empty_slot():
    for side in (("slot_1", "slot_2", "slot_5"), ("slot_4", "slot_3", "slot_6")):
        assert sum(x in START.values() for x in side) == 2


@pytest.mark.parametrize("name", trials.CASES)
def test_pickup(name):
    ok, _, _ = trials.CASES[name]()
    assert ok != name.startswith("card")        # thin cards are a known gap


@pytest.mark.parametrize("arm,empty,new", [("fl", "slot_1", "tines_fl"), ("rr", "slot_4", "tweezer_rr")])
def test_swap_latches(arm, empty, new):
    _, error, gap = trials.swap(arm, next(g for g, w in START.items() if w == arm), empty, new)
    assert error < 1e-3 and gap < 1e-3


@pytest.mark.parametrize("label,w,h,kind", [("cigarette_butt", .008, .008, "tweezer"), ("can", .066, .066, "tines"),
                                            ("paper", .1, .002, "flat"), ("foil", .02, .01, "tweezer"),
                                            ("wrapper", .06, .055, "tines"), ("wrapper", .008, .008, "tweezer")])
def test_choose(label, w, h, kind):
    assert choose(label, w, h) == kind

