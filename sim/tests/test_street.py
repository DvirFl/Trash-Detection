import numpy as np
import pytest

from garbage_sim import budget, field_test, real_run, scenes, street, tip_camera
from rover_control.eye import looking
from rover_control.pick import FAST


def test_same_seed_same_street_and_debris_keeps_off_the_butt():
    a, b = (scenes.make("street", 7, stand=True) for _ in range(2))
    assert np.array_equal(a.data.qpos, b.data.qpos) and a.debris
    assert not any(t.is_trash for t in a.debris.values())


@pytest.mark.parametrize("kind", street.LOOKALIKES)
def test_lookalikes_are_small_and_not_trash(kind):
    t = street.lookalike(kind, np.random.default_rng(1))
    assert not t.is_trash and max(t.size) < .17 and t.mass < .05


@pytest.mark.skipif(not (tip_camera.HANDS / "field_arm_tweezer.xml").exists(), reason="needs the drawn hands")
def test_a_grabbed_lookalike_is_counted():
    pytest.importorskip("rover_vision.pick")
    got = [real_run.run(k, "street", budget.CASES["no cords, one elbow"], "tweezer", budget.MAST, looking(FAST), rendered=True,
                        decoy="twig_piece", debris=0)[1].wrong() for k in range(6000, 6004)]
    assert sum(g == ["twig_piece"] for g in got) >= 2


def test_every_target_gets_one_stop_within_reach():
    things = field_test.layout(0)
    plan = field_test.stops(field_test.seen(things, "perfect", 0))
    at = [xy - o for o, take in plan for _, xy in take]
    assert len(at) == field_test.BUTTS
    assert np.all(at >= field_test.ZONE[0] - 1e-9) and np.all(at <= field_test.ZONE[1] + 1e-9)


def test_a_bottle_cap_is_no_bottle():
    from garbage_sim import nature
    assert max(nature.trash("bottle_cap", np.random.default_rng(0)).size) < .035


@pytest.mark.skipif(not (tip_camera.HANDS / "field_arm_tweezer.xml").exists(), reason="needs the drawn hands")
def test_the_butt_check_leaves_a_pebble():
    pytest.importorskip("rover_vision.butt_check")
    pytest.importorskip("onnxruntime")
    r, sim = real_run.run(6003, "street", budget.CASES["no cords, one elbow"], "tweezer", budget.MAST, looking(FAST), rendered=True, decoy="white_pebble", check=True)
    assert r.reasons == ["not a butt"] and not sim.wrong() and r.tries == 1
