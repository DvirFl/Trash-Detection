import numpy as np
import pytest

from rover_vision.crew import Crew, Item, Motion, best_stop, plan_stop
from rover_vision.garbage_map import to_base

CYCLE = {(a, "tweezer"): 8.0 for a in ("fl", "fr", "rl", "rr")} | {("fr", "tines"): 8.0}


def reach(arm, kind, p):
    x, y = p[0], p[1] * (1 if arm[1] == "l" else -1)
    return 0.4 <= x <= 0.6 and 0 <= y <= 0.4 if arm[0] == "f" else -0.3 <= x <= 0 and 0.4 <= y <= 0.6


def litter(n, seed=0, kinds=("tweezer",)):
    rng = np.random.default_rng(seed)
    return [Item(str(i), *rng.uniform((0, -1), (2, 1)), str(rng.choice(kinds))) for i in range(n)]


def test_every_arm_gets_work_and_can_reach_it():
    items = litter(60)
    stop = plan_stop((0, 0, 0), items, reach, CYCLE)
    assert min(map(len, stop.jobs.values())) >= 1
    assert sum(stop.jobs.values(), []) and len(set(sum(stop.jobs.values(), []))) == sum(map(len, stop.jobs.values()))
    at = {i.id: to_base(stop.pose, np.array([i.x, i.y])) for i in items}
    assert all(reach(a, "tweezer", at[i]) for a, ids in stop.jobs.items() for i in ids)


def test_kinds_changes_and_empty_cases():
    fitted = dict.fromkeys(("fl", "fr"), "tweezer")
    can = [Item("can", 1.0, 0.0, "tines")]
    assert plan_stop((0, 0, 0), can, reach, CYCLE, fitted=fitted) is None
    stop = plan_stop((0, 0, 0), can, reach, CYCLE, fitted=fitted, change={("fr", "tines"): 14.0})
    assert stop.jobs["fr"] == ["can"] and stop.grippers["fr"] == "tines" and stop.work == pytest.approx(22.0)
    assert plan_stop((0, 0, 0), [], reach, CYCLE) is None
    assert plan_stop((0, 0, 0), can, reach, CYCLE, allowed=lambda p: np.zeros(len(p), bool)) is None


def test_allowed_region_busy_arms_and_leaving_early():
    items = litter(20, 1)
    stop = plan_stop((0, 0, 0), items, reach, CYCLE, allowed=lambda p: p[:, 1] < -0.3)
    assert stop.pose[1] < -0.3
    crew = Crew(dict.fromkeys(("fl", "fr"), "tweezer"), CYCLE, reach, drive_on=True)
    stop = best_stop((0, 0, 0), items, crew, busy={"fl": 1000.0})
    assert not stop.jobs["fl"] and stop.jobs["fr"]


def test_motion_time_prefers_reversing_to_two_half_turns():
    m = Motion(speed=0.25, spin=0.5, per_move=1.0)
    assert m.time((0, 0, 0), np.array([[-0.5, 0, 0], [0, 0, 0], [0, 0, np.pi / 2]])) == pytest.approx([3.0, 0.0, np.pi + 1])
