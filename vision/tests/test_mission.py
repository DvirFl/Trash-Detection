"""Closed-loop run with a simulated camera, drift, a mounting error and a curb."""
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).parents[1] / "scripts"))
from run_sim import run  # noqa: E402


@pytest.mark.parametrize("posts", [(), [(1.8, 1.0)]], ids=["open", "post"])
def test_collects_butts_and_avoids_edges(posts):
    r = run(seed=1, length=3.5, n=5, posts=posts)
    assert r["finished"] and r["picked"] >= 4 and r["false_grasps"] == 0
    assert r["max_y"] < 1.75                    # wheels stay on the sidewalk
    assert not posts or r["post_gap"] > 0.30    # half the rover's width


@pytest.mark.parametrize("arms", [2, 4])
def test_several_arms_share_mixed_items(arms):
    r = run(seed=2, length=3.0, n=8, n_other=6, arms=arms)
    assert r["finished"] and r["picked"] >= 13 and r["wrong_type"] == 0
    assert r["per_stop"] > 1.2


@pytest.mark.parametrize("arms, scan", [(2, False), (4, False), (4, True)])
def test_shared_stops_clear_mixed_items(arms, scan):
    r = run(seed=3, length=3.0, n=8, n_other=6, arms=arms, share=True, scan_first=scan)
    assert r["finished"] and r["picked"] >= 12
    assert r["max_y"] < 1.75


def test_arms_may_finish_while_the_rover_drives():
    from rover_vision.mission import Mission, Mode
    from rover_vision.sim import Sidewalk, SimRover, TruthDetector
    from rover_vision.types import GraspResult, Outcome
    world = Sidewalk(3.0, 2.0, 6, seed=4)
    rover = SimRover(world, (0.0, 0.8, 0.0), 4)
    m, t, batch = Mission(rover.nominal, TruthDetector(rover), [(0, 0), (3, 0), (3, 2), (0, 2)]), 0.0, None
    while batch is None and t < 300:
        step = m.step(*rover.frame(image=False), rover.odom.copy(), t)
        rover.drive(step.command, 0.5)
        batch, t = step.batch, t + 0.5
    m.on_arms_clear(t)
    assert m.mode == Mode.SEARCH and m.pending
    assert not {x.id for x in m._wanted(t)} & set(m.pending)
    for g in batch.targets:
        m.on_grasp_result(GraspResult(g.id, Outcome.NOT_TRASH, t))
    assert not m.pending and m.mode == Mode.SEARCH
    assert not {x.id for x in m.map.confirmed()} & {g.id for g in batch.targets}
