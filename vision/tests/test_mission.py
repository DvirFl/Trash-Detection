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
