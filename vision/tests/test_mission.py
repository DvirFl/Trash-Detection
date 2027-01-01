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


def test_several_arms_share_mixed_items():
    one, two = (run(seed=2, length=3.0, n=5, n_other=5, arms=k) for k in (1, 2))
    for r in (one, two):
        assert r["finished"] and r["picked"] >= 9 and r["wrong_type"] == 0
    assert two["per_stop"] > 1 and two["minutes"] < one["minutes"]
