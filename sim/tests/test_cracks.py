from types import SimpleNamespace

import numpy as np
import pytest

from garbage_sim import budget, real_run
from rover_control.hand import Tweezer

ARM = budget.CASES["no cords, one elbow"]


@pytest.mark.parametrize("gap", [.012, .016, .020, .028])
def test_open_blades_fit_into_the_crack(gap):
    shares = []
    hand = Tweezer(SimpleNamespace(write=shares.append))
    hand.fit(gap)
    hand.ready()
    outside = shares[-1] * hand.span + 2 * hand.blade
    assert hand.span * shares[-1] > .008                          # a butt fits between them
    assert outside < gap


@pytest.mark.parametrize("depth, least", [("two looks", 3), ("body camera", 3), ("unknown", 2)])   # without a depth it misses more
def test_picks_butts_out_of_wide_cracks(depth, least):
    seeds = [k for k in range(6000, 6012) if real_run.run(k, "crack", ARM, "tweezer", budget.MAST, depth=depth)[1].info["crack_width"] > .02][:4]
    done = [real_run.run(k, "crack", ARM, "tweezer", budget.MAST, depth=depth)[1].p.in_bin() for k in seeds]
    assert np.sum(done) >= least
