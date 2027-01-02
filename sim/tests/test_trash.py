"""The rake on general trash, with the real arm's code."""
import os

import numpy as np
import pytest

pytestmark = pytest.mark.skipif(os.environ.get("ROVER_ARM") != "field", reason="set ROVER_ARM=field: the rake is drawn for the printed arm")


@pytest.mark.parametrize("kind", ["can", "cup", "bag", "bottle"])
def test_picks_it_up_and_drops_it_into_the_box(kind):
    from garbage_sim import trash
    r, sim = trash.run(1000, "sidewalk", kind)
    assert r.picked and sim.boxed(), r.reasons


def test_the_wires_reach_as_low_as_the_arm_believes():
    from garbage_sim import rake_hand as H
    share = np.linspace(H.SHUT, H.OPEN, 50)
    low = [max((x * np.cos(q) - z * np.sin(q)) for x, z in (H.FOOT, H.LEG)) * H.MM for q in share]
    assert np.allclose([H.below(q) for q in share], np.array(low) - H.FOOT[0] * H.MM + H.WIRE / 2 * H.MM, atol=.0017)
    assert .015 < max(map(H.below, share)) - H.below(H.OPEN) < .020
