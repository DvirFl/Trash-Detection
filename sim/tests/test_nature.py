import numpy as np

from garbage_sim import nature


def test_hard_scene_is_calm_and_labelled():
    s = nature.make(1, "concrete", n_trash=6, n_natural=8, n_rooted=2)
    assert not any(w.number for w in s.data.warning)
    assert sum(t.is_trash for t in s.things.values()) == 6 and len(s.rooted) >= 2
    assert np.isfinite(s.data.qpos).all()
