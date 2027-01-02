import numpy as np
import pytest

from rover_vision.plan import go_to
from rover_vision.terrain import BLOCKED, TerrainMap
from rover_vision.trust import Trust, Verdict, close_score, fit, logit
from rover_vision.types import Detection


def test_verdicts():
    t = Trust()
    assert [t.verdict(p) for p in (0.97, 0.6, 0.1)] == [Verdict.GRAB, Verdict.LOOK, Verdict.LEAVE]
    assert t.verdict(0.6, looked=True) == Verdict.LEAVE
    assert t.verdict(0.99, label="dog_poop") == Verdict.LEAVE


def test_fit_recovers_weights_and_survives_saving(tmp_path):
    rng = np.random.default_rng(0)
    c = rng.uniform(0.05, 0.95, 20000)
    y = rng.random(len(c)) < 1 / (1 + np.exp(-(0.5 + 2 * logit(c))))
    w = fit(logit(c)[:, None], y)
    assert w == pytest.approx([0.5, 2.0], abs=0.1)
    t = Trust(mast=tuple(w))
    t.save(tmp_path / "t.json")
    assert Trust.load(tmp_path / "t.json").p_mast(0.5) == pytest.approx(t.p_mast(0.5))


def test_close_score_zooms_to_the_item():
    image = np.zeros((1440, 1920, 3), np.uint8)
    image[700:710, 1000:1030] = 255

    def detector(view):
        v, u = np.nonzero(view[..., 0] > 128)
        c = np.array([u.mean(), v.mean()])
        return [Detection(c + np.array([[-9, -3], [9, -3], [9, 3], [-9, 3]]), 0.8)]
    assert close_score(detector, image, (1015, 705), 30) == pytest.approx(0.8)
    assert close_score(lambda v: [], image, (1015, 705), 30) == pytest.approx(0.01)


def test_wheels_stay_off_avoided_spots():
    g = TerrainMap((0, 0, 3, 3))
    g.avoid["poop"] = (1.5, 1.5, 0.08)
    assert g.state()[tuple(g.index((1.5, 1.5)))] == BLOCKED
    assert g.blocked(0.36)[tuple(g.index((1.5, 1.8)))] and not g.blocked(0.36)[tuple(g.index((1.5, 2.2)))]


@pytest.mark.parametrize("goal", [(1.0, 0.5, 1.0), (-0.6, 0.1, 0.0), (0.0, 0.3, 0.0), (0.05, 0.0, 3.0)])
def test_go_to_arrives(goal):
    p = np.zeros(3)
    for _ in range(600):
        c = go_to(p, goal)
        if c is None:
            break
        a = p[2] + (c.spin if c.v == 0 else c.w) * 0.05
        p += [c.v * 0.1 * np.cos(a), c.v * 0.1 * np.sin(a), 0.1 * (c.spin if c.v == 0 else c.w)]
    assert c is None and np.hypot(*(p[:2] - goal[:2])) < 0.06
