import numpy as np
import pytest
from test_outline import scene
from test_pick import CAM, Bench, Gantry
from test_vision import targets

from rover_vision.butt_check import TWO_LOOKS, Answer, ButtCheck, Limits, chip
from rover_vision.garbage_map import GarbageMap
from rover_vision.pick import Picker, Settings, State, run


def test_chip_is_level_centred_and_hides_the_hand():
    at, hand = np.array([300.0, 280.0]), np.zeros((600, 600), bool)
    hand[:, :250] = True
    c = chip(scene(at, 0.5), at, 0.5, 5.0, hand)
    assert c.shape == (128, 128, 3)
    row = c[64].astype(int)
    assert row[45, 2] - row[45, 0] > 80 and row[75].min() > 200          # cork on the left, paper on the right
    assert (c[64, 2] == 114).all()


def test_model_tells_a_butt_from_bare_ground():
    check, at = ButtCheck(), np.array([300.0, 300.0])
    butt, ground = scene(at, 0.3), scene(np.array([-200.0, -200.0]), 0.3)
    assert check(butt, at, 0.3, 5.0) > check(ground, at, 0.3, 5.0) + 1


@pytest.mark.parametrize("score, before, answer", [(0.0, None, Answer.YES), (-3.0, None, Answer.NO), (-2.0, None, Answer.UNSURE),
                                                   (-2.0, -2.0, Answer.YES), (-2.5, -2.0, Answer.NO)])
def test_picker_stops_at_what_is_not_a_butt(score, before, answer):
    b = Bench((0.50, 0.20), 0.3)
    picker = Picker(CAM, Gantry(), (0.495, 0.204, 0.3), Settings(), check=lambda *_: score, before=before, limits=TWO_LOOKS)
    b.start(picker.first())
    end = run(picker, b.take, b, clock=lambda: b.t)
    assert TWO_LOOKS.answer(score, before) == answer and picker.score == score
    assert end.state == State.READY if answer == Answer.YES else (end.state, end.reason) == (State.GAVE_UP, answer)


def test_one_look_decides_by_default():
    assert [Limits().answer(s) for s in (-2.0, -3.0)] == [Answer.YES, Answer.NO]


def test_patient_map_counts_pictures_that_showed_nothing():
    m, see = GarbageMap(patient=True), lambda p: np.ones(len(p), bool)
    always, once = (0.5, 0.0), (0.5, 0.3)
    for t in range(6):
        m.observe(np.array([0.1 * t, 0, 0]), targets(*[(x - 0.1 * t, y) for x, y in ((always, once) if t == 4 else (always,))]), see, t)
    a, b = sorted(m.tracks.values(), key=lambda t: t.xy[1])
    assert len(a.said) == len(b.said) == 6 and a.average > 0.5 > 0.1 > b.average
    assert m.likely() == [a]
