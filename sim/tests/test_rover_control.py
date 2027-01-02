import numpy as np
import pytest

from rover_control import bench
from rover_control.bus import Bus, BusError, decode, encode, packet
from rover_control.fake import FakePort
from rover_control.servos import BusServos, Limits, Motor, Tripped


class Clock:
    t = 0.0

    def __call__(self):
        return self.t


def arm(motors=(Motor(1, 0), Motor(2, 1, sign=-1)), **kw):
    c = Clock()
    port = FakePort([m.id for m in motors], c)
    n = 1 + max(m.joint for m in motors)
    return c, port, BusServos(Bus(port), list(motors), Limits(np.full(n, -1.5), np.full(n, 1.5), **kw), c)


def go(c, s, q, seconds=4.0):
    for _ in range(int(seconds / .05)):
        c.t += .05
        s.write(q)
        s.read()


def test_packet_matches_the_manuals_example():
    assert packet(1, bytes([2, 0x38, 2])).hex() == "ffff0104023802be"


def test_signs_survive():
    for name, v in (("position", -5), ("load", -300), ("goal", 4000)):
        assert decode(name, encode(name, v)) == v


def test_moves_there_within_the_dead_band():
    c, port, s = arm()
    s.start()
    go(c, s, np.array([.5, -.4]))
    assert np.abs(s.read() - [.5, -.4]).max() < np.radians(1)
    assert port.pos[2] > 2048                                    # turns against its joint


def test_a_pair_pushes_against_itself():
    _, port, s = arm((Motor(1, 0, push=.01), Motor(2, 0, sign=-1, push=.01)))
    s.start()
    assert port.get(1, "goal") == port.get(2, "goal") == 2048 + 7


def test_speed_is_limited_also_after_a_pause():
    c, _, s = arm(speed=.6)
    s.start()
    c.t += 60
    s.write([1.0, 0])
    assert s.target[0] <= .6 * .04 + 1e-9


@pytest.mark.parametrize("bad", [[2.0, 0], [np.nan, 0], [0.0]])
def test_bad_targets_are_refused(bad):
    _, _, s = arm()
    s.start()
    with pytest.raises(ValueError):
        s.write(bad)


def test_heat_and_long_overload_stop_the_arm():
    c, port, s = arm()
    s.start()
    port.load[1] = 500
    s.read()
    c.t += .4
    s.read()                                                     # a short peak is fine
    c.t += .2
    with pytest.raises(Tripped):
        s.read()
    with pytest.raises(Tripped):
        s.write([0, 0])
    assert port.get(1, "torque_on") == 1                         # holds, doesn't fall
    port.load[1] = 0
    s.reset()
    port.heat[2] = 70
    with pytest.raises(Tripped):
        s.read()


def test_a_damaged_answer_is_asked_again_and_silence_is_an_error():
    _, port, s = arm()
    port.broken = 2
    s.read()
    with pytest.raises(BusError):
        s.bus.read(9, "position")


def test_tune_finds_hunting_and_restores_the_dead_band(monkeypatch):
    c = Clock()
    monkeypatch.setattr(bench.time, "sleep", lambda s: setattr(c, "t", c.t + s))
    monkeypatch.setattr(bench, "one", lambda bus, i: BusServos(bus, [Motor(i, 0)], Limits(np.array([-2.]), np.array([2.])), c))
    port = FakePort([1], c)
    port.hunts_below = 3
    rows = bench.tune(Bus(port), 1)
    assert [r["hunts"] for r in rows] == [False] * 7 + [True]          # 9 down to 3, then 2
    assert rows[6]["step_deg"] < rows[0]["step_deg"]
    assert port.get(1, "dead_cw") == port.get(1, "dead_ccw") == 9


def test_lag_is_measured_apart_from_the_dead_band(monkeypatch):
    c = Clock()
    monkeypatch.setattr(bench.time, "sleep", lambda s: setattr(c, "t", c.t + s))
    for true in (.05, .1):
        port = FakePort([1], c)
        port.lag = true
        s = BusServos(Bus(port), [Motor(1, 0)], Limits(np.array([-2.]), np.array([2.]), speed=2.5), c)
        late, _ = bench.lag(s)
        assert abs(late - true) < .025
