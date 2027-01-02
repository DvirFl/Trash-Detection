import numpy as np
import pytest

from garbage_sim import real_run
from garbage_sim.control import Noise
from garbage_sim.real_arm import field_arm
from rover_control.bus import Bus
from rover_control.fake import FakePort
from rover_control.follow import Follower
from rover_control.hand import BusJaw, HallFoot, Locked, NeedleLock, Needles, Tweezer
from rover_control.pick import FAST, Arm, Settings, pick
from rover_control.pico.lock import Lock, travel
from rover_control.servos import BusServos, Limits, Motor

NOISE = Noise(xy=.0018, yaw=np.radians(7.5))


class World:
    """Five fake servos on a bus and a made-up arm: joint 1 is the height."""
    t, ground, held, seen = 0.0, 0.0, True, True

    def __init__(self, tool="needles"):
        self.port = FakePort(range(1, 7), lambda: self.t)
        for n in ("dead_cw", "dead_ccw"):
            for i in range(1, 7):
                self.port._set(i, n, 1)
        bus = Bus(self.port)
        self.servos = BusServos(bus, [Motor(i + 1, i) for i in range(5)], Limits(np.full(5, -1.5), np.full(5, 1.5), speed=3.), lambda: self.t)
        self.servos.start()
        bus.write(6, "torque_on", 1)
        jaw = BusJaw(bus, 6, 2048, 2448)
        self.lock = NeedleLock(jaw, self)
        home = np.zeros(5)
        self.arm = Arm(Follower(self.servos, self.wait), self, Needles(self.lock) if tool == "needles" else Tweezer(jaw), self,
                       lambda x, y, yaw: (.1, .05, yaw) if self.seen else None, lambda: self.held, [home + .3, home + .4], home)

    def wait(self, s):
        self.t += s

    def solve(self, x, y, height, yaw):
        return np.array([x, height * 5, y, 0, yaw])

    def forward(self, q):
        return q[0], q[2], q[1] / 5, q[4]

    def travel(self):
        return float(np.clip(self.ground - self.servos.read()[1] / 5, 0, .014))

    @property
    def jaw(self):
        return self.port.get(6, "goal")


@pytest.mark.parametrize("tool", ["needles", "tweezer"])
def test_whole_sequence_on_the_bus(tool):
    w = World(tool)
    r = pick(w.arm, .08, .05, 0)
    assert r.picked and r.tries == 1 and not r.stopped
    assert w.jaw == (2048 if tool == "needles" else 2448)            # needles in, or tweezer open


def test_three_tries_then_gives_up():
    w = World()
    w.held = False
    r = pick(w.arm, .1, .05, 0)
    assert not r.picked and r.tries == 3 and w.jaw == 2048


def test_no_ground_and_not_seen_are_failures_without_needles():
    for name, value, why in (("ground", -1.0, "no ground"), ("seen", False, "not seen")):
        w = World()
        setattr(w, name, value)
        r = pick(w.arm, .1, .05, 0)
        assert not r.picked and why in r.reasons[0] and not w.lock.out


def test_broken_foot_sensor_stops_the_arm():
    w = World()
    w.travel = lambda: float("nan")
    r = pick(w.arm, .1, .05, 0)
    assert "foot sensor" in r.stopped and w.jaw == 2048 and w.servos.tripped


def test_overload_pulls_the_needles_in():
    w, push = World(), NeedleLock.push_out

    def out(lock):
        push(lock)
        w.port.load[2] = 900
    w.lock.push_out = lambda: out(w.lock)
    r = pick(w.arm, .1, .05, 0)
    assert "overloaded" in r.stopped and w.jaw == 2048


def test_lock_wants_up_then_pressed():
    class Hand:
        mm, goal = 0.0, None

        def travel(self):
            return self.mm / 1000

        def write(self, share):
            self.goal = share
    h = Hand()
    lock = NeedleLock(h, h)
    with pytest.raises(Locked):
        lock.push_out()                                              # never seen up
    lock.check_up()
    for mm in (1.5, 13, float("nan")):
        h.mm = mm
        with pytest.raises(Locked):
            lock.push_out()
    h.mm = 3
    lock.push_out()
    assert h.goal == 1
    lock.pull_in()
    with pytest.raises(Locked):
        lock.push_out()                                              # one push per check


def test_hall_sensor_reads_travel_and_notices_a_broken_wire():
    volts = [1.0]
    foot = HallFoot(lambda: volts[0], {0: 2.4, 2: 2.1, 7: 1.8, 14: 1.7})
    for v, mm in ((2.4, 0), (1.95, 4.5), (1.7, 14)):
        volts[0] = v
        assert foot.travel() == pytest.approx(mm / 1000)
    for v in (0.0, 3.3, None):
        volts[0] = v
        assert np.isnan(foot.travel())


def test_rules_on_the_safety_board():
    table = [(1.7, 14), (1.8, 7), (2.1, 2), (2.4, 0)]
    assert travel(1.95, table) == pytest.approx(4.5) and travel(0, table) is None and travel(3.3, table) is None
    k = Lock(0)
    assert not k.step(1, 5, "out")                                   # not seen up
    k.step(2, 0)
    assert not k.step(3, 1.5, "out") and not k.step(4, 13, "out")
    assert k.step(5, 5, "out") and k.step(400, 0)                    # stays out while it lifts the butt
    assert not k.step(1000, 0)                                       # silence
    k.step(1001, 0, "alive")
    assert k.step(1002, 5, "out") and not k.step(1003, None)         # sensor broken
    k.step(1004, 0, "alive")
    assert k.step(1005, 5, "out") and not k.step(1006, 5, "in")


def test_path_ends_at_its_last_pose():
    """Also if the last leg is so short that it is over before the one ahead of it."""
    w = World()
    for last in (.301, .35, .8):
        w.arm.follow.go(np.zeros(5))
        w.arm.follow.go(np.full(5, .3), np.full(5, last))
        assert np.allclose(w.arm.follow.q, last)


def test_hand_is_slow_unless_told_otherwise():
    """0.25 m/s for the first runs on real hardware. FAST is for later."""
    top = {}
    for name, set in (("slow", Settings()), ("fast", FAST)):
        w, way = World("tweezer"), []
        step = w.arm.follow.step
        w.arm.follow.step = lambda q, *a, **k: (way.append(w.forward(np.asarray(q))[:3]), step(q, *a, **k))
        assert pick(w.arm, .3, .05, 0, set).picked
        top[name] = np.linalg.norm(np.diff(way, axis=0), axis=1).max() / w.arm.follow.dt
    assert top["slow"] < .27 < top["fast"]


def test_default_speeds_stay_within_the_servo_limit():
    """Else BusServos cuts the targets short, and the arm is not where the sequence thinks it is."""
    w, rates = World("tweezer"), []
    w.servos.limits = Limits(np.full(5, -1.5), np.full(5, 1.5))
    write = w.servos.write

    def spy(q):
        write(q)
        rates.append(np.abs(w.servos.target - q).max())
    w.servos.write = spy
    assert pick(w.arm, .3, .05, 0, FAST).picked
    assert max(rates[1:]) < 1e-9                                        # no time has passed before the first


@pytest.mark.parametrize("tool", ["tweezer", "needles"])
def test_same_code_picks_butts_in_physics(tool):
    done = []
    for k in range(3):
        r, sim = real_run.run(k, "sidewalk", field_arm(), tool, NOISE)
        done.append(r.picked and sim.p.in_bin())
        assert sum(r.seconds.values()) < 12 * r.tries
    assert sum(done) >= 2


@pytest.mark.parametrize("butt", [True, False])
def test_when_unsure_it_looks_from_the_other_side(butt):
    from rover_control.pick import NotAButt, Unsure
    w, asked, rolls = World("tweezer"), [], []

    def aim(x, y, yaw):
        asked.append(yaw)
        if len(asked) == 1:
            raise Unsure
        return .1, .05, yaw

    def again(x, y, roll):
        rolls.append((roll, w.servos.read()[4]))
        if not butt:
            raise NotAButt("not a butt")
    w.arm.aim, w.arm.again = aim, again
    r = pick(w.arm, .1, .05, .3, Settings(roll=1.4))
    assert len(rolls) == 1 and rolls[0][0] == pytest.approx(-1.4) and rolls[0][1] == pytest.approx(-1.4, abs=.1)
    assert r.picked == butt and (butt or r.reasons == ["not a butt"])
