"""The adapter with the vision thread's real map and navigation. Needs ../vision or $ROVER_VISION_DIR."""
import os
import random
import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, os.environ.get("ROVER_VISION_DIR", str(Path(__file__).parents[2] / "vision")))
pytest.importorskip("rover_vision")
import rover_vision.mission as vm  # noqa: E402
from rover_vision.garbage_map import GarbageMap  # noqa: E402
from rover_vision.sim import Sidewalk, SimRover, TruthDetector  # noqa: E402
from rover_vision.types import GraspResult, GraspTarget, Outcome, ReportState  # noqa: E402

from rover_comms.fleet import Fleet  # noqa: E402
from rover_comms.links import lora_airtime  # noqa: E402
from rover_comms.mission import Mission  # noqa: E402
from rover_comms.node import Node, Scout  # noqa: E402
from rover_comms.runner import Comms  # noqa: E402
from rover_comms.security import new_keys  # noqa: E402
from rover_comms.sim.channel import Channel, Trouble  # noqa: E402
from rover_comms.wire import Kind  # noqa: E402

KEYS = new_keys()


class Port:
    def __init__(self, ch, me):
        self.ch, self.me, self.now = ch, me, 0.0
        ch.join(me)

    def send(self, f):
        self.ch.send(self.me, f, self.now)

    def poll(self):
        return self.ch.poll(self.me, self.now)


def comms(ch, me, m, shift=(0, 0), sigma=.03):
    c = Comms(Node(me, 1, m, KEYS, random.Random(me), lora_airtime), Port(ch, me))
    c.align.add((0, 0), shift, sigma, "marker", turn=0.0, turn_sigma=.005)
    return c


def spin(ch, cs, t0, t1):
    for t in np.arange(t0, t1, .1):
        for c in cs:
            c.link.now = t
            c.spin(t)
        ch.step(t)


def see(gmap, xy, stamp, label="can", n=3):
    cov = tuple(map(tuple, (np.eye(3) * 1e-5).tolist()))
    for k in range(n):
        gmap.observe(np.zeros(3), [GraspTarget("x", stamp, label, .9, (*xy, 0), 0, .1, .06, (0, 0, 1), cov, .1)],
                     lambda p: np.zeros(len(p), bool), stamp + k * .1)
    return next(t for t in gmap.tracks.values() if np.allclose(t.xy, xy, atol=.05))


M = Mission((31.25, 34.79), (40, 40), (1, 2))


@pytest.fixture
def pair():
    ch = Channel(0, Trouble(loss=.3))
    a, b = comms(ch, 1, M), comms(ch, 2, M, shift=(10, 0))           # b's own frame is shifted by 10 m
    return ch, a, b, Fleet(GarbageMap("a"), a), Fleet(GarbageMap("b"), b)


def test_claims_items_and_outcomes_cross_frames(pair):
    ch, a, b, fa, fb = pair
    t = see(fa.map, (12, 5), 0)                       # outside any block of a's: worth sharing
    fa.sync(1)
    spin(ch, (a, b), 1, 30)
    fb.sync(30)
    tb = next(iter(fb.map.tracks.values()))
    assert tb.remote and tb.label == "can" and np.allclose(tb.xy, (2, 5), atol=.05)
    assert fa.claim(t, 30)
    spin(ch, (a, b), 30, 50)
    assert not fb.free(tb, 50) and not fb.claim(tb, 50)
    fa.map.result(t.id, Outcome.SUCCESS, 51)
    fa.sync(51)
    spin(ch, (a, b), 51, 80)
    fb.sync(80)
    assert tb.state == ReportState.COLLECTED
    fa.sync(51 + 130); spin(ch, (a, b), 181, 200)     # idle: the block is given back
    assert fb.free(tb, 200)


def test_drone_hint_leads_to_a_visit_and_avoid_spots_arrive(pair):
    ch, a, b, fa, fb = pair
    s = Scout(200, 1, M, KEYS)
    s.report(Kind.SEEN, 4, (3, 3), 1.0, .6)
    ch.join(200)
    for t in range(0, 20, 4):
        ch.send(200, s.next_frame(), t)
        spin(ch, (a, b), t, t + 4)
    fa.report_avoid((1, 1))
    spin(ch, (a, b), 20, 60)
    fb.sync(60)
    hint = fb.map.confirmed()[0]
    assert hint.remote and hint.label == "bottle" and hint.target is None
    xy, err, label = fb.avoid()[0]
    assert np.allclose(xy, (-9, 1), atol=.05) and err < .1 and label == "dog_poop"


def test_no_position_or_no_link_means_working_alone():
    ch = Channel(0, Trouble(loss=1.0))
    c = Comms(Node(1, 1, M, KEYS), Port(ch, 1))
    f = Fleet(GarbageMap("a"), c)
    t = see(f.map, (3, 3), 0)
    f.sync(1)
    assert f.free(t, 1) and f.claim(t, 1) and not c.node.mine


def test_two_real_missions_share_a_sidewalk(monkeypatch):
    monkeypatch.setattr(vm, "Fleet", Fleet)           # the one import that changes in mission.py
    length, width = 6.0, 2.0
    world, ch = Sidewalk(length, width, 12, seed=3), Channel(3, Trouble(loss=.3, delay=1))
    m = Mission((31.25, 34.79), (length, width), (1, 2), block=2.0)
    area = [(0, 0), (length, 0), (length, width), (0, width)]
    rovers = []
    for me, start in ((1, (0.0, .35, 0.0)), (2, (length, width - .35, np.pi))):
        r = SimRover(world, start, me)
        c = comms(ch, me, m, shift=(-length / 2, -width / 2))
        rovers.append([r, vm.Mission(r.nominal, TruthDetector(r, seed=me), area, name=f"r{me}", fleet_port=c), c, None])
    t, both = 0.0, 0
    while t < 1500 and any(x[1].mode != vm.Mode.DONE for x in rovers):
        spin(ch, [x[2] for x in rovers], t, t + .5)
        t += .5
        for x in rovers:
            r, mission, _, batch = x
            if batch and t >= batch[0]:
                for g in batch[1].targets:
                    left = [b for b in world.items if not b.taken]
                    b = min(left, key=lambda b: np.linalg.norm(np.array(g.position) - r.truth(b)[0]), default=None)
                    ok = b is not None and np.linalg.norm((np.array(g.position) - r.truth(b)[0])[:2]) < .0095
                    if ok:
                        world.take(b)
                    mission.on_grasp_result(GraspResult(g.id, Outcome.SUCCESS if ok else Outcome.MISSED, t))
                x[3] = batch = None
            if batch is None and mission.mode != vm.Mode.DONE:
                img, z = r.frame(image=False)
                step = mission.step(img, z, r.odom.copy(), t)
                r.drive(step.command, .5)
                if step.batch:
                    x[3] = (t + 7.5 * len(step.batch.targets), step.batch)
        held = [{a for a in x[2].node.mine if a < 3} for x in rovers]
        both += bool(held[0] & held[1])
    picked = sum(b.taken for b in world.items)
    print(f"{picked}/12 in {t:.0f} s, same block claimed by both for {both * .5:.1f} s")
    assert picked >= 11 and both * .5 < 20
