import random

import numpy as np

from rover_comms.areas import drop_turn, leave_drop, next_block
from rover_comms.mission import DROP, Mission
from rover_comms.node import Node, Scout, stop_frame
from rover_comms.security import Sealer, new_keys
from rover_comms.sim.world import Setup, Trouble, run
from rover_comms.wire import Kind, Record, Records, Type

M, KEYS = Mission((31.25, 34.79), (60, 40), (1, 2, 3)), new_keys()


def node(i, boot=1):
    return Node(i, boot, M, KEYS, random.Random(i))


def talk(nodes, t0, t1, loss=0.0, rng=random.Random(0)):
    for k in range(int(round((t1 - t0) * 10))):
        t = t0 + k / 10
        for n in nodes:
            for f in n.tick(t):
                for o in nodes:
                    if o is not n and rng.random() >= loss:
                        o.receive(f, t)
    return t1


def test_simultaneous_claims_have_one_winner():
    a, b = node(1), node(2)
    assert a.claim(5, 0) and b.claim(5, 0)
    t = talk([a, b], 0, 5)
    assert a.claim(5, t) and not b.claim(5, t) and 5 not in b.mine


def test_claims_of_a_lost_rover_lapse_and_it_wins_them_back_if_it_was_first():
    a, b = node(1), node(2)
    a.claim(5, 0)
    t = talk([a, b], 0, 10)
    assert not b.claim(5, t + 30)
    assert b.claim(5, t + 50)
    talk([a, b], t + 50, t + 60)
    assert a.holder(5, t + 60) == b.holder(5, t + 60) == 1


def test_finished_block_is_never_offered_before_the_news_arrives():
    a, b = node(1), node(2)
    a.claim(0, 0)
    t = talk([a, b], 0, 10)
    a.finish(0)
    while a.beats[0] <= t + 5 and 0 not in b.store.done():
        for f in a.tick(t):
            if f[0] & 15 == Type.HEARTBEAT:          # the record itself is lost
                b.receive(f, t)
        assert b.holder(0, t) == 1
        t += .1
        if t > 12:
            break
    t = talk([a, b], t, t + 20)
    assert 0 in b.store.done() and b.holder(0, t) is None


def test_records_arrive_despite_loss_and_through_a_third_rover():
    a, b, c = node(1), node(2), node(3)
    for i in range(60):
        a.record(Kind.SEEN, label=3, xy=(i / 10, 0), sigma=.5)
    t = talk([a, b], 0, 200, loss=.5)
    assert len(b.store.items()) == 60
    talk([b, c], t, t + 200, loss=.5)                # c never hears a
    assert c.store.items() == b.store.items()


def test_queue_at_the_drop_point():
    a, b, c = node(1), node(2), node(3)
    nodes, t = [a, b, c], 0
    for n in (c, a, b):
        drop_turn(n, (0, 0), t)
        t = talk(nodes, t, t + 5)
    order = []
    for _ in range(3):
        now = [n for n in nodes if DROP in n.mine and drop_turn(n, (0, 0), t)[1]]
        assert len(now) == 1
        order.append(now[0].me)
        leave_drop(now[0])
        t = talk(nodes, t, t + 5)
    assert order == [3, 1, 2]


def test_drone_can_report_but_not_claim_finish_or_collect():
    a, s = node(1), Scout(200, 1, M, KEYS)
    for i in range(30):
        s.report(Kind.SEEN, 1, (i, 0), 1.0)
    s.report(Kind.AVOID, 11, (3, 3), 1.0)
    for _ in range(6):
        a.receive(s.next_frame(), 0)
    assert len(a.store.items()) == 30 and len(a.store.avoid()) == 1
    bad = Records((200, 1), 31, 32, (Record(32, Kind.DONE, (0, 0), 4),))
    a.receive(s.sealer.seal(Type.RECORDS, bad.pack()), 0)
    fake = Records((2, 1), 0, 1, (Record(1, Kind.SEEN, (2, 1), 1, 1, (0, 0)),))
    a.receive(s.sealer.seal(Type.RECORDS, fake.pack()), 0)
    a.receive(s.sealer.seal(Type.STOP, b""), 0)
    assert not a.store.done() and len(a.store.items()) == 30 and not a.stopped
    a.receive(stop_frame(Sealer(240, 1, M.tag, KEYS)), 0)
    assert a.stopped


def test_unknown_record_kinds_are_passed_on():
    a, b = node(1), node(2)
    new = Records((3, 1), 0, 1, (Record(1, 77, (3, 1), 1, 50, (1, 1)),))
    a.receive(Sealer(3, 1, M.tag, KEYS).seal(Type.RECORDS, new.pack()), 0)
    talk([a, b], 0, 30)
    assert next(iter(b.store)).kind == 77


def test_one_rover_alone_covers_everything():
    n, seen = node(2), []
    while (b := next_block(n, (0, 0), 0.0)) is not None:
        seen.append(b)
        n.finish(b)
    assert sorted(seen) == list(range(24)) and set(seen[:8]) == set(M.sector(2))


def test_rovers_finish_with_a_bad_link_and_a_lost_rover():
    r = run(Setup(size=(40, 30), density=.1, rovers=3, trouble=Trouble(.6, 5, .2), dead=(2, 300)), 1)
    assert np.isfinite(r.covered) and r.agreed and r.clash_longest < 60
