import json

import numpy as np
import pytest

from rover_comms.frame import Alignment
from rover_comms.mission import PROFILES, Mission
from rover_comms.security import Sealer, new_keys, next_boot
from rover_comms.store import Store
from rover_comms.wire import Heartbeat, Kind, Mode, Record, Records, Status, label_name

M = Mission((31.25, 34.79), (60, 40), (1, 2, 3))


def test_messages_survive_packing():
    r = Record(7, Kind.SEEN, (3, 1), 9, 4, (-12.34, 250.5), 1.5, .8)
    q = Records.unpack(Records((3, 1), 2, 7, (r,)).pack()).records[0]
    assert np.allclose(q.xy, r.xy, atol=.011) and r.sigma <= q.sigma < 1.05 * r.sigma and q.owner == r.owner
    h = Heartbeat(Status((1, 2), 1.0, .5, Mode.WAITING, .5, .9, True), 8, {3: 1, 0xF000: 8}, {(1, 1): 5, (200, 2): 7})
    g = Heartbeat.unpack(h.pack())
    assert (g.clock, g.claims, g.heads, g.status.needs_emptying, g.status.mode) == (8, h.claims, h.heads, True, Mode.WAITING)
    assert Heartbeat.unpack(Heartbeat(Status()).pack()).status.xy is None
    assert label_name(99) == "type_99"


def test_forged_replayed_and_foreign_frames_are_dropped(tmp_path):
    keys = new_keys()
    a, b = Sealer(1, 1, M.tag, keys), Sealer(2, 1, M.tag, keys)
    f = a.seal(1, b"hello")
    assert b.open(f).body == b"hello" and b.open(f) is None
    for i in range(len(f)):
        assert b.open(f[:i] + bytes([f[i] ^ 1]) + f[i + 1:]) is None
    assert Sealer(3, 1, M.tag, new_keys()).open(a.seal(1, b"x")) is None
    assert Sealer(3, 1, M.tag + 1, keys).open(a.seal(1, b"x")) is None
    late, newer = a.seal(1, b"late"), a.seal(1, b"newer")
    assert b.open(newer) and b.open(late) and b.open(late) is None
    assert b.open(Sealer(1, 2, M.tag, keys).seal(1, b"restarted")) and b.open(a.seal(1, b"old boot")) is None
    assert [next_boot(tmp_path / "boot") for _ in range(3)] == [1, 2, 3]


def test_store_converges_in_any_order():
    full, rng = Store(), np.random.default_rng(0)
    for i in range(1, 41):
        full.append((1, 1), Record(i, Kind.SEEN if i % 3 else Kind.COLLECTED, (1, 1), i - (i % 3 == 0), 1, (i, 0)))
    parts, lo = [], 0
    while lo < 40:
        parts.append(full.since((1, 1), lo, 5))
        lo = parts[-1].hi
    other = Store()
    while other.heads.get((1, 1), 0) < 40:
        other.merge(parts[rng.integers(len(parts))])
    assert other.items() == full.items() and len(full.items()) == 14


def test_mission_file_blocks_and_gps(tmp_path):
    m = Mission((31.25, 34.79), (60, 40), (1, 2, 3), turn=.3, profile=PROFILES["duty1"], drops=((0, 1), (2, 3)))
    m.save(tmp_path / "m.json")
    n = Mission.load(tmp_path / "m.json")
    assert n == m and n.tag == m.tag and n.tag != M.tag
    assert all(m.block_at(c) == i for i, c in enumerate(m.centres)) and m.block_at((99, 0)) is None
    assert sorted(b for r in m.rovers for b in m.sector(r)) == list(range(24))
    assert np.allclose(m.from_gps(*m.to_gps((120, -80))), (120, -80))
    lat = m.origin[0] + .001                     # WGS84: one degree of latitude is 110.86 km at 31.25 deg
    assert np.isclose(np.linalg.norm(m.from_gps(lat, m.origin[1])), 110.86, atol=.02)


@pytest.mark.parametrize("source, limit", [("gps", 4.0), ("rtk", .1)])
def test_alignment_finds_the_frame_and_reports_honest_error(source, limit):
    rng, bias = np.random.default_rng(1), {"gps": 1.5, "rtk": .02}[source]
    inside = 0
    for _ in range(60):
        al, t, c, s = Alignment(drift=0), rng.uniform(-np.pi, np.pi), 0, 0
        R = np.array([[np.cos(t), -np.sin(t)], [np.sin(t), np.cos(t)]])
        shift, off = rng.uniform(-50, 50, 2), rng.normal(0, bias, 2)
        for d in np.linspace(0, 20, 40):
            p = np.array([d, 3 * np.sin(d / 3)])
            al.move(p)
            al.add(p, R @ p + shift + off + rng.normal(0, bias / 2, 2), bias / 2, source)
        q = np.array([10.0, 2.0])
        e = np.linalg.norm(al.to_map(q) - (R @ q + shift))
        assert e < limit * 1.5 and np.allclose(al.to_odom(al.to_map(q)), q)
        inside += e < 2.45 * al.sigma(q)          # 95 % circle
    assert inside >= 53


def test_one_marker_is_enough():
    al = Alignment()
    assert not al.ready and al.sigma((0, 0)) > 100
    al.add((2, 0), (5, 5), .02, "marker", turn=np.pi / 2)
    assert al.ready and np.allclose(al.to_map((3, 0)), (5, 6))
    al.move((2, 0)); al.move((52, 0))
    assert .9 < al.sigma((2, 0)) < 1.1            # 2 % of 50 m driven since
