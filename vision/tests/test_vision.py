import json

import numpy as np
import pytest

from rover_vision.camera import BASE_Z, Camera, rot
from rover_vision.detect import nms, tile_origins
from rover_vision.fleet import Fleet, MemoryBus, wgs84_to_map
from rover_vision.garbage_map import GarbageMap, recall, to_base
from rover_vision.learn import SampleLog
from rover_vision.localize import find_crack, find_filter, localize, on_rover, plausible
from rover_vision.plan import MIN_RADIUS, REACH, Command, PickZone, astar, dock, lanes, safe, steer, stop_pose
from rover_vision.terrain import BLOCKED, TerrainMap
from rover_vision.types import Detection, GarbageReport, GraspBatch, GraspResult, GraspTarget, Outcome, ReportState

CAM = Camera.mast()
COV2 = ((1e-4, 0.0), (0.0, 1e-4))


def boxed(cam, p, yaw, length=0.03, width=0.0078, z=0.0):
    """Detection of a butt whose footprint centre is p = (x, y), on ground at height z."""
    u = np.array([np.cos(yaw), np.sin(yaw), 0]) * length / 2
    v = np.array([-np.sin(yaw), np.cos(yaw), 0]) * width / 2
    c = np.array([*p, -BASE_Z + z + width / 2])
    return Detection(cam.project([c - u - v, c + u - v, c + u + v, c - u + v])[0], 0.9)


def depth_of(cam, height):
    """Depth image of a surface z = height(x, y) above flat ground, by fixed-point iteration."""
    v, u = np.mgrid[0:cam.height, 0:cam.width]
    r = cam.rays(np.column_stack([u.ravel(), v.ravel()]) + 0.5)
    h = np.zeros(len(r))
    for _ in range(4):
        z = (-BASE_Z + h - cam.t[2]) / r[:, 2]
        p = cam.t + r * z[:, None]
        h = height(p[:, 0], p[:, 1])
    return np.where(z > 0, z, np.inf).reshape(u.shape)


def item(p, yaw, top):
    def h(x, y):
        a = (x - p[0]) * np.cos(yaw) + (y - p[1]) * np.sin(yaw)
        b = -(x - p[0]) * np.sin(yaw) + (y - p[1]) * np.cos(yaw)
        return np.where((np.abs(a) < 0.015) & (np.abs(b) < 0.004), top, 0.0)
    return h


def test_projection_round_trip():
    p = np.array([[0.4, 0.1, -BASE_Z], [1.2, -0.3, -BASE_Z]])
    px, z = CAM.project(p)
    assert np.allclose(CAM.on_plane(px, np.array([0, 0, 1.0]), -BASE_Z), p)
    assert np.allclose(CAM.t + CAM.rays(px) * z[:, None], p)
    assert CAM.sees(np.array([[0.44, 0.35, -BASE_Z]])).all()       # the pick zone is in view


@pytest.mark.parametrize("yaw", [-1.2, 0.0, 0.7, 1.5])
@pytest.mark.parametrize("p", [(0.4, 0.07), (0.9, -0.3)])
def test_localize_flat(p, yaw):
    t = localize(CAM, boxed(CAM, p, yaw))
    assert np.allclose(t.position, [*p, -BASE_Z], atol=5e-4)
    assert abs(np.sin(t.yaw - yaw)) < 0.01
    assert t.length == pytest.approx(0.03, abs=1e-3)


@pytest.mark.parametrize("top, z", [(0.0078, 0.0), (0.001, 0.0), (-0.010, -0.0178)],
                         ids=["lying", "crushed", "in crack"])
def test_surface_height_from_depth(top, z):
    p, yaw = (0.45, 0.0), 0.4
    t = localize(CAM, boxed(CAM, p, yaw, z=z), depth_of(CAM, item(p, yaw, top)))
    assert t.position[2] + BASE_Z == pytest.approx(z, abs=0.002)
    assert np.allclose(t.position[:2], p, atol=0.003)


def test_localize_on_slope():
    slope = np.tan(np.radians(6))
    n = np.array([-slope, 0, 1]) / np.hypot(slope, 1)
    t = localize(CAM, boxed(CAM, (0.5, 0.0), 1.57, z=slope * 0.5), depth_of(CAM, lambda x, y: slope * x))
    assert np.allclose(t.normal, n, atol=0.01)
    assert t.position[2] + BASE_Z == pytest.approx(slope * 0.5, abs=0.002)


def test_crack_from_wrist_view():
    wrist = Camera(848, 480, 440.0, rot("y", np.pi / 2) @ np.array([[0, 0, 1], [-1, 0, 0], [0, -1, 0]], float),
                   np.array([0.4, 0.0, -BASE_Z + 0.14]))
    a = 0.5
    z = depth_of(wrist, lambda x, y: np.where(np.abs(-(x - 0.4) * np.sin(a) + y * np.cos(a)) < 0.0075, -0.02, 0.0))
    t = find_crack(wrist, z, localize(CAM, boxed(CAM, (0.4, 0.0), a)))
    assert t.crack_yaw == pytest.approx(a, abs=0.06)
    assert t.crack_width == pytest.approx(0.015, abs=0.003)
    assert np.allclose(t.crack_point, (0.4, 0.0), atol=0.001)
    flat = find_crack(wrist, depth_of(wrist, lambda x, y: 0 * x), t.__class__(**{**t.__dict__, "crack_yaw": None}))
    assert flat.crack_yaw is None


def test_messages_survive_json():
    t = localize(CAM, boxed(CAM, (0.4, 0), 0.3), id="a")
    assert np.allclose(GraspTarget.from_json(t.to_json()).cov, t.cov)
    r = GraspResult.from_json(GraspResult("a", Outcome.MISSED, 1.0).to_json())
    assert r.outcome == Outcome.MISSED


def test_tiles_cover_and_nms_merges():
    o = tile_origins(1920, 640, 128)
    assert o[0] == 0 and o[-1] == 1280 and max(np.diff(o)) <= 512
    box = np.array([[0, 0], [30, 0], [30, 9], [0, 9]], float)
    far = Detection(box + 100, 0.5)
    assert len(nms([Detection(box, 0.9), Detection(box + 1, 0.8), Detection(box[:] * [0.5, 1], 0.4), far])) == 2


def targets(*xy):
    return [GraspTarget(f"{i}", 0, "cigarette_butt", 0.8, (*p, -BASE_Z), 0, 0.03, 0.008, (0, 0, 1),
                        tuple(map(tuple, np.eye(3) * 1e-5)), 0.1) for i, p in enumerate(xy)]


def test_map_keeps_neighbours_apart_and_forgets_ghosts():
    m, pose = GarbageMap(), np.array([1.0, 2.0, np.pi / 2])
    see = lambda p: np.ones(len(p), bool)
    for t in range(3):
        m.observe(pose, targets((0.5, 0.0), (0.5, 0.055)), see, t)
    assert len(m.confirmed()) == 2
    assert sorted(t.xy[0].round(3) for t in m.confirmed()) == [0.945, 1.0]
    for t in range(3, 20):
        m.observe(pose, targets((0.5, 0.0)), see, t)
    assert len(m.confirmed()) == 1


def test_map_gives_up_after_repeated_misses():
    m = GarbageMap()
    for t in range(3):
        m.observe(np.zeros(3), targets((0.5, 0)), lambda p: np.ones(len(p), bool), t)
    i = m.confirmed()[0].id
    for _ in range(3):
        m.result(i, Outcome.MISSED, 5)
    assert not m.confirmed()


def rover(bus, name):
    m = GarbageMap(name)
    return m, Fleet(m, bus.join(name))


def test_fleet_shares_claims_and_clears():
    bus = MemoryBus()
    (ma, a), (mb, b) = rover(bus, "a"), rover(bus, "b")
    for t in range(3):
        ma.observe(np.zeros(3), targets((0.5, 0)), lambda p: np.ones(len(p), bool), t)
    a.sync(3); b.sync(3)
    ta, tb = ma.confirmed()[0], mb.confirmed()[0]
    assert tb.remote
    assert a.claim(ta, 4)
    b.sync(5)
    assert not b.claim(tb, 5)
    assert b.free(tb, 4 + a.lease + 1)                  # the claim expires if rover a dies
    ma.result(ta.id, Outcome.SUCCESS, 20)
    a.sync(20); b.sync(21)
    assert not mb.confirmed()


def test_simultaneous_claims_have_one_winner():
    bus = MemoryBus()
    (ma, a), (mb, b) = rover(bus, "a"), rover(bus, "b")
    for m in (ma, mb):
        for t in range(3):
            m.observe(np.zeros(3), targets((0.5, 0)), lambda p: np.ones(len(p), bool), t)
    ta, tb = ma.confirmed()[0], mb.confirmed()[0]
    assert a.claim(ta, 5) and b.claim(tb, 5)
    a.sync(6); b.sync(6)
    assert a.free(ta, 6) and not b.free(tb, 6)


def test_drone_report_in_wgs84():
    origin = (31.25, 34.79)
    bus = MemoryBus()
    m = GarbageMap("a")
    f = Fleet(m, bus.join("a"), origin)
    lat = origin[0] + np.degrees(3 / 6378137)
    bus.join("drone").publish(GarbageReport("drone", "drone", "1", 0, "wgs84", (lat, origin[1]),
                                            ((0.25, 0), (0, 0.25)), "cigarette_butt", 0.6).to_json())
    f.sync(1)
    assert np.allclose(m.confirmed()[0].xy, [0, 3], atol=0.01)
    assert wgs84_to_map(origin, origin) == (0, 0)


def wall_grid():
    g = TerrainMap((-1, -1, 4, 3))
    g.score[:] = -5
    i, j = g.index([1.5, 0.5])
    g.score[i - 1:i + 2, j - 1:j + 2] = 5
    return g


def test_astar_goes_round_and_safety_check_stops():
    g = wall_grid()
    path = astar(g, (0, 0.5), (3, 0.5))
    assert np.linalg.norm(path - [1.5, 0.5], axis=1).min() > 0.35
    assert safe(g, (0, 0.5, 0), Command(v=0.25))
    assert not safe(g, (1.0, 0.5, 0), Command(v=0.25))
    assert safe(g, (1.0, 0.5, 0), Command(v=-0.1))


def test_curb_drop_is_blocked():
    g = TerrainMap((-1, -2, 3, 2))
    g.update(CAM, depth_of(CAM, lambda x, y: np.where(y > 0.3, -0.12, 0.0)), (0, 0, 0))
    s = g.state()
    assert s[tuple(g.index([0.8, 0.45]))] == BLOCKED
    assert s[tuple(g.index([0.8, 0.0]))] == 0


def test_lanes_cover_rotated_area():
    a = 0.6
    R = np.array([[np.cos(a), -np.sin(a)], [np.sin(a), np.cos(a)]])
    w = lanes(np.array([[0, 0], [6, 0], [6, 2], [0, 2]]) @ R.T) @ R
    assert w.min() >= 0.44 and w[:, 0].max() <= 5.56 and w[:, 1].max() <= 1.56
    ys = np.unique(w[:, 1].round(2))
    assert np.diff(ys).max() <= 0.76


def test_steering_respects_turning_radius():
    for b in np.radians([-24, 10, 24]):
        c = steer(b, 0.2, 0.25)
        assert abs(c.w) <= c.v / MIN_RADIUS + 1e-9
    assert steer(1.0, 1, 0.25).v == 0


@pytest.mark.parametrize("start", [(1.2, 0.5), (0.9, -0.6), (0.2, 0.3), (-0.5, 0.1), (0.3, 0.05)])
def test_dock_reaches_pick_zone(start):
    x, y = start
    for _ in range(200):
        c = dock((x, y))
        if c == Command():
            break
        a = (c.w if c.v else c.spin) * 0.2
        x, y = x - c.v * 0.2, y
        x, y = x * np.cos(a) + y * np.sin(a), -x * np.sin(a) + y * np.cos(a)
    assert PickZone().contains((x, y))


def test_sample_log_labels_from_grasps(tmp_path):
    log = SampleLog(tmp_path, max_per_minute=2)
    img, d = np.zeros((1440, 1920, 3), np.uint8), boxed(CAM, (0.4, 0), 0)
    unsure = Detection(d.corners, 0.3)
    for t in range(5):
        log.frame(img, [unsure], now=100 + t)
    log.grasp(img, d, Outcome.SUCCESS, now=110)
    meta = [json.loads(p.read_text()) for p in sorted(tmp_path.glob("*.json"))]
    assert [m["reason"] for m in meta] == ["unsure", "unsure", "picked"]
    assert all(0 <= v <= 640 for v in np.ravel(meta[-1]["target"]))


def test_rejects_rover_parts_and_bottles():
    assert not plausible(localize(CAM, boxed(CAM, (0.6, 0), 0, 0.2, 0.06)))
    assert plausible(localize(CAM, boxed(CAM, (0.6, 0), 0)))
    wheel = boxed(CAM, (0.3, 0.2), 0, z=0.12)
    assert on_rover(CAM, np.full((1440, 1920), CAM.project([0.3, 0.2, -BASE_Z + 0.124])[1][0]), wheel)
    assert not on_rover(CAM, depth_of(CAM, lambda x, y: 0 * x), boxed(CAM, (0.34, 0.0), 0))
    g = TerrainMap((-1, -1, 3, 1))
    g.update(CAM, depth_of(CAM, lambda x, y: np.where((x < 0.36) & (np.abs(y) > 0.13) & (np.abs(y) < 0.3), 0.1, 0.0)), (0, 0, 0))
    assert not (g.state() == BLOCKED).any()


def test_measures_height_of_larger_items():
    def can(x, y):
        return np.where((np.abs(x - 0.6) < 0.055) & (np.abs(y) < 0.03), 0.055, 0.0)
    c = np.array([0.6, 0, -BASE_Z + 0.0275])
    q = CAM.project(c + np.array([[-0.055, -0.03, 0], [0.055, -0.03, 0], [0.055, 0.03, 0], [-0.055, 0.03, 0]]))[0]
    t = localize(CAM, Detection(q, 0.9, "can"), depth_of(CAM, can))
    assert t.height == pytest.approx(0.055, abs=0.005)
    assert np.allclose(t.position, [0.6, 0, -BASE_Z], atol=0.006)


def test_batch_survives_json_and_label_is_voted():
    t = targets((0.5, 0.0))[0]
    b = GraspBatch.from_json(GraspBatch("x", 1.0, [t, t]).to_json())
    assert len(b.targets) == 2 and b.targets[0].label == t.label
    m = GarbageMap()
    for i, label in enumerate(["wrapper", "bag", "wrapper", "wrapper"]):
        m.observe(np.zeros(3), [GraspTarget(**{**t.__dict__, "label": label})], lambda p: np.ones(len(p), bool), i)
    assert [x.label for x in m.confirmed()] == ["wrapper"]


@pytest.mark.parametrize("label", ["cigarette_butt", "can"])
def test_stop_pose_puts_item_in_its_zone(label):
    xy = np.array([2.0, 1.0])
    for z in REACH.dock_zones(label):
        assert np.allclose(to_base(stop_pose(np.array([0.5, 0.2, 0.3]), xy, z), xy), [z.x, z.y], atol=1e-6)
        assert REACH.in_front(label, (z.x + z.dx * 0.9, z.y - z.dy * 0.9))


@pytest.mark.parametrize("start", [(1.2, 0.5), (0.9, -0.6), (0.2, 0.3)])
def test_dock_reaches_zone_on_the_other_side(start):
    x, y = start
    z = PickZone(0.5, -0.2, 0.035, 0.05)
    for _ in range(300):
        c = dock((x, y), z)
        if c == Command():
            break
        a = (c.w if c.v else c.spin) * 0.2
        x -= c.v * 0.2
        x, y = x * np.cos(a) + y * np.sin(a), -x * np.sin(a) + y * np.cos(a)
    assert z.contains((x, y))


def test_recall_follows_the_rover():
    m, a, b = GarbageMap(), np.array([0, 0, 0.0]), np.array([0.7, -0.35, 0.2])
    for i in range(3):
        m.observe(a, targets((0.5, 0.0)), lambda p: np.ones(len(p), bool), i)
    t = m.confirmed()[0]
    g = recall(t, b)
    assert g.from_memory and np.allclose(g.position[:2], to_base(b, [0.5, 0.0]), atol=1e-6)
    assert g.yaw == pytest.approx(-0.2) and np.array(g.cov)[0, 0] > np.array(t.target.cov)[0, 0]


@pytest.mark.parametrize("yaw", [0.3, 0.3 + np.pi, -2.0])
def test_filter_end_from_colour(yaw):
    import cv2
    img = np.full((1440, 1920, 3), 130, np.uint8)
    u, p = np.array([np.cos(yaw), np.sin(yaw)]), np.array([0.5, 0.0])
    for s0, s1, col in ((-0.015, -0.003, (228, 226, 222)), (-0.003, 0.015, (62, 128, 205))):
        q = boxed(CAM, p + u * (s0 + s1) / 2, yaw, s1 - s0).corners
        cv2.fillConvexPoly(img, q.round().astype(np.int32), col)
    d = boxed(CAM, p, yaw)
    t = find_filter(CAM, img, d, localize(CAM, d))
    assert abs(np.angle(np.exp(1j * (t.filter_yaw - yaw)))) < 0.05
    assert np.allclose(t.filter_point, p + u * 0.006, atol=0.003)
    white = np.where(img == [62, 128, 205], np.uint8(225), img).astype(np.uint8)
    assert find_filter(CAM, white, d, localize(CAM, d)).filter_point is None
