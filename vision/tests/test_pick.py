import json

import cv2
import numpy as np
import pytest

from rover_vision.pick import ArmKinematics, Picker, Recorder, Settings, State, replay, run
from rover_vision.servo import HandCamera

CAM = HandCamera(1000.0, (480, 360))


class Gantry:
    """The simplest tool: joints are x, y, height and heading. Shows that the picker is not tied to one arm."""
    def solve(self, x, y, height, yaw):
        return np.array([x, y, height, yaw], float)

    def forward(self, q):
        return tuple(q)


class Bench:
    """Camera, clock and servos with a dead band, play and a wrong calibration, for a butt on paving. 15 pictures per second, 0.1 s old."""
    def __init__(self, butt, yaw, dead=0.0008, off=(0.004, -0.003), ground_colour=128, floor=0.0, kick=None, controller=False, sole=0.0):
        rng = np.random.default_rng(3)
        self.k = 5000                                               # texture px per m
        g = cv2.GaussianBlur(rng.normal(ground_colour, 45, (1000, 1000)), (0, 0), 3)
        self.tex = np.clip(g[..., None] * [0.95, 1, 1.02], 0, 255).astype(np.uint8)
        self.zero = np.array(butt) - 0.1
        u = np.array([np.cos(yaw), np.sin(yaw)])
        for a, b, colour in ((-13.5, 13.5, (225, 230, 235)), (-13.5, 7, (70, 140, 205))):
            mid = 500 + u * (a + b) / 2 * 5
            cv2.fillPoly(self.tex, [cv2.boxPoints((tuple(map(float, mid)), ((b - a) * 5, 40), float(np.degrees(yaw)))).astype(np.int32)], colour)
        self.filter = np.array(butt) + u * (-3.25e-3)
        self.dead, self.off, self.t = dead, np.array([*off, 0, 0]), 0.0
        self.q = self.goal = None
        self.old = []
        self.controller, self.extra = controller, np.zeros(4)
        self.sole = sole                                            # m, how far the foot reaches below the tips
        self.floor, self.kick, self.dragged, self.touches = floor, kick, 0.0, 0

    def start(self, q):
        self.q = self.goal = np.array(q, float)

    def tool(self):
        """x, y, height above the real ground, heading. The ground stops the foot."""
        x, y, h, yaw = self.q + self.off
        return np.array([x, y, max(h - self.floor, self.sole), yaw])

    def foot(self):
        return bool(self.tool()[2] <= self.sole)

    def read(self):
        return self.q + np.random.default_rng(int(self.t * 1e3)).normal(0, 1e-4, 4)

    def write(self, q):
        self.goal = np.array(q, float)

    def picture(self):
        x, y, h, yaw = self.tool()
        c, s = np.cos(yaw), np.sin(yaw)
        hand = np.array([[-.04, -.04], [.04, -.04], [.04, .04], [-.04, .04]])
        px = CAM.to_pixel(np.column_stack([hand, np.full(4, 0.004 - h)])).astype(np.float32)
        world = hand @ np.array([[c, s], [-s, c]]) + [x, y]
        H = cv2.getPerspectiveTransform(((world - self.zero) * self.k).astype(np.float32), px)
        return cv2.warpPerspective(self.tex, H, (960, 720), borderMode=cv2.BORDER_REFLECT)

    def take(self):
        for _ in range(4):                                          # the servos move while the next picture is on its way
            self.t += 1 / 60
            if self.controller:                                     # adds up what the servo does not follow
                self.extra = np.clip(self.extra + 0.1 * (self.goal - self.q), -self.dead, self.dead)
            gap = self.goal + self.extra - self.q
            was, before = self.foot(), self.q.copy()
            self.q = self.q + np.where(np.abs(gap) > self.dead / 2, gap * 0.25, 0)
            if was and self.foot():
                self.dragged += np.hypot(*(self.q - before)[:2])
            if self.foot() and not was:
                self.touches += 1
                if self.kick and self.touches == 1:                 # the first touch shifts the tool
                    self.off = self.off + [*self.kick, 0, 0]
        self.old.append((self.picture(), self.t))
        return self.old[max(0, len(self.old) - 3)]


def pick(bench, start, folder=None, foot=False, **kw):
    picker = Picker(CAM, Gantry(), start, Settings(**kw))
    bench.start(picker.first())
    rec = Recorder(folder, start=start) if folder else None
    end = run(picker, bench.take, bench, rec, clock=lambda: bench.t, foot=bench.foot if foot else None)
    if rec:
        rec.close()
    return end


@pytest.mark.parametrize("yaw", [0.1, 0.9])
def test_lands_on_the_filter_despite_dead_band_and_wrong_calibration(yaw):
    b = Bench((0.50, 0.20), yaw)
    end = pick(b, (0.506, 0.195, yaw + 0.1))
    assert end.state == State.READY, end.reason
    d = b.filter - b.tool()[:2]
    u = np.array([np.cos(yaw), np.sin(yaw)])
    assert abs(d @ [-u[1], u[0]]) < 0.003 and abs(d @ u) < 0.005 and b.t < 5


def test_hidden_last_centimetre():
    b = Bench((0.50, 0.20), 0.3)
    end = pick(b, (0.495, 0.204, 0.3), blind=0.010)
    assert end.state == State.READY and end.seen["hidden"]
    assert np.linalg.norm(b.filter - b.tool()[:2]) < 0.004


@pytest.mark.parametrize("floor", [-0.005, 0.0, 0.005])
@pytest.mark.parametrize("blind", [0.0, 0.012])
def test_foot_sensor_ends_the_way_down_without_dragging(floor, blind):
    b = Bench((0.50, 0.20), 0.3, floor=floor)
    end = pick(b, (0.495, 0.204, 0.3), foot=True, blind=blind)
    assert end.state == State.READY and b.foot(), end.reason
    assert b.dragged < 0.001
    assert np.linalg.norm(b.filter - b.tool()[:2]) < 0.004


@pytest.mark.parametrize("floor", [-0.003, 0.003])
def test_a_foot_below_the_tips_does_not_raise_the_learned_ground(floor):
    b = Bench((0.50, 0.20), 0.3, floor=floor, sole=0.0065)
    picker = Picker(CAM, Gantry(), (0.495, 0.204, 0.3), Settings(foot=0.0065))
    b.start(picker.first())
    end = run(picker, b.take, b, clock=lambda: b.t, foot=b.foot)
    assert end.state == State.READY, end.reason
    assert abs(picker.floor - floor) < 0.002


def test_works_with_a_controller_that_adds_up_small_moves():
    b = Bench((0.50, 0.20), 0.3, dead=0.004, controller=True)
    end = pick(b, (0.495, 0.204, 0.3), foot=True, blind=0.012, controller=True)
    assert end.state == State.READY, end.reason
    assert np.linalg.norm(b.filter - b.tool()[:2]) < 0.003


@pytest.mark.parametrize("controller", [False, True])
def test_one_look_corrects_once_and_hands_over_up_there(controller, tmp_path):
    b = Bench((0.50, 0.20), 0.3, controller=controller)
    end = pick(b, (0.495, 0.204, 0.2), tmp_path / "p", foot=True, looks=4, height=0.025, controller=controller)
    assert end.state == State.READY, end.reason
    assert 0.022 < b.tool()[2] < 0.028 and b.touches == 0
    assert np.linalg.norm(b.filter - b.tool()[:2]) < 0.003 and abs(b.tool()[3] - 0.3) < 0.1
    rows = [json.loads(l) for l in open(tmp_path / "p/steps.jsonl")]
    moving = [any(r["move"]) for r in rows]
    assert sum(moving) and not any(moving[:3]) and not any(moving[-3:]) and "left" in rows[-1]["seen"]
    b.tex[:], b.old = 128, []
    assert pick(b, (0.495, 0.204, 0.2), looks=4, height=0.025).reason == "butt not found"


def test_tweezer_takes_the_middle_and_waits_until_the_arm_is_near():
    b = Bench((0.50, 0.20), 0.3, controller=True)
    picker = Picker(CAM, Gantry(), (0.495, 0.204, 0.2), Settings(looks=4, height=0.03, controller=True, part="middle"))
    b.start(picker.first() + [0.03, 0.02, 0, 0])                     # still on its way
    b.write(picker.first())
    end = run(picker, b.take, b, clock=lambda: b.t)
    assert end.state == State.READY, end.reason
    assert np.linalg.norm(b.tool()[:2] - [0.50, 0.20]) < 0.003


def test_lifts_before_it_corrects_a_landing_that_slipped():
    b = Bench((0.50, 0.20), 0.3, kick=(-0.0018, 0.0057))            # 6 mm across the butt
    end = pick(b, (0.495, 0.204, 0.3), foot=True)
    assert end.state == State.READY and b.touches == 2 and b.dragged < 0.001, end.reason
    d = b.filter - b.tool()[:2]
    assert abs(d @ [-np.sin(0.3), np.cos(0.3)]) < 0.003


def test_gives_up_when_the_ground_is_not_where_it_should_be():
    assert pick(Bench((0.50, 0.20), 0.3, floor=-0.02), (0.50, 0.20, 0.3), foot=True).reason == "the foot never felt the ground"
    assert pick(Bench((0.50, 0.20), 0.3, floor=0.02), (0.50, 0.20, 0.3), foot=True).reason == "touched something above the ground"


def test_gives_up_when_there_is_no_butt_or_a_joint_is_blocked():
    b = Bench((0.50, 0.20), 0.3)
    b.tex[:] = 128
    assert pick(b, (0.50, 0.20, 0.3)).reason == "butt not found"
    b = Bench((0.50, 0.20), 0.3)
    b.write = lambda q: None
    end = pick(b, (0.505, 0.20, 0.3), stuck=0.004)
    assert end.state == State.GAVE_UP and "blocked" in end.reason


def test_moves_are_small_and_a_record_replays_the_same(tmp_path):
    b, start = Bench((0.50, 0.20), 0.4), (0.494, 0.203, 0.4)
    pick(b, start, tmp_path / "pick1", joint_speed=0.1)
    rows = [json.loads(l) for l in open(tmp_path / "pick1/steps.jsonl")]
    assert len(rows) > 10 and max(max(map(abs, r["move"])) for r in rows) <= 0.1 * 0.2 + 1e-9
    again = Picker(CAM, Gantry(), start, Settings(joint_speed=0.1))
    for row, step in replay(tmp_path / "pick1", again):
        assert step.state.value == row["state"]
        assert np.abs(step.target - row["target"]).max() < 0.002    # pictures were saved as JPEG


def test_kinematics_of_the_arm_package_go_there_and_back():
    import os
    import sys
    from pathlib import Path
    sys.path.insert(0, os.environ.get("ROVER_ARMS_DIR", str(Path(__file__).resolve().parents[2] / "arms")))
    ik, design = pytest.importorskip("rover_arms.ik"), pytest.importorskip("rover_arms.design")
    k = ArmKinematics(design.BY_NAME["fl"], design.GRIPPERS["tweezer_fl"], ik.solve, -design.BASE_Z)
    for want in ((0.50, 0.20, 0.03, 0.4), (0.45, 0.10, 0.0, -0.8)):
        assert np.allclose(k.forward(k.solve(*want)), want, atol=1e-9)
