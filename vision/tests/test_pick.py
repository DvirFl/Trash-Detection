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
    def __init__(self, butt, yaw, dead=0.0008, off=(0.004, -0.003), ground_colour=128):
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

    def start(self, q):
        self.q = self.goal = np.array(q, float)

    def tool(self):
        return self.q + self.off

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
            gap = self.goal - self.q
            self.q = self.q + np.where(np.abs(gap) > self.dead / 2, gap * 0.25, 0)
        self.old.append((self.picture(), self.t))
        return self.old[max(0, len(self.old) - 3)]


def pick(bench, start, folder=None, **kw):
    picker = Picker(CAM, Gantry(), start, Settings(**kw))
    bench.start(picker.first())
    rec = Recorder(folder, start=start) if folder else None
    end = run(picker, bench.take, bench, rec, clock=lambda: bench.t)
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
    assert end.state == State.READY and end.seen == {"hidden": True}
    assert np.linalg.norm(b.filter - b.tool()[:2]) < 0.004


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
