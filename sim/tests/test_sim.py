import mujoco
import numpy as np
import pytest

from garbage_sim import dataset, litter, rover, scenes
from garbage_sim.control import Noise, Picker
from garbage_sim.render import Camera

EXACT = Noise(xy=0, z=0, yaw=0, size=0)


@pytest.mark.parametrize("name", scenes.SCENES)
def test_scene_settles(name):
    s = scenes.make(name, 3)
    v = s.data.qvel[:6]
    assert np.abs(v).max() < .05                          # rover at rest
    up = s.data.body("base_link").xmat.reshape(3, 3)[2, 2]
    assert up > np.cos(np.radians(4))
    assert not any(w.number for w in s.data.warning)


def test_same_seed_same_result():
    a, b = (Picker(scenes.make("sidewalk", 5)).run() for _ in range(2))
    assert a == b


def test_resting_butt_keeps_its_real_weight():
    """The added grip inertia must not change gravity load on the floor."""
    s = scenes.make("sidewalk", 2)
    f, total = np.zeros(6), 0.0
    target = s.model.body("target").id
    for i, c in enumerate(s.data.contact):
        if target in s.model.geom_bodyid[list(c.geom)]:
            mujoco.mj_contactForce(s.model, s.data, i, f)
            total += f[0] * abs(c.frame[2])
    assert total == pytest.approx(s.item.mass * 9.81, rel=.05)


def test_exact_aim_picks_up_butts():
    assert all(Picker(scenes.make("sidewalk", k), EXACT).run(1).success for k in range(5))


def test_footprint_pose_round_trip():
    item = litter.make("butt_bent", np.random.default_rng(1))
    pos, a = item.body_pose([.4, .1, .004], .7)
    R = np.array([[np.cos(a), -np.sin(a), 0], [np.sin(a), np.cos(a), 0], [0, 0, 1]])
    back, yaw = item.pose(pos, R)
    assert back == pytest.approx([.4, .1, .004]) and yaw == pytest.approx(.7)


def test_close_look_agrees_with_rendered_wrist_image():
    s = scenes.make("crack", 3)
    p = Picker(s)
    assert p.drive(p.look_closer(p.perceive(p.noise)))
    cam = Camera(s.model, 640, 480)
    assert (cam.body_ids(s.data, "fl_cam") == s.model.body("target").id).sum() > 200
    cam.close()


def test_crack_geometry():
    s = scenes.make("crack", 0, crack_width=.02, crack_depth=.02, kind="butt_round")
    assert s.item_pose()[0][2] == pytest.approx(-.02 + s.item.height / 2, abs=.002)


def test_drive_forward_and_turn():
    s = scenes.make("sidewalk", 0)
    for v, w in ((.2, 0.0), (.2, .3)):
        p0, q0 = s.data.qpos[:2].copy(), _yaw(s)
        for name, u in rover.drive_command(v, w).items():
            s.data.actuator(name).ctrl[0] = u
        for _ in range(2000):
            mujoco.mj_step(s.model, s.data)
        assert np.linalg.norm(s.data.qpos[:2] - p0) == pytest.approx(.4, rel=.25)
        assert _yaw(s) - q0 == pytest.approx(.6 if w else 0, abs=.2)


def _yaw(s):
    R = s.data.body("base_link").xmat.reshape(3, 3)
    return np.arctan2(R[1, 0], R[0, 0])


def test_frame_labels_project_onto_the_item(tmp_path):
    import json
    dataset.write(tmp_path, 1, 640, 480, distractors=0, names=("sidewalk",))
    f = json.loads((tmp_path / "frames.json").read_text())["frames"][0]
    item, T = f["items"][0], np.array(f["T_base_cam"])
    p = np.array(f["K"]) @ (T[:3, :3].T @ (np.array(item["position"]) - T[:3, 3]))
    u, v = p[:2] / p[2]
    x0, y0, x1, y1 = item["bbox"]
    assert x0 - 2 <= u <= x1 + 2 and y0 - 2 <= v <= y1 + 2
    depth = np.load(tmp_path / f["depth"])["depth"]
    assert depth[int(v), int(u)] == pytest.approx(p[2], abs=.01)
