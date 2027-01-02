"""The MuJoCo model of the drawn arm has the same weights, geometry and spring torques as the design's own figures."""
import numpy as np
import pytest

pytest.importorskip("build123d")
mujoco = pytest.importorskip("mujoco")
from cad import assembly as A, field as F, loads as L, mjcf, needle as N  # noqa: E402

JOINTS = ("turret", "upper", "fore", "wrist", "roll")


@pytest.fixture(scope="module", params=["needle", "tweezer"])
def arm(request):
    return request.param, mujoco.MjModel.from_xml_string(mjcf.build(request.param))


@pytest.mark.parametrize("where", [(250, 0), (350, 0), (300, 250)])
def test_holding_torques_and_tip_match_the_design(arm, where):
    hand, m = arm
    d = mujoco.MjData(m)
    q = F.solve(*where, 30 - F.DECK, hand=hand)
    for j in JOINTS:
        d.joint("fl_" + j).qpos[0] = q[j]
    mujoco.mj_forward(m, d)
    want = L.torques(q, 0.0, L.SPRING, hand)
    for j in ("upper", "fore", "wrist"):                 # what the motor must add to hold still
        dof = m.joint("fl_" + j).dofadr[0]
        assert -(d.qfrc_bias[dof] - d.qfrc_passive[dof]) == pytest.approx(want[j], abs=0.03), j
    assert d.site("fl_tip").xpos[:2] * 1000 == pytest.approx(where, abs=7)


def test_arm_holds_still_without_touching_itself(arm):
    hand, m = arm
    d = mujoco.MjData(m)
    q = F.solve(300, 0, 30 - F.DECK, hand=hand)
    for j in JOINTS:
        d.joint("fl_" + j).qpos[0] = d.actuator("fl_" + j).ctrl[0] = q[j]
    mujoco.mj_step(m, d, 1000)
    assert d.ncon == 0 and np.abs(d.qvel).max() < 0.01
    assert all(abs(d.joint("fl_" + j).qpos[0] - q[j]) < 0.05 for j in JOINTS)


def test_tip_camera_looks_past_the_tips(arm):
    from cad import hand as H
    _, m = arm
    d = mujoco.MjData(m)
    mujoco.mj_forward(m, d)
    look = -d.camera("fl_tip").xmat.reshape(3, 3)[:, 2]
    tool = d.body("fl_roll").xmat.reshape(3, 3)
    tilt = np.degrees(np.arctan2(-(tool.T @ look)[2], (tool.T @ look)[0]))
    assert tilt == pytest.approx(np.degrees(np.arctan2(H.LENS[2], 104 + H.BEYOND - H.LENS[0])), abs=0.1)


def test_v_guide_is_open_in_the_model():
    m = mujoco.MjModel.from_xml_string(mjcf.build("needle"))
    d = mujoco.MjData(m)
    mujoco.mj_forward(m, d)
    rot, pos = d.body("fl_slide").xmat.reshape(3, 3), d.body("fl_slide").xpos
    for y, z, first in ((11, 0, N.FACE - 7), (11, 10, N.GUIDE), (0, 0, N.FACE)):      # looking up into the guide, along the tool
        start = pos + rot @ np.array([0.13, y / 1000, z / 1000])
        far = mujoco.mj_ray(m, d, start, -rot[:, 0], None, 1, -1, np.zeros(1, dtype=np.int32))
        assert 130 - far * 1000 == pytest.approx(first, abs=8 if first == N.FACE - 7 else 0.5), (y, z)
