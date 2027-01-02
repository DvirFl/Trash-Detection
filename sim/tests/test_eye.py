"""The vision thread's picker on rendered tip-camera pictures. Needs its package on the Python path, and a graphics library."""
import numpy as np
import pytest

from garbage_sim import real_run, tip_camera
from garbage_sim.control import Noise
from garbage_sim.real_arm import field_arm
from rover_control.follow import Follower
from rover_control.pick import FAST

pytest.importorskip("rover_vision.pick")


@pytest.mark.skipif(not (tip_camera.HANDS / "field_arm_tweezer.xml").exists(), reason="needs the drawn hands")
def test_picks_butts_it_sees_in_rendered_pictures():
    from rover_control.eye import looking
    done = []
    for k in range(1000, 1004):
        r, sim = real_run.run(k, "pavers", field_arm(), "tweezer", Noise(xy=.0018, yaw=np.radians(7.5)), looking(FAST), rendered=True)
        done.append(r.picked and sim.p.in_bin())
    assert sum(done) >= 3


def test_no_new_picture_means_not_seen():
    from rover_control.eye import TipEye
    from rover_vision.servo import HandCamera

    class Still:
        t = 0.0

        def read(self):
            return np.zeros(4)

        def write(self, q):
            pass

        def solve(self, *at):
            return np.zeros(4)

        def forward(self, q):
            return tuple(q)

        def wait(self, s):
            self.t += s
    w = Still()
    eye = TipEye(HandCamera(700., (480, 270)), w, lambda: (np.zeros((540, 960, 3), np.uint8), -1.0), Follower(w, w.wait), clock=lambda: w.t)
    assert eye.aim(0, 0, 0) is None and "in time" in eye.why and w.t < 2.1


@pytest.mark.skipif(not (tip_camera.HANDS / "field_arm_tweezer.xml").exists(), reason="needs the drawn hands")
@pytest.mark.parametrize("tool", ["tweezer", "needles"])
def test_the_picker_s_camera_agrees_with_the_picture(tool):
    """Where the software expects a point 40 mm below the tips, and where the rendered camera really has it."""
    from rover_control.pick import FAST
    mount, off = tip_camera.Mount(), []

    def watch(eye):
        aim, camera = eye.aim, eye.take.__self__

        def spy(x, y, yaw):
            p, d = camera.p, camera.p.d
            camera.shoot()
            site, h = d.site(p.tool.site).xpos, camera.sim.forward(eye.follow.seen)[3]
            for a in ([.01, 0, 0], [0, .01, 0]):
                c, s = np.cos(h), np.sin(h)
                w = site + [c * a[0] - s * a[1], s * a[0] + c * a[1], -p.tool.extension(p.tool.gripper.open_cmd) - .04]
                v = d.cam_xmat[camera.id].reshape(3, 3).T @ (w - d.cam_xpos[camera.id])
                seen = np.array([mount.width / 2, mount.height / 2]) + mount.f * np.array([v[0], -v[1]]) / -v[2]
                off.append(np.hypot(*(seen - mount.nominal(tool == "needles").to_pixel([[*a[:2], -.04]])[0])))
            return aim(x, y, yaw)
        eye.aim = spy
    real_run.run(1000, "sidewalk", field_arm(), tool, Noise(), FAST, rendered=True, mount=mount, on_eye=watch)
    assert max(off) < 20                                             # px, about 3.5 mm: play, sag and the mounting error
