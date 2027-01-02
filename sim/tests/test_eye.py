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
