"""Picture of the assembled arm: MUJOCO_GL=egl python3 -m cad.render [out.png]"""
import sys
import tempfile
from pathlib import Path

import mujoco
import numpy as np
from build123d import export_stl
from PIL import Image

from . import assembly as A, field as F

COLOR = {"servo": ".12 .12 .13 1", "tube": ".75 .77 .8 1", "blade_l": ".8 .8 .85 1", "blade_r": ".8 .8 .85 1", "guide": ".8 .8 .85 1", "needle_l": ".1 .1 .1 1", "needle_r": ".1 .1 .1 1", "needle_pin": ".8 .8 .85 1", "needle_cross": ".2 .5 .9 1", "needle_hold": ".2 .7 .3 1", "wires": ".8 .8 .85 1", "camera": ".1 .4 .2 1", "blade_pad": ".1 .1 .1 1", "magnet": ".2 .5 .9 1",
         "cart": ".80 .66 .45 1", "can_": ".35 .5 .7 1",
         "slide_s": ".8 .8 .85 1", "butt": ".35 .5 .7 1"}


DARK = ("needle_nose", "needle_cover", "jaw_", "magnet_ring", "blade_cover", "tweezer_carriage", "camera_frame", "needle_cross", "needle_hold")


def main(out="cad_arm.png", hand="needle"):
    r = np.radians
    q = F.solve(300, 40, 40 - F.DECK, hand=hand)
    tf = A.poses(q, 4 if hand == "needle" else 30, hand=hand)
    with tempfile.TemporaryDirectory() as d:
        mesh, geom = "", ""
        for link, parts in A.links("cart", hand).items():
            quat = np.zeros(4); mujoco.mju_mat2Quat(quat, tf[link][:3, :3].flatten())
            for n, p in parts.items():
                export_stl(p, f"{d}/{n}.stl", tolerance=0.05, angular_tolerance=0.3)
                mesh += f'<mesh name="{n}" file="{d}/{n}.stl" scale=".001 .001 .001" inertia="shell"/>'
                c = next((v for k, v in COLOR.items() if n.startswith(k) and "plate" not in n), ".93 .45 .13 1")
                if n in ("cart_wheels", "cart_mast") or n.startswith(DARK):
                    c = ".3 .3 .3 1"
                geom += (f'<body pos="{" ".join(map(str, tf[link][:3, 3] / 1000))}" quat="{" ".join(map(str, quat))}">'
                         f'<geom type="mesh" mesh="{n}" rgba="{c}"/></body>')
        m = mujoco.MjModel.from_xml_string(
            f'<mujoco><visual><global offwidth="1800" offheight="1200"/><headlight ambient=".45 .45 .45" diffuse=".4 .4 .4"/></visual>'
            f'<asset><texture type="skybox" builtin="flat" rgb1=".96 .96 .96" rgb2=".96 .96 .96" width="64" height="64"/>{mesh}</asset>'
            f'<worldbody><light pos="1 -1 2" dir="-.5 .5 -1" diffuse=".5 .5 .5"/>{geom}</worldbody></mujoco>')
        data = mujoco.MjData(m); mujoco.mj_forward(m, data)
        ims = []
        with mujoco.Renderer(m, 1200, 900) as v:
            for look, dist, az, el in (((.10, 0, -.06), 1.15, 125, -18), ((.30, .04, -.25), .42, 150, -10)):
                cam = mujoco.MjvCamera(); cam.lookat[:] = look; cam.distance, cam.azimuth, cam.elevation = dist, az, el
                v.update_scene(data, cam); ims.append(v.render())
    Image.fromarray(np.hstack(ims)).save(out)


if __name__ == "__main__":
    main(*sys.argv[1:])
