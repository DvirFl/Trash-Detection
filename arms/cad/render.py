"""Picture of the assembled arm: MUJOCO_GL=egl python3 -m cad.render [out.png]"""
import sys
import tempfile
from pathlib import Path

import mujoco
import numpy as np
from build123d import export_stl
from PIL import Image

from . import assembly as A

COLOR = {"servo": ".12 .12 .13 1", "tube": ".75 .77 .8 1", "blade_l": ".8 .8 .85 1", "blade_r": ".8 .8 .85 1", "guide": ".8 .8 .85 1",
         "slide_s": ".8 .8 .85 1", "stand": ".80 .66 .45 1", "board": ".72 .58 .38 1", "butt": ".35 .5 .7 1"}


def main(out="cad_arm.png"):
    r = np.radians
    tf = A.poses(dict(turret=r(12), upper=r(-22), fore=r(98), wrist=r(14), roll=0), 9)
    with tempfile.TemporaryDirectory() as d:
        mesh, geom = "", ""
        for link, parts in A.links().items():
            quat = np.zeros(4); mujoco.mju_mat2Quat(quat, tf[link][:3, :3].flatten())
            for n, p in parts.items():
                export_stl(p, f"{d}/{n}.stl", tolerance=0.05, angular_tolerance=0.3)
                mesh += f'<mesh name="{n}" file="{d}/{n}.stl" scale=".001 .001 .001" inertia="shell"/>'
                c = next((v for k, v in COLOR.items() if n.startswith(k) and "plate" not in n), ".93 .45 .13 1")
                geom += (f'<body pos="{" ".join(map(str, tf[link][:3, 3] / 1000))}" quat="{" ".join(map(str, quat))}">'
                         f'<geom type="mesh" mesh="{n}" rgba="{c}"/></body>')
        m = mujoco.MjModel.from_xml_string(
            f'<mujoco><visual><global offwidth="1800" offheight="1200"/><headlight ambient=".45 .45 .45" diffuse=".4 .4 .4"/></visual>'
            f'<asset><texture type="skybox" builtin="flat" rgb1=".96 .96 .96" rgb2=".96 .96 .96" width="64" height="64"/>{mesh}</asset>'
            f'<worldbody><light pos="1 -1 2" dir="-.5 .5 -1" diffuse=".5 .5 .5"/>{geom}</worldbody></mujoco>')
        data = mujoco.MjData(m); mujoco.mj_forward(m, data)
        ims = []
        with mujoco.Renderer(m, 1200, 900) as v:
            for look, dist, az, el in (((.2, 0, -.05), 1.15, 130, -18), ((.44, .09, -.2), .48, 150, -12)):
                cam = mujoco.MjvCamera(); cam.lookat[:] = look; cam.distance, cam.azimuth, cam.elevation = dist, az, el
                v.update_scene(data, cam); ims.append(v.render())
    Image.fromarray(np.hstack(ims)).save(out)


if __name__ == "__main__":
    main(*sys.argv[1:])
