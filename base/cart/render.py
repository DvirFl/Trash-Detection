"""3D picture of the cart: python render.py writes cart.png."""
import os
os.environ.setdefault("MUJOCO_GL", "egl")
import mujoco
from PIL import Image

import cart as c


def box(b, rgba):
    p = " ".join(f"{(b[i] + b[i + 1]) / 2000}" for i in (0, 2, 4)); s = " ".join(f"{(b[i + 1] - b[i]) / 2000}" for i in (0, 2, 4))
    return f'<geom type="box" pos="{p}" size="{s}" rgba="{rgba}"/>'


def cyl(a, b, r, rgba):
    return f'<geom type="cylinder" fromto="{" ".join(str(v / 1000) for v in (*a, *b))}" size="{r / 1000}" rgba="{rgba}"/>'


def main(out="cart.png"):
    g = [box(p.box, ".80 .62 .36 1" if p.name == "arm plate" else ".92 .82 .64 1") for p in c.panels()]
    dark, grey = ".2 .2 .2 1", ".6 .6 .62 1"
    for s in (1, -1):
        g += [cyl((c.AXLE_X, s * (c.WHEEL_Y - 25), 100), (c.AXLE_X, s * (c.WHEEL_Y + 25), 100), 100, dark),
              cyl((c.AXLE_X, s * 240, 100), (c.AXLE_X, s * (c.WHEEL_Y + 40), 100), 10, grey),
              box((-675, -630, *sorted((s * 267, s * 287)), 150, 950), ".85 .72 .5 1")]
    g += [cyl((c.CASTER_X - c.TRAIL, -25, 100), (c.CASTER_X - c.TRAIL, 25, 100), 100, dark), box((-600, -500, -50, 50, 215, 240), grey),
          cyl((-652, -310, 940), (-652, 310, 940), 14, grey), box((-55, -15, -20, 20, c.DECK, 770), ".95 .9 .8 1"),
          box((-60, 0, -62, 62, 760, 790), dark)]
    g += [box(b, ".75 .8 .85 1") for b in (c.TIN, c.CAN_BOX)] + [box(c.BATTERY, ".25 .35 .55 1"), box(c.COMPUTER, ".3 .3 .3 1")]
    for _, y in c.TURRETS[:1]:
        g.append(cyl((-70, y, c.DECK), (-70, y, c.DECK + 30), 37, ".93 .45 .13 1"))
    m = mujoco.MjModel.from_xml_string(
        '<mujoco><visual><global offwidth="1600" offheight="1100"/><headlight ambient=".45 .45 .45" diffuse=".4 .4 .4"/></visual>'
        '<asset><texture type="skybox" builtin="flat" rgb1=".96 .96 .96" rgb2=".96 .96 .96" width="64" height="64"/></asset>'
        '<worldbody><light pos="2 -1 3" dir="-.5 .3 -1" diffuse=".5 .5 .5"/>'
        f'<geom type="plane" size="4 4 .1" rgba=".85 .85 .85 1"/>{"".join(g)}</worldbody></mujoco>')
    d = mujoco.MjData(m); mujoco.mj_forward(m, d)
    cam = mujoco.MjvCamera(); cam.lookat[:] = (-.35, 0, .38); cam.distance, cam.azimuth, cam.elevation = 1.9, 145, -22
    with mujoco.Renderer(m, 1100, 1600) as r:
        r.update_scene(d, cam); Image.fromarray(r.render()).save(out)


if __name__ == "__main__":
    main()
