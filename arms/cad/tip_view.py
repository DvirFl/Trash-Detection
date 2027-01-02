"""What the tip camera sees of a butt, past the hand: python3 -m cad.tip_view [folder]     (needs MUJOCO_GL=egl without a screen)

Writes pictures, the hand as STL files and camera.json. Tool frame, mm: x along the tool towards the ground, y along a butt under
the needles and the opening direction of the tweezer, z towards the camera. Height: lowest point of the hand above the ground.
"""
import json
import sys
from dataclasses import dataclass
from pathlib import Path

import numpy as np

from . import hand as H, needle as N, tweezer as Z
from .common import *

F, W, HIGH = 739.0, 960, 540                     # px: the focal length that vision and simulation use, 66 deg wide
AIM = (Z.BLADE[2] + H.BEYOND, 0.0, 0.0)          # the lens points here
HEIGHTS = (25, 40, 60)
LOW = {"needle": N.GUIDE, "tweezer": Z.BLADE[2]}


@dataclass(frozen=True)
class View:
    lens: tuple = H.LENS
    colour: str = ".22 .22 .23 1"


def parts(hand: str) -> dict:
    """The hand as it is before a pick: needles in, tweezer open."""
    out = {"hand_carriage": Z.carriage(), "magnet_ring": Z.magnet_ring(), "guide_rods": Z.guide_rods(), "slide_screws": Z.slide_screws()}
    if hand == "needle":
        b = N.STROKE / N.CO
        return out | {"needle_nose": N.nose(), "needle_cover": N.cover(), "needle_crosshead": N.crosshead(N.STROKE),
                      "needle_l": N.needle(1, b), "needle_r": N.needle(-1, b)}
    d = Z.TRAVEL[1] - Z.TRAVEL[0]
    for s, name, left in ((1, "l", True), (-1, "r", False)):
        move = Pos(0, s * d, 0)
        out |= {f"jaw_{name}": move * (Z.jaw() if left else Z.jaw_right()), f"blade_{name}": move * Z.blade(left), f"blade_pad_{name}": move * Z.pad(left)}
    return out


def axes(lens) -> np.ndarray:
    """Columns: picture right, picture up, backwards."""
    back = np.array(lens) - AIM
    back /= np.linalg.norm(back)
    right = np.array([0, 1.0, 0])
    return np.column_stack([right, np.cross(back, right), back])


class Scene:
    def __init__(self, hand: str, solids: dict, folder: Path):
        from build123d import export_stl
        self.hand, self.names, self.folder = hand, list(solids), folder
        folder.mkdir(parents=True, exist_ok=True)
        for n, p in solids.items():
            export_stl(p, str(folder / f"{n}.stl"), tolerance=0.05, angular_tolerance=0.2)

    def shoot(self, height, turn=0.0, off=(0.0, 0.0), view=View(), show=True):
        """Picture, mask of the butt and mask of the hand. turn: deg from y. off: mm along y and z."""
        import mujoco
        ground = LOW[self.hand] + height
        a = np.radians(turn)
        c, e = np.array([ground - 4, *off]), np.array([0, np.cos(a), np.sin(a)]) * 12.5
        s = lambda v: " ".join(f"{k / 1000:.6f}" for k in v)  # noqa: E731
        mesh = "".join(f'<mesh name="{n}" file="{n}.stl" scale=".001 .001 .001"/>' for n in self.names)
        metal = ("needle_l", "needle_r", "blade_l", "blade_r", "guide", "slide")
        geoms = "".join(f'<geom type="mesh" mesh="{n}" rgba="{".6 .6 .62 1" if n.startswith(metal) else view.colour}"/>' for n in self.names) if show else ""
        r = axes(view.lens)
        m = mujoco.MjModel.from_xml_string(f'''<mujoco><compiler meshdir="{self.folder}"/><visual><global offwidth="{W}" offheight="{HIGH}"/>
<map znear="0.001"/><headlight ambient=".5 .5 .5" diffuse=".3 .3 .3"/></visual><asset>{mesh}</asset><worldbody><light pos="-.2 .1 .3" dir=".6 -.2 -.7"/>{geoms}
<geom type="box" size=".002 .3 .3" pos="{(ground + 2) / 1000} 0 0" rgba=".6 .6 .58 1"/>
<geom name="filter" type="cylinder" size=".004" fromto="{s(c + e)} {s(c - e * 0.1)}" rgba=".85 .6 .35 1"/>
<geom name="paper" type="cylinder" size=".004" fromto="{s(c - e * 0.1)} {s(c - e)}" rgba=".95 .94 .9 1"/>
<camera name="c" pos="{s(view.lens)}" xyaxes="{" ".join(f"{k:.6f}" for k in (*r[:, 0], *r[:, 1]))}" fovy="{2 * np.degrees(np.arctan(HIGH / 2 / F)):.4f}"/>
</worldbody></mujoco>''')
        d = mujoco.MjData(m)
        mujoco.mj_forward(m, d)
        with mujoco.Renderer(m, HIGH, W) as ren:
            ren.update_scene(d, "c")
            picture = ren.render().copy()
            ren.enable_segmentation_rendering()
            ren.update_scene(d, "c")
            seg = ren.render()[..., 0]
        butt = np.isin(seg, [m.geom("filter").id, m.geom("paper").id])
        return picture, butt, (seg >= 0) & (seg < len(self.names)) if show else np.zeros_like(butt)

    def measure(self, height, turn=0.0, off=(0.0, 0.0), view=View()) -> tuple:
        """Share of the butt in view, and the gap between it and the hand in the picture, in px (0: they touch)."""
        from scipy.ndimage import distance_transform_edt
        _, seen, hand = self.shoot(height, turn, off, view)
        whole = self.shoot(height, turn, off, view, show=False)[1]
        if not seen.any():
            return 0.0, 0.0
        gap = distance_transform_edt(~hand)[seen].min() - 1 if hand.any() else np.inf
        return seen.sum() / whole.sum(), float(gap)


CASES = {"along y": (0, (0, 0)), "across": (90, (0, 0)), "45 deg": (45, (0, 0)), "6 mm to the camera": (0, (0, 6)), "6 mm away": (0, (0, -6))}


def table(scene: Scene, view=View(), heights=HEIGHTS) -> None:
    for name, (turn, off) in CASES.items():
        row = [scene.measure(h, turn, off, view) for h in heights]
        print(f"  {name:20s}" + "".join(f"{100 * v:5.0f} % {g:4.0f} px" for v, g in row))


def main(out="tip_view"):
    from PIL import Image
    out = Path(out)
    for hand in LOW:
        sc = Scene(hand, parts(hand), (out / hand).resolve())
        print(f"{hand}: share of the butt in view and gap to the hand, at {HEIGHTS} mm")
        table(sc)
        rows = [np.hstack([sc.shoot(h, turn)[0] for h in HEIGHTS]) for turn in (0, 90)]
        Image.fromarray(np.vstack(rows)[::2, ::2]).save(out / f"{hand}.png")
    lens = np.array(H.LENS)
    d = np.array(AIM) - lens
    (out / "camera.json").write_text(json.dumps({
        "frame": "tool frame, mm: x along the tool to the ground, y opening direction, z to the camera; origin 75 mm from the wrist pitch axis",
        "lens": H.LENS, "looks_at": AIM, "tilt_from_tool_axis_deg": round(float(np.degrees(np.arctan2(-d[2], d[0]))), 2),
        "axes_right_up_back": axes(lens).round(5).T.tolist(), "focal_px_at_960x540": F, "lowest_point_x": LOW}, indent=1))


if __name__ == "__main__":
    main(*sys.argv[1:])
