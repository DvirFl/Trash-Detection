"""Record MP4s: one pickup beside a close-up that follows the item, or a whole crew collecting."""
from __future__ import annotations

from pathlib import Path

import imageio.v2 as imageio
import numpy as np

from PIL import Image, ImageDraw, ImageFont

from . import field, scenes, throughput
from .collect import SETUPS, Report
from .control import Noise, Picker, Result
from .render import Camera, free_camera


def record(path: str | Path, scene: str, seed: int, fps=25, noise: Noise = Noise(), size=(640, 480)) -> Result:
    s = scenes.make(scene, seed)
    cam, every = Camera(s.model, *size), int(1 / fps / s.model.opt.timestep)
    wide = free_camera([.2, 0, .18], 1.35, 145, -22)
    steps = 0
    Path(path).parent.mkdir(parents=True, exist_ok=True)
    with imageio.get_writer(path, fps=fps, macro_block_size=16, quality=7) as w:
        def frame(data):
            nonlocal steps
            if steps % every == 0:
                near = free_camera(data.body("target").xpos, .28 if s.gripper.startswith("tweezer") else .6, 160, -30)
                w.append_data(np.hstack([cam.rgb(data, wide), cam.rgb(data, near)]))
            steps += 1
        result = Picker(s, noise, on_step=frame).run()
    cam.close()
    return result


def record_crew(path: str | Path, setup: str, mix: str, seed: int, speed: int = 3, fps: int = 25, size=(640, 480), density: float = 5.0,
                area=(3.0, 3.6)) -> Report:
    """A collection run from two sides, `speed` times faster than real time."""
    s = SETUPS[setup]
    f = field.make(seed, mix, density, area, loadout=s.loadout, swappable=len(s.loadout) > len(s.arms), arms=s.arms)
    cam, every = Camera(f.model, *size), round(speed / fps / f.model.opt.timestep)
    font, steps = ImageFont.load_default(18), 0
    Path(path).parent.mkdir(parents=True, exist_ok=True)
    with imageio.get_writer(path, fps=fps, macro_block_size=16, quality=7) as w:
        def frame(data):
            nonlocal steps
            if steps % every == 0:
                x, y = data.body("base_link").xpos[:2]
                img = Image.fromarray(np.hstack([cam.rgb(data, free_camera([x, y, .3], 2.2, 150, -28)),
                                                 cam.rgb(data, free_camera([x, y, .3], 2.2, 35, -35))]))
                text = (f"{setup.replace('_', ' ')}, {mix} litter, {speed}x speed   {data.time:4.0f} s   "
                        f"in bins: {sum(crew.count.values())} of {len(f.items)}")
                ImageDraw.Draw(img).text((12, 8), text, fill="white", font=font, stroke_width=2, stroke_fill="black")
                w.append_data(np.asarray(img))
            steps += 1
        crew = throughput.make_crew(f, s, on_step=frame)
        report = crew.run()
    cam.close()
    return report
