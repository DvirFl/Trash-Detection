"""Record MP4s: one pickup beside a close-up that follows the item."""
from __future__ import annotations

from pathlib import Path

import imageio.v2 as imageio
import numpy as np

from . import scenes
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
