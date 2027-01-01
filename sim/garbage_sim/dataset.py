"""Labelled mast-camera frames in the format vision/INTERFACE.md asks for.

frame_NNN.png (RGB), frame_NNN_depth.npz (`depth`, float32 metres along the optical axis), frames.json.
"""
from __future__ import annotations

import json
from pathlib import Path

import numpy as np
from PIL import Image

from . import field, scenes
from .render import Camera

CAMERA = "mast_cam"


def _labels(s: scenes.Scene | field.Field, ids: np.ndarray, base_T: np.ndarray, min_pixels=12) -> list[dict]:
    out = []
    for b in range(s.model.nbody):
        name = s.model.body(b).name
        if name not in s.items:
            continue
        kind = s.items[name].kind
        ys, xs = np.nonzero(ids == b)
        p, heading = s.items[name].pose(s.data.xpos[b], s.data.xmat[b])
        pos = base_T[:3, :3].T @ (p - base_T[:3, 3])
        ax = base_T[:3, :3].T @ [np.cos(heading), np.sin(heading), 0]
        out.append(dict(name=name, kind=kind, label="cigarette_butt" if kind.startswith("butt") else kind,
                        position=pos.round(5).tolist(),
                        yaw=round(float((np.arctan2(ax[1], ax[0]) + np.pi / 2) % np.pi - np.pi / 2), 4),
                        visible_pixels=int(xs.size),
                        bbox=[int(xs.min()), int(ys.min()), int(xs.max()), int(ys.max())] if xs.size >= min_pixels else None))
    return out


def write(out: str | Path, n: int = 20, width=1920, height=1440, distractors=4, first_seed=1000,
          names=("sidewalk", "crack", "rough_crack")) -> Path:
    out = Path(out)
    out.mkdir(parents=True, exist_ok=True)
    frames = []
    for i in range(n):
        name = names[i % len(names)]
        if name in field.MIXES:                       # many kinds together, within the arms' reach
            s, info = field.make(first_seed + i, name, size=(.5, .7), ahead=.45, density=26), {}
        else:
            s = scenes.make(name, first_seed + i, distractors=distractors)
            info = s.info
        cam = Camera(s.model, width, height)
        K, T = cam.matrices(s.data, CAMERA)
        base = np.eye(4)
        base[:3, :3], base[:3, 3] = s.data.body("base_link").xmat.reshape(3, 3), s.data.body("base_link").xpos
        stem = f"frame_{i:03d}"
        Image.fromarray(cam.rgb(s.data, CAMERA)).save(out / f"{stem}.png")
        np.savez_compressed(out / f"{stem}_depth.npz", depth=cam.depth(s.data, CAMERA).astype(np.float32))
        frames.append(dict(image=f"{stem}.png", depth=f"{stem}_depth.npz", scene=name, seed=s.seed, info=info,
                           K=K.round(4).tolist(), T_base_cam=(np.linalg.inv(base) @ T).round(6).tolist(),
                           T_world_base=base.round(6).tolist(), items=_labels(s, cam.body_ids(s.data, CAMERA), base)))
        cam.close()
    (out / "frames.json").write_text(json.dumps(dict(
        camera=CAMERA, width=width, height=height, units="metres, radians",
        convention="T_* map OpenCV camera coordinates (x right, y down, z forward) to the frame named first; "
                   "position is the centre of the item's footprint, at mid-height, in base_link",
        frames=frames), indent=1))
    return out
