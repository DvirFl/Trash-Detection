"""An area of pavement scattered with litter, for timing whole collection runs."""
from __future__ import annotations

from dataclasses import dataclass

import mujoco
import numpy as np

from . import litter, scenes, terrain
from .rover import design, load_rover

# Share of each kind. "general" is the main case: half small items, half large ones.
MIXES = {
    "general": {"butt_round": .12, "butt_crushed": .08, "butt_bent": .05, "bottle_cap": .08, "wrapper": .10, "stick": .07,
                "can": .13, "bottle": .10, "cup": .12, "carton": .07, "bag": .08},
    "butts": {"butt_round": .5, "butt_crushed": .3, "butt_bent": .2},
    "everything": {"butt_round": .14, "butt_crushed": .1, "butt_bent": .08, "bottle_cap": .08, "wrapper": .08, "stick": .07,
                   "can": .08, "cup": .08, "bottle": .07, "carton": .08, "bag": .07, "glass_shard": .07},
}


@dataclass
class Field:
    """Litter lies in ahead < x < ahead + size[0], |y| < size[1] / 2. The rover starts at the origin, facing +x."""
    seed: int
    mix: str
    model: mujoco.MjModel
    data: mujoco.MjData
    items: dict[str, litter.Litter]
    size: tuple[float, float]
    ahead: float = .9


def make(seed: int, mix: str = "general", density: float = 5.0, size: tuple[float, float] = (3.0, 2.4), ahead: float = .9,
         loadout: dict[str, str] | None = None, swappable: bool = False, arms=None) -> Field:
    """density: items per m2. ahead: x where the litter starts. The layout depends only on seed, mix, density and size."""
    rng = np.random.default_rng([99, list(MIXES).index(mix), seed, round(density * 10), round(size[0] * 100)])
    spec = load_rover(loadout, swappable, arms)
    scenes.set_options(spec)
    terrain.add_materials(spec, rng)
    spec.worldbody.add_geom(name="ground", type=mujoco.mjtGeom.mjGEOM_BOX, size=[size[0] / 2 + 12, size[1] / 2 + 12, .05],
                            pos=[size[0] / 2, 0, -.05], material="concrete", **terrain.GROUND)
    kinds, p = zip(*MIXES[mix].items())
    items, placed = {}, []
    for i in range(max(round(density * size[0] * size[1]), 1)):
        item = litter.make(str(rng.choice(kinds, p=np.array(p) / sum(p))), rng)
        r = np.hypot(item.length, item.width) / 2
        for _ in range(200):
            xy = rng.uniform((ahead, -size[1] / 2), (ahead + size[0], size[1] / 2))
            if all(np.linalg.norm(xy - q) > r + s + .01 for q, s in placed):
                break
        placed.append((xy, r))
        name, yaw = f"item_{i}", rng.uniform(-np.pi, np.pi)
        pos, a = item.body_pose([*xy, item.height / 2 + .002], yaw)
        item.add_to(spec, name, pos, a)
        items[name] = item
    model = spec.compile()
    data = mujoco.MjData(model)
    scenes.set_ready(model, data, loadout or design.START)
    for _ in range(int(.5 / model.opt.timestep)):
        mujoco.mj_step(model, data)
    return Field(seed, mix, model, data, items, size, ahead)
