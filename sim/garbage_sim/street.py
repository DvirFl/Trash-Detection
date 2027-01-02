"""Interlocking concrete stones as on pavements in Israel: sandy joints, debris that looks like butts, weeds in the joints, strong sun.

Sizes are general knowledge, not measurements. `scenes.make("street", seed)` builds it.
"""
from __future__ import annotations

import mujoco
import numpy as np

from . import nature, shapes as sh
from .nature import TAU, Thing

G = mujoco.mjtGeom
LOOKALIKES = ("sunflower_shell", "olive_stone", "pine_needles", "eucalyptus_bark", "carob_pod", "dry_leaf", "twig_piece", "white_pebble")
OFTEN = np.array([5, 2, 2, 2, 1, 2, 2, 2]) / 18
STONES = ((.78, .76, .72), (.88, .78, .62), (.80, .58, .50))      # grey, sand yellow, brick red


def lookalike(kind: str, rng) -> Thing:
    shade = rng.uniform(.8, 1.15)
    if kind == "sunflower_shell":                             # half a shell, dark with pale stripes
        l, w = rng.uniform(.010, .015), rng.uniform(.005, .008)
        dark, pale = np.array((.16, .15, .15)) * shade, np.array((.80, .77, .70))
        t = (np.sin(np.linspace(0, 5 * TAU, 64)) > .35)[:, None, None]
        img = np.repeat(np.where(t, pale, dark), 64, axis=1)
        m = sh.sheet(l, w, rng, .03, .28, lambda s: np.maximum(np.sin(np.pi * s ** .8) ** .8, .03), n=14)
        return Thing(kind, kind, False, (l, w, .003), .00004, [(m, img, {})])
    if kind == "olive_stone":
        l, d = rng.uniform(.012, .017), rng.uniform(.006, .008)
        c = np.array((.52, .38, .24)) * shade
        return Thing(kind, kind, False, (l, d, d), .0006, [(sh.ball(rng, (l, d, d), .05, 3, .05), sh.blend(rng, [c * .6, c, c * 1.3]), {})], round=True)
    if kind == "pine_needles":                                # a pair joined at the base
        l, c, a = rng.uniform(.06, .12), np.array((.55, .36, .17)) * shade, rng.uniform(.05, .3)
        vis = [dict(type=G.mjGEOM_CAPSULE, size=[.0006, 0, 0], rgba=(*c, 1), fromto=[-l / 2, 0, 0, l / 2, s * l * np.sin(a) / 2, 0]) for s in (-1, 1)]
        return Thing(kind, kind, False, (l, .004, .0015), .0001, vis)
    if kind == "eucalyptus_bark":                             # narrow curled strips
        l, w = rng.uniform(.03, .09), rng.uniform(.006, .016)
        c = np.array([(.62, .47, .34), (.48, .33, .24), (.72, .64, .54)][rng.integers(3)]) * shade
        m = sh.sheet(l, w, rng, .1, .3, lambda s: .75 + .25 * np.sin(7 * s + 1), freq=3)
        return Thing(kind, kind, False, (l, w, max(w * .35, .003)), .0008, [(m, sh.blend(rng, [c * .7, c, c * 1.2], low=2), {})])
    if kind == "carob_pod":
        l, w, c = rng.uniform(.09, .16), rng.uniform(.016, .024), np.array((.20, .11, .08)) * shade
        v, f, uv = sh.ball(rng, (l, w, .009), .08, 2)
        v[:, 1] += rng.uniform(-.25, .25) * 4 * v[:, 0] ** 2 / l     # slightly bent
        return Thing(kind, kind, False, (l, w, .009), .012, [((v, f, uv), sh.blend(rng, [c * .7, c, c * 1.5]), dict(shine=.3))])
    if kind == "twig_piece":                                  # as long and thick as a butt
        l, r, c = rng.uniform(.018, .045), rng.uniform(.002, .004), np.array((.50, .38, .26)) * shade
        return Thing(kind, "twig", False, (l, 2 * r, 2 * r), 600 * np.pi * r * r * l,
                     [dict(type=G.mjGEOM_CAPSULE, size=[r, l / 2 - r, 0], quat=[.7071068, 0, .7071068, 0], rgba=(*c, 1))], round=True)
    if kind == "dry_leaf":
        return nature.natural("leaf_brown", rng)
    return nature.natural(kind, rng)


def add_sun(spec, rng) -> None:
    """One hard, strong light, from low morning sun to near noon."""
    az, el = rng.uniform(0, TAU), rng.uniform(.4, 1.35)
    light = spec.worldbody.lights[-1]
    d = -np.array([np.cos(az) * np.cos(el), np.sin(az) * np.cos(el), np.sin(el)])
    light.pos, light.dir, light.diffuse, light.ambient = -3 * d, d, [1.0, .97, .90], [.22, .23, .26]


def add_sand(spec, rng, xy, n: int, reach=.15) -> None:
    """Grains on the stones. Only seen."""
    for p in rng.uniform(-reach, reach, (n, 2)):
        r = rng.uniform(.0003, .0012)
        spec.worldbody.add_geom(type=G.mjGEOM_SPHERE, size=[r, 0, 0], pos=[*(xy + p), r], rgba=(*(np.array((.80, .68, .48)) * rng.uniform(.7, 1.1)), 1),
                                contype=0, conaffinity=0)


def add_weeds(spec, rng, along: float, joint: float, n: int, name="weed", stone="stone_0_0") -> None:
    """Tufts in the long joint beside a stone."""
    stone = spec.geom(stone)
    off = -(stone.size[1] + joint / 2)
    for i in range(n):
        u = rng.uniform(.02, .12) * rng.choice([-1, 1])
        at = np.array(stone.pos[:2]) + [np.cos(along) * u - np.sin(along) * off, np.sin(along) * u + np.cos(along) * off]
        b = spec.worldbody.add_body(name=f"{name}_{i}", pos=[*at, -.003], quat=[np.cos(along / 2), 0, 0, np.sin(along / 2)])
        green = np.array((.30, .42, .14)) * rng.uniform(.8, 1.3)
        m = sh.blades(rng, int(rng.integers(8, 22)), rng.uniform(.01, .035), .008, width=.002)
        sh.mesh(spec, f"{name}_{i}", m)
        sh.material(spec, f"{name}_{i}", sh.blend(rng, [green * .6, green, green * 1.4], n=32))
        b.add_geom(type=G.mjGEOM_MESH, meshname=f"{name}_{i}", material=f"{name}_{i}", contype=0, conaffinity=0, mass=0)


def add_debris(spec, rng, xy, item, yaw: float, n: int, reach=.13, gap=.003, decoy: str | None = None) -> dict[str, Thing]:
    """n look-alikes around the item, none on top of it or of each other. decoy: one of this kind, debris_0, lies at xy instead of the item."""
    def circles(at, turn, size, r):                           # covers a long thing with a row of discs
        k = max(int(np.ceil(size / r)), 1)
        return [(at + np.array([np.cos(turn), np.sin(turn)]) * (s - .5) * size, r) for s in (np.arange(k) + .5) / k]
    taken, out = circles(np.asarray(xy), yaw, item.length, max(item.width, .006) / 2 * 1.2), {}
    if decoy:
        taken = [(np.asarray(xy), .02)]
        if decoy != "nothing":
            t, turn = lookalike(decoy, rng), rng.uniform(-np.pi, np.pi)
            nature.add_thing(spec, "debris_0", t, [*xy, t.size[2] / 2 + .007], turn)
            taken, out["debris_0"] = circles(np.asarray(xy), turn, t.size[0], max(t.size[1], .004) / 2 * 1.2), t
    for i in range(1, n + 1):
        kind = str(rng.choice(LOOKALIKES, p=OFTEN))
        t = lookalike(kind, rng)
        for _ in range(40):
            at, turn = np.asarray(xy) + rng.uniform(-reach, reach, 2), rng.uniform(-np.pi, np.pi)
            mine = circles(at, turn, t.size[0], max(t.size[1], .004) / 2 * 1.2)
            if all(np.hypot(*(a - b)) > r + q + gap for a, r in mine for b, q in taken):
                name = f"debris_{i}"
                nature.add_thing(spec, name, t, [*at, t.size[2] / 2 + .007], turn)
                taken += mine
                out[name] = t
                break
    return out


def make(seed: int, n_trash: int = 7, n_debris: int = 32) -> nature.HardScene:
    """A wide piece of pavement in front of the rover, for pictures from the body camera: butts, caps and glass among look-alikes."""
    from . import scenes, terrain
    from .rover import load_rover
    rng = np.random.default_rng([1948, seed])
    spec = load_rover()
    scenes.set_options(spec)
    terrain.add_materials(spec, rng)
    add_sun(spec, rng)
    middle, joint = np.array([.75, 0.0]), rng.uniform(.002, .008)
    along = terrain.add_pavers(spec, rng, middle, joint, rng.uniform(.002, .008), .005, half=1.3, colour=STONES[rng.integers(3)], sand="sand")
    add_sand(spec, rng, middle, 500, .45)
    things, used = {}, []
    stones = [g.name for g in spec.worldbody.geoms if g.name.startswith("stone_") and np.linalg.norm(g.pos[:2] - middle) < .5]
    for i, s in enumerate(rng.choice(stones, int(rng.integers(0, 7)), replace=False)):
        add_weeds(spec, rng, along, joint, int(rng.integers(1, 4)), f"weeds{i}", str(s))
    kinds = [str(k) for k in rng.choice(nature.litter.BUTTS, n_trash - 2)] + ["bottle_cap", "glass_shard"] + [None] * n_debris
    for i, kind in enumerate(kinds):
        t = nature.trash(kind, rng) if kind else lookalike(str(rng.choice(LOOKALIKES, p=OFTEN)), rng)
        r = max(t.size[:2]) / 2
        for _ in range(60):
            p = np.array([rng.uniform(.42, 1.1), rng.uniform(-.4, .4)])
            if all(np.linalg.norm(p - q) > .8 * (r + w) for q, w in used):
                break
        used.append((p, r))
        name = f"{'trash' if kind else 'debris'}_{i}"
        things[name] = t
        nature.add_thing(spec, name, t, [*p, t.size[2] / 2 + .007], rng.uniform(-np.pi, np.pi))
    model = spec.compile()
    data = mujoco.MjData(model)
    scenes.set_ready(model, data, {})
    for _ in range(int(1.0 / model.opt.timestep)):
        mujoco.mj_step(model, data)
    return nature.HardScene(seed, "street", model, data, things, {})
