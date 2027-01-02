"""Hard scenes: many kinds of trash among rocks, leaves, twigs and plants that look like it."""
from __future__ import annotations

from dataclasses import dataclass, field

import mujoco
import numpy as np

from . import litter, scenes, terrain
from . import shapes as sh
from .rover import load_rover

G = mujoco.mjtGeom
TAU = 2 * np.pi
SURFACES = ("concrete", "asphalt", "gravel", "soil", "grass")


@dataclass
class Thing:
    """Something on the ground. size: length, width, height of its collision box or ellipsoid."""
    kind: str
    label: str                       # type name in vision/INTERFACE.md, or the natural kind
    is_trash: bool
    size: tuple[float, float, float]
    mass: float
    visual: list = field(default_factory=list)     # (mesh, image, options) or geom keyword dicts
    round: bool = False                            # rolls: cylinder along x instead of a box
    butt: litter.Litter | None = None


# --- trash -----------------------------------------------------------------------------
def _can(rng, crush):
    l, r = .115, rng.uniform(.026, .033)
    prof = [(-l / 2 + .004, 0), (-l / 2 + .004, r * .75), (-l / 2, r * .8), (-l / 2 + .01, r), (l / 2 - .012, r),
            (l / 2, r * .78), (l / 2 - .003, r * .74), (l / 2 - .003, 0)]
    img = sh.print_skin(rng)
    img[:6], img[-6:] = .75, .75
    return sh.tube(prof, rng, crush), np.swapaxes(img, 0, 1), dict(shine=.7), (l * (1 - .25 * crush), 2 * r * (1 + .3 * crush), 2 * r * (1 - .55 * crush)), .014


def _bottle(rng, crush):
    l, r, colour = .2, .032, [(.75, .87, .92), (.2, .5, .25), (.45, .28, .12)][rng.integers(3)]
    prof = [(-l / 2, 0), (-l / 2, r * .9), (-l / 2 + .01, r), (l * .18, r), (l * .36, .013), (l * .42, .013), (l * .42, .015),
            (l / 2, .015), (l / 2, 0)]
    img = np.ones((128, 128, 3)) * colour
    img[:, 45:80] = sh.print_skin(rng)[:, 45:80]
    img[:, 112:] = rng.uniform(.1, .9, 3)
    return sh.tube(prof, rng, crush), np.swapaxes(np.swapaxes(img, 0, 1), 0, 1), dict(shine=.9, alpha=.75), (l * (1 - .25 * crush), 2 * r * (1 + .3 * crush), 2 * r * (1 - .55 * crush)), .025


def _cup(rng, crush):
    l, r = .1, rng.uniform(.035, .042)
    prof = [(-l / 2, 0), (-l / 2, r * .7), (l / 2, r), (l / 2 + .003, r * 1.04), (l / 2, r * .97), (-l / 2 + .004, r * .66),
            (-l / 2 + .004, 0)]
    img = sh.print_skin(rng, [(.95, .95, .93), (.72, .55, .38), None][rng.integers(3)])
    return sh.tube(prof, rng, crush), np.swapaxes(img, 0, 1), dict(shine=.1), (l * (1 - .25 * crush), 2 * r * (1 + .3 * crush), 2 * r * (1 - .55 * crush)), .009


def trash(kind: str, rng) -> Thing:
    """One piece of trash with a random look."""
    if kind in litter.BUTTS:
        b = litter.make(kind, rng)
        return Thing(kind, "cigarette_butt", True, (b.length, b.width, b.height), b.mass, butt=b)
    base, _, state = kind.partition("_")
    if base in ("can", "bottle", "cup") and state in ("", "crushed"):
        crush = rng.uniform(.5, 1) if state == "crushed" else 0.0
        m, img, opt, size, mass = dict(can=_can, bottle=_bottle, cup=_cup)[base](rng, crush)
        return Thing(kind, base, True, size, mass, [(m, img, opt)], round=not crush)
    flat = dict(                         # label, length, width, crumple, colour, shine, mass
        candy_wrapper=("wrapper", (.06, .10), (.03, .05), .25, None, .6, .001),
        chip_bag=("wrapper", (.12, .18), (.09, .13), .22, None, .7, .005),
        napkin=("wrapper", (.08, .14), (.07, .12), .35, (.93, .92, .9), 0, .002),
        receipt=("wrapper", (.07, .14), (.05, .06), .15, (.95, .95, .93), 0, .001),
        kraft_paper=("wrapper", (.08, .15), (.06, .11), .3, (.62, .45, .28), 0, .004),
        mask=("other", (.14, .17), (.08, .095), .2, (.55, .75, .9), 0, .003),
        glove=("other", (.16, .2), (.08, .1), .25, (.25, .4, .85), .2, .006))
    if kind in flat:
        label, L, W, c, colour, shine, mass = flat[kind]
        l, w = rng.uniform(*L), rng.uniform(*W)
        m = sh.sheet(l, w, rng, crumple=c * rng.uniform(.5, 1.3), freq=rng.uniform(1.5, 3))
        img = sh.print_skin(rng) if colour is None else sh.blend(rng, [np.array(colour) * .8, colour], speckle=.01)
        if kind == "receipt":
            for y in range(12, 116, 8):
                img[y:y + 2, 20:int(rng.integers(50, 110))] = .35
        return Thing(kind, label, True, (l, w, max(float(m[0][:, 2].max()), .002)), mass, [(m, img, dict(shine=shine))])
    lumps = dict(                        # label, size range, rough, folds, colour, shine, mass, flattening
        paper_ball=("wrapper", (.035, .07), .15, .35, (.92, .91, .88), 0, .004, .8),
        foil_ball=("wrapper", (.02, .05), .15, .35, (.75, .76, .78), .9, .003, .8),
        bag_white=("bag", (.10, .18), .25, .35, (.93, .94, .95), .5, .005, .4),
        bag_black=("bag", (.12, .20), .25, .35, (.08, .08, .09), .6, .008, .45))
    if kind in lumps:
        label, S, rough, folds, colour, shine, mass, flatness = lumps[kind]
        s = rng.uniform(*S)
        size = (s, s * rng.uniform(.65, .95), s * flatness * rng.uniform(.7, 1))
        img = sh.blend(rng, [np.array(colour) * .78, colour, np.clip(np.array(colour) * 1.08, 0, 1)])
        return Thing(kind, label, True, size, mass, [(sh.ball(rng, size, rough, 1.6, folds, 40), img, dict(shine=shine))])
    box = dict(drink_carton=("carton", (.10, .055, .038), .01), food_box=("carton", (.15, .13, .05), .02),
               cigarette_packet=("carton", (.086, .055, .022), .006), battery=("other", (.05, .0145, .0145), .023),
               bottle_cap=("bottle_cap", (.029, .029, .012), .0025))
    if kind in box:
        label, size, mass = box[kind]
        mat = (None, sh.print_skin(rng), dict(shine=.3))
        cyl = kind in ("battery", "bottle_cap")
        return Thing(kind, label, True, size, mass, [mat], round=kind == "battery") if not cyl else Thing(
            kind, label, True, size, mass, [dict(type=G.mjGEOM_CYLINDER, size=[size[1] / 2, (size[0] if kind == "battery" else size[2]) / 2, 0],
                                                 quat=[.7071068, 0, .7071068, 0] if kind == "battery" else [1, 0, 0, 0],
                                                 rgba=(*rng.uniform(.1, .9, 3), 1))], round=kind == "battery")
    if kind in ("straw", "ice_cream_stick", "fork"):
        l = dict(straw=.19, ice_cream_stick=.11, fork=.16)[kind]
        if kind == "straw":
            c = (*rng.choice([[.9, .2, .2], [.95, .95, .95], [.2, .6, .3], [.2, .2, .2]]), 1)
            return Thing(kind, "stick", True, (l, .006, .006), .0005,
                         [dict(type=G.mjGEOM_CAPSULE, size=[.003, 0, 0], fromto=[-l / 2, 0, 0, l / 2, 0, 0], rgba=c)], round=True)
        c = (.83, .68, .47, 1) if kind == "ice_cream_stick" else (.95, .95, .95, 1)
        parts = [dict(type=G.mjGEOM_BOX, size=[l / 2 if kind != "fork" else l * .36, .0045, .001], pos=[0 if kind != "fork" else -l * .14, 0, 0], rgba=c)]
        if kind == "fork":
            parts += [dict(type=G.mjGEOM_BOX, size=[l * .05, .011, .001], pos=[l * .27, 0, 0], rgba=c)]
            parts += [dict(type=G.mjGEOM_BOX, size=[l * .09, .0015, .001], pos=[l * .41, y, 0], rgba=c) for y in (-.009, -.003, .003, .009)]
        return Thing(kind, "stick", True, (l, .010 if kind != "fork" else .022, .003), .0015, parts)
    if kind == "glass_shard":
        l, w = rng.uniform(.02, .04), rng.uniform(.012, .025)
        k = rng.uniform(.3, 1, 3)
        v = np.array([[-l / 2, -w * k[0] / 2, 0], [l / 2, -w * k[1] / 2, 0], [l * (k[2] - .5) * .5, w / 2, 0]])
        v = np.r_[v, v + [0, 0, .004]]
        f = np.array([[0, 2, 1], [3, 4, 5], [0, 1, 4], [0, 4, 3], [1, 2, 5], [1, 5, 4], [2, 0, 3], [2, 3, 5]])
        img = np.ones((16, 16, 3)) * np.array([(.25, .55, .3), (.5, .3, .12), (.8, .9, .9)][rng.integers(3)])
        return Thing(kind, kind, True, (l, w, .004), .005, [((v - [0, 0, .002], f, np.zeros((6, 2))), img, dict(shine=1, alpha=.7))])
    if kind == "dog_poop":
        colour = np.array([(.25, .16, .09), (.36, .25, .13), (.18, .12, .08)][rng.integers(3)])
        vis, x = [], 0.0
        n, d = rng.integers(2, 5), rng.uniform(.018, .028)
        img = sh.blend(rng, [colour * .7, colour, colour * 1.25], speckle=.03)
        for i in range(n):
            s = (d * rng.uniform(1.6, 2.8), d, d * .9)
            a, y = rng.uniform(-.9, .9), rng.normal(0, d * .5)
            vis.append((sh.ball(rng, s, .1, 2.5, .05), img, dict(shine=.25, pos=(x, y, 0), yaw=a)))
            x += d * rng.uniform(.6, 1.2)
        for v in vis:
            v[2]["pos"] = (v[2]["pos"][0] - x / 2, v[2]["pos"][1], 0)
        return Thing(kind, kind, True, (x + d, 2 * d, .9 * d), .06, vis)
    raise ValueError(kind)


TRASH = (*litter.BUTTS, "bottle_cap", "can", "can_crushed", "bottle", "bottle_crushed", "cup", "cup_crushed", "candy_wrapper",
         "chip_bag", "napkin", "receipt", "kraft_paper", "paper_ball", "foil_ball", "mask", "glove", "battery", "bag_white",
         "bag_black", "drink_carton", "food_box", "cigarette_packet", "straw", "ice_cream_stick", "fork", "glass_shard",
         "dog_poop")


# --- nature ------------------------------------------------------------------------------
def natural(kind: str, rng) -> Thing:
    if kind in ("rock", "white_pebble", "clod"):
        s = rng.uniform(*dict(rock=(.02, .09), white_pebble=(.012, .035), clod=(.02, .06))[kind])
        size = (s, s * rng.uniform(.6, .95), s * rng.uniform(.4, .75))
        c = np.array(dict(rock=[(.5, .48, .45), (.38, .36, .35), (.55, .45, .36)][rng.integers(3)],
                          white_pebble=(.9, .88, .84), clod=(.33, .24, .16))[kind])
        img = sh.blend(rng, [c * .6, c, np.clip(c * 1.25, 0, 1)], speckle=.05)
        return Thing(kind, "rock" if kind != "clod" else kind, False, size, 1800 * np.prod(size) * .52,
                     [(sh.ball(rng, size, .22, 1.5, .12 if kind != "white_pebble" else 0), img, dict(shine=.05))])
    if kind.startswith("leaf_"):
        l = rng.uniform(.03, .11)
        w = l * rng.uniform(.35, .8)
        c = np.array(dict(green=(.25, .45, .14), brown=(.45, .29, .15), yellow=(.82, .65, .15), red=(.6, .18, .1))[kind[5:]])
        m = sh.sheet(l, w, rng, crumple=rng.uniform(.03, .15), curl=rng.uniform(0, .25), outline=sh.leaf_outline(rng), freq=1.5)
        return Thing(kind, "leaf", False, (l, w * .8, max(float(m[0][:, 2].max()), .002)), .0005, [(m, sh.leaf_skin(rng, c), dict(shine=.1))])
    if kind in ("twig", "bark"):
        c = np.array((.36, .26, .17)) * rng.uniform(.7, 1.3)
        if kind == "bark":
            l, w = rng.uniform(.03, .08), rng.uniform(.012, .035)
            m = sh.sheet(l, w, rng, .2, .15, lambda s: .7 + .3 * np.sin(9 * s + 1), freq=3)
            return Thing(kind, kind, False, (l, w, .006), .003, [(m, sh.blend(rng, [c * .5, c, c * 1.3], low=2), {})])
        l, r = rng.uniform(.04, .22), rng.uniform(.0018, .005)
        pts, h = [np.array([-l / 2, 0.0])], 0.0
        for _ in range(4):
            h += rng.normal(0, .22)
            pts.append(pts[-1] + l / 4 * np.array([np.cos(h), np.sin(h)]))
        vis = [dict(type=G.mjGEOM_CAPSULE, size=[r * (1 - .12 * i), 0, 0], fromto=[*a, 0, *b, 0], rgba=(*c, 1))
               for i, (a, b) in enumerate(zip(pts, pts[1:]))]
        for p in pts[1:4]:
            if rng.random() < .5:
                a = rng.choice([-1, 1]) * rng.uniform(.5, 1)
                vis.append(dict(type=G.mjGEOM_CAPSULE, size=[r * .5, 0, 0], rgba=(*c, 1),
                                fromto=[*p, 0, *(p + l * .2 * np.array([np.cos(a), np.sin(a)])), r]))
        return Thing(kind, kind, False, (l, .3 * l if len(vis) > 4 else 2 * r, 2 * r), 600 * np.pi * r * r * l, vis)
    if kind == "pine_cone":
        l, r = rng.uniform(.04, .08), rng.uniform(.014, .022)
        c, vis = np.array((.38, .26, .16)), []
        img = sh.blend(rng, [c * .6, c, c * 1.4])
        for i in range(44):                                   # scales on a spiral
            s, a = (i + .5) / 44, i * 2.39996
            rad = r * np.sin(np.pi * (.12 + .8 * s)) ** .7
            d = np.array([.55, np.cos(a), np.sin(a)]) / np.hypot(1, .55)
            vis.append(dict(type=G.mjGEOM_ELLIPSOID, size=[r * .42, r * .36, r * .13], rgba=(*(c * rng.uniform(.7, 1.4)), 1),
                            pos=[(s - .5) * l, rad * .7 * np.cos(a), rad * .7 * np.sin(a)], x=d))
        vis.append((sh.ball(rng, (l, 1.3 * r, 1.3 * r), .05), img, {}))
        return Thing(kind, kind, False, (l, 2 * r, 2 * r), .012, vis, round=True)
    if kind == "acorn":
        r, c = rng.uniform(.006, .009), rng.uniform(.8, 1.2)
        return Thing(kind, kind, False, (.026, 2 * r, 2 * r), .003, [
            dict(type=G.mjGEOM_ELLIPSOID, size=[.011, r, r], rgba=(.55 * c, .36 * c, .14 * c, 1)),
            dict(type=G.mjGEOM_ELLIPSOID, size=[.005, r * 1.15, r * 1.15], pos=[-.008, 0, 0], rgba=(.33, .24, .14, 1))], round=True)
    raise ValueError(kind)


NATURAL = ("rock", "rock", "white_pebble", "leaf_green", "leaf_brown", "leaf_brown", "leaf_yellow", "leaf_red", "twig", "twig",
           "bark", "pine_cone", "acorn", "clod")
ROOTED = ("tuft", "dandelion", "daisy", "mushroom", "broad_plant")


def add_rooted(spec, name: str, kind: str, rng, xy) -> None:
    """A plant fixed in the ground. It is only seen: nothing collides with it."""
    b = spec.worldbody.add_body(name=name, pos=[*xy, 0], quat=[np.cos(a := rng.uniform(0, np.pi)), 0, 0, np.sin(a)])
    see = dict(contype=0, conaffinity=0, mass=0)
    green = np.array((.25, .42, .13)) * rng.uniform(.7, 1.25)

    def surface(tag, m, img, **kw):
        sh.mesh(spec, f"{name}_{tag}", m)
        sh.material(spec, f"{name}_{tag}", img)
        b.add_geom(type=G.mjGEOM_MESH, meshname=f"{name}_{tag}", material=f"{name}_{tag}", **see, **kw)

    if kind in ("tuft", "dandelion", "daisy"):
        surface("grass", sh.blades(rng, int(rng.integers(25, 60)), rng.uniform(.03, .09), .03), sh.blend(rng, [green * .6, green, green * 1.4]))
    if kind in ("dandelion", "daisy"):
        for _ in range(rng.integers(1, 4)):
            p, h = rng.normal(0, .02, 2), rng.uniform(.05, .11)
            b.add_geom(type=G.mjGEOM_CAPSULE, size=[.0012, 0, 0], fromto=[0, 0, 0, *p, h], rgba=(*green, 1), **see)
            if kind == "dandelion":
                b.add_geom(type=G.mjGEOM_ELLIPSOID, size=[.013, .013, .005], pos=[*p, h], rgba=(.95, .8, .1, 1), **see)
                continue
            b.add_geom(type=G.mjGEOM_ELLIPSOID, size=[.005, .005, .003], pos=[*p, h + .001], rgba=(.95, .78, .1, 1), **see)
            for a in np.arange(0, TAU, TAU / 11):
                b.add_geom(type=G.mjGEOM_ELLIPSOID, size=[.0065, .0025, .0008], rgba=(.96, .96, .94, 1), **see,
                           pos=[p[0] + .010 * np.cos(a), p[1] + .010 * np.sin(a), h], quat=[np.cos(a / 2), 0, 0, np.sin(a / 2)])
    if kind == "mushroom":
        for _ in range(rng.integers(1, 5)):
            p, h, r = rng.normal(0, .018, 2), rng.uniform(.015, .04), rng.uniform(.008, .02)
            cap = [(.93, .89, .8), (.62, .45, .3)][rng.integers(2)]
            b.add_geom(type=G.mjGEOM_CAPSULE, size=[r * .3, 0, 0], fromto=[*p, 0, *p, h], rgba=(.9, .87, .8, 1), **see)
            b.add_geom(type=G.mjGEOM_ELLIPSOID, size=[r, r, r * .5], pos=[*p, h], rgba=(*cap, 1), **see)
    if kind == "broad_plant":
        for i in range(rng.integers(6, 12)):
            a, tilt, l = rng.uniform(0, TAU), rng.uniform(.15, .8), rng.uniform(.06, .13)
            m = sh.sheet(l, l * .45, rng, .05, .15, sh.leaf_outline(rng), n=14)
            v = m[0] + [l / 2, 0, 0]
            c, s = np.cos(tilt), np.sin(tilt)
            v = np.c_[v[:, 0] * c - v[:, 2] * s, v[:, 1], v[:, 0] * s + v[:, 2] * c + .003]
            surface(f"l{i}", (v, *m[1:]), sh.leaf_skin(rng, green), quat=[np.cos(a / 2), 0, 0, np.sin(a / 2)])


def add_thing(spec, name: str, t: Thing, pos, yaw: float) -> None:
    """A free body: a simple solid that collides, and detailed shapes that are only seen."""
    if t.butt:
        t.butt.add_to(spec, name, pos, yaw)
        return
    b = spec.worldbody.add_body(name=name, pos=pos, quat=[np.cos(yaw / 2), 0, 0, np.sin(yaw / 2)])
    b.add_freejoint(name=f"{name}_free")
    l, w, h = t.size
    solid = dict(type=G.mjGEOM_CYLINDER, size=[h / 2, l / 2, 0], quat=[.7071068, 0, .7071068, 0]) if t.round else \
        dict(type=G.mjGEOM_BOX, size=[l / 2, w / 2, h / 2])
    look = dict(rgba=(0, 0, 0, 0), group=4)
    if t.visual and isinstance(t.visual[0], tuple) and t.visual[0][0] is None:      # a printed box shows itself
        _, img, opt = t.visual[0]
        look = dict(material=sh.material(spec, f"{name}_box", img, (1 / .08, 1 / .08), True, **opt))
    b.add_geom(**solid, mass=max(t.mass, 1e-4), condim=6, friction=[.5, .003, .0004], solref=[.004, 1], **look)
    see = dict(contype=0, conaffinity=0, mass=0)
    for i, v in enumerate(t.visual):
        if isinstance(v, dict):
            v = dict(v)
            if (d := v.pop("x", None)) is not None:          # turn the geom's z axis along d
                q = np.zeros(4)
                mujoco.mju_quatZ2Vec(q, np.asarray(d, float))
                v["quat"] = q
            b.add_geom(**v, **see)
        elif v[0] is not None:
            m, img, opt = v[0], v[1], dict(v[2])
            p, a = opt.pop("pos", (0, 0, 0)), opt.pop("yaw", 0.0)
            if p == (0, 0, 0):                               # centre it on the solid
                lo, hi = m[0].min(0), m[0].max(0)
                m = (m[0] - (lo + hi) / 2, *m[1:])
            sh.mesh(spec, f"{name}_{i}", m)
            b.add_geom(type=G.mjGEOM_MESH, meshname=f"{name}_{i}", pos=p, quat=[np.cos(a / 2), 0, 0, np.sin(a / 2)],
                       material=sh.material(spec, f"{name}_{i}", img, **opt), **see)


def add_ground(spec, rng, kind: str) -> None:
    n = 1024
    img = dict(
        concrete=lambda: sh.blend(rng, [(.50, .49, .46), (.62, .6, .57), (.7, .68, .65)], n, 2, .05),
        asphalt=lambda: sh.blend(rng, [(.16, .16, .17), (.25, .25, .26), (.33, .33, .33)], n, 4, .09),
        gravel=lambda: sh.blend(rng, [(.3, .28, .25), (.52, .48, .43), (.72, .68, .62)], n, 5, .05),
        soil=lambda: sh.blend(rng, [(.18, .13, .08), (.3, .22, .15), (.4, .31, .22)], n, 3, .06),
        grass=lambda: sh.blend(rng, [(.15, .2, .07), (.24, .3, .11), (.33, .33, .17)], n, 3, .07))[kind]()
    spec.worldbody.add_geom(name="ground", type=G.mjGEOM_BOX, size=[2.5, 2, .05], pos=[1, 0, -.05], group=0,
                            material=sh.material(spec, "surface", img, (1.3, 1.3), True, shine=.03), **terrain.GROUND)
    see = dict(contype=0, conaffinity=0)
    area = (.25, 1.5), (-.9, .9)
    if kind == "grass":
        for k in range(8):
            g = np.array((.27, .42, .13)) * rng.uniform(.75, 1.25)
            sh.mesh(spec, f"lawn_{k}", sh.blades(rng, 45, rng.uniform(.02, .05), .045, .003))
            sh.material(spec, f"lawn_{k}", sh.blend(rng, [g * .6, g, g * 1.35, (.55, .5, .25)], 64))
        for i in range(2200):
            a = rng.uniform(0, np.pi)
            k = f"lawn_{rng.integers(8)}"
            spec.worldbody.add_geom(type=G.mjGEOM_MESH, meshname=k, material=k, pos=[rng.uniform(*area[0]), rng.uniform(*area[1]), 0],
                                    quat=[np.cos(a), 0, 0, np.sin(a)], **see)
    if kind in ("gravel", "soil"):
        for k in range(6):
            sh.mesh(spec, f"stone_{k}", sh.ball(rng, (1, .8, .6), .2, 1.5, n=8))
        for i in range(900 if kind == "gravel" else 150):
            s = rng.uniform(.005, .016)
            c = np.array((.55, .5, .45)) * rng.uniform(.5, 1.5)
            spec.worldbody.add_geom(type=G.mjGEOM_ELLIPSOID, size=[s * .5, s * .4, s * .3], rgba=(*np.clip(c, 0, 1), 1),
                                    pos=[rng.uniform(*area[0]), rng.uniform(*area[1]), s * .15],
                                    euler=[0, 0, rng.uniform(0, 180)] if False else [0, 0, 0], **see)


@dataclass
class HardScene:
    seed: int
    surface: str
    model: mujoco.MjModel
    data: mujoco.MjData
    things: dict[str, Thing]           # body name -> thing, free objects only
    rooted: dict[str, str]             # body name -> plant kind


def make(seed: int, surface: str | None = None, n_trash: int = 9, n_natural: int = 22, n_rooted: int = 6,
         cover: float = .5) -> HardScene:
    """cover: chance that a piece of trash gets leaves, a twig or a plant on or beside it."""
    rng = np.random.default_rng([2027, seed])
    surface = surface or SURFACES[seed % len(SURFACES)]
    spec = load_rover()
    scenes.set_options(spec)
    terrain.add_materials(spec, rng)
    add_ground(spec, rng, surface)
    things, rooted, drop = {}, {}, []
    spot = lambda: np.array([rng.uniform(.42, 1.05), rng.uniform(-.42, .42)])  # noqa: E731
    used: list[tuple[np.ndarray, float]] = []

    def place(kind_r):
        for _ in range(60):
            p = spot()
            if all(np.linalg.norm(p - q) > kind_r + r for q, r in used):
                break
        used.append((p, kind_r))
        return p

    plants = ROOTED if surface != "asphalt" else ("tuft", "dandelion")
    for i, kind in enumerate(rng.choice(TRASH, n_trash, replace=False)):
        t = trash(str(kind), rng)
        p = place(max(t.size[:2]) * .5)
        things[f"trash_{i}"] = t
        drop.append((f"trash_{i}", t, p, t.size[2] / 2 + .002))
        if rng.random() < cover:
            r = max(t.size[:2]) / 2
            if rng.random() < .35:
                name = f"plant_c{i}"
                rooted[name] = str(rng.choice(plants))
                add_rooted(spec, name, rooted[name], rng, p + rng.normal(0, .5 * r + .01, 2))
            for j in range(rng.integers(1, 5)):
                c = natural(str(rng.choice(["leaf_brown", "leaf_yellow", "leaf_green", "leaf_red", "twig"])), rng)
                name = f"nature_c{i}_{j}"
                things[name] = c
                drop.append((name, c, p + rng.normal(0, .45 * r + .008, 2), t.size[2] + .02 + .012 * j))
    for i, kind in enumerate(rng.choice(NATURAL, n_natural)):
        t = natural(str(kind), rng)
        things[f"nature_{i}"] = t
        drop.append((f"nature_{i}", t, place(max(t.size[:2]) * .4), t.size[2] / 2 + .003))
    for name, t, p, z in drop:
        add_thing(spec, name, t, [*p, z], rng.uniform(-np.pi, np.pi))
    for i in range(n_rooted):
        rooted[f"plant_{i}"] = str(rng.choice(plants))
        add_rooted(spec, f"plant_{i}", rooted[f"plant_{i}"], rng, spot())
    model = spec.compile()
    data = mujoco.MjData(model)
    scenes.set_ready(model, data, {})
    for _ in range(int(1.0 / model.opt.timestep)):
        mujoco.mj_step(model, data)
    return HardScene(seed, surface, model, data, things, rooted)
