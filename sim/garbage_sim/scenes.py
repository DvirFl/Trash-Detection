"""Random scenes: rover parked within reach of one target item."""
from __future__ import annotations

from dataclasses import dataclass, field

import mujoco
import numpy as np

from . import litter, street, terrain
from .rover import design, load_rover, load_stand, place_gripper
from .tools import kind_for

SCENES = ("sidewalk", "crack", "curb", "mixed", "shrub", "rough_crack", "pavers", "street")   # order seeds the scenes: append only
TIMESTEP = 0.001
LOADOUT = {"tweezer_fl": "fl", "tines_fr": "fr"}     # single-pickup scenes use the two front arms


@dataclass
class Scene:
    name: str
    seed: int
    model: mujoco.MjModel
    data: mujoco.MjData
    item: litter.Litter
    arm: str
    gripper: str
    info: dict = field(default_factory=dict)  # scene parameters, logged with each trial
    items: dict[str, litter.Litter] = field(default_factory=dict)   # body name -> item, target included

    crack: object = None                      # terrain.Crack
    debris: dict = field(default_factory=dict)                      # body name -> nature.Thing that looks like trash but isn't

    def item_pose(self) -> tuple[np.ndarray, float]:
        """Footprint centre and heading of the target's long axis."""
        b = self.data.body("target")
        return self.item.pose(b.xpos, b.xmat)


def set_options(spec) -> None:
    spec.option.timestep = TIMESTEP
    spec.visual.global_.offwidth, spec.visual.global_.offheight = 1920, 1440
    spec.visual.map.znear = 0.01
    spec.visual.quality.shadowsize = 8192
    spec.visual.map.shadowclip = 0.6


def make(name: str, seed: int, settle: float = 0.8, distractors: int = 0, kind: str | None = None,
         stand: bool = False, modify=None, tool: str | None = None, **params) -> Scene:
    """Build and settle a scene. params: crack_width, crack_depth, crack_lip, curb_gap, joint [m], pebbles,
    area (corners of where the item lies), on_joint (butt lies "along" or "across" a joint of the paving).
    Street: debris (number of look-alikes), decoy (kind, or "nothing": it lies at the spot and the butt 25 cm beside it).
    stand: one arm on a fixed stand, without a rover. modify: called with the spec before it is compiled.
    tool: gripper on the stand's arm, instead of the usual choice."""
    rng, scenery = np.random.default_rng([SCENES.index(name), seed]), np.random.default_rng([7, seed])
    big = name in ("mixed", "shrub")
    kind = kind or str(rng.choice(litter.MIXED if big else litter.BUTTS, p=None if big else [.5, .3, .2]))
    item = litter.make(kind, rng)
    fine = kind_for(item) == "tweezer"
    arm, gripper = ("fl", "tweezer_fl") if fine else ("fl", "tines_fl") if stand else ("fr", "tines_fr")
    gripper = tool or gripper
    loadout = {gripper: arm} if stand else LOADOUT
    spec = load_stand(loadout, [arm]) if stand else load_rover(loadout)
    set_options(spec)
    terrain.add_materials(spec, scenery)
    wide = ((.47, -.03), (.60, .15)) if stand else ((.47, -.15), (.60, .03))
    lo, hi = wide if not fine else ((.41, -.04), (.50, .12))
    lo, hi = params.get("area", (lo, hi))
    xy, yaw, info = rng.uniform(lo, hi), rng.uniform(-np.pi, np.pi), {}
    z = item.height / 2 + .004

    if name in ("crack", "rough_crack"):
        width = params.get("crack_width", rng.uniform(.010, .030))
        depth = params.get("crack_depth", rng.uniform(.005, .030))
        angle = rng.choice([0, np.pi / 2]) + rng.normal(0, .15)
        rough = name == "rough_crack"
        lip = params.get("crack_lip", rng.uniform(.0, .008) if rough else 0.0)
        pebbles = params.get("pebbles", int(rng.integers(3, 13)) if rough else 0)
        crack = terrain.add_cracked_sidewalk(spec, rng, xy, angle, width, depth, lip)
        terrain.add_pebbles(spec, rng, crack, pebbles)
        spec.body("base_link").pos[2] += lip
        v, clear, yaw = crack.at(0.0)
        xy, z = crack.to_world(0.0, v), -depth + item.height / 2 + .002
        info = dict(crack_width=float(clear), crack_depth=float(depth), crack_lip=float(lip), pebbles=pebbles)
    elif name in ("pavers", "street"):
        joint, recess = params.get("joint", rng.uniform(.002, .008)), rng.uniform(.002, .008)
        on = params.get("on_joint")
        look = dict(colour=street.STONES[scenery.integers(3)], sand="sand") if name == "street" else {}
        along = terrain.add_pavers(spec, rng, xy, joint, recess, .005, on_joint=bool(on), **look)
        yaw = along + rng.normal(0, .05) + (np.pi / 2 if on == "across" else 0) if on else yaw
        z += .006
        info = dict(on_joint=on, joint=float(joint), recess=float(recess), spot=[float(v) for v in xy])
    else:
        terrain.add_flat(spec, "soil" if name == "shrub" else "concrete")
    if name == "curb":                         # curb straight ahead, butt lying close to it
        gap = params.get("curb_gap", rng.uniform(.0, .02))
        yaw = np.pi / 2 + rng.normal(0, .3)
        reach = (abs(np.cos(yaw)) * item.length + abs(np.sin(yaw)) * item.width) / 2
        terrain.add_curb(spec, xy[0] + reach + gap)
        info = dict(curb_gap=float(gap))
    if name == "shrub":
        terrain.add_shrub(spec, rng, xy + np.array([rng.uniform(.10, .16), rng.uniform(-.05, .05)]))

    spot, decoy = np.array(xy, float), params.get("decoy")
    if decoy:
        xy = spot + [0, -.25 if spot[1] > 0 else .25]
    body_pos, body_yaw = item.body_pose([*xy, z], yaw)
    item.add_to(spec, "target", body_pos, body_yaw)
    things = {}
    if name == "street":
        street.add_sun(spec, scenery)
        street.add_sand(spec, scenery, xy, int(scenery.integers(20, 120)))
        street.add_weeds(spec, scenery, along, joint, int(scenery.integers(0, 4)))
        things = street.add_debris(spec, scenery, spot, item, yaw, decoy=decoy, n= params.get("debris", int(scenery.integers(3, 11))))
    items = {"target": item}
    for i in range(distractors):
        k = str(rng.choice(litter.BUTTS + litter.MIXED))
        d = litter.make(k, rng)
        items[f"litter_{i}_{k}"] = d
        d.add_to(spec, f"litter_{i}_{k}", [rng.uniform(.45, 1.3), rng.uniform(-.5, .5), d.height / 2 + .01 + .07 * i],
                 rng.uniform(-np.pi, np.pi))

    if modify:
        modify(spec)
    model = spec.compile()
    data = mujoco.MjData(model)
    set_ready(model, data, loadout)
    for _ in range(int(settle / TIMESTEP)):
        mujoco.mj_step(model, data)
    if info.get("on_joint") == "along":                   # butts can roll out of their joint while they settle
        e = data.body("target").xpos[:2] - xy
        info["off_joint_mm"] = round(1000 * abs(float(np.cos(along) * e[1] - np.sin(along) * e[0])), 1)
    return Scene(name, seed, model, data, item, arm, gripper, info, items, crack if name in ("crack", "rough_crack") else None, things)


def set_ready(model, data, loadout: dict[str, str]) -> None:
    """All arms in the carry pose, jaws closed, grippers where the loadout says."""
    for arm, pose in design.CARRY.items():
        if mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, f"{arm}_turret") < 0:
            continue                                      # this rover has fewer arms
        for j, q in pose.items():
            data.joint(f"{arm}_{j}").qpos[0] = data.actuator(f"{arm}_{j}").ctrl[0] = q
    mujoco.mj_kinematics(model, data)
    for g, place in loadout.items():
        grip = design.GRIPPERS[g]
        for l in grip.links:
            if "_jaw_" in l.name:
                data.joint(l.name).qpos[0] = grip.close_cmd
        data.actuator(grip.jaw).ctrl[0] = grip.close_cmd
        place_gripper(model, data, g, place)
    mujoco.mj_forward(model, data)
