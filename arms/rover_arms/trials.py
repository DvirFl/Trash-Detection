"""Scripted pickups and gripper swaps in MuJoCo, as a sanity check of the geometry."""
from math import pi, radians

import mujoco
import numpy as np

from . import ik, mjcf
from .analysis import named, swap_path
from .design import ARMS, BASE_Z, BY_NAME, CARRY, GRIPPERS, SLOTS, START, TRANSIT, bin_for, drop
from .mjcf import slot_quat


class Rig:
    """Drives arms along joint paths, with gravity sag cancelled."""

    def __init__(self, loadout=None, item="", swappable=False):
        self.loadout = dict(START if loadout is None else loadout)
        self.m = mujoco.MjModel.from_xml_string(mjcf.build("fixed", self.loadout, swappable, extra=item))
        self.d = mujoco.MjData(self.m)
        self.q = {f"{a.name}_{k}": v for a in ARMS for k, v in CARRY[a.name].items()}
        for k, v in self.q.items():
            self.d.joint(k).qpos[0] = v
        self.amps = []                              # summed servo current per step
        self.servos = {l.name: l.servo for a in ARMS for l in a.links}
        self.ids = {k: (self.m.actuator(k).id, self.m.joint(k).dofadr[0]) for k in self.q}
        if swappable:
            mujoco.mj_kinematics(self.m, self.d)
            for g, w in self.loadout.items():
                self.snap(g, w)
        mujoco.mj_forward(self.m, self.d)

    def snap(self, g, w):
        """Put a free gripper exactly where it is held."""
        b = self.d.body("base_link" if w in SLOTS else f"{w}_roll")
        rel = (np.array(SLOTS[w][0]), np.array(slot_quat(SLOTS[w][1]))) if w in SLOTS else \
            (np.array([mjcf.FACE_X, 0, 0.]), np.array([1., 0, 0, 0]))
        p, r = np.zeros(3), np.zeros(4)
        mujoco.mju_mulPose(p, r, b.xpos, b.xquat, *rel)
        self.d.joint(f"{g}_base_free").qpos[:] = [*p, *r]

    def step(self):
        d = self.d
        total = 0.0
        for k, (i, v) in self.ids.items():
            d.ctrl[i] = self.q[k] + (d.qfrc_bias[v] - d.qfrc_passive[v]) / self.m.actuator_gainprm[i, 0]
            s = self.servos[k]
            total += s.stall_amps * min(abs(d.actuator_force[i]) / s.stall, 1.0)
        if d.time > 0.3:                            # skip the start-up jolt
            self.amps.append(total)
        mujoco.mj_step(self.m, d)

    def hold(self, secs):
        for _ in range(int(secs / self.m.opt.timestep)):
            self.step()

    def move(self, goal: dict, speed=1.8):
        """speed: mean of the fastest joint, rad/s."""
        q0 = {k: self.q[k] for k in goal}
        n = max(int(max(abs(goal[k] - q0[k]) for k in goal) / speed / self.m.opt.timestep), 25)
        for s in np.linspace(0, 1, n):
            e = s * s * (3 - 2 * s)
            self.q.update({k: q0[k] + e * (goal[k] - q0[k]) for k in goal})
            self.step()

    def jaw(self, g, cmd, secs=0.6):
        i = self.m.actuator(GRIPPERS[g].jaw).id
        for c in np.linspace(self.d.ctrl[i], cmd, int(secs / self.m.opt.timestep)):
            self.d.ctrl[i] = c
            self.step()


def item_xml(size, pos, mass, kind="cylinder", mu=0.6, euler=(pi / 2, 0, 0)):
    soft = 'solref="0.005 1" priority="1"' if mass < 0.001 else ""
    return (f'<body name="item" pos="{pos[0]} {pos[1]} {pos[2]}"><freejoint/><geom type="{kind}" '
            f'size="{" ".join(map(str, size))}" euler="{euler[0]} {euler[1]} {euler[2]}" mass="{mass}" '
            f'friction="{mu} .005 .0005" condim="6" rgba=".95 .75 .4 1" {soft}/></body>')


def pickup(arm: str, gripper: str, item: dict, xyz, close: float, pitch=pi / 2, roll=0.0, open_cmd=None,
           lift=0.15) -> tuple[bool, Rig, float]:
    """Pick, carry and drop one item."""
    a, g = BY_NAME[arm], GRIPPERS[gripper]
    load = {k: w for k, w in START.items() if w != arm and k != gripper} | {gripper: arm}
    rig = Rig(load, item_xml(**item))
    at = lambda dz=0.0: ik.solve(a, (xyz[0], xyz[1], xyz[2] + dz - BASE_Z), pitch, roll, g)  # noqa: E731
    yaw, up = f"{arm}_turret", named(a, TRANSIT[arm])
    i = rig.m.actuator(g.jaw).id
    rig.d.ctrl[i] = rig.d.joint(g.jaw).qpos[0] = g.open_cmd if open_cmd is None else open_cmd
    t0 = rig.d.time
    rig.move(up | {yaw: at()[yaw]})
    rig.move(at(0.08))
    rig.move(at(), speed=0.5)
    rig.hold(0.2)
    rig.jaw(gripper, close)
    rig.hold(0.2)
    rig.move(at(lift))
    held = bool(rig.d.body("item").xpos[2] > 0.10)
    name = bin_for(a, g)
    q = ik.solve(a, drop(a, name), tool=g)
    rig.move(up | {yaw: at()[yaw]})
    rig.move(up | {yaw: q[yaw]})
    rig.move(q)
    rig.jaw(gripper, g.open_cmd, 0.3)
    rig.hold(0.4)
    c, size = next((c, s) for n, c, s, _ in mjcf.BINS if n == name)
    p = rig.d.body("item").xpos - [0, 0, BASE_Z] - c
    return held and bool(np.all(np.abs(p) < np.array(size) / 2 + .01)), rig, rig.d.time - t0


def swap(arm: str, old: str, empty: str, new: str) -> tuple[float, float, float]:
    """Return `old` to the slot `empty` and fetch `new`. Returns (time, latch error m, droop m)."""
    a = BY_NAME[arm]
    rig = Rig(swappable=True)
    m, d = rig.m, rig.d
    weld = lambda g, w, on: d.eq_active.__setitem__(m.equality(f"weld_{g}__{w}").id, int(on))  # noqa: E731
    src, t0 = rig.loadout[new], d.time

    def follow(path, last_speed=0.8):
        rig.move(path[0])
        for q in path[1:]:
            rig.move(q, last_speed)
    back = swap_path(a, empty, True)
    follow(back[:-1])
    rig.hold(0.2)
    weld(old, arm, False), weld(old, empty, True)
    rig.move(back[-1], 0.9)                          # untwist
    follow(swap_path(a, empty, False)[:-1][::-1])
    get = swap_path(a, src, False)
    follow(get[:-1])
    rig.move(get[-1], 0.9)                           # twist to lock
    rig.hold(0.2)
    err = float(np.linalg.norm(d.site(f"{arm}_face").xpos - d.body(f"{new}_base").xpos))
    weld(new, src, False), weld(new, arm, True)
    follow(swap_path(a, src, True)[:-1][::-1])
    rig.hold(0.3)
    gap = float(np.linalg.norm(d.site(f"{arm}_face").xpos - d.body(f"{new}_base").xpos))
    return d.time - t0, err, gap


BUTT = dict(size=(.0039, .0135), mass=.0004)
CASES = {
    "butt, front arm": lambda: pickup("fl", "tweezer_fl", BUTT | dict(pos=(.5, .2, .004)), (.5, .2, .001), .0027,
                                      roll=pi / 2 + _yaw("fl", .5, .2)),
    "butt, rear arm": lambda: pickup("rl", "tweezer_rl", BUTT | dict(pos=(-.2, .5, .004)), (-.2, .5, .001), .0027,
                                     roll=pi / 2 + _yaw("rl", -.2, .5)),
    "can, front arm": lambda: pickup("fl", "tines_fl", dict(size=(.033, .0575), mass=.014, pos=(.52, .2, .033)), (.52, .2, .030),
                          radians(-4), roll=_yaw("fl", .52, .2), open_cmd=radians(45)),
    "can, rear arm": lambda: pickup("rl", "tines_rl", dict(size=(.033, .0575), mass=.014, pos=(-.15, .5, .033)),
                                    (-.15, .5, .030), radians(-4), roll=_yaw("rl", -.15, .5), open_cmd=radians(45)),
    "full 0.5 L bottle, rear arm": lambda: pickup(
        "rl", "tines_rl", dict(size=(.0325, .1), mass=.52, pos=(-.15, .5, .033)), (-.15, .5, .030), radians(-4),
        roll=_yaw("rl", -.15, .5), open_cmd=radians(45)),
    "full 0.5 L bottle, front arm": lambda: pickup("fl", "tines_fl", dict(size=(.0325, .1), mass=.52, pos=(.47, .1, .033)),
                                        (.47, .1, .030), radians(-4), roll=_yaw("fl", .47, .1), open_cmd=radians(45)),
    "tray 80 x 60 x 10 mm": lambda: _flat(.010),
    "card 80 x 60 x 2 mm": lambda: _flat(.002),         # expected to fail: see the README
}


def _flat(height):
    return pickup("fl", "flat_1", dict(size=(.04, .03, height / 2), mass=.01, kind="box", euler=(0, 0, 0),
                                       pos=(.55, .2, height / 2)),
                  (.55, .2, -.002), radians(4), roll=_yaw("fl", .55, .2) + pi / 2, open_cmd=radians(21))


def _yaw(arm, x, y):
    """Turret heading at a target: adding it to roll keeps the jaws square to the rover."""
    mx, my, _ = BY_NAME[arm].mount
    return float(np.arctan2(y - my, x - mx))
