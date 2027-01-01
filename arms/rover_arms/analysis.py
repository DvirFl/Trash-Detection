"""Static checks: reach, joint torque, tipping, and clear paths to the ground, bins and rack."""
import mujoco
import numpy as np

from . import ik, mjcf
from .design import ARMS, BASE_Z, BY_NAME, CARRY, GRIPPERS, START, TRANSIT, Arm, bin_for, drop
from .grippers import Gripper

G = 9.81
# Wheel contact points in base_link (osr.urdf.xacro), counter-clockwise from front left.
HULL = np.array([(.292, .20), (.0154, .2817), (-.296, .189), (-.296, -.189), (.0154, -.2817), (.292, -.20)])
WRIST_LIFT = 0.10


def named(a: Arm, pose: dict) -> dict:
    return {f"{a.name}_{k}": v for k, v in pose.items()}


class Statics:
    def __init__(self, loadout=None):
        self.loadout = dict(START if loadout is None else loadout)
        self.m = mujoco.MjModel.from_xml_string(mjcf.build("fixed", self.loadout))
        self.d = mujoco.MjData(self.m)
        self.tool = {w: GRIPPERS[g] for g, w in self.loadout.items()}
        self.owner = {}
        for i in range(self.m.nbody):
            n = self.m.body(i).name
            own = next((a.name for a in ARMS if n.startswith(a.name + "_")), None)
            g = next((w for g, w in self.loadout.items() if n.startswith(g + "_")), None)
            self.owner[i] = own or g or n
        self.carry_all()

    def set(self, q: dict):
        for k, v in q.items():
            self.d.joint(k).qpos[0] = v

    def carry_all(self):
        self.d.qpos[:] = 0
        for g in self.loadout:
            for l in GRIPPERS[g].links:
                if l.joint != "fixed" and "float" not in l.name:
                    self.d.joint(l.name).qpos[0] = l.range[0]
        for a in ARMS:
            self.set(named(a, CARRY[a.name]))
        mujoco.mj_forward(self.m, self.d)

    def hits(self, *arms: str, depth=1e-4) -> set:
        """Contacts of these arms (and what they hold) with anything but the ground."""
        mujoco.mj_kinematics(self.m, self.d)
        mujoco.mj_collision(self.m, self.d)
        out = set()
        for c in self.d.contact:
            b = [self.m.geom_bodyid[g] for g in (c.geom1, c.geom2)]
            o = [self.owner[x] for x in b]
            if c.dist < -depth and o[0] != o[1] and "world" not in o and any(x in arms for x in o):
                out.add(" x ".join(sorted(self.m.geom(g).name or self.m.body(x).name
                                          for g, x in zip((c.geom1, c.geom2), b))))
        return out

    def torques(self, a: Arm, payload: float) -> dict:
        """Holding torque of each arm joint as a fraction of its rating."""
        mujoco.mj_forward(self.m, self.d)
        jac = np.zeros((3, self.m.nv))
        t = self.tool.get(a.name)
        mujoco.mj_jacSite(self.m, self.d, jac, None, self.m.site(f"{t.name}_grasp" if t else f"{a.name}_face").id)
        tau = self.d.qfrc_bias - self.d.qfrc_passive + jac[2] * payload * G
        return {l.name: abs(tau[self.m.joint(l.name).dofadr[0]]) / l.servo.rated for l in a.links}

    def tip_margin(self, payloads: dict) -> float:
        """Smallest slope (deg), in any direction, that tips the rover in this pose."""
        pts, w = [self.d.xipos[1:]], [self.m.body_mass[1:]]
        for a, kg in payloads.items():
            pts.append(self.d.site(f"{self.tool[a].name}_grasp").xpos[None])
            w.append([kg])
        pts, w = np.vstack(pts), np.concatenate(w)
        com = (pts * w[:, None]).sum(0) / w.sum()
        e, r = np.roll(HULL, -1, 0) - HULL, com[:2] - HULL
        dist = (e[:, 0] * r[:, 1] - e[:, 1] * r[:, 0]) / np.linalg.norm(e, axis=1)
        return float(np.degrees(np.arctan2(dist.min(), com[2])))


def interp(path: list[dict], step=0.04):
    """Joint-space samples along a path, no joint moving more than `step` rad between them."""
    for p, q in zip(path, path[1:]):
        n = max(int(max(abs(q[k] - p[k]) for k in p) / step), 1)
        for f in np.linspace(0, 1, n + 1):
            yield {k: p[k] + f * (q[k] - p[k]) for k in p}


def collect_path(a: Arm, tool: Gripper, target, pitch=None, roll=0.0) -> list[dict]:
    """Carry pose, pick at target (base_link), drop in the right bin."""
    pitch = tool.pitch if pitch is None else pitch
    up = lambda p, dz: (p[0], p[1], p[2] + dz)  # noqa: E731
    raised = named(a, TRANSIT[a.name])
    yaw = f"{a.name}_turret"
    pick, lift = ik.solve(a, target, pitch, roll, tool), ik.solve(a, up(target, WRIST_LIFT), pitch, roll, tool)
    rel = drop(a, bin_for(a, tool))
    rel = ik.solve(a, rel, tool=tool)
    return [named(a, CARRY[a.name]), raised | {yaw: CARRY[a.name]["turret"]}, raised | {yaw: lift[yaw]}, lift, pick, lift,
            raised | {yaw: lift[yaw]}, raised | {yaw: rel[yaw]}, rel, raised | {yaw: rel[yaw]}]


def check_collect(s: Statics, a: Arm, target, pitch=None, roll=0.0) -> set:
    s.carry_all()
    out = set()
    for q in interp(collect_path(a, s.tool[a.name], target, pitch, roll)):
        s.set(q)
        out |= s.hits(a.name)
    return out


def check_loads(s: Statics, a: Arm, target, kg: float, pitch=None) -> tuple[float, str]:
    """Worst holding torque (fraction of rated, joint) from the pick to the release, carrying kg."""
    top = (0.0, "")
    for q in interp(collect_path(a, s.tool[a.name], target, pitch)[4:9]):
        s.carry_all()
        s.set(q)
        top = max(top, *((v, k) for k, v in s.torques(a, kg).items()))
    return top


def swap_path(a: Arm, slot: str, holding: bool) -> list[dict]:
    """Raised pose to latched in a slot. holding: bringing a gripper back, so already twisted."""
    top = 0.21 if holding else 0.05
    yaw = f"{a.name}_turret"
    over = ik.at_slot(a, slot, top, holding)
    raised = named(a, TRANSIT[a.name]) | {yaw: over[yaw], f"{a.name}_roll": over[f"{a.name}_roll"]}
    down = [ik.at_slot(a, slot, h, holding) for h in np.linspace(top, 0, 8)]
    return [raised, *down, ik.at_slot(a, slot, 0.0, not holding)]
