"""Static checks: reach, joint torque against servo limits, and tipping."""
import numpy as np
import mujoco

from . import ik, mjcf
from .design import ARMS, BASE_Z, CARRY, DROPS, HOVER, TRANSIT, Arm

G = 9.81
# Wheel contact points in base_link (osr.urdf.xacro): front, middle, rear.
CONTACTS = np.array([(x, s * y) for x, y in ((.292, .20), (.0154, .2817), (-.296, .189)) for s in (1, -1)])


class Statics:
    def __init__(self):
        self.m = mujoco.MjModel.from_xml_string(mjcf.build("fixed"))
        self.d = mujoco.MjData(self.m)

    def pose(self, arm: Arm, target, pitch, roll=0.0):
        """Pose one arm by IK and leave the other in its carry pose."""
        self.d.qpos[:] = 0
        for a in ARMS:
            for k, v in CARRY[a.name].items():
                self.d.joint(f"{a.name}_{k}").qpos[0] = v
        for k, v in ik.solve(arm, target, pitch, roll).items():
            self.d.joint(k).qpos[0] = v
        mujoco.mj_forward(self.m, self.d)

    def torques(self, arm: Arm, payload: float) -> dict:
        """Holding torque per driven rotary joint, as (N*m, fraction of rated)."""
        jac = np.zeros((3, self.m.nv))
        mujoco.mj_jacSite(self.m, self.d, jac, None, self.m.site(f"{arm.name}_grasp").id)
        tau = self.d.qfrc_bias - self.d.qfrc_passive + jac[2] * payload * G
        out = {}
        for l in arm.links:
            if l.servo and l.joint == "hinge" and "jaw" not in l.name:
                t = abs(tau[self.m.joint(l.name).dofadr[0]])
                out[l.name] = (t, t / l.servo.rated)
        return out

    def collides(self) -> bool:
        """True when any arm link touches the body, a bin, or the other arm."""
        for c in self.d.contact:
            names = [self.m.body(self.m.geom_bodyid[g]).name for g in (c.geom1, c.geom2)]
            arms = [n for n in names if n.startswith(("picker", "grabber"))]
            if c.dist < -1e-4 and arms and "world" not in names and not all("jaw" in n for n in names):
                return True
        return False

    def tip_margin(self, arm: Arm, payload: float) -> float:
        """Smallest slope (deg), in any direction, that tips the rover in this pose."""
        m, d = self.m, self.d
        mass = m.body_mass[1:]
        pts, w = np.vstack([d.xipos[1:], d.site(f"{arm.name}_grasp").xpos]), np.append(mass, payload)
        com = (pts * w[:, None]).sum(0) / w.sum()
        hull = CONTACTS[[0, 2, 4, 5, 3, 1]]      # counter-clockwise from front left
        nxt = np.roll(hull, -1, 0)
        e = nxt - hull
        r = com[:2] - hull
        dist = (e[:, 0] * r[:, 1] - e[:, 1] * r[:, 0]) / np.linalg.norm(e, axis=1)
        return float(np.degrees(np.arctan2(dist.min(), com[2])))


def sweep(arm: Arm, z: float, pitch: float, payload: float, step=0.03) -> list[dict]:
    """Evaluate a grid of targets z metres above ground, ahead of the rover."""
    s, rows = Statics(), []
    for x in np.arange(0.18, 1.1, step):
        for y in np.arange(-0.6, 0.6001, step):
            try:
                s.pose(arm, (x, y, z - BASE_Z), pitch)
            except ik.Unreachable:
                continue
            tq = s.torques(arm, payload)
            rows.append(dict(x=x, y=y, hit=s.collides(), load=max(v[1] for v in tq.values()),
                             joint=max(tq, key=lambda k: tq[k][1]), tip=s.tip_margin(arm, payload)))
    return rows


def drop_path(arm: Arm, target, pitch: float, n=60) -> list[str]:
    """Walk from the carry pose to a pick and on to the bin. List what the arm hits."""
    s = Statics()
    m, d = s.m, s.d
    up = lambda p, dz: (p[0], p[1], p[2] + dz)  # noqa: E731
    fold = {f"{arm.name}_{k}": v for k, v in TRANSIT.items()} | {f"{arm.name}_roll": 0.0}
    drop = ik.solve(arm, DROPS[arm.name])
    pick, lift = ik.solve(arm, target, pitch), ik.solve(arm, up(target, 0.12), pitch)
    yaw = f"{arm.name}_turret"
    carry = {f"{arm.name}_{k}": v for k, v in CARRY[arm.name].items()} | {f"{arm.name}_roll": 0.0}
    path = [carry, fold | {yaw: carry[yaw]}, fold | {yaw: lift[yaw]}, lift, pick, lift, fold | {yaw: lift[yaw]}, fold | {yaw: drop[yaw]}, ik.solve(arm, up(DROPS[arm.name], HOVER[arm.name])), drop]
    s.pose(arm, target, pitch)
    hits = set()
    for a, b in zip(path, path[1:]):
        for f in np.linspace(0, 1, n):
            for k in a:
                d.joint(k).qpos[0] = a[k] + f * (b[k] - a[k])
            mujoco.mj_forward(m, d)
            for c in d.contact:
                ids = (c.geom1, c.geom2)
                names = [m.geom(g).name or m.body(m.geom_bodyid[g]).name for g in ids]
                if c.dist < -1e-4 and any(x.startswith(arm.name) for x in names) and "ground" not in names \
                        and not all("jaw" in x for x in names):
                    hits.add(" x ".join(names))
    return sorted(hits)
