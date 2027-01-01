"""Pick a grasp by checking candidates for collisions in a scratch copy of the world.

The planner sees the true terrain and the *perceived* item pose.
"""
from __future__ import annotations

from dataclasses import dataclass
from itertools import product
from math import cos, pi, radians, sin

import mujoco
import numpy as np

from .rover import design, ik, place_gripper
from .tools import TOOLS, Tool

ARMS = {a.name: a for a in design.ARMS}
COLLISION_COST = .06      # grasps costing more than this are blocked by terrain
ENDS_COST = .04
BUTT_GRIP = .0085          # thickness assumed for a butt, whose footprint is wider if it is bent
STANDOFF = .13          # straight-line approach length; clears a 12 cm curb


@dataclass
class Grasp:
    arm: str
    tool: Tool
    pos: np.ndarray        # jaw centre in base_link, at the item's base height
    pitch: float
    heading: float         # closing direction in base_link
    jaw: float             # jaw command for the approach
    span: float = 0.0      # item size along the closing direction
    cost: float = 0.0


def _wrap(a, lim):
    """Headings repeat every half turn, so bring a into [-pi/2, pi/2] if the joint limit allows."""
    a = (a + pi / 2) % pi - pi / 2
    return a if abs(a) <= lim else None


def _grips(item, know_halves: bool):
    """(x, y, heading, thickness, angle of the jaws from straight across, extra cost) in the footprint frame.

    Squeezing a bent item by its ends makes it pivot out, so grip one leg, and its ends as a last resort.
    That needs know_halves. Otherwise only the footprint box is known, and butts are closed on as unbent."""
    legs = item.legs if know_halves else ()
    thick = item.width if know_halves or not item.kind.startswith("butt") else min(item.width, BUTT_GRIP)
    spots = legs or ((0.0, 0.0, 0.0, thick),)
    for (x, y, h, t), off in product(spots, (0, 15, -15, 30, -30, 50, -50)):
        yield x, y, h, t, off, 0.0
    yield 0.0, 0.0, 0.0, item.length, 90, ENDS_COST if legs else 0.0


def joints(g: Grasp, back: float = 0.0, jaw: float | None = None) -> dict[str, float]:
    """Joint angles for grasp g, retreated by `back` along the approach. Raises ik.Unreachable."""
    arm, tool = ARMS[g.arm], g.tool
    yaw = np.arctan2(g.pos[1] - arm.mount[1], g.pos[0] - arm.mount[0])
    d = np.array([cos(yaw) * cos(g.pitch), sin(yaw) * cos(g.pitch), -sin(g.pitch)])
    site = g.pos - d * (tool.extension(g.jaw if jaw is None else jaw) - tool.press + back)
    roll = _wrap(yaw + tool.heading_offset - g.heading, radians(100))
    return ik.solve(arm, site, g.pitch, roll, tool.gripper)


def camera_sees(m, d, camera: str, item, name: str = "target") -> bool:
    """Body `name` is in frame, with a clear line to its middle and both ends."""
    cam, body = d.camera(camera), d.body(name)
    R, hit = cam.xmat.reshape(3, 3), np.zeros(1, np.int32)
    pos, yaw = item.pose(body.xpos, body.xmat)
    half_v = np.tan(radians(m.camera(camera).fovy[0]) / 2)
    for along in (-.35, 0, .35):
        ray = pos + along * item.length * np.array([cos(yaw), sin(yaw), 0]) - cam.xpos
        x, y, z = R.T @ ray
        if z >= 0 or abs(y / z) > half_v or abs(x / z) > half_v * 4 / 3:
            return False
        mujoco.mj_ray(m, d, cam.xpos, ray, None, 1, -1, hit)
        if hit[0] < 0 or m.geom_bodyid[hit[0]] != body.id:
            return False
    return True


class Planner:
    def __init__(self, model, know_halves: bool = False):
        self.know_halves = know_halves      # does vision report the two halves of a bent butt?
        self.m, self.d = model, mujoco.MjData(model)
        names = [model.body(model.geom_bodyid[i]).name for i in range(model.ngeom)]
        self.arm_geoms = {a: np.array([n.startswith(a + "_") for n in names]) for a in ARMS}
        self.tool_geoms = {t: np.array([n.startswith(t + "_") for n in names]) for t in TOOLS}
        self.any_arm = np.any([*self.arm_geoms.values(), *self.tool_geoms.values()], axis=0)
        self.swappable = any(model.joint(j).name.endswith("_base_free") for j in range(model.njnt))
        self.soft = np.array([n.startswith("branch_") for n in names])
        self.bodies, self.name = np.array(names), "target"
        self.item = self.bodies == "target"
        self.ground = np.array([model.geom(i).name == "ground" for i in range(model.ngeom)])

    def aim_at(self, name: str) -> None:
        self.name, self.item = name, self.bodies == name

    def _penetration(self, arm: str, tool: Tool) -> float:
        """Sum of arm overlap with the world. Branches bend, so they count a little."""
        mujoco.mj_kinematics(self.m, self.d)
        if self.swappable:                   # the scratch copy has no physics to pull the gripper along
            place_gripper(self.m, self.d, tool.name, arm)
            mujoco.mj_kinematics(self.m, self.d)
        mujoco.mj_collision(self.m, self.d)
        c, total = self.d.contact, 0.0
        mine = self.arm_geoms[arm] | self.tool_geoms[tool.name]
        for (g1, g2), dist in zip(c.geom, c.dist):
            if mine[g1] == mine[g2] or dist >= 0:
                continue
            other = g2 if mine[g1] else g1
            if self.any_arm[other]:
                continue                     # other arms move away; collect.Guard keeps them apart
            if self.item[other] and not self.know_halves:
                continue                     # the item's true shape is not known
            slack = .012 if self.ground[other] else .0005    # the sprung slide absorbs floor contact
            total += max(-dist - slack, 0) * (.1 if self.soft[other] else 1.0)
        return total

    def plan(self, data, arm: str, tool: Tool, pos_b, yaw_b: float, item, item_pos_w, item_yaw_w: float,
             name: str = "target") -> Grasp | None:
        """pos_b/yaw_b: perceived item base point and heading in base_link; *_w the same in world.

        If terrain blocks the perceived spot, try aiming up to 5 mm to either side of it: an item in a
        crack must be where the crack is open."""
        self.aim_at(name)
        side = np.array([-sin(yaw_b), cos(yaw_b), 0])
        best = None
        for shift in (0, .0015, -.0015, .003, -.003, .005, -.005):
            if best and best.cost < COLLISION_COST:
                break
            g = self._search(data, arm, tool, np.asarray(pos_b) + shift * side, yaw_b, item, item_pos_w, item_yaw_w)
            if g and (best is None or g.cost < best.cost):
                best = g
        return best

    def find_view(self, data, arm: str, tool: Tool, pos_b, item, item_pos_w, item_yaw_w,
                  name: str = "target") -> dict[str, float] | None:
        """Joint angles from which the wrist camera should see the item, or None."""
        self.aim_at(name)
        self.d.qpos[:] = data.qpos
        free = self.d.joint(f"{self.name}_free")
        free.qpos[:3], a = item.body_pose(item_pos_w, item_yaw_w)
        free.qpos[3:] = [cos(a / 2), 0, 0, sin(a / 2)]
        for pitch, back in product((75, 90, 60), (.13, .10)):
            p = radians(pitch)
            yaw = np.arctan2(pos_b[1] - ARMS[arm].mount[1], pos_b[0] - ARMS[arm].mount[0])
            d = np.array([cos(yaw) * cos(p), sin(yaw) * cos(p), -sin(p)])
            try:
                q = ik.solve(ARMS[arm], pos_b - d * back, p, 0.0, tool.gripper)
            except ik.Unreachable:
                continue
            for name, v in q.items():
                self.d.joint(name).qpos[0] = v
            clear = self._penetration(arm, tool) == 0
            mujoco.mj_camlight(self.m, self.d)
            if clear and camera_sees(self.m, self.d, f"{arm}_cam", item, self.name):
                return q
        return None

    def _search(self, data, arm, tool, pos_b, yaw_b, item, item_pos_w, item_yaw_w) -> Grasp | None:
        self.d.qpos[:] = data.qpos
        free = self.d.joint(f"{self.name}_free")
        free.qpos[:3], a = item.body_pose(item_pos_w, item_yaw_w)
        if tool.kind == "tweezer":
            free.qpos[3:] = [cos(a / 2), 0, 0, sin(a / 2)]
        pitches = (90, 75, 60, 50) if tool.kind == "tweezer" else (90, 75, 60, 45)
        best = None
        c, s = cos(yaw_b), sin(yaw_b)
        for p, (x, y, turn, span, o, extra) in product(pitches, _grips(item, self.know_halves)):
            across = radians(o)
            halves = self.know_halves and item.legs
            need = span if o == 90 else (abs(cos(across)) * (span if halves else item.width)
                                         + abs(sin(across)) * item.length / (2 if halves else 1))
            full = tool.gripper.opening(tool.gripper.open_cmd)
            if need + .002 > full:
                continue
            for margin in sorted({full - need, *(m for m in (.012, .008, .005, .003) if need + m < full)}, reverse=True):
                g = Grasp(arm, tool, pos_b + np.array([c * x - s * y, s * x + c * y, 0]), radians(p),
                          yaw_b + turn + pi / 2 + across, tool.command(need + margin), span)
                g.cost = extra + .004 * (90 - p) / 15 + .01 * abs(o) / 90 + .03 * max(.012 - margin, 0) / .012
                if best and g.cost >= best.cost:
                    continue
                try:
                    poses = [joints(g, back) for back in (STANDOFF, .07, .025, 0.0)]
                except ik.Unreachable:
                    continue
                for q in poses:
                    for name, v in q.items():
                        self.d.joint(name).qpos[0] = v
                    for j in tool.mates:
                        self.d.joint(j).qpos[0] = g.jaw
                    if tool.kind == "tweezer":   # the sprung slide gives way by about the press depth
                        self.d.joint(f"{tool.name}_float").qpos[0] = tool.press if q is poses[-1] else 0.0
                    g.cost += 20 * self._penetration(arm, tool)
                if best is None or g.cost < best.cost:
                    best = g
        return best
