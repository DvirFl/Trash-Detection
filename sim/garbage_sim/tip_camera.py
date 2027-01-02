"""Renders what the tip camera sees, so that rover_control.eye can be tried with the vision thread's code. Not photorealistic.

Shows the arm thread's drawn hands, not the simple ones that touch things in the physics. They come from `field_arm_*.xml` in
$ROVER_HANDS_DIR.
"""
from __future__ import annotations

import os
import xml.etree.ElementTree as ET
from collections import deque
from dataclasses import dataclass
from pathlib import Path

import mujoco
import numpy as np

NAME = "tip_eye"
HANDS = Path(os.environ.get("ROVER_HANDS_DIR", Path(__file__).resolve().parents[2] / "arms/models"))
LIGHT, GREY, STEEL, DARK = (.85, .85, .83, 1), (.2, .2, .21, 1), (.6, .6, .62, 1), (.08, .08, .09, 1)
COLOURS = {"servo": DARK, "camera": DARK, "foot_sensor": DARK, "blade_pad": DARK, "blade": STEEL, "needle_l": STEEL, "needle_r": STEEL,
           "needle_pin": STEEL, "needle_nose": DARK, "needle_cover": DARK, "guide_rods": STEEL, "slide_screws": STEEL, "magnet": STEEL}      # the rest is light ASA. The needle hand's front will be painted dark; pad colour is a guess


@dataclass(frozen=True)
class Mount:
    """Where the lens sits, in the drawn hand's frame: x along the tool, z to the lens's side. It looks at a point `ahead` beyond `tip`.
    Both hands are drawn with y from one jaw or needle to the other. The tweezer grips across the butt, the needles stab along it: so the
    needle hand sits turned by a quarter on the roll joint, and its lens beside the butt."""
    lens: tuple[float, float, float] = (.017, 0., .045)
    tip: float = .104                    # m along the tool: blade tips, and lower edge of the needles' V guide
    ahead: float = .045                  # m along the tool, from the tip to where the middle of the picture meets the tool's axis
    grey: bool = True                    # printed parts in matt dark grey instead of light
    width: int = 960                     # px: half the resolution of the 1920 x 1080 picture, to save time
    height: int = 540
    f: float = 739.0                     # px at this width: 66 degrees across, the IMX219's figure in rover_vision

    @property
    def tilt(self) -> float:
        return float(np.arctan2(self.lens[2], self.tip + self.ahead - self.lens[0]))

    def nominal(self, needles: bool = False):
        """The same as a rover_vision.servo.HandCamera. Its x is the heading of the butt. The lens sits ahead of the
        tweezer, which turns the camera by 180 degrees, and to the right of the needles, by 90."""
        from rover_vision.servo import HandCamera
        out, side, up = self.lens[2], self.lens[1], self.tip - self.lens[0]
        x, y, turn = (side, -out, np.pi / 2) if needles else (out, side, np.pi)
        return HandCamera(self.f, (self.width / 2, self.height / 2), (x, y, up), self.tilt, turn=turn)


def _drawn(needles: bool) -> Path:
    path = HANDS / f"field_arm_{'needle' if needles else 'tweezer'}.xml"
    if not path.exists():
        raise FileNotFoundError(f"{path}: set ROVER_HANDS_DIR to the folder with the drawn hands")
    return path


def _parts(path: Path) -> list[str]:
    """The names of all geoms from the wrist to the tips."""
    wrist = next(b for b in ET.parse(path).iter("body") if b.get("name") == "fl_wrist")
    return [g.get("name") for g in wrist.iter("geom")]


def add(spec: mujoco.MjSpec, needles: bool, mount: Mount = Mount()) -> None:
    """The camera, and the drawn hand as shapes that touch nothing. `TipCamera` puts them in place for each picture."""
    spec.worldbody.add_camera(name=NAME, fovy=float(np.degrees(2 * np.arctan(mount.height / 2 / mount.f))))
    spec.visual.global_.offwidth, spec.visual.global_.offheight = max(mount.width, 1280), max(mount.height, 960)
    path = _drawn(needles)
    meshes = {m.get("name"): m.get("vertex") for m in ET.parse(path).iter("mesh")}
    for n in _parts(path):
        spec.add_mesh(name=f"drawn_{n}", uservert=np.array(meshes[n].split(), float))
        colour = next((c for k, c in COLOURS.items() if n.startswith(k)), GREY if mount.grey else LIGHT)
        spec.worldbody.add_geom(name=f"drawn_{n}", type=mujoco.mjtGeom.mjGEOM_MESH, meshname=f"drawn_{n}", contype=0, conaffinity=0, mass=0,
                                rgba=colour, group=0, pos=[0, 0, -5])


class TipCamera:
    """fps and delay as of a USB camera. off: how far the real mounting is from what the software believes (m, rad)."""

    def __init__(self, sim, mount: Mount = Mount(), fps: float = 15., delay: float = .1, off: tuple[float, float] = (.0005, np.radians(.3))):
        self.sim, self.every, self.delay, self.mount = sim, 1 / fps, delay, mount
        p = self.p = sim.p
        m = p.m
        self.r, self.id = mujoco.Renderer(m, mount.height, mount.width), m.camera(NAME).id
        path = _drawn(sim.needles)
        self.hand = mujoco.MjModel.from_xml_path(str(path))
        self.pose = mujoco.MjData(self.hand)
        self.parts = [(self.hand.geom(n).id, m.geom(f"drawn_{n}").id) for n in _parts(path)]
        self.local = {mine: self._own_frame(m, mine, drawn) for drawn, mine in self.parts}
        self._hide_simple_hand(m)
        # the drawn hand lies in the simulated roll body with the same axes or a quarter turn, moved along the tool so that both reach equally low
        self.turned = np.array([[1, 0, 0], [0, 0, -1], [0, 1, 0]]) if sim.needles else np.eye(3)         # a quarter turn about the tool
        float_body = m.site(p.tool.site).bodyid[0]
        self.roll = p.d.body(m.body(m.body_parentid[float_body]).name)      # does not slide with the tips
        site = p.d.site(p.tool.site)
        R = self.roll.xmat.reshape(3, 3)
        reach = (R.T @ (site.xpos - self.roll.xpos))[0] + sim.travel() + p.tool.extension(p.tool.gripper.open_cmd)
        self.origin = np.array([reach - mount.tip, 0, 0])
        s, c = np.sin(mount.tilt), np.cos(mount.tilt)
        look = np.column_stack([[0, 1, 0], [s, 0, c], [c, 0, -s]])                                   # right, down, forward in the drawn frame
        small, turn = p.rng.normal(0, off[1], 3) / 2, np.zeros(9)
        mujoco.mju_quat2Mat(turn, np.array([1, *small]) / np.linalg.norm([1, *small]))
        self.look = turn.reshape(3, 3) @ look @ np.diag([1, -1, -1])                                 # MuJoCo looks along -z, with y up
        self.lens = np.array(mount.lens) + p.rng.normal(0, off[0], 3)
        self.show = mujoco.MjvOption()
        self.show.sitegroup[:] = 0                                                                   # no markers in the picture
        self.old, self.next = deque(maxlen=20), 0.0

    def _own_frame(self, m, mine: int, drawn: int):
        """MuJoCo moves a mesh into its own frame when it compiles. How my copy's frame lies in the drawn one's."""
        h = self.hand
        a, b = np.zeros(9), np.zeros(9)
        mujoco.mju_quat2Mat(a, h.mesh_quat[h.geom_dataid[drawn]])
        mujoco.mju_quat2Mat(b, m.mesh_quat[m.geom_dataid[mine]])
        a, b = a.reshape(3, 3), b.reshape(3, 3)
        return a.T @ (m.mesh_pos[m.geom_dataid[mine]] - h.mesh_pos[h.geom_dataid[drawn]]), a.T @ b

    def _hide_simple_hand(self, m) -> None:
        wrist = m.body(f"{self.p.arm}_wrist").id
        for g in range(m.ngeom):
            b = m.geom_bodyid[g]
            while b > 0 and b != wrist:
                b = m.body_parentid[b]
            if b == wrist:
                m.geom_group[g] = 5                                                                  # not drawn

    def _place_hand(self) -> tuple[np.ndarray, np.ndarray]:
        """Returns the drawn hand's frame in the world."""
        p, h, q = self.p, self.hand, self.pose
        q.qpos[:] = 0
        q.joint("fl_wrist").qpos = p.d.qpos[p.adr[3]]
        q.joint("fl_roll").qpos = p.d.qpos[p.adr[4]]
        q.joint("fl_float").qpos = max(self.sim.travel(), 0)
        if self.sim.needles:                                                                         # looks happen with the needles in
            top = h.joint("fl_needle_cross").range[1]
            q.joint("fl_needle_cross").qpos = top
            q.joint("fl_needle_a").qpos = q.joint("fl_needle_b").qpos = h.joint("fl_needle_a").range[1]
        else:
            share = p.d.ctrl[p.jaw] / p.tool.gripper.open_cmd
            q.joint("fl_jaw_a").qpos = q.joint("fl_jaw_b").qpos = np.clip(share, 0, 1) * h.joint("fl_jaw_a").range[1]
        mujoco.mj_kinematics(h, q)
        R = self.roll.xmat.reshape(3, 3) @ self.turned
        at = self.roll.xpos + R @ self.origin
        base, B = q.body("fl_roll").xpos, q.body("fl_roll").xmat.reshape(3, 3)
        for drawn, mine in self.parts:
            D = R @ B.T @ q.geom_xmat[drawn].reshape(3, 3)
            shift, turn = self.local[mine]
            p.d.geom_xpos[mine] = at + R @ B.T @ (q.geom_xpos[drawn] - base) + D @ shift
            p.d.geom_xmat[mine] = (D @ turn).ravel()
        return at, R

    def shoot(self) -> np.ndarray:
        d = self.p.d
        at, R = self._place_hand()
        d.cam_xpos[self.id], d.cam_xmat[self.id] = at + R @ self.lens, (R @ self.look).ravel()
        self.r.update_scene(d, NAME, self.show)
        return self.r.render()[..., ::-1].copy()                                                     # BGR, as OpenCV has it

    def close(self) -> None:
        """Frees most of the graphics memory. Use `max_tasks_per_child` in a pool all the same: some of it stays."""
        self.r.close()

    def take(self) -> tuple[np.ndarray, float]:
        """The newest picture that has arrived by now."""
        now = self.p.d.time
        if now >= self.next:
            self.old.append((self.shoot(), now))
            self.next = now + self.every
        ready = [o for o in self.old if o[1] <= now - self.delay]
        return ready[-1] if ready else (self.old[0][0], -np.inf)
