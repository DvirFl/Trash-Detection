"""What ground the mast camera sees around the rover, with the rover's own body and arms in the way.

Needs the arm package and MuJoCo. Prints coverage, and `seen(...)` gives compare_arms.py its view.
"""
import argparse
from functools import lru_cache

import numpy as np

from rover_vision.camera import BASE_Z, Camera

SIGHT = {"tweezer": 0.785, "tines": 1.335}         # m from the lens along the ground at which a type is still found
EXTENT, CELL = 2.0, 0.04
LENS, VIEW = np.array([0.165, 0.0]), (0, 50, 66)   # (x, y); heading, pitch down and horizontal view in degrees


def ground_grid():
    c = np.arange(-EXTENT + CELL / 2, EXTENT, CELL)
    return c, np.stack(np.meshgrid(c, c, indexing="ij"), -1)


def in_frame(lens, heading, pitch, hfov, p):
    """Ground points p [n, 2] inside the picture (4:3), and their distance along the ground."""
    h, t = np.radians([heading, pitch])
    f = np.array([np.cos(h) * np.cos(t), np.sin(h) * np.cos(t), -np.sin(t)])
    r = np.array([np.sin(h), -np.cos(h), 0.0])
    d = np.column_stack([p - lens, np.full(len(p), -BASE_Z - 0.50)])
    z, u, v = d @ f, d @ r, d @ np.cross(f, r)
    k = np.tan(np.radians(hfov / 2))
    return (z > 0) & (abs(u) < k * z) & (abs(v) < 0.75 * k * z), np.hypot(*d[:, :2].T)


class Body:
    """Rays against the arm package's model, arms in their carry pose or at given joint angles."""

    def __init__(self, folder, arms=4):
        import mujoco
        from compare_arms import rover_arms
        rover_arms(folder)
        from rover_arms.analysis import Statics
        self.mj, self.s = mujoco, Statics()
        self.skip = {"world"} | ({"rl", "rr"} if arms == 2 else set())

    def blocked(self, lens, p) -> np.ndarray:
        m, d = self.s.m, self.s.d
        self.mj.mj_kinematics(m, d)
        hit, out = np.zeros(1, np.int32), np.zeros(len(p), bool)
        base = np.array(d.body("base_link").xpos) if any(m.body(i).name == "base_link" for i in range(m.nbody)) else np.zeros(3)
        for i, q in enumerate(p):
            ray = np.array([*(q - lens), -BASE_Z - 0.50])
            at, left = base + [*lens, 0.50] + 0.09 * ray / np.linalg.norm(ray), 0.90
            while left > 0.03:                     # pass through bodies that are not there in this crew
                far = self.mj.mj_ray(m, d, at, ray, None, 1, -1, hit)
                if hit[0] < 0 or far > left:
                    break
                owner = self.s.owner[m.geom_bodyid[hit[0]]]
                if owner not in self.skip and "mast" not in m.geom(hit[0]).name:
                    out[i] = True
                    break
                at, left = at + (far + 1e-3) * ray, left - far - 1e-3
        return out


@lru_cache(maxsize=None)
def seen(arms, folder, sight=1.0) -> dict:
    """{gripper kind: [x, y] raster in base_link}: ground seen well enough to find that kind. `sight` scales the distances."""
    c, g = ground_grid()
    p = g.reshape(-1, 2)
    frame, dist = in_frame(LENS, *VIEW, p)
    near = frame & (dist < sight * max(SIGHT.values()))
    near[near] = ~Body(folder, arms).blocked(LENS, p[near])
    return {k: (near & (dist < sight * d)).reshape(len(c), len(c)) for k, d in SIGHT.items()}


def main():
    from compare_arms import ARMS, make_reach
    argparse.ArgumentParser(description=__doc__).parse_args()
    c, g = ground_grid()
    reach = make_reach(ARMS)
    for k in ("fl", "rl"):
        area = np.array([[reach(k, "tweezer", q) for q in row] for row in g])
        v = seen(4, ARMS)["tweezer"]
        print(f"{k}: {(v & area).sum() / area.sum():.0%} of its reach is in the mast camera's view")
    strip = c[v.any(0)]
    print(f"one pass finds small items from y = {strip.min():+.2f} to {strip.max():+.2f} m")


if __name__ == "__main__":
    main()
