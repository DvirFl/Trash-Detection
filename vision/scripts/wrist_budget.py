"""Expected aiming error of a close second look at a butt in a crack, by simulation.

`relative`: the jaw tips are in view too, so the camera's mounting error largely cancels.
"""
import numpy as np

from rover_vision.camera import BASE_Z, Camera, rot
from rover_vision.localize import find_crack, localize
from rover_vision.types import Detection

DOWN = np.array([[0, -1, 0], [-1, 0, 0], [0, 0, -1]], float)      # optical axis straight down
rng = np.random.default_rng(0)


def scene(cam, yaw, width=0.015, depth=0.02):
    v, u = np.mgrid[0:cam.height, 0:cam.width]
    r = cam.rays(np.column_stack([u.ravel(), v.ravel()]) + 0.5)
    s, c = np.sin(yaw), np.cos(yaw)
    z = (-BASE_Z - cam.t[2]) / r[:, 2]
    todo = np.arange(len(r))
    for h in np.arange(0, -depth - 2e-4, -2.5e-4):          # march down until each ray meets something
        zi = (-BASE_Z + h - cam.t[2]) / r[todo, 2]
        p = cam.t + r[todo] * zi[:, None]
        a, b = (p[:, 0] - 0.4) * c + p[:, 1] * s, -(p[:, 0] - 0.4) * s + p[:, 1] * c
        solid = (np.abs(b) > width / 2) | (h <= -depth)
        butt = (np.abs(a) < 0.014) & (b ** 2 + (h + 0.0139) ** 2 < 0.0039 ** 2)
        z[todo] = zi
        todo = todo[~(solid | butt)]
    return z.reshape(cam.height, cam.width)


def trial(mount_deg, mount_mm, px=1.0, depth_mm=0.4):
    yaw = rng.uniform(-1.5, 1.5)
    nominal = Camera(640, 360, 337.0, DOWN, np.array([0.4, 0.045, -BASE_Z + 0.13]))      # D405 at half resolution
    nominal = Camera(640, 360, 337.0, rot("x", np.radians(19)) @ DOWN, nominal.t)        # aimed at the tips
    true = nominal.perturbed(np.radians(rng.normal(0, mount_deg, 3)), rng.normal(0, mount_mm / 1000, 3))
    z = scene(true, yaw) + rng.normal(0, depth_mm / 1000, (360, 640))
    u = np.array([np.cos(yaw), np.sin(yaw), 0]) * 0.014
    v = np.array([-np.sin(yaw), np.cos(yaw), 0]) * 0.0039
    c = np.array([0.4, 0, -BASE_Z - 0.0139])
    q = true.project([c - u - v, c + u - v, c + u + v, c - u + v])[0]
    d = Detection(q + rng.normal(0, px / 2, 2) + rng.normal(0, px / 2, (4, 2)), 0.9)     # px at full resolution
    t = find_crack(nominal, z, localize(nominal, d, z))
    dy = (t.crack_yaw - yaw + np.pi / 2) % np.pi - np.pi / 2 if t.crack_yaw is not None else np.nan
    across = np.nan
    if t.crack_point:
        across = (np.array(t.crack_point) - [0.4, 0]) @ [-np.sin(yaw), np.cos(yaw)]
    return (*(np.array(t.position) - c + [0, 0, 0.0039]) * 1000, np.degrees(dy), across * 1000)


for name, deg, mm in (("absolute, mount known to 0.3 deg, 0.5 mm", 0.3, 0.5), ("relative to visible jaw tips", 0.05, 0.1)):
    e = np.array([trial(deg, mm) for _ in range(40)])
    print(f"{name}: std x {np.std(e[:, 0]):.2f} y {np.std(e[:, 1]):.2f} z {np.std(e[:, 2]):.2f} mm, mean {e[:, :3].mean(0).round(2)}; "
          f"crack found {np.isfinite(e[:, 3]).mean():.0%}, yaw {np.nanstd(e[:, 3]):.1f} deg, across {np.nanstd(e[:, 4]):.2f} mm")
