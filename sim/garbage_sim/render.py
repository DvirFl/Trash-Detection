"""Headless rendering (EGL): RGB, depth, segmentation, camera matrices."""
from __future__ import annotations

import mujoco
import numpy as np


def free_camera(lookat, distance, azimuth, elevation) -> mujoco.MjvCamera:
    cam = mujoco.MjvCamera()
    cam.lookat[:], cam.distance, cam.azimuth, cam.elevation = lookat, distance, azimuth, elevation
    return cam


class Camera:
    def __init__(self, model, width=640, height=480):
        self.model, self.w, self.h = model, width, height
        self.r = mujoco.Renderer(model, height, width)

    def rgb(self, data, cam) -> np.ndarray:
        self.r.update_scene(data, cam)
        return self.r.render().copy()

    def depth(self, data, cam) -> np.ndarray:
        """Metres along the optical axis."""
        self.r.enable_depth_rendering()
        try:
            self.r.update_scene(data, cam)
            return self.r.render().copy()
        finally:
            self.r.disable_depth_rendering()

    def body_ids(self, data, cam) -> np.ndarray:
        """Body id per pixel, -1 for sky."""
        self.r.enable_segmentation_rendering()
        try:
            self.r.update_scene(data, cam)
            seg = self.r.render().copy()
        finally:
            self.r.disable_segmentation_rendering()
        geom = (seg[..., 1] == mujoco.mjtObj.mjOBJ_GEOM) & (seg[..., 0] >= 0)
        return np.where(geom, self.model.geom_bodyid[np.where(geom, seg[..., 0], 0)], -1)

    def matrices(self, data, name: str) -> tuple[np.ndarray, np.ndarray]:
        """(K, T_world_cam) in the OpenCV convention: x right, y down, z forward."""
        f = self.h / 2 / np.tan(np.radians(self.model.camera(name).fovy[0]) / 2)
        K = np.array([[f, 0, self.w / 2], [0, f, self.h / 2], [0, 0, 1]])
        T = np.eye(4)
        T[:3, :3] = data.camera(name).xmat.reshape(3, 3) @ np.diag([1, -1, -1])
        T[:3, 3] = data.camera(name).xpos
        return K, T

    def close(self):
        self.r.close()
