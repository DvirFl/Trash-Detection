"""Find where the body camera sits relative to a tool: an arm, a nozzle on a rail, anything that can touch a mark and read its position.

Print the board, lay it flat under the camera, take a picture, and touch some of its numbered crosses with the tool's tip.
The picture tells where each cross is for the camera; the tool tells where it is for the tool. The best rigid fit joins the two.
"""
from __future__ import annotations

import json
from dataclasses import asdict, dataclass
from pathlib import Path

import cv2
import numpy as np

from .camera import Camera

COLS, ROWS, SQUARE, MARKER = 6, 8, 0.030, 0.022      # fits A4 with a margin, m
CROSSES = {1: (0, 0), 2: (6, 0), 3: (6, 8), 4: (0, 8), 5: (3, 4)}        # corner of the board: (column, row)


@dataclass(frozen=True)
class Lens:
    """The camera's own numbers, from its factory calibration. In pixels of the picture size given."""
    width: int
    height: int
    fx: float
    fy: float
    cx: float
    cy: float
    dist: tuple = (0.0,) * 5

    @property
    def K(self):
        return np.array([[self.fx, 0, self.cx], [0, self.fy, self.cy], [0, 0, 1.0]])


def board():
    return cv2.aruco.CharucoBoard((COLS, ROWS), SQUARE, MARKER, cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_5X5_50))


def draw(dpi=300) -> np.ndarray:
    """A4 page at `dpi`, with the board, the numbered crosses and a 100 mm line to check the print."""
    px, k = lambda m: int(round(m / 0.0254 * dpi)), dpi / 300
    page = np.full((px(0.297), px(0.210)), 255, np.uint8)
    w, h = px(COLS * SQUARE), px(ROWS * SQUARE)
    x0, y0 = (page.shape[1] - w) // 2, px(0.018)
    page[y0:y0 + h, x0:x0 + w] = board().generateImage((w, h))
    for n, (c, r) in CROSSES.items():
        x, y, a = x0 + px(c * SQUARE), y0 + px(r * SQUARE), px(0.005)
        ink = 0 if n != 5 else 128
        cv2.line(page, (x - a, y), (x + a, y), ink, 2)
        cv2.line(page, (x, y - a), (x, y + a), ink, 2)
        cv2.putText(page, str(n), (x + (a if c else -2 * a), y - a // 2 if r == 0 else y + 2 * a), 0, 1.2 * k, 0, max(1, round(3 * k)))
    y, x = page.shape[0] - px(0.012), x0
    cv2.line(page, (x, y), (x + px(0.100), y), 0, 3)
    cv2.putText(page, "this line must measure 100 mm", (x + px(0.105), y), 0, 1.0 * k, 0, max(1, round(2 * k)))
    return page


def see(image, lens: Lens) -> tuple[np.ndarray, np.ndarray, float]:
    """Pose of the board (R, t: board -> optical) and the remaining error in pixels."""
    if image.shape[1::-1] != (lens.width, lens.height):
        raise ValueError(f"picture is {image.shape[1]} x {image.shape[0]}, the lens data is for {lens.width} x {lens.height}")
    corners, ids, *_ = cv2.aruco.CharucoDetector(board()).detectBoard(image)
    if ids is None or len(ids) < 12:
        raise ValueError(f"only {0 if ids is None else len(ids)} of {(COLS - 1) * (ROWS - 1)} board corners seen: more light, less glare, whole board in view")
    obj, px = board().matchImagePoints(corners, ids)
    dist = np.array(lens.dist, float)
    _, r, t = cv2.solvePnP(obj, px, lens.K, dist)
    err = cv2.projectPoints(obj, r, t, lens.K, dist)[0].reshape(-1, 2) - px.reshape(-1, 2)
    return cv2.Rodrigues(r)[0], t.ravel(), float(np.sqrt((err ** 2).sum(1).mean()))


def rigid(a, b) -> tuple[np.ndarray, np.ndarray]:
    """R, t with b = R a + t, least squares."""
    ma, mb = a.mean(0), b.mean(0)
    u, _, vt = np.linalg.svd((a - ma).T @ (b - mb))
    R = vt.T @ np.diag([1, 1, np.sign(np.linalg.det(vt.T @ u.T))]) @ u.T
    return R, mb - R @ ma


@dataclass
class Result:
    R: list                          # tool frame <- optical
    t: list                          # camera centre in the tool frame, m
    lens: dict
    rms_mm: float                    # distance between touched and seen crosses
    left_out_mm: float               # the same for the worst cross when it is left out of the fit: what to expect at a new spot
    touches: int

    def save(self, path):
        Path(path).write_text(json.dumps(asdict(self), indent=1))

    def camera(self) -> Camera:
        """For pictures that are already undistorted, with the middle of the lens in the middle of the picture."""
        l = self.lens
        return Camera(l["width"], l["height"], (l["fx"] + l["fy"]) / 2, np.array(self.R), np.array(self.t))


def solve(shots, lens: Lens) -> Result:
    """shots: (image, {cross number: (x, y, z) read from the tool, m}) for one or more places of the board."""
    cam, tool = [], []
    for image, touched in shots:
        R, t, _ = see(image, lens)
        for n, p in touched.items():
            c, r = CROSSES[int(n)]
            cam.append(R @ [c * SQUARE, r * SQUARE, 0] + t)
            tool.append(p)
    cam, tool = np.array(cam), np.array(tool, float)
    if len(cam) < 4 or np.linalg.svd(tool - tool.mean(0))[1][1] < 0.02:
        raise ValueError("touch at least 4 crosses that are not on one line")
    R, t = rigid(cam, tool)
    err = np.linalg.norm(cam @ R.T + t - tool, axis=1)
    out = []
    for k in range(len(cam)):
        keep = np.arange(len(cam)) != k
        if np.linalg.svd(tool[keep] - tool[keep].mean(0))[1][1] > 0.02:
            Rk, tk = rigid(cam[keep], tool[keep])
            out.append(np.linalg.norm(Rk @ cam[k] + tk - tool[k]))
    return Result(R.tolist(), t.tolist(), asdict(lens), float(1000 * np.sqrt((err ** 2).mean())), float(1000 * max(out, default=np.nan)), len(cam))


def centred(image, lens: Lens) -> np.ndarray:
    """The picture as `Result.camera()` expects it: straight lines, lens middle in the middle, one focal length."""
    f = (lens.fx + lens.fy) / 2
    K = np.array([[f, 0, lens.width / 2], [0, f, lens.height / 2], [0, 0, 1.0]])
    return cv2.undistort(image, lens.K, np.array(lens.dist, float), None, K)
