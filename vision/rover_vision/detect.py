"""Oriented-box detector on ONNX Runtime. Large frames run as overlapping tiles at full resolution,
because shrinking a frame to 640 px would leave a butt only a few pixels wide."""
from __future__ import annotations

import ast
from dataclasses import replace
from typing import Protocol

import cv2
import numpy as np

from .types import Detection


class Detector(Protocol):
    def __call__(self, image: np.ndarray) -> list[Detection]: ...


def tile_origins(size: int, tile: int, overlap: int) -> list[int]:
    if size <= tile:
        return [0]
    n = int(np.ceil((size - overlap) / (tile - overlap)))
    return np.linspace(0, size - tile, n).round().astype(int).tolist()


def nms(dets: list[Detection], iou=0.3) -> list[Detection]:
    """Greedy rotated NMS. Also drops a box mostly covered by a better one (cut at a tile edge)."""
    keep: list[Detection] = []
    for d in sorted(dets, key=lambda d: -d.confidence):
        a = cv2.contourArea(d.corners.astype(np.float32))
        for k in keep:
            if np.linalg.norm(d.centre - k.centre) > 400:
                continue
            b = cv2.contourArea(k.corners.astype(np.float32))
            # Different types may overlap, such as a cap on a bottle, unless they are the same object.
            if d.label != k.label and max(a, b) > 2 * min(a, b):
                continue
            inter = cv2.intersectConvexConvex(d.corners.astype(np.float32), k.corners.astype(np.float32))[0]
            if inter > iou * (a + b - inter) or inter > 0.7 * min(a, b):
                break
        else:
            keep.append(d)
    return keep


class OnnxObbDetector:
    def __init__(self, path, conf=0.25, overlap=128, providers=None, threads=0):
        import onnxruntime as ort
        opts = ort.SessionOptions()
        opts.intra_op_num_threads = threads
        self.net = ort.InferenceSession(str(path), opts, providers=providers or ort.get_available_providers())
        inp = self.net.get_inputs()[0]
        self.name, self.tile = inp.name, int(inp.shape[2])
        self.conf, self.overlap = conf, overlap
        self.labels = ast.literal_eval(self.net.get_modelmeta().custom_metadata_map["names"])   # class -> label

    def _run(self, tile_bgr: np.ndarray):
        """Yields cx, cy, w, h, confidence, class, angle."""
        x = tile_bgr[None, :, :, ::-1].transpose(0, 3, 1, 2).astype(np.float32) / 255
        out = self.net.run(None, {self.name: np.ascontiguousarray(x)})[0][0]
        # Ultralytics OBB layout: box (4), one score per class, angle; one column per anchor.
        scores = out[4:-1]
        best = scores.max(0)
        for i in np.flatnonzero(best >= self.conf):
            yield (*out[:4, i], best[i], scores[:, i].argmax(), out[-1, i])

    def __call__(self, image: np.ndarray) -> list[Detection]:
        h, w = image.shape[:2]
        pad = [max(0, self.tile - h), max(0, self.tile - w)]
        if any(pad):
            image = cv2.copyMakeBorder(image, 0, pad[0], 0, pad[1], cv2.BORDER_CONSTANT, value=(114,) * 3)
        dets = []
        for y in tile_origins(h, self.tile, self.overlap):
            for x in tile_origins(w, self.tile, self.overlap):
                for cx, cy, bw, bh, conf, cls, ang in self._run(image[y:y + self.tile, x:x + self.tile]):
                    u = np.array([np.cos(ang), np.sin(ang)]) * bw / 2
                    v = np.array([-np.sin(ang), np.cos(ang)]) * bh / 2
                    c = np.array([cx + x, cy + y])
                    dets.append(Detection(np.array([c - u - v, c + u - v, c + u + v, c - u + v]),
                                          float(conf), self.labels[int(cls)]))
        return nms(dets)


class FarNear:
    """Full-resolution pictures at two thirds of the work: full detail above `row`, where things are far, half detail below.

    row: first pixel row that is near enough for half detail, see `near_row`.
    """

    def __init__(self, detector: Detector, row: int, overlap=200):
        self.detect, self.row, self.overlap = detector, row, overlap

    def __call__(self, image: np.ndarray) -> list[Detection]:
        top = max(0, self.row - self.overlap)
        near = image[top:]
        half = cv2.resize(near, (near.shape[1] // 2, near.shape[0] // 2), interpolation=cv2.INTER_AREA)
        scale = np.array(near.shape[1::-1]) / half.shape[1::-1]
        found = [d for d in self.detect(image[:self.row + self.overlap])]
        found += [replace(d, corners=(d.corners * scale + [0, top]).astype(d.corners.dtype)) for d in self.detect(half)]
        return nms(found)


def near_row(cam, ahead=0.95) -> int:
    """The picture row of flat ground `ahead` m in front of base_link."""
    from .camera import BASE_Z
    return int(cam.project([[ahead, 0.0, -BASE_Z]])[0][0, 1])
