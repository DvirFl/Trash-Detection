import json
import sys
from argparse import Namespace
from pathlib import Path

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).parents[1] / "scripts"))
import score_clips as sc
from rover_vision.sim import Sidewalk, SimRover, TruthDetector


def test_clip_gives_true_distances_and_counts(tmp_path, monkeypatch):
    world = Sidewalk(2.5, 1.6, 8, seed=5)
    rover = SimRover(world, (0, 0.8, 0), 5, mount_deg=0)
    (tmp_path / "clips").mkdir()
    size = rover.cam.width, rover.cam.height
    clip, poses = cv2.VideoWriter(str(tmp_path / "clips/a.mp4"), cv2.VideoWriter_fourcc(*"mp4v"), 5, size), []
    for i in range(24):
        rover.true[:] = i * 0.05, 0.8 + 0.02 * np.sin(i / 4), 0.03 * np.sin(i / 5)
        poses.append(rover.true.copy())
        clip.write(rover.frame()[0])
    clip.release()

    class Det:
        """The true boxes of the frame that is asked for, in order."""
        def __init__(self, *_, **__):
            self.n, self.det = 0, TruthDetector(rover, noise=0, miss=0, false_rate=0)

        def __call__(self, img):
            rover.true[:] = poses[self.n]
            self.n += 1
            return self.det(img)
    monkeypatch.setattr(sc, "OnnxObbDetector", Det)
    a = Namespace(clips=tmp_path / "clips", out=tmp_path / "out", model="", keep=0.1, every=0.2, height=0.774, pitch=50.0, hfov=66.0,
                  sight=0.785, scale=800.0, overwrite=False)
    sc.prepare(a)
    truth = json.loads((a.out / "a/truth.json").read_text())
    at = np.array([t["at"] for t in truth]) / a.scale
    true = np.array([b.xy for b in world.items])
    dist = np.linalg.norm(at[:, None] - at, axis=-1)
    real = np.linalg.norm(true[:, None] - true, axis=-1)[np.triu_indices(len(true), 1)]
    for d in dist[np.triu_indices(len(at), 1)]:
        assert abs(real - d).min() < 0.03
    assert 3 <= len(truth) <= len(true)
    for t in truth:
        assert min(abs(t["length"] - 1000 * b.length) for b in world.items) < 5
    r = sc.score(a.out / "a", 0.1)
    assert r["items"] == len(truth) and r["wrong"] == 0 and (r["hits"] > 0).all()
    truth[0]["label"] = sc.NATURE
    (a.out / "a/truth.json").write_text(json.dumps(truth))
    assert sc.score(a.out / "a", 0.1)["wrong"] == 1
