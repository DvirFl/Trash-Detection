"""Train the butt check on chips from tip_photos.py: two small ImageNet networks that vote. About 20 minutes on four cores.

The limits come from cross-validation on the training photos. The test photos are only looked at once, at the end.
"""
import argparse
import multiprocessing as mp
import zlib
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import cv2
import numpy as np
import torch
from torch import nn

KINDS, DEPTHS, FOLDS = ("butt", "ground", "mistake"), (9, 7), 3
BATCH = dict(butt=24, ground=32, mistake=12)


class Net(nn.Module):
    """The first `depth` layers of YOLO11n-cls, averaged over the picture and over its middle."""

    def __init__(self, base: str, depth: int):
        super().__init__()
        from ultralytics import YOLO
        self.body = nn.Sequential(*list(YOLO(base).model.float().model[:depth]))
        for p in self.body.parameters():
            p.requires_grad_(True)
        self.drop, self.out = nn.Dropout(.3), nn.Linear(2 * self.body(torch.zeros(1, 3, 128, 128)).shape[1], 1)

    def forward(self, x):
        f = self.body(x)
        k = f.shape[2] // 2
        return self.out(self.drop(torch.cat([f.mean((2, 3)), f[:, :, k - 1:k + 1, k - 1:k + 1].mean((2, 3))], 1)))[:, 0]


class Vote(nn.Module):
    def __init__(self, nets):
        super().__init__()
        self.nets = nn.ModuleList(nets)

    def forward(self, x):
        return sum(n(x) + n(x.flip(2, 3)) for n in self.nets) / 2 / len(self.nets)


def tensor(chips):
    return torch.from_numpy(np.ascontiguousarray(chips[..., ::-1])).permute(0, 3, 1, 2).float() / 255


def worn(chips, r) -> np.ndarray:
    """Flips, blur, light, colour, small shifts. Blur matters: otherwise sharpness would give away which photos hold butts."""
    out = []
    for c in chips:
        c = c[::r.choice([-1, 1]), ::r.choice([-1, 1])].copy()
        if (s := r.uniform(0, 2.2)) > .4:
            c = cv2.GaussianBlur(c, (0, 0), s)
        c = np.clip((c / 255) ** np.exp(r.uniform(-.35, .35)) * r.uniform(.75, 1.2) * 255 * (1 + r.uniform(-.06, .06, 3)), 0, 255).astype(np.uint8)
        M = cv2.getRotationMatrix2D((64, 64), r.normal(0, 6), np.exp(r.normal(0, .1)))
        M[:, 2] += r.normal(0, 4, 2)
        c = cv2.warpAffine(c, M, (128, 128), borderValue=(114,) * 3)
        out.append(np.repeat(c.mean(-1, keepdims=True), 3, -1).astype(np.uint8) if r.random() < .3 else c)
    return np.array(out)


def fit(job):
    """Weights of one network. chips: kind -> [n, 128, 128, 3]."""
    chips, base, depth, seed, epochs = job
    torch.set_num_threads(1)
    cv2.setNumThreads(1)
    torch.manual_seed(seed)
    r, net = np.random.default_rng(seed), Net(base, depth)
    n = int(epochs * len(chips["ground"]) // 48)
    opt = torch.optim.AdamW([dict(params=net.body.parameters(), lr=3e-4), dict(params=net.out.parameters(), lr=2e-3)], weight_decay=.02)
    plan = torch.optim.lr_scheduler.OneCycleLR(opt, [3e-4, 2e-3], total_steps=n + 1, pct_start=.15)
    y = torch.cat([torch.full((BATCH[k],), .97 if k == "butt" else .03) for k in KINDS])
    net.train()
    for _ in range(n):
        x = worn(np.concatenate([chips[k][r.integers(len(chips[k]), size=BATCH[k])] for k in KINDS]), r)
        loss = nn.functional.binary_cross_entropy_with_logits(net(tensor(x)), y)
        opt.zero_grad()
        loss.backward()
        opt.step()
        plan.step()
    return net.state_dict()


def build(base, weights) -> Vote:
    nets = [Net(base, d) for d in DEPTHS]
    for n, w in zip(nets, weights):
        n.load_state_dict(w)
    return Vote(nets).eval()


@torch.no_grad()
def score(model, chips) -> np.ndarray:
    return np.concatenate([model(tensor(chips[i:i + 128])).numpy() for i in range(0, len(chips), 128)])


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("chips", type=Path)
    p.add_argument("--base", default="yolo11n-cls.pt")
    p.add_argument("--epochs", type=float, default=12)
    p.add_argument("--jobs", type=int, default=4)
    p.add_argument("--out", type=Path, default=Path("models/butt_check.onnx"))
    a = p.parse_args()
    with np.load(a.chips) as z:
        d = {k: z[k] for k in z.files}
    use = (d["kind"] != "butt") | d["right"]                 # a chip whose outline missed the butt shows something else
    fold = np.array([zlib.crc32(s.encode()) % FOLDS for s in d["photo"]])
    train = use & ~d["test"]
    Net(a.base, 1)                                           # fetches the base model once, before the workers need it
    groups = [train & (fold != k) for k in range(FOLDS)] + [train]
    jobs = [({k: d["chips"][g & (d["kind"] == k)] for k in KINDS}, a.base, depth, i, a.epochs) for g in groups for i, depth in enumerate(DEPTHS)]
    with ProcessPoolExecutor(a.jobs, mp_context=mp.get_context("spawn")) as pool:
        weights = list(pool.map(fit, jobs))
    models = [build(a.base, weights[2 * k:2 * k + 2]) for k in range(FOLDS + 1)]
    held = np.concatenate([score(models[k], d["chips"][train & (fold == k) & (d["kind"] == "butt")]) for k in range(FOLDS)])
    test = {k: (score(models[-1], d["chips"][m]), d["photo"][m]) for k in KINDS for m in [use & d["test"] & (d["kind"] == k)]}
    print("limits for butt_check.Limits, and what they do to the unseen photos")
    for name, q in (("no", .03), ("both", .05), ("yes", .10)):
        t = np.quantile(held, q)
        s, photo = test["mistake"]
        print(f"{name:5s}{t:6.2f}: {(test['butt'][0] <= t).mean():.1%} of butts turned away, {(test['ground'][0] > t).mean():.1%} of other ground let through, "
              f"{np.mean([(s[photo == n] > t).mean() for n in set(photo)]):.0%} of the detector's mistakes ({len(set(photo))} photos)")
    torch.onnx.export(models[-1], torch.zeros(2, 3, 128, 128), str(a.out), input_names=["chips"], output_names=["score"],
                      dynamic_axes=dict(chips={0: "n"}, score={0: "n"}), opset_version=17, dynamo=False)


if __name__ == "__main__":
    main()
