"""Do the needles hit the filter? Real photos, filter spans labelled by eye in data/filter_ends.json."""
import argparse
import json
from pathlib import Path

import cv2
import numpy as np

import evaluate as ev
from rover_vision.outline import filter_part

HERE = Path(__file__).resolve().parents[1]


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--photos", type=Path, required=True)
    p.add_argument("--split", default="train", help="the settings were tuned on 'test', so score on 'train'")
    p.add_argument("--margin", type=float, default=2.0, help="mm that must be left to the end of the filter")
    p.add_argument("--aim", type=float, default=2.4, help="mm along the butt, one sigma, box error included, from scripts/aim_error.py")
    p.add_argument("--list", action="store_true")
    a = p.parse_args()
    photos = {x["stem"]: x for x in json.loads(a.photos.read_text())}
    hits, plain = [], []
    rows, rng = [], np.random.default_rng(0)
    for l in json.loads((HERE / "data/filter_ends.json").read_text()):
        if l["split"] != a.split:
            continue
        x = photos[l["photo"]]
        box = np.array(x["boxes"][l["item"]], float)
        L, c, yaw, img = ev.length(box), box.mean(0), ev.angle(box), cv2.imread(x["path"])
        u = np.array([np.cos(yaw), np.sin(yaw)])
        flip = -1 if (ends(box)[1] - ends(box)[0]) @ u < 0 else 1
        m = a.margin / 27
        f = filter_part(img, box)
        e0, e1 = ends(box)
        at = ((e0 + f.at * (e1 - e0)) - c) @ u / L + 0.5
        hits += [np.mean([(l["lo"] + m <= v + d) & (v + d <= l["hi"] - m) for d in rng.normal(0, a.aim / 27, 2000)]) for v in (at,)]
        plain.append(np.mean([(l["lo"] + m <= .5 + d) & (.5 + d <= l["hi"] - m) for d in rng.normal(0, a.aim / 27, 2000)]))
        for noisy in (0, 1, 1, 1):                            # the true box, and boxes as wrong as the finder's
            turn, size = (np.radians(rng.normal(0, 4)), rng.normal(1, 0.08)) if noisy else (0, 1)
            shift = rng.normal(0, [1.0, 0.85]) / 27 * L if noisy else np.zeros(2)
            R = np.array([[np.cos(turn), -np.sin(turn)], [np.sin(turn), np.cos(turn)]])
            q = (box - c) @ R.T * size + c + shift[0] * u + shift[1] * np.array([-u[1], u[0]])
            f = filter_part(img, q)
            e0, e1 = ends(q)
            at = ((e0 + f.at * (e1 - e0)) - c) @ u / L + 0.5
            mid = (q.mean(0) - c) @ u / L + 0.5
            want = {"L": -1, "R": 1, "A": 0}[l["end"]]
            ok = lambda v: l["lo"] + m <= v <= l["hi"] - m
            rows.append((noisy, want, flip * f.end, ok(at), ok(mid), 27 * abs(at - (l["lo"] + l["hi"]) / 2), f.sure))
            if a.list and not noisy and (not ok(at) or want * f.end * flip < 0):
                print(l["photo"], l["item"], l["end"], l["lo"], l["hi"], f, round(at, 2))
    R = np.array(rows, float)
    print(f"with the arm's error along the butt: needles on the filter {np.mean(hits):.0%}, if they just aim at the middle {np.mean(plain):.0%}")
    for noisy in (0, 1):
        r = R[R[:, 0] == noisy]
        e = r[r[:, 1] != 0]
        print(f"{'box as the finder gives it' if noisy else 'true box':28}{len(r)} tries: needles on the filter {r[:, 3].mean():.0%}, if they just aim at the middle "
              f"{r[:, 4].mean():.0%}; distance to the filter's middle median {np.median(r[:, 5]):.1f}, 95% {np.percentile(r[:, 5], 95):.1f} mm")
        print(f"{'':28}butts with a visible end ({len(e)}): right {np.mean(e[:, 1] == e[:, 2]):.0%}, wrong {np.mean(e[:, 1] == -e[:, 2]):.0%}, not told {np.mean(e[:, 2] == 0):.0%}")


def ends(q):
    long_first = np.linalg.norm(q[1] - q[0]) > np.linalg.norm(q[2] - q[1])
    return ((q[0] + q[3]) / 2, (q[1] + q[2]) / 2) if long_first else ((q[0] + q[1]) / 2, (q[2] + q[3]) / 2)


if __name__ == "__main__":
    main()
