"""Trash against nature: how many grabs would be wrong, and how much trash would be missed, at each confidence limit.

Uses real photos kept out of training: TACO photos taken on vegetation, sand, soil or stones, and Open Images photos of
natural ground without trash. A wrong grab is a detection whose centre is on no labelled item. TACO leaves some trash
unlabelled, so the true number of wrong grabs is somewhat lower.
"""
import argparse
import json
from collections import defaultdict
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np
from download_data import FILES, NATURE, nature_path
from evaluate import score, start

NATURAL = {3, 5}                     # TACO scene classes: sand, dirt, pebbles; vegetation


def backgrounds(taco: Path) -> dict[str, set]:
    return {f"{tag}{s['image_id']:06d}": set(s["background_ids"]) for tag, name in FILES.items()
            for s in json.loads((taco / name).read_text())["scene_annotations"]}


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--model", required=True)
    p.add_argument("--photos", type=Path, required=True, help="photos.json from prepare_data.py")
    p.add_argument("--taco", type=Path, required=True)
    p.add_argument("--nature", type=Path, required=True, help="folder made by download_data.py --nature")
    p.add_argument("--jobs", type=int, default=4)
    p.add_argument("--out", type=Path, help="write the curve and every detection as JSON")
    a = p.parse_args()
    ground = backgrounds(a.taco)
    trash = [x for x in json.loads(a.photos.read_text()) if x["split"] == "test" and ground.get(x["stem"], set()) & NATURAL]
    nature = [{"stem": n["id"].replace("/", "_"), "path": str(nature_path(a.nature, n["id"])), "labels": [], "boxes": [],
               "group": n["group"]} for n in json.loads(NATURE.read_text()) if n["split"] == "test"]
    nature = [n for n in nature if Path(n["path"]).exists()]
    with ProcessPoolExecutor(a.jobs, initializer=start, initargs=(a.model,)) as pool:
        rows = [r for r, _ in pool.map(score, trash)]
        alarms = [r for r, _ in pool.map(score, nature)]
    items = sum(len(x["labels"]) for x in trash)
    hit = np.array([r[0] for rs in rows for r in rs if r[2]])
    wrong = np.array([r[0] for rs in rows for r in rs if not r[5]])
    false = np.array([r[0] for rs in alarms for r in rs])
    print(f"{len(trash)} photos with {items} items on natural ground, {len(nature)} photos of nature without trash")
    print("limit  trash missed  wrong of 100 grabs  same, with the nature photos  nature photos with a false alarm")
    curve = []
    for c in np.arange(0.05, 0.95, 0.05):
        h, w, f = (int((x >= c).sum()) for x in (hit, wrong, false))
        share = float(np.mean([any(r[0] >= c for r in rs) for rs in alarms]))
        curve.append(dict(limit=round(float(c), 2), missed=1 - h / items, wrong=100 * w / max(h + w, 1),
                          wrong_with_nature=100 * (w + f) / max(h + w + f, 1), photos=share, grabs=h + w))
        x = curve[-1]
        print(f"{c:4.2f}  {x['missed']:10.0%}  {x['wrong']:14.0f}  {x['wrong_with_nature']:20.0f}  {share:24.0%}")
    groups = defaultdict(list)
    for n, rs in zip(nature, alarms):
        groups[n["group"]].append([sum(r[0] >= c for r in rs) for c in (0.1, 0.2, 0.4)])
    print("false alarms per photo at 0.1, 0.2, 0.4")
    for g, v in sorted(groups.items()):
        print(f"{g:14}{len(v):4d} photos  {np.mean(v, 0).round(2)}")
    if a.out:
        a.out.write_text(json.dumps({"curve": curve, "trash": [[x["stem"], r] for x, r in zip(trash, rows)],
                                     "nature": [[x["stem"], r] for x, r in zip(nature, alarms)]}))


if __name__ == "__main__":
    main()
