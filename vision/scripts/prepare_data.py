"""Build a YOLO-OBB dataset of litter types from TACO. Split by photo, so no photo is in two splits."""
import argparse
import json
import zlib
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import cv2
import numpy as np
from download_data import FILES, NATURE, nature_path

from rover_vision.taxonomy import type_of
from rover_vision.types import BUTT
from rover_vision.types import TRAINED as LABELS

TILE = 640


def write(out, split, name, img, items):
    for sub in ("images", "labels"):
        (out / sub / split).mkdir(parents=True, exist_ok=True)
    cv2.imwrite(str(out / "images" / split / f"{name}.jpg"), img, [cv2.IMWRITE_JPEG_QUALITY, 92])
    size = img.shape[1::-1]
    (out / "labels" / split / f"{name}.txt").write_text("\n".join(
        f"{LABELS.index(k)} " + " ".join(f"{v:.6f}" for v in np.clip(np.array(b) / size, 0, 1).ravel()) for k, b in items))


def crop(img, items, x, y):
    """One tile with its labels. Items cut by the edge keep the visible part if it is large enough."""
    frame = np.array([[x, y], [x + TILE, y], [x + TILE, y + TILE], [x, y + TILE]], np.float32)
    keep = []
    for k, b in items:
        area, part = cv2.intersectConvexConvex(np.array(b, np.float32), frame)
        if area > 0.35 * max(cv2.contourArea(np.array(b, np.float32)), 1):
            keep.append((k, cv2.boxPoints(cv2.minAreaRect(part)) - [x, y]))
    return img[y:y + TILE, x:x + TILE], keep


def tiles(img, items, rng):
    """Tiles around items, with more weight on butts, plus one random tile."""
    pad = [max(0, TILE - s) for s in img.shape[:2]]
    img = cv2.copyMakeBorder(img, 0, pad[0], 0, pad[1], cv2.BORDER_CONSTANT, value=(114,) * 3)
    top = np.array([img.shape[1] - TILE, img.shape[0] - TILE])
    butts = [i for i, (k, _) in enumerate(items) if k == BUTT]
    rest = [i for i, (k, _) in enumerate(items) if k != BUTT]
    pick = list(rng.permutation(butts)[:4]) + list(rng.permutation(rest)[:1])
    for i in pick:
        o = np.array(items[i][1]).mean(0) - rng.uniform(0.25, 0.75, 2) * TILE
        yield crop(img, items, *np.clip(o, 0, top).astype(int))
    yield crop(img, items, *(rng.uniform(0, 1, 2) * top).astype(int))


def split_of(stem, fixed_test):
    h = zlib.crc32(stem.encode()) % 100
    return "test" if stem in fixed_test or h < 12 else "val" if h < 18 else "train"


def work(job):
    photo, out = job
    img = cv2.imread(photo["path"])
    if img is None:
        return None
    s = np.array(img.shape[1::-1]) / photo.pop("full")
    photo["boxes"] = [(np.array(b) * s).tolist() for b in photo["boxes"]]
    photo["size"] = img.shape[1::-1]
    items = list(zip(photo["labels"], photo["boxes"]))
    if photo["split"] != "test":              # test photos are scored whole by evaluate.py
        rng = np.random.default_rng(zlib.crc32(photo["stem"].encode()))
        for j, (t, kept) in enumerate(tiles(img, items, rng)):
            write(out, photo["split"], f"{photo['stem']}_{j}", t, kept)
    return photo


def nature_tiles(job):
    """Background tiles without labels: this is how the detector learns what is not trash."""
    path, stem, out = job
    img = cv2.imread(str(path))
    if img is None:
        return 0
    rng = np.random.default_rng(zlib.crc32(stem.encode()))
    s = rng.uniform(0.65, 1.0) if min(img.shape[:2]) > TILE else 1.0
    img = cv2.resize(img, None, fx=s, fy=s, interpolation=cv2.INTER_AREA)
    split = "val" if zlib.crc32(stem.encode()) % 100 < 6 else "train"
    for j, (t, _) in enumerate(tiles(img, [], rng)):
        write(out, split, f"nature_{stem}_{j}", t, [])
    return 1


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--taco", type=Path, required=True, help="folder made by download_data.py")
    p.add_argument("--out", type=Path, required=True)
    p.add_argument("--data", type=Path, default=Path("data"), help="bad labels and fixed test photos")
    p.add_argument("--nature", type=Path, help="folder of nature photos made by download_data.py")
    a = p.parse_args()
    bad = set((a.data / "bad_labels.txt").read_text().split())
    fixed = set(json.loads((a.data / "butt_test_photos.json").read_text()))
    jobs = []
    for tag, name in FILES.items():
        d = json.loads((a.taco / name).read_text())
        names = {c["id"]: type_of(c["name"]) for c in d["categories"]}
        found = {}
        for x in d["annotations"]:
            if x["segmentation"]:
                pts = np.concatenate([np.asarray(s, np.float32).reshape(-1, 2) for s in x["segmentation"]])
                found.setdefault(x["image_id"], []).append((names[x["category_id"]], cv2.boxPoints(cv2.minAreaRect(pts)).tolist()))
        for i in d["images"]:
            stem = f"{tag}{i['id']:06d}"
            path = a.taco / "img" / f"{stem}.jpg"
            if path.exists() and stem not in bad:
                items = found.get(i["id"], [])
                jobs.append(({"stem": stem, "split": split_of(stem, fixed), "path": str(path), "full": [i["width"], i["height"]],
                              "labels": [k for k, _ in items], "boxes": [b for _, b in items]}, a.out))
    a.out.mkdir(parents=True, exist_ok=True)
    with ProcessPoolExecutor() as pool:
        photos = [x for x in pool.map(work, jobs, chunksize=16) if x]
    if a.nature:
        names = [n["id"] for n in json.loads(NATURE.read_text()) if n["split"] == "train"]
        with ProcessPoolExecutor() as pool:
            print("nature", sum(pool.map(nature_tiles, [(nature_path(a.nature, n), n.replace("/", "_"), a.out) for n in names],
                                         chunksize=16)), "background photos")
    (a.out / "photos.json").write_text(json.dumps(photos))
    (a.out / "data.yaml").write_text(f"path: {a.out.resolve()}\ntrain: images/train\nval: images/val\nnames: {list(LABELS)}\n")
    for split in ("train", "val", "test"):
        labels = [k for x in photos if x["split"] == split for k in x["labels"]]
        print(split, sum(x["split"] == split for x in photos), "photos", {k: labels.count(k) for k in LABELS})


if __name__ == "__main__":
    main()
