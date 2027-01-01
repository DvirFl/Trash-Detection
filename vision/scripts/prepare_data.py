"""Build a YOLO-OBB dataset of cigarette butts from COCO sources.

Real photos are cut into native-resolution tiles and split by photo, so no photo is in two splits.
Synthetic cut-paste images only ever go to train.
"""
import argparse
import json
import random
from pathlib import Path

import cv2
import numpy as np

CIGARETTE = 59
TILE = 640


def obb(seg):
    pts = np.concatenate([np.asarray(s, np.float32).reshape(-1, 2) for s in seg])
    return cv2.boxPoints(cv2.minAreaRect(pts))


def load_coco(path, category=None):
    d = json.loads(Path(path).read_text())
    boxes = {}
    for a in d["annotations"]:
        if (category is None or a["category_id"] == category) and a["segmentation"]:
            boxes.setdefault(a["image_id"], []).append(obb(a["segmentation"]))
    return {i["id"]: i for i in d["images"]}, boxes


def write(out, split, name, img, boxes):
    for sub in ("images", "labels"):
        (out / sub / split).mkdir(parents=True, exist_ok=True)
    cv2.imwrite(str(out / "images" / split / f"{name}.jpg"), img, [cv2.IMWRITE_JPEG_QUALITY, 92])
    h, w = img.shape[:2]
    rows = ["0 " + " ".join(f"{v:.6f}" for v in (np.clip(b / [w, h], 0, 1)).ravel()) for b in boxes]
    (out / "labels" / split / f"{name}.txt").write_text("\n".join(rows))


def tiles(img, boxes, rng, per_box, n_neg, max_len=200):
    """Crops around butts plus random background crops. Very large butts are shrunk first."""
    if boxes:
        longest = max(np.linalg.norm(b - np.roll(b, 1, 0), axis=1).max() for b in boxes)
        if longest > max_len:
            s = max_len / longest
            img, boxes = cv2.resize(img, None, fx=s, fy=s, interpolation=cv2.INTER_AREA), [b * s for b in boxes]
    h, w = img.shape[:2]
    ph, pw = max(0, TILE - h), max(0, TILE - w)
    if ph or pw:
        img = cv2.copyMakeBorder(img, 0, ph, 0, pw, cv2.BORDER_CONSTANT, value=(114,) * 3)
        h, w = img.shape[:2]
    origins = []
    for b in boxes:
        c = b.mean(0)
        for _ in range(per_box):
            o = c - rng.uniform(0.15, 0.85, 2) * TILE
            origins.append(np.clip(o, 0, [w - TILE, h - TILE]).astype(int))
    for _ in range(n_neg):
        origins.append(np.array([rng.integers(0, w - TILE + 1), rng.integers(0, h - TILE + 1)]))
    for x, y in origins:
        keep, cut = [], False
        for b in boxes:
            q = b - [x, y]
            inside = ((q >= 0) & (q <= TILE)).all(1).mean()
            c = q.mean(0)
            if inside == 1 or ((c > 0) & (c < TILE)).all():
                keep.append(q)
            elif inside > 0:
                cut = True
        if not cut:
            yield img[y:y + TILE, x:x + TILE], keep


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--repo-data", type=Path, required=True, help="data/ folder of Trash-Detection")
    p.add_argument("--taco", type=Path, required=True, help="annotations*.json and img/[ou]NNNNNN.jpg")
    p.add_argument("--synthetic", type=Path, required=True, help="folder with coco_annotations.json and images/")
    p.add_argument("--out", type=Path, required=True)
    p.add_argument("--n-synthetic", type=int, default=600)
    p.add_argument("--exclude", type=Path, help="text file of photo stems with bad labels")
    a = p.parse_args()
    rng = np.random.default_rng(0)
    bad = set(a.exclude.read_text().split()) if a.exclude else set()

    photos = []                                   # (stem, path, boxes)
    for tag, f in (("o", "annotations.json"), ("u", "annotations_unofficial.json")):
        images, boxes = load_coco(a.taco / f, CIGARETTE)
        for i in images:
            path = a.taco / "img" / f"{tag}{i:06d}.jpg"
            if not path.exists() and tag == "o":
                path = a.repo_data / "images" / f"{i:06d}.jpg"
            if path.exists() and f"{tag}{i:06d}" not in bad:
                photos.append((f"{tag}{i:06d}", path, boxes.get(i, []), (images[i]["width"], images[i]["height"])))
    random.Random(0).shuffle(photos)
    count = {"train": [0, 0, 0], "val": [0, 0, 0], "test": [0, 0, 0]}
    k, manifest = {True: 0, False: 0}, []
    for stem, path, boxes, size in photos:
        img = cv2.imread(str(path))
        if img is None:
            continue
        sx, sy = img.shape[1] / size[0], img.shape[0] / size[1]
        if abs(sx - sy) > 0.02:                   # labelled before EXIF rotation was applied
            img = cv2.imread(str(path), cv2.IMREAD_COLOR | cv2.IMREAD_IGNORE_ORIENTATION)
            sx, sy = img.shape[1] / size[0], img.shape[0] / size[1]
        if abs(sx - sy) > 0.02:
            print("size mismatch, skipped:", stem, img.shape, size)
            continue
        boxes = [b * [sx, sy] for b in boxes]
        i = k[bool(boxes)]; k[bool(boxes)] += 1
        split = "test" if i % 10 < 3 else "val" if i % 10 == 3 else "train"
        train = split == "train"
        for j, (t, bs) in enumerate(tiles(img, boxes, rng, 3 if train else 1, 1)):
            write(a.out, split, f"{stem}_{j}", t, bs)
            count[split][1] += 1; count[split][2] += len(bs)
        count[split][0] += 1
        manifest.append({"stem": stem, "split": split, "path": str(path), "size": img.shape[1::-1],
                         "boxes": [b.tolist() for b in boxes]})
    (a.out / "photos.json").write_text(json.dumps(manifest))

    images, boxes = load_coco(a.synthetic / "coco_annotations.json")
    for i in random.Random(0).sample(sorted(images), a.n_synthetic):
        img = cv2.imread(str(a.synthetic / "images" / Path(images[i]["file_name"]).name))
        s = rng.uniform(0.35, 1.0)                # match butt size seen from the mast
        img = cv2.resize(img, None, fx=s, fy=s, interpolation=cv2.INTER_AREA)
        write(a.out, "train", f"syn{i:05d}", img, [b * s for b in boxes.get(i, [])])
    (a.out / "data.yaml").write_text(
        f"path: {a.out.resolve()}\ntrain: images/train\nval: images/val\ntest: images/test\nnames: [cigarette_butt]\n")
    print("split: photos, tiles, butts", count)


if __name__ == "__main__":
    main()
