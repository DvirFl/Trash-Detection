"""Download the TACO photos and labels, shrunk to 1920 px, about the mast camera's resolution, and photos of nature
without trash from Open Images (data/nature_photos.json, CC BY 2.0)."""
import argparse
import concurrent.futures as cf
import json
import urllib.request
from pathlib import Path

import cv2
import numpy as np

ANNOTATIONS = "https://raw.githubusercontent.com/pedropro/TACO/master/data/"
NATURE = Path(__file__).parents[1] / "data" / "nature_photos.json"
OPEN_IMAGES = "https://open-images-dataset.s3.amazonaws.com/"
FILES = {"o": "annotations.json", "u": "annotations_unofficial.json"}


def decode(data: bytes, width: int, height: int):
    """The photo in the orientation in which it was labelled, or None."""
    for flag in (cv2.IMREAD_COLOR, cv2.IMREAD_COLOR | cv2.IMREAD_IGNORE_ORIENTATION):
        img = cv2.imdecode(np.frombuffer(data, np.uint8), flag)
        if img is not None and abs(img.shape[1] / width - img.shape[0] / height) < 0.02:
            return img
    return None


def fetch(job):
    path, source, info, size = job
    if path.exists():
        return True
    try:
        data = source.read_bytes() if isinstance(source, Path) else urllib.request.urlopen(source, timeout=30).read()
    except OSError:
        return False
    img = decode(data, info["width"], info["height"])
    if img is None:
        return False
    s = min(1.0, size / max(img.shape))
    return cv2.imwrite(str(path), cv2.resize(img, None, fx=s, fy=s, interpolation=cv2.INTER_AREA))


def nature_path(folder: Path, name: str) -> Path:
    return folder / f"{name.replace('/', '_')}.jpg"


def fetch_nature(job):
    path, name = job
    if not path.exists():
        try:
            path.write_bytes(urllib.request.urlopen(f"{OPEN_IMAGES}{name}.jpg", timeout=30).read())
        except OSError:
            return False
    return True


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("out", type=Path)
    p.add_argument("--repo-data", type=Path, default=Path("../data"), help="data/ of Trash-Detection, used first")
    p.add_argument("--size", type=int, default=1920)
    p.add_argument("--nature", type=Path, help="folder for the nature photos")
    a = p.parse_args()
    (a.out / "img").mkdir(parents=True, exist_ok=True)
    jobs = []
    for tag, name in FILES.items():
        text = urllib.request.urlopen(ANNOTATIONS + name, timeout=60).read()
        (a.out / name).write_bytes(text)
        for i in json.loads(text)["images"]:
            local = a.repo_data / "images" / f"{i['id']:06d}.jpg"
            source = local if tag == "o" and local.exists() else i["flickr_url"]
            if source:
                jobs.append((a.out / "img" / f"{tag}{i['id']:06d}.jpg", source, i, a.size))
    with cf.ThreadPoolExecutor(16) as pool:
        ok = sum(pool.map(fetch, jobs))
    print(f"{ok} of {len(jobs)} photos in {a.out}")
    if a.nature:
        a.nature.mkdir(parents=True, exist_ok=True)
        names = [n["id"] for n in json.loads(NATURE.read_text())]
        with cf.ThreadPoolExecutor(16) as pool:
            ok = sum(pool.map(fetch_nature, [(nature_path(a.nature, n), n) for n in names]))
        print(f"{ok} of {len(names)} nature photos in {a.nature}")


if __name__ == "__main__":
    main()
