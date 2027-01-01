"""Download TACO photos that show cigarette butts, plus some without, and the annotation files."""
import argparse
import concurrent.futures as cf
import json
import urllib.request
from pathlib import Path

ANNOTATIONS = "https://raw.githubusercontent.com/pedropro/TACO/master/data/"
CIGARETTE = 59


def get(url, path):
    if path.exists():
        return True
    try:
        data = urllib.request.urlopen(url, timeout=30).read()
    except OSError as e:
        print("failed:", url, e)
        return False
    path.write_bytes(data)
    return True


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("out", type=Path)
    p.add_argument("--negatives", type=int, default=60, help="photos without butts, per annotation file")
    a = p.parse_args()
    (a.out / "img").mkdir(parents=True, exist_ok=True)
    jobs = []
    for tag, name in (("o", "annotations.json"), ("u", "annotations_unofficial.json")):
        if not get(ANNOTATIONS + name, a.out / name):
            raise SystemExit("could not download " + name)
        d = json.loads((a.out / name).read_text())
        butts = {x["image_id"] for x in d["annotations"] if x["category_id"] == CIGARETTE}
        photos = [i for i in d["images"] if i["flickr_url"]]
        chosen = [i for i in photos if i["id"] in butts] + [i for i in photos if i["id"] not in butts][:a.negatives]
        jobs += [(i["flickr_url"], a.out / "img" / f"{tag}{i['id']:06d}.jpg") for i in chosen]
    with cf.ThreadPoolExecutor(12) as pool:
        ok = sum(pool.map(lambda j: get(*j), jobs))
    print(f"{ok} of {len(jobs)} photos in {a.out}")


if __name__ == "__main__":
    main()
