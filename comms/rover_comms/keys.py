"""python -m rover_comms.keys OUT: write new random keys, one file per role. Make new ones for every outing."""
import json
import os
import sys
from pathlib import Path

from .security import new_keys

HOLDS = {"rover": ("rover", "drone", "operator"), "drone": ("drone",), "operator": ("operator",)}


def write(out):
    out, keys = Path(out), new_keys()
    out.mkdir(parents=True, exist_ok=True)
    for r, names in HOLDS.items():
        fd = os.open(out / f"{r}.json", os.O_WRONLY | os.O_CREAT | os.O_EXCL, 0o600)
        with os.fdopen(fd, "w") as f:
            json.dump({n: keys[n].hex() for n in names}, f)


def load(path) -> dict[str, bytes]:
    return {k: bytes.fromhex(v) for k, v in json.loads(Path(path).read_text()).items()}


if __name__ == "__main__":
    write(sys.argv[1])
