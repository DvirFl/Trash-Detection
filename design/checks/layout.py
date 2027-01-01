"""Check that the rover folders work together from a plain clone. Exit code 1 if a rule is broken."""
from __future__ import annotations

import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
FOLDERS = ("arms", "base", "sim", "vision", "comms", "design")
LIMIT = 10e6                                    # bytes per file
TEXT = {".py", ".toml", ".ipynb", ".json", ".yaml", ".yml"}
LOCAL = "/mnt/" + "project-files"               # split, so that this file passes its own check
SECRET = (".key", ".pem")


def problems(root: Path = ROOT) -> list[str]:
    tracked = subprocess.run(["git", "ls-files", "-z", *FOLDERS], cwd=root, capture_output=True, text=True,
                             check=True).stdout.split("\0")
    out = []
    for name in filter(None, tracked):
        path = root / name
        if path.stat().st_size > LIMIT:
            out.append(f"{name}: {path.stat().st_size / 1e6:.0f} MB, over the limit")
        if path.suffix in SECRET or "keys" in path.parent.parts:
            out.append(f"{name}: looks like a key file")
        if path.suffix in TEXT and LOCAL in path.read_text(errors="ignore"):
            out.append(f"{name}: refers to {LOCAL}")
    return out


if __name__ == "__main__":
    found = problems()
    print("\n".join(found) or "layout ok")
    sys.exit(bool(found))
