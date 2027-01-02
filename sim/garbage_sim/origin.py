"""What a result was made with. Goes into every row, so that a table can show it and a wrong setting can't hide."""
from __future__ import annotations

import hashlib
import os
from functools import cache
from pathlib import Path

from .real_arm import Effects
from .rover import arms_version

HERE = Path(__file__).resolve().parents[1]


@cache
def code_version() -> str:
    """Hash of the simulation's and the arm code's sources: changes with every edit, committed or not."""
    h = hashlib.sha256()
    for f in sorted([*HERE.glob("garbage_sim/*.py"), *HERE.glob("rover_control/**/*.py")]):
        if f.name not in ("tables.py", "origin.py"):
            h.update(f.name.encode() + f.read_bytes())
    return h.hexdigest()[:10]


def origin(fx: Effects, ground: str) -> dict:
    """Goes next to the row's own tool, case and seed."""
    return dict(model="printed arm" if os.environ.get("ROVER_ARM") == "field" else "arms package", arms=arms_version(), ground=ground,
                play_deg=list(fx.play), cords=fx.preload > 0, elbow_servos=round(fx.stiff[2] / 47) if fx.stiff[2] < 1e6 else None,
                code=code_version())
