"""Regenerate models/ from rover_arms/design.py."""
import sys
from pathlib import Path

import mujoco

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from rover_arms import mjcf, urdf  # noqa: E402
from rover_arms.design import ARMS, CARRY  # noqa: E402


def with_ready_key(base: str) -> str:
    m = mujoco.MjModel.from_xml_string(mjcf.build(base))
    d = mujoco.MjData(m)
    for a in ARMS:
        for k, v in CARRY[a.name].items():
            d.joint(f"{a.name}_{k}").qpos[0] = v
            d.actuator(f"{a.name}_{k}").ctrl[0] = v
    for j in ("picker_jaw_l", "picker_jaw_r"):
        d.joint(j).qpos[0] = m.joint(j).range[0]
    d.actuator("picker_jaw_l").ctrl[0] = m.joint("picker_jaw_l").range[0]
    fmt = lambda x: " ".join(f"{v:.5g}" for v in x)  # noqa: E731
    return mjcf.build(base, keys=f'  <keyframe><key name="ready" qpos="{fmt(d.qpos)}" ctrl="{fmt(d.ctrl)}"/></keyframe>')


out = ROOT / "models"
out.mkdir(exist_ok=True)
(out / "rover_arms_fixed.xml").write_text(with_ready_key("fixed"))
(out / "rover_arms_free.xml").write_text(with_ready_key("free"))
(out / "rover_arms.urdf").write_text(urdf.build())
print("wrote", *sorted(p.name for p in out.iterdir()))
