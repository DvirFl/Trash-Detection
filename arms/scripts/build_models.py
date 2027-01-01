"""Regenerate models/ from rover_arms/design.py."""
import sys
from pathlib import Path

import mujoco

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from rover_arms import mjcf, urdf  # noqa: E402
from rover_arms.design import ARMS, CARRY, GRIPPERS, START  # noqa: E402


def with_ready_key(**kw) -> str:
    m = mujoco.MjModel.from_xml_string(mjcf.build(**kw))
    d = mujoco.MjData(m)
    pose = {f"{a.name}_{k}": v for a in ARMS for k, v in CARRY[a.name].items()}
    for g in START:
        pose |= {l.name: l.range[0] for l in GRIPPERS[g].links if "_jaw_" in l.name}
    acts = {m.actuator(i).name for i in range(m.nu)}
    for k, v in pose.items():
        d.joint(k).qpos[0] = v
        if k in acts:
            d.actuator(k).ctrl[0] = v
    if kw.get("swappable"):                     # put each free gripper where it starts
        mujoco.mj_kinematics(m, d)
        for g, w in START.items():
            frame = d.body(f"{w}_roll" if f"{w}_roll" in pose else "base_link")
            rel = m.equality(f"weld_{g}__{w}").data[3:10]
            q = d.joint(f"{g}_base_free").qpos
            pos, quat = q[:3].copy(), q[3:].copy()
            mujoco.mju_mulPose(pos, quat, frame.xpos, frame.xquat, rel[:3], rel[3:])
            q[:3], q[3:] = pos, quat
    fmt = lambda x: " ".join(f"{v:.6g}" for v in x)  # noqa: E731
    return mjcf.build(**kw, keys=f'  <keyframe><key name="ready" qpos="{fmt(d.qpos)}" ctrl="{fmt(d.ctrl)}"/></keyframe>')


if __name__ == "__main__":
    out = ROOT / "models"
    out.mkdir(exist_ok=True)
    (out / "rover_arms_fixed.xml").write_text(with_ready_key(base="fixed"))
    (out / "rover_arms_free.xml").write_text(with_ready_key(base="free"))
    (out / "rover_arms_swappable.xml").write_text(with_ready_key(base="fixed", swappable=True))
    (out / "rover_arms.urdf").write_text(urdf.build())
    print("wrote", *sorted(p.name for p in out.iterdir()))
