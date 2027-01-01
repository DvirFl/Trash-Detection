"""Headless MuJoCo simulation of a litter-picking rover."""
import os

os.environ.setdefault("MUJOCO_GL", "egl")   # must be set before mujoco is first imported
