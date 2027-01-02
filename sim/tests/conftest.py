import os

os.environ.setdefault("ROVER_ARM", "field")      # test the printed arm, which is the one to build. Before garbage_sim loads the arms

import garbage_sim  # noqa: E402,F401  (selects the EGL backend before the tests import mujoco)
