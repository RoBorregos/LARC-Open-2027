import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
# source checkout: larc_webui and larc_core importable without colcon
sys.path.insert(0, os.path.abspath(os.path.join(HERE, "..")))
sys.path.insert(0, os.path.abspath(os.path.join(HERE, "..", "..", "larc_core")))
if sys.platform.startswith("linux") and not os.environ.get("DISPLAY"):
    os.environ.setdefault("MUJOCO_GL", "egl")
