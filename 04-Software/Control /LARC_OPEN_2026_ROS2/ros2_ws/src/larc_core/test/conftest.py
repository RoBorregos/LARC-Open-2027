import os
import sys

sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), "..")))
# headless Linux (CI / Docker): render with EGL unless the caller chose a backend (osmesa, glfw)
if sys.platform.startswith("linux") and not os.environ.get("DISPLAY"):
    os.environ.setdefault("MUJOCO_GL", "egl")


def pytest_configure(config):
    config.addinivalue_line("markers", "slow: full-sim tests (minutes); deselect with -m 'not slow'")
