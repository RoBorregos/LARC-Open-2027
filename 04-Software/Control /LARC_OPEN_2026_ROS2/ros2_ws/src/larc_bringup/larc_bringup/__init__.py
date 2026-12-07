"""LARC OPEN 2026 bringup helpers."""
import os
from pathlib import Path


def user_config_dir() -> Path:
    """Where the WebUI saves edited YAML when the install share dir is read-only (see larc_webui.config_store)."""
    return Path(os.environ.get("LARC_CONFIG_DIR", Path.home() / ".larc" / "config"))


def config_path(name: str) -> str:
    """robot.yaml / calibration.yaml / sorting.yaml: a WebUI-saved user copy wins over the packaged default."""
    user = user_config_dir() / name
    if user.is_file():
        return str(user)
    from ament_index_python.packages import get_package_share_directory
    return os.path.join(get_package_share_directory("larc_bringup"), "config", name)


ZED_XACRO = {"cam_x": "zed_x", "cam_y": "zed_y", "cam_z": "zed_z", "cam_pitch_deg": "zed_pitch_deg",
             "cam_yaw_deg": "zed_yaw_deg"}


def zed_xacro_args(cfg_file: str, node: str = "localization") -> list[str]:
    """The ZED mount (robot.yaml <node>.cam_*, the ZED centre) as xacro arguments, so the URDF the
    robot_state_publisher serves matches what localization uses (and what the ZED calibration wrote)."""
    import yaml
    try:
        with open(cfg_file, encoding="utf-8") as f:
            p = (yaml.safe_load(f) or {}).get(node, {}).get("ros__parameters", {})
    except OSError:
        p = {}
    return [f" {arg}:={float(p[k])}" for k, arg in ZED_XACRO.items() if k in p]
