"""The editable configuration behind the Component Tests / Config view.

Three YAML files, all in larc_bringup/config:
  robot.yaml        ROS node parameters (<node>: ros__parameters: {...})
  calibration.yaml  Teensy servo endpoints / wheel gains (mirrors firmware/include/Calibration.h)
  sorting.yaml      the single sorting table (larc_core.sorting)

set_param / set_calibration only change the in-memory copy (and, through the backend, the live
node or the Teensy). save() writes the files back; when the install share dir is read-only the
files go to $LARC_CONFIG_DIR (default ~/.larc/config) and the launch files pick them up from there
on the next start (see larc_bringup.config_path).
"""
from __future__ import annotations

import copy
import json
import os
from pathlib import Path
import threading

import yaml

# Parameters the running nodes apply without a restart (on_set_parameters callbacks).
LIVE_PARAMS = {
    "vision": {"tape_thr", "base_thr", "use_base", "imu_level", "bean_min_fraction", "bean_s_min", "bean_v_min",
               "bean_v_black_max"},
    "mission": {"teleop_max_lin", "teleop_max_spin", "teleop_kp", "teleop_ki", "teleop_kd", "teleop_max_corr",
                "teleop_deadman_s"},
}


def _here_config_dir() -> Path | None:
    """ros2_ws/src/larc_bringup/config when running from a source checkout."""
    p = Path(__file__).resolve().parents[2] / "larc_bringup" / "config"
    return p if p.is_dir() else None


def default_paths() -> dict:
    d = None
    try:
        from ament_index_python.packages import get_package_share_directory
        d = Path(get_package_share_directory("larc_bringup")) / "config"
    except Exception:  # noqa: BLE001 - no ROS / not installed
        d = _here_config_dir()
    d = d or Path(".")
    return {"robot": d / "robot.yaml", "calibration": d / "calibration.yaml", "sorting": d / "sorting.yaml"}


def user_dir() -> Path:
    return Path(os.environ.get("LARC_CONFIG_DIR", Path.home() / ".larc" / "config"))


def _coerce(old, new):
    """Keep the YAML type of the existing value (the WebUI sends strings from <input>s)."""
    if isinstance(old, bool):
        if isinstance(new, str):
            return new.strip().lower() in ("1", "true", "yes", "on")
        return bool(new)
    if isinstance(old, int) and not isinstance(old, bool):
        return int(round(float(new)))
    if isinstance(old, float):
        return float(new)
    if isinstance(old, list):
        if isinstance(new, str):
            new = json.loads(new)
        return [_coerce(o, n) for o, n in zip(old, new)] if len(old) == len(new) and old else list(new)
    if old is None:
        return new
    return str(new)


class ConfigStore:
    def __init__(self, robot=None, calibration=None, sorting=None):
        d = default_paths()
        self.paths = {"robot": Path(robot or d["robot"]), "calibration": Path(calibration or d["calibration"]),
                      "sorting": Path(sorting or d["sorting"])}
        # a previously saved user copy wins over the packaged defaults
        for k, p in list(self.paths.items()):
            u = user_dir() / p.name
            if u.exists() and not (robot if k == "robot" else calibration if k == "calibration" else sorting):
                self.paths[k] = u
        self.lock = threading.Lock()
        self.data = {k: self._load(p) for k, p in self.paths.items()}
        self.dirty = set()

    @staticmethod
    def _load(p: Path) -> dict:
        try:
            return yaml.safe_load(p.read_text()) or {}
        except FileNotFoundError:
            return {}

    # ------------------------------------------------------------------ read
    def snapshot(self) -> dict:
        with self.lock:
            params = {n: dict(v.get("ros__parameters", {})) for n, v in self.data["robot"].items()
                      if isinstance(v, dict)}
            return {"params": params, "calibration": copy.deepcopy(self.data["calibration"].get("calibration", {})),
                    "sorting": copy.deepcopy(self.data["sorting"].get("sorting", {})),
                    "live": {k: sorted(v) for k, v in LIVE_PARAMS.items()},
                    "paths": {k: str(p) for k, p in self.paths.items()}, "dirty": sorted(self.dirty)}

    def param(self, node, name, default=None):
        with self.lock:
            return self.data["robot"].get(node, {}).get("ros__parameters", {}).get(name, default)

    def calibration(self) -> dict:
        with self.lock:
            return copy.deepcopy(self.data["calibration"].get("calibration", {}))

    # ------------------------------------------------------------------ write
    def set_param(self, node: str, name: str, value):
        with self.lock:
            sect = self.data["robot"].setdefault(node, {}).setdefault("ros__parameters", {})
            if name not in sect:
                raise KeyError(f"unknown parameter {node}.{name}")
            sect[name] = _coerce(sect[name], value)
            self.dirty.add("robot")
            return sect[name], name in LIVE_PARAMS.get(node, set())

    def set_calibration(self, path: list, value):
        """path e.g. ["servos", "separator", "min_deg"]."""
        with self.lock:
            node = self.data["calibration"].setdefault("calibration", {})
            for k in path[:-1]:
                if not isinstance(node, dict) or k not in node:
                    raise KeyError("unknown calibration key " + ".".join(map(str, path)))
                node = node[k]
            if path[-1] not in node:
                raise KeyError("unknown calibration key " + ".".join(map(str, path)))
            node[path[-1]] = _coerce(node[path[-1]], value)
            self.dirty.add("calibration")
            return node[path[-1]]

    def set_sorting(self, key: str, sub: str, value):
        with self.lock:
            s = self.data["sorting"].setdefault("sorting", {})
            if key == "verified":
                s["verified"] = _coerce(False, value)
            else:
                if key not in s or sub not in s[key]:
                    raise KeyError(f"unknown sorting key {key}.{sub}")
                s[key][sub] = str(value)
            from larc_core.sorting import SortingTable
            SortingTable.from_dict(s)            # validate before accepting (raises ValueError)
            self.dirty.add("sorting")
            return s

    def save(self) -> dict:
        written = {}
        with self.lock:
            for k in sorted(self.dirty) or ["robot", "calibration", "sorting"]:
                p = self.paths[k]
                text = yaml.safe_dump(self.data[k], sort_keys=False, default_flow_style=None)
                try:
                    p.parent.mkdir(parents=True, exist_ok=True)
                    p.write_text(text)
                except OSError:
                    p = user_dir() / p.name
                    p.parent.mkdir(parents=True, exist_ok=True)
                    p.write_text(text)
                    self.paths[k] = p
                written[k] = str(p)
            self.dirty.clear()
        return written

    def export(self, fmt: str = "yaml") -> str:
        with self.lock:
            doc = {"robot": self.data["robot"], "calibration": self.data["calibration"].get("calibration", {}),
                   "sorting": self.data["sorting"].get("sorting", {})}
            if fmt == "json":
                return json.dumps(doc, indent=1)
            if fmt == "yaml":
                return yaml.safe_dump(doc, sort_keys=False, default_flow_style=None)
        raise ValueError("fmt must be yaml or json")
