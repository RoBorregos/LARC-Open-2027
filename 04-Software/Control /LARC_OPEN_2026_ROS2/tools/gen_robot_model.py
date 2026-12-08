"""Generate larc_description (URDF, Xacro, standalone MJCF, renders) from larc_core/robot_model.py.

    python tools/gen_robot_model.py            # writes ros2_ws/src/larc_description/{urdf,mjcf,renders}
    python tools/gen_robot_model.py --check    # fail if the committed files are out of date

robot_model.py is the single source of truth: the MuJoCo sim, the URDF (RViz / TF) and the
Xacro all come from the same part list, so the ZED extrinsics and the sensor frames agree
everywhere.
"""
from __future__ import annotations

import argparse
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "ros2_ws" / "src" / "larc_core"))

from larc_core import robot_model as rm  # noqa: E402

DESC = ROOT / "ros2_ws" / "src" / "larc_description"


def outputs() -> dict[Path, str]:
    mesh_dir = DESC / "meshes"
    mj = rm.mjcf_standalone(mesh_dir)
    mj = mj.replace(mesh_dir.as_posix() + "/", "")
    mj = mj.replace('<mujoco model="larc_robot">', '<mujoco model="larc_robot">\n  <compiler meshdir="../meshes"/>', 1)
    return {
        DESC / "urdf" / "larc_robot.urdf": rm.urdf(xacro=False),
        DESC / "urdf" / "larc_robot.urdf.xacro": rm.urdf(xacro=True),
        DESC / "mjcf" / "larc_robot.xml": mj,
    }


def render(out_dir: Path):
    import cv2
    import mujoco
    import numpy as np
    m = mujoco.MjModel.from_xml_path(str(DESC / "mjcf" / "larc_robot.xml"))
    d = mujoco.MjData(m)
    opt = mujoco.MjvOption()
    opt.geomgroup[:] = 1
    r = mujoco.Renderer(m, 600, 800)
    out_dir.mkdir(parents=True, exist_ok=True)
    poses = {"folded": {}, "picking_high": {"elevator_joint": 0.15, "intake_upper_flap_joint": 0.68},
             "deposit": {"door_benefit2_joint": -1.5, "separator_joint": -0.77}}
    tiles = []
    for name, q in poses.items():
        d.qpos[:] = 0
        for jn, v in q.items():
            d.qpos[m.joint(jn).qposadr[0]] = v
        mujoco.mj_forward(m, d)
        for cam in ("front_left", "rear_right", "side"):
            r.update_scene(d, camera=cam, scene_option=opt)
            img = r.render()
            cv2.imwrite(str(out_dir / f"{name}_{cam}.png"), cv2.cvtColor(img, cv2.COLOR_RGB2BGR))
            if cam != "side":
                tiles.append(img)
    grid = np.vstack([np.hstack(tiles[i:i + 2]) for i in range(0, len(tiles), 2)])
    small = cv2.resize(grid, (grid.shape[1] // 2, grid.shape[0] // 2), interpolation=cv2.INTER_AREA)
    cv2.imwrite(str(out_dir / "robot_overview.png"), cv2.cvtColor(small, cv2.COLOR_RGB2BGR))


def main(argv=None):
    p = argparse.ArgumentParser()
    p.add_argument("--check", action="store_true")
    p.add_argument("--no-render", action="store_true")
    a = p.parse_args(argv)
    stale = []
    for path, text in outputs().items():
        if a.check:
            if not path.exists() or path.read_text(encoding="utf-8") != text:
                stale.append(path)
            continue
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(text, encoding="utf-8", newline="\n")
        print("wrote", path.relative_to(ROOT))
    if a.check:
        if stale:
            print("out of date:", *[str(s.relative_to(ROOT)) for s in stale])
            return 1
        print("robot description up to date")
        return 0
    if not a.no_render:
        render(DESC / "renders")
        print("wrote renders")
    return 0


if __name__ == "__main__":
    sys.exit(main())
