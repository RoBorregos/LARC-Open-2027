"""Builds the MuJoCo scene (MJCF) for one round: canvas + tape, trees + beans,
pools, boxes, spectators, and a kinematic (mocap) robot carrying the ZED."""
from __future__ import annotations

import math

import numpy as np

from .world import (Round, SIM_FIELD, tape_rects, pool_rect, box_rect, TREE_BASE, TREE_TRUNK,
                   TREE_CANOPY, TREE_THICKNESS, POOL_HEIGHT, BOX_HEIGHT)
from .field_geometry import (FIELD_X, FIELD_Y, ROWS, ROW_SLOTS, BEAN_DIAMETER, ROW_HOLDER_TOP_Z,
                            tree_center_y, tree_front_x, slot_position)

COLOR_RGBA = {
    "red": "0.85 0.08 0.08 1", "orange": "0.95 0.45 0.05 1", "yellow": "0.95 0.85 0.1 1",
    "green": "0.15 0.7 0.2 1", "blue": "0.1 0.25 0.85 1", "black": "0.06 0.06 0.06 1",
    "empty": "0 0 0 0",
}


def bean_geom_name(tree, row, slot):
    return f"bean_{tree}_{row}_{slot}"


def _box(name, x0, x1, y0, y1, z0, z1, rgba, extra=""):
    return (f'<geom name="{name}" type="box" pos="{(x0+x1)/2:.5f} {(y0+y1)/2:.5f} {(z0+z1)/2:.5f}" '
            f'size="{(x1-x0)/2:.5f} {(y1-y0)/2:.5f} {(z1-z0)/2:.5f}" rgba="{rgba}" {extra}/>')


def camera_xyaxes(pitch_down_rad):
    s, c = math.sin(pitch_down_rad), math.cos(pitch_down_rad)
    return f"0 -1 0 {s:.6f} 0 {c:.6f}"


def build_mjcf(rnd: Round, cam, robot: str = "full", mesh_dir=None) -> str:
    """robot: "full" = the generated 3D robot (robot_model.py, STEP meshes when available),
    "box" = the original placeholder box the localization study was validated with."""
    L = rnd.lighting
    g = []
    g.append(f'<geom name="venue" type="plane" pos="{FIELD_X/2} {FIELD_Y/2} -0.002" size="8 8 0.1" '
             f'rgba="0.42 0.40 0.38 1"/>')
    g.append(_box("canvas", 0, FIELD_X, 0, FIELD_Y, -0.001, 0.0, "0.93 0.93 0.91 1"))
    for i, (x0, x1, y0, y1) in enumerate(tape_rects()):
        g.append(_box(f"tape{i}", x0, x1, y0, y1, 0.0, 0.0002 + 0.00001 * i, "0.03 0.03 0.03 1"))

    fx = tree_front_x(SIM_FIELD)
    green, brown = "0.22 0.5 0.2 1", "0.45 0.3 0.15 1"
    for t in range(3):
        cy = tree_center_y(t, SIM_FIELD)
        for part, spec in (("base", (TREE_BASE["width"], 0.0, TREE_BASE["height"])),
                           ("trunk", (TREE_TRUNK["width"], *TREE_TRUNK["z"])),
                           ("canopy", (TREE_CANOPY["width"], *TREE_CANOPY["z"]))):
            w, z0, z1 = spec
            g.append(_box(f"tree{t}_{part}", fx, fx + TREE_THICKNESS, cy - w/2, cy + w/2, z0, z1, green))
        for row in ROWS:
            for i in range(ROW_SLOTS[row]):
                bx, by, bz = slot_position(t, row, i, SIM_FIELD)
                top = ROW_HOLDER_TOP_Z[row]
                g.append(_box(f"holder_{t}_{row}_{i}", bx - 0.03, fx, by - 0.02, by + 0.02,
                              top - 0.008, top, brown))
                color = rnd.beans.trees[t][row][i]
                g.append(f'<geom name="{bean_geom_name(t, row, i)}" type="sphere" '
                         f'pos="{bx:.5f} {by:.5f} {bz:.5f}" size="{BEAN_DIAMETER/2}" '
                         f'rgba="{COLOR_RGBA[color]}"/>')

    for k in rnd.pools:
        x0, x1, y0, y1 = pool_rect(k)
        g.append(_box(f"pool{k}", x0, x1, y0, y1, 0, POOL_HEIGHT, "0.55 0.75 0.92 1"))
    for color, sector in rnd.box_sectors.items():
        x0, x1, y0, y1 = box_rect(sector)
        rgba = "0.8 0.1 0.1 1" if color == "red" else "0.1 0.2 0.8 1"
        g.append(_box(f"box_{color}", x0, x1, y0, y1, 0, BOX_HEIGHT, rgba))

    # spectators: mocap capsules outside the field (moved during the run)
    spect = []
    for i in range(8):
        spect.append(f'<body name="spect{i}" mocap="true" pos="-1 {i*0.5} 0">'
                     f'<geom type="capsule" fromto="0 0 0.2 0 0 1.5" size="0.18" '
                     f'rgba="{0.1+0.08*i:.2f} 0.15 {0.3-0.03*i:.2f} 1"/></body>')

    from .robot_model import zed_cameras_mjcf
    a = math.radians(cam.yaw_deg)       # camera body just behind the lenses' plane, between them
    zx = cam.x + math.sin(a) * cam.baseline / 2 - math.cos(a) * 0.03
    zy = cam.y - math.cos(a) * cam.baseline / 2 - math.sin(a) * 0.03
    assets = ""
    if robot == "full":
        from .robot_model import mjcf_robot
        assets, robot = mjcf_robot(mesh_dir, cam)
    else:
        robot = f"""
    <body name="robot" mocap="true" pos="0 0 0">
      <geom name="chassis" type="box" pos="0 0 0.14" size="0.2 0.2 0.1" rgba="0.3 0.3 0.34 1" group="3"/>
      <geom name="wheel_fl" type="cylinder" pos="0.15 0.19 0.04" euler="90 0 0" size="0.04 0.015" rgba="0.1 0.1 0.1 1" group="3"/>
      <geom name="wheel_fr" type="cylinder" pos="0.15 -0.19 0.04" euler="90 0 0" size="0.04 0.015" rgba="0.1 0.1 0.1 1" group="3"/>
      <geom name="wheel_rl" type="cylinder" pos="-0.15 0.19 0.04" euler="90 0 0" size="0.04 0.015" rgba="0.1 0.1 0.1 1" group="3"/>
      <geom name="wheel_rr" type="cylinder" pos="-0.15 -0.19 0.04" euler="90 0 0" size="0.04 0.015" rgba="0.1 0.1 0.1 1" group="3"/>
      <geom name="zed_body" type="box" pos="{zx:.4f} {zy:.4f} {cam.z:.4f}" euler="0 0 {cam.yaw_deg:.3f}" size="0.015 0.09 0.015" rgba="0.15 0.15 0.15 1" group="3"/>
      {zed_cameras_mjcf(cam)}
    </body>"""

    return f"""<mujoco model="larc_open_field">
  <visual>
    <global offwidth="1920" offheight="1200"/>
    <quality shadowsize="4096"/>
    <map znear="0.002" zfar="40"/>
    <headlight ambient="{0.35*L:.3f} {0.35*L:.3f} {0.35*L:.3f}" diffuse="{0.25*L:.3f} {0.25*L:.3f} {0.25*L:.3f}"/>
  </visual>
  <asset>{assets}</asset>
  <default><geom contype="0" conaffinity="0"/></default>
  <worldbody>
    <light name="hall1" pos="0.8 1.2 4" dir="0.1 0.1 -1" diffuse="{0.45*L:.3f} {0.45*L:.3f} {0.45*L:.3f}" castshadow="true"/>
    <light name="hall2" pos="2.4 2.6 4" dir="-0.1 -0.1 -1" diffuse="{0.35*L:.3f} {0.35*L:.3f} {0.35*L:.3f}" castshadow="false"/>
    <camera name="overview" pos="{FIELD_X/2} {FIELD_Y/2} 6.2" xyaxes="0 -1 0 1 0 0" fovy="33"/>
    {''.join(g)}
    {''.join(spect)}
    {robot}
  </worldbody>
</mujoco>"""


def euler_to_quat(yaw, pitch, roll):
    """ZYX (yaw, pitch, roll) -> MuJoCo quaternion (w, x, y, z)."""
    cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
    cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
    cr, sr = math.cos(roll / 2), math.sin(roll / 2)
    return np.array([cr*cp*cy + sr*sp*sy, sr*cp*cy - cr*sp*sy,
                     cr*sp*cy + sr*cp*sy, cr*cp*sy - sr*sp*cy])
