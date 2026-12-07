"""Full 3D robot model in the sim: compiles, the ZED view is clear of the robot, ToFs ignore the robot."""
import numpy as np
import pytest

mujoco = pytest.importorskip("mujoco")

from larc_core.robot_model import find_mesh_dir, mjcf_standalone   # noqa: E402
from larc_core.sim_world import SimConfig, SimWorld                  # noqa: E402

ROBOT_GROUP = 3


@pytest.fixture(scope="module")
def world():
    if find_mesh_dir() is None:
        pytest.skip("larc_description meshes not found")
    w = SimWorld(SimConfig(seed=3, robot="full"))
    yield w
    w.close()


def _robot_fraction(w, camera, width, height):
    w._sync_scene()
    r = mujoco.Renderer(w.model, height, width)
    try:
        r.enable_segmentation_rendering()
        r.update_scene(w.data, camera=camera, scene_option=w.scene_opt)
        seg = r.render()
    finally:
        r.close()
    ids, types = seg[..., 0], seg[..., 1]
    geom = (types == int(mujoco.mjtObj.mjOBJ_GEOM)) & (ids >= 0)
    robot = np.zeros_like(geom)
    robot[geom] = w.model.geom_group[ids[geom]] == ROBOT_GROUP
    return float(robot.mean())


def test_standalone_mjcf_compiles():
    if find_mesh_dir() is None:
        pytest.skip("meshes not found")
    m = mujoco.MjModel.from_xml_string(mjcf_standalone(find_mesh_dir()))
    assert m.nmesh >= 10


def test_full_robot_is_visible_from_outside(world):
    assert _robot_fraction(world, "robot_chase", 320, 240) > 0.05


@pytest.mark.parametrize("pose", ["folded", "picking"])
def test_zed_view_clear_of_robot(world, pose):
    w = world
    w.elev_pos = 0.0 if pose == "folded" else 1.0
    w.flaps = {"lower": pose == "picking", "upper": pose == "picking"}
    frac = _robot_fraction(w, "zed_left", w.cam.width, w.cam.height)
    assert frac < 0.002, f"robot occupies {100 * frac:.2f}% of the ZED image"


def test_tof_rays_skip_robot_geoms(world):
    """Rays from every ToF hit the robot's own (child-body) geoms unless group 3 is masked off."""
    w, tr = world, world.truth
    g = np.zeros(1, np.int32)
    c, s = np.cos(tr.th), np.sin(tr.th)
    self_hits = 0
    for sx, sy, sz, syaw in tr.TOFS.values():
        p = np.array([tr.x + c * sx - s * sy, tr.y + s * sx + c * sy, sz])
        d = np.array([np.cos(tr.th + syaw), np.sin(tr.th + syaw), 0.0])
        for start in (p, p - 0.12 * d):              # also from inside the chassis
            raw = mujoco.mj_ray(w.model, w.data, start, d, None, 1, -1, g)
            self_hits += 0 <= raw < 0.15 and w.model.geom_group[g[0]] == ROBOT_GROUP
            masked = mujoco.mj_ray(w.model, w.data, start, d, w.ray_groups, 1, -1, g)
            assert masked < 0 or w.model.geom_group[g[0]] != ROBOT_GROUP
    assert self_hits > 0                              # the test geometry really is inside the robot
    assert all(v is None or v > 0.05 for v in w.tof().values())
