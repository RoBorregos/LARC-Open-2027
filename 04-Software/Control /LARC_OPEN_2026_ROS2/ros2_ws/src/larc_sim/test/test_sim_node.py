"""mujoco_sim_node smoke test: /clock, ground truth, ToF, round, and /cmd_vel drives the robot."""
import json
import threading
import time

import pytest

rclpy = pytest.importorskip("rclpy")
pytest.importorskip("mujoco")
pytest.importorskip("larc_interfaces")

from geometry_msgs.msg import PoseStamped, Twist  # noqa: E402
from rclpy.executors import MultiThreadedExecutor  # noqa: E402
from rclpy.node import Node  # noqa: E402
from rclpy.qos import DurabilityPolicy, QoSProfile  # noqa: E402
from rosgraph_msgs.msg import Clock  # noqa: E402
from std_msgs.msg import String  # noqa: E402

from larc_interfaces.msg import ToFRanges  # noqa: E402


@pytest.fixture(scope="module")
def sim():
    rclpy.init(args=["--ros-args", "-p", "render:=false", "-p", "real_time_factor:=4.0", "-p", "seed:=3"])
    from larc_sim.mujoco_sim_node import MujocoSimNode
    n = MujocoSimNode()
    cl = Node("sim_test_client")
    got = {"clock": [], "truth": [], "tof": [], "round": []}
    cl.create_subscription(Clock, "/clock", lambda m: got["clock"].append(m), 50)
    cl.create_subscription(PoseStamped, "/sim/ground_truth", lambda m: got["truth"].append(m), 50)
    cl.create_subscription(ToFRanges, "/tof/ranges", lambda m: got["tof"].append(m), 50)
    cl.create_subscription(String, "/sim/round", lambda m: got["round"].append(m),
                           QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    ex = MultiThreadedExecutor(num_threads=4)
    ex.add_node(n)
    ex.add_node(cl)
    th = threading.Thread(target=ex.spin, daemon=True)
    th.start()
    assert n.ready.wait(120), "sim did not start"
    yield n, cl, got
    ex.shutdown()
    n.destroy_node()
    cl.destroy_node()
    rclpy.shutdown()


def wait(pred, timeout=20.0):
    t0 = time.monotonic()
    while time.monotonic() - t0 < timeout:
        if pred():
            return True
        time.sleep(0.05)
    return False


def test_topics_flow(sim):
    _, _, got = sim
    ok = wait(lambda: len(got["clock"]) > 20 and got["truth"] and got["tof"] and got["round"])
    assert ok, {k: len(v) for k, v in got.items()}
    r = json.loads(got["round"][-1].data)
    assert {"beans", "pools", "box_sectors", "start_sector"} <= set(r)
    c = [m.clock.sec + m.clock.nanosec * 1e-9 for m in got["clock"][-10:]]
    assert all(b >= a for a, b in zip(c, c[1:])), "sim clock went backwards"


def test_cmd_vel_moves_truth(sim):
    _, cl, got = sim
    pub = cl.create_publisher(Twist, "/cmd_vel", 10)
    x0 = got["truth"][-1].pose.position.x
    t0 = time.monotonic()
    while time.monotonic() - t0 < 1.5:
        m = Twist()
        m.linear.x = 0.25
        pub.publish(m)
        time.sleep(0.05)
    pub.publish(Twist())
    assert wait(lambda: got["truth"][-1].pose.position.x - x0 > 0.05), "robot did not move forward in the sim"
