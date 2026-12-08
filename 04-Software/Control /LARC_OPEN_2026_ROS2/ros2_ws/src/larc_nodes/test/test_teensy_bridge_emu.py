"""teensy_bridge against the in-process firmware emulator (port emu://): telemetry, tests, e-stop."""
import threading
import time

import pytest

rclpy = pytest.importorskip("rclpy")
pytest.importorskip("larc_interfaces")

from geometry_msgs.msg import Twist  # noqa: E402
from nav_msgs.msg import Odometry  # noqa: E402
from rclpy.executors import MultiThreadedExecutor  # noqa: E402
from sensor_msgs.msg import Imu  # noqa: E402
from rclpy.node import Node  # noqa: E402

from larc_interfaces.msg import RobotHealth, ToFRanges  # noqa: E402
from larc_interfaces.srv import TeensyTest  # noqa: E402


@pytest.fixture(scope="module")
def stack():
    rclpy.init(args=["--ros-args", "-p", "port:=emu://"])
    from larc_nodes.teensy_bridge import TeensyBridge
    br = TeensyBridge()
    cl = Node("bridge_test_client")
    got = {"odom": [], "health": [], "tof": [], "imu": []}
    cl.create_subscription(Odometry, "/wheel/odom", lambda m: got["odom"].append(m), 20)
    cl.create_subscription(Imu, "/imu/bno085", lambda m: got["imu"].append(m), 20)
    cl.create_subscription(RobotHealth, "/robot/health", lambda m: got["health"].append(m), 10)
    cl.create_subscription(ToFRanges, "/tof/ranges", lambda m: got["tof"].append(m), 10)
    cl.cli = cl.create_client(TeensyTest, "/teensy/test")
    ex = MultiThreadedExecutor(num_threads=4)
    ex.add_node(br)
    ex.add_node(cl)
    th = threading.Thread(target=ex.spin, daemon=True)
    th.start()
    yield br, cl, got
    ex.shutdown()
    br.destroy_node()
    cl.destroy_node()
    rclpy.shutdown()


def call(cl, name, args=(), timeout=5.0):
    assert cl.cli.wait_for_service(timeout_sec=5.0)
    fut = cl.cli.call_async(TeensyTest.Request(test=name, args=[float(a) for a in args]))
    t0 = time.monotonic()
    while not fut.done() and time.monotonic() - t0 < timeout:
        time.sleep(0.02)
    assert fut.done(), f"{name} timed out"
    return fut.result()


def wait(pred, timeout=5.0):
    t0 = time.monotonic()
    while time.monotonic() - t0 < timeout:
        if pred():
            return True
        time.sleep(0.05)
    return False


def test_telemetry_flows(stack):
    _, _, got = stack
    assert wait(lambda: got["odom"] and got["health"] and got["tof"]), {k: len(v) for k, v in got.items()}
    assert wait(lambda: got["health"][-1].link_up)
    # the BNO085 yaw goes out on every fast frame (Humble rejects ints in the covariance and drops it)
    assert wait(lambda: got["imu"]), "no /imu/bno085"
    assert got["imu"][-1].orientation_covariance[8] > 0.0


def test_component_test_acks(stack):
    _, cl, _ = stack
    r = call(cl, "servo_pose", [2, 1])
    assert r.ok, r.message
    r = call(cl, "motor_pwm", [9, 100, 100])
    assert not r.ok and "range" in r.message


def test_cmd_vel_moves_odometry(stack):
    _, cl, got = stack
    pub = cl.create_publisher(Twist, "/cmd_vel", 10)
    x0 = got["odom"][-1].pose.pose.position.x
    t0 = time.monotonic()
    while time.monotonic() - t0 < 1.5:
        m = Twist()
        m.linear.x = 0.2
        pub.publish(m)
        time.sleep(0.05)
    assert wait(lambda: got["odom"][-1].pose.pose.position.x - x0 > 0.05), "wheel odometry did not advance"


def test_estop_refuses_motor_tests(stack):
    _, cl, _ = stack
    assert call(cl, "estop", [1]).ok
    r = call(cl, "motor_pwm", [0, 100, 200])
    assert not r.ok and "e-stop" in r.message
    assert call(cl, "estop", [0]).ok


def test_release_frees_port_and_reacquire_relatches_estop(stack):
    from std_msgs.msg import Bool
    from std_srvs.srv import SetBool
    br, cl, got = stack
    rel = cl.create_client(SetBool, "/teensy/release")
    assert rel.wait_for_service(timeout_sec=5.0)

    def release(on):
        fut = rel.call_async(SetBool.Request(data=on))
        assert wait(fut.done, 5.0)
        assert fut.result().success

    br.on_estop(Bool(data=True))                       # operator e-stop on before the "flash"
    release(True)
    assert wait(lambda: br.tr is None and br.released, 2.0)
    time.sleep(0.6)                                    # longer than link_timeout_s
    assert wait(lambda: got["health"] and not got["health"][-1].link_up, 3.0), "link should be down"
    assert br.tr is None, "port reopened while released"
    release(False)
    assert wait(lambda: got["health"] and got["health"][-1].link_up, 5.0), "link did not come back"
    # a fresh emulator (= rebooted Teensy) boots un-latched; the bridge must have re-sent the e-stop
    assert wait(lambda: br.tr is not None and br.tr.emu.estop, 3.0), "e-stop not re-latched after reopen"
    br.on_estop(Bool(data=False))
    assert wait(lambda: not got["health"][-1].estop, 3.0)
