"""Message <-> larc_core conversions (needs the ROS message packages; colcon test / Docker)."""
import math

import numpy as np
import pytest

pytest.importorskip("rclpy")
pytest.importorskip("larc_interfaces")

from larc_interfaces.msg import ToFRanges  # noqa: E402

from larc_nodes import conv  # noqa: E402


def test_stamp_roundtrip():
    for t in (0.0, 1.5, 123.456789, 600.0):
        assert conv.stamp_to_sec(conv.sec_to_stamp(t)) == pytest.approx(t, abs=1e-9)


def test_yaw_quat_roundtrip():
    for y in np.linspace(-math.pi + 1e-6, math.pi - 1e-6, 13):
        assert conv.quat_to_yaw(conv.yaw_to_quat(float(y))) == pytest.approx(float(y), abs=1e-9)


def test_tof_roundtrip_keeps_none():
    r = {"front_left": 0.42, "front_right": None, "rear_left": 1.1, "rear_right": 0.05}
    back = conv.msg_to_tof(conv.tof_to_msg(ToFRanges(), r))
    for k, v in r.items():
        if v is None:
            assert back[k] is None
        else:
            assert back[k] == pytest.approx(v, abs=1e-6)


def test_jdump_numpy():
    s = conv.jdump({"a": np.float32(1.5), "b": np.arange(3), "c": (1, 2)})
    assert "1.5" in s and "[0, 1, 2]" in s
