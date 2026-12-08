"""ZED left image over UVC: calibration file parsing, lookup and rectification."""
import numpy as np
import pytest

from larc_core import zed_uvc as U

# VGA part of a real ZED 2 factory calibration (SN21904602), other resolutions trimmed.
CONF = """[LEFT_CAM_VGA]
fx=266.08
fy=266.1875
cx=336.575
cy=185.0395
k1=-0.0483623
k2=0.023984
p1=0.000272389
p2=-0.000778866
k3=-0.00978467

[RIGHT_CAM_VGA]
fx=266.325
fy=266.4625
cx=339.355
cy=185.01875
k1=-0.0460908
k2=0.0184691
p1=0.000220308
p2=-0.000164885
k3=-0.00773267

[STEREO]
Baseline=119.992
TY=-0.109612
TZ=0.10989
CV_VGA=0.000424536
RX_VGA=0.00337255
RZ_VGA=0.000157171
"""


@pytest.fixture
def conf(tmp_path):
    p = tmp_path / "SN21904602.conf"
    p.write_text(CONF)
    return p


def test_load_calibration(conf):
    c = U.load_calibration(str(conf))
    assert c.K_left[0, 0] == pytest.approx(266.08) and c.K_right[1, 2] == pytest.approx(185.01875)
    assert c.T[0] == pytest.approx(-119.992)                 # right camera 120 mm to the left's right
    assert np.allclose(c.R @ c.R.T, np.eye(3))


def test_rectifier_matches_vision_camera(conf):
    r = U.LeftRectifier(U.load_calibration(str(conf)))
    assert r.vfov_deg == pytest.approx(70.0, abs=1.0)        # robot.yaml cam_fovy_deg: 70
    frame = np.random.default_rng(0).integers(0, 255, (376, 1344, 3), dtype=np.uint8)
    out = r(frame)
    assert out.shape == (376, 672, 3) and out.dtype == np.uint8
    with pytest.raises(ValueError):
        r(frame[:, :672])


def test_rectified_centre_maps_to_centre(conf):
    """A bright dot at the left camera's principal point lands near the rectified principal point."""
    r = U.LeftRectifier(U.load_calibration(str(conf)))
    frame = np.zeros((376, 1344, 3), np.uint8)
    frame[183:188, 334:339] = 255                            # around (cx, cy) = (336.6, 185.0)
    out = r(frame)
    ys, xs = np.nonzero(out[..., 0] > 100)
    assert abs(xs.mean() - r.K[0, 2]) < 5 and abs(ys.mean() - r.K[1, 2]) < 5


def test_find_calibration_local(tmp_path, conf):
    assert U.find_calibration("21904602", download=False, dirs=(str(tmp_path / "x"), str(conf.parent))) \
        == str(conf)
    with pytest.raises(FileNotFoundError):
        U.find_calibration("1", download=False, dirs=(str(tmp_path),))
