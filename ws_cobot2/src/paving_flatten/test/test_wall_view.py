"""F17-2. ROS 통신 없이 높이 지도와 같은 때에 찍힌 색영상만 고른다."""
from types import SimpleNamespace

import numpy as np
import pytest

cv2 = pytest.importorskip("cv2")
pytest.importorskip("rclpy")
pytest.importorskip("realsense2_camera_msgs.msg")
from sensor_msgs.msg import CameraInfo, CompressedImage, Image
from std_msgs.msg import Header

from paving_flatten.wall_view import WallView

K = np.array([[100., 0, 1], [0, 100., 1], [0, 0, 1.]])
IMAGE = np.arange(18, dtype=np.uint8).reshape(2, 3, 3)
DEPTH = {"stamp": [100., 100.25]}


class FakeNode:
    color_frame = "color"

    def __init__(self, **params):
        self.params, self.on = params, {}

    def declare_parameter(self, name, default):
        return SimpleNamespace(value=self.params.get(name, default))

    def create_subscription(self, kind, topic, callback, qos):
        self.on[topic] = callback


def pair(ns=100_125_000_000):
    h = Header(frame_id="color")
    h.stamp.sec, h.stamp.nanosec = divmod(ns, 10**9)
    image = Image(header=h, encoding="rgb8", height=2, width=3, step=9, data=IMAGE[..., ::-1].tobytes())
    info = CameraInfo(height=2, width=3, k=K.ravel().tolist())
    info.header.frame_id = h.frame_id
    info.header.stamp.sec, info.header.stamp.nanosec = h.stamp.sec, h.stamp.nanosec
    return image, info


def test_f17_2_wall_view_picks_only_a_matched_frame(monkeypatch):
    from paving_flatten import gap_node
    node = FakeNode()
    view = WallView(node)
    calls, decode = [], gap_node.picture
    monkeypatch.setattr(gap_node, "picture", lambda m: calls.append(m) or decode(m))
    for ns in (99_999_998_000, 100_125_000_000, 100_250_002_000):
        photo, calibration = pair(ns)
        node.on["/camera/color/image_raw"](photo)
        node.on["/camera/color/camera_info"](calibration)
    assert not calls
    image, k, stamp = view.get(DEPTH)
    assert len(calls) == 1 and stamp == 100_125_000_000
    np.testing.assert_array_equal(image, IMAGE)
    np.testing.assert_array_equal(k, K)


def test_f17_2_wall_view_compressed_image_and_float_rounding():
    node = FakeNode(image="/color/compressed", info="/calibration")
    view = WallView(node)
    ns = 1_798_355_384_090_523_713
    photo, calibration = pair(ns)
    msg = CompressedImage(header=photo.header, format="png", data=cv2.imencode(".png", IMAGE)[1].tobytes())
    node.on["/calibration"](calibration)
    node.on["/color/compressed"](msg)
    image, _, stamp = view.get({"stamp": [ns / 1e9, ns / 1e9 + .3]})
    assert stamp == ns
    np.testing.assert_array_equal(image, IMAGE)
    msg.data = b"broken"
    with pytest.raises(ValueError):
        view.get({"stamp": [ns / 1e9, ns / 1e9 + .3]})


def test_f17_2_wall_view_drops_old_frames_and_handles_row_padding():
    node = FakeNode(image="/test", info="/calibration")
    view = WallView(node)
    for i in range(20):
        photo, calibration = pair((100 + i) * 10**9)
        photo.encoding, photo.step = "bgr8", 12
        photo.data = np.pad(IMAGE, ((0, 0), (0, 1), (0, 0))).tobytes()
        node.on["/test"](photo)
        node.on["/calibration"](calibration)
    with pytest.raises(ValueError):
        view.get(DEPTH)
    image, _, stamp = view.get({"stamp": [118.5, 119.1]})
    assert stamp == 119 * 10**9
    np.testing.assert_array_equal(image, IMAGE)


@pytest.mark.parametrize("fault", [
    "absent", "early", "late", "wrong_frame", "wrong_camera", "different_times", "wrong_size",
    "focal_length", "nonfinite", "bad_bytes", "unknown_encoding", "bad_range", "reverse", "single",
])
def test_f17_2_wall_view_rejects_invalid_pair(fault):
    node = FakeNode(image="/test", info="/calibration")
    view = WallView(node)
    photo, calibration = pair({"early": 99_999_998_999, "late": 100_250_001_001}.get(fault, 100_125_000_000))
    if fault == "wrong_frame":
        photo.header.frame_id = "depth"
    if fault == "wrong_camera":
        calibration.header.frame_id = "other"
    if fault == "different_times":
        calibration.header.stamp.nanosec += 1
    if fault == "wrong_size":
        calibration.width = 4
    if fault == "focal_length":
        calibration.k[0] = 0.
    if fault == "nonfinite":
        calibration.k[4] = np.nan
    if fault == "bad_bytes":
        photo.data = b"bad"
    if fault == "unknown_encoding":
        photo.encoding = "mono8"
    node.on["/test"](photo)
    if fault != "absent":
        node.on["/calibration"](calibration)
    depth = {"bad_range": [100., np.nan], "reverse": [101., 100.], "single": [100.]}.get(fault, DEPTH["stamp"])
    with pytest.raises(ValueError):
        view.get({"stamp": depth})
