"""F1-5: 기울어진 카메라의 PointCloud2 와 TF 로 노드 전체를 확인한다."""
import json
import threading
from types import SimpleNamespace

import numpy as np
import pytest

rclpy = pytest.importorskip("rclpy")
from geometry_msgs.msg import TransformStamped
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Header
from sensor_msgs.msg import PointCloud2
from tf2_ros import StaticTransformBroadcaster

from paving_flatten import height_map as hm
from paving_flatten import height_map_node
from paving_flatten import site
from test_height_map import PKG, UP, error


def test_f1_5_node(tmp_path, monkeypatch):
    f = lambda x, y: 12 + 0.02 * (x - 355) + 3 * np.exp(-((x - 500) ** 2 + (y - 150) ** 2) / 200)
    tcp = [470.0, 80.0, 400.0, 10.0, 175.0, 5.0]
    T_tcp_color = np.eye(4)
    T_tcp_color[:3, 3] = [31.6, 78.3, -206.8]
    np.save(tmp_path / "he.npy", T_tcp_color)
    found = {"x0": 358.8, "x1": 660.5, "y0": 110.8, "y1": 191.3, "yaw": 1.3}
    (tmp_path / "bed.json").write_text(json.dumps(found))
    T_color_depth = np.eye(4)
    T_color_depth[:3, 3] = [15.0, 0.0, 0.0]           # 깊이-컬러 센서 간격 (시험용)
    T = hm.posx_to_matrix(tcp) @ T_tcp_color @ T_color_depth

    rng = np.random.default_rng(1)
    x, y = (a.ravel() for a in np.meshgrid(np.arange(335, 680, 0.7), np.arange(95, 215, 0.7), indexing="ij"))
    msgs = []                                         # 프레임마다 잡음이 다른 10장
    for _ in range(10):
        base = np.stack([x, y, f(x, y) + rng.normal(0, 0.5, x.size)], 1)
        cam = hm.transform(base, np.linalg.inv(T))
        assert (cam[:, 2] > 0).all()
        msgs.append(point_cloud2.create_cloud_xyz32(Header(frame_id="f1_5_depth"), (cam / 1000).astype(np.float32)))

    rclpy.init(args=["--ros-args", "-p", f"tcp:={tcp}", "-p", f"handeye:={tmp_path/'he.npy'}",
                     "-p", f"out:={tmp_path/'out'}", "-p", "topic:=/f1_5/points", "-p", "frames:=10",
                     "-p", "color_frame:=f1_5_color", "-p", f"bed:={tmp_path/'bed.json'}",
                     "-p", f"site:={PKG/'config/site.json'}"])
    monkeypatch.setattr(height_map_node.rclpy, "init", lambda: None)
    monkeypatch.setattr(height_map_node.rclpy, "try_shutdown", lambda: None)
    pub_node = rclpy.create_node("f1_5_pub", use_global_arguments=False)
    tf = TransformStamped()
    tf.header.frame_id, tf.child_frame_id = "f1_5_color", "f1_5_depth"
    tf.transform.translation.x, tf.transform.rotation.w = 0.015, 1.0
    caster = StaticTransformBroadcaster(pub_node)
    caster.sendTransform(tf)
    pub = pub_node.create_publisher(PointCloud2, "/f1_5/points", 5)
    stop = threading.Event()

    def publish():
        i = 0
        while not stop.wait(0.1):
            pub.publish(msgs[i % 10])
            i += 1

    th = threading.Thread(target=publish)
    th.start()
    try:
        assert height_map_node.main() == 0
    finally:
        stop.set()
        th.join()
        pub_node.destroy_node()
        monkeypatch.undo()
        rclpy.shutdown()

    out = next((tmp_path / "out").iterdir())
    info = json.loads((out / "result.json").read_text())
    d = np.load(out / "map.npz")
    area = site.register(UP, found)
    m = SimpleNamespace(z=d["z"], u=d["u"], v=d["v"], cell=2.0, area=(3, area.length - 3, 3, area.width - 3))
    assert d["plan_z"].shape == (152, 40)
    assert info["placed_by"] == "bed" and d["center"] == pytest.approx(area.center) and d["yaw"] == 1.3
    assert info["valid"] and info["plan_ready"] and np.nanmax(error(m, f, area)) <= 0.5
    assert {"map.png", "run.log"} <= {p.name for p in out.iterdir()}
