"""포인트클라우드 몇 장으로 높이 지도를 한 번 만들어 저장한다. 로봇을 움직이지 않는다.

ros2 run paving_flatten height_map --ros-args -p tcp:="[x, y, z, a, b, c]" -p handeye:=/경로/T_gripper2camera.npy
bed: paving_vision.bed.find_bed 결과를 저장한 json. 없으면 1차 배치값으로 지도만 만들고 계획에는 넘기지 않는다.
tcp: 촬영할 때의 TCP 자세 (mm, 도). handeye 를 만들 때와 같은 TCP 길이(228 mm)여야 한다.
"""
import json
import os
import time
from datetime import datetime

import numpy as np
import rclpy
from ament_index_python.packages import get_package_share_directory
from numpy.lib.recfunctions import structured_to_unstructured
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from tf2_ros import Buffer, TransformException, TransformListener

from . import height_map as hmap
from . import sand_sim as sim
from . import site as sites


def tf_to_matrix(t):
    T = np.eye(4)
    T[:3, :3] = Rotation.from_quat([t.rotation.x, t.rotation.y, t.rotation.z, t.rotation.w]).as_matrix()
    T[:3, 3] = np.array([t.translation.x, t.translation.y, t.translation.z]) * 1000.0
    return T


def save(hm, area, out, info, grid):
    np.savez_compressed(os.path.join(out, "map.npz"), z=hm.z, state=hm.state, u=hm.u, v=hm.v,
                        center=area.center, yaw=area.yaw, size=(area.length, area.width),
                        **({} if grid is None else {"plan_z": grid}))
    with open(os.path.join(out, "result.json"), "w") as f:
        json.dump(info, f, ensure_ascii=False, indent=1)

    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    plt.rcParams["font.family"] = ["Noto Sans CJK JP", "DejaVu Sans"]
    plt.rcParams["axes.unicode_minus"] = False
    fig, ax = plt.subplots(figsize=(11, 3.6), layout="constrained")
    x0, x1, y0, y1 = hm.area
    cmap = plt.get_cmap("viridis").copy()
    cmap.set_bad("#d9d9d9")
    im = ax.imshow(np.ma.masked_invalid(hm.z.T), origin="lower", extent=(x0, x1, y0, y1), cmap=cmap)
    occ = np.ma.masked_where(hm.state.T != hmap.OCCLUDED, np.ones(hm.z.T.shape))
    ax.imshow(occ, origin="lower", extent=(x0, x1, y0, y1), cmap="autumn", vmin=1, vmax=2)
    fig.colorbar(im, ax=ax, label="BASE 높이 (mm)", shrink=0.8)
    ax.set(xlabel="인도 길이 방향 u (mm)", ylabel="폭 방향 v (mm)",
           title=f"{'유효' if hm.valid else '무효'} · 확인된 칸 {hm.known:.0%} · 회색 결측, 빨강 가림")
    fig.savefig(os.path.join(out, "map.png"), dpi=130)
    plt.close(fig)


class HeightMapNode(Node):
    def __init__(self):
        super().__init__("height_map")
        p = lambda name, default: self.declare_parameter(name, default).value
        self.topic = p("topic", "/camera/depth/color/points")
        self.color_frame = p("color_frame", "camera_color_optical_frame")
        self.frames = p("frames", 10)
        self.timeout = p("timeout", 15.0)
        self.tcp = list(p("tcp", [0.0] * 6))
        self.handeye = p("handeye", "")
        self.z_max = p("z_max", 45.0)
        self.site = p("site", "") or os.path.join(get_package_share_directory("paving_flatten"), "config", "site.json")
        self.area_name = p("area", "upper")
        self.bed = p("bed", "")
        self.out = os.path.join(os.path.expanduser(p("out", "~/c1_logs/height_map")),
                                datetime.now().strftime("%Y%m%d_%H%M%S_%f"))
        os.makedirs(self.out)
        self.log_file = open(os.path.join(self.out, "run.log"), "a", buffering=1)
        self.clouds = []
        self.tf = Buffer()
        self.tf_listener = TransformListener(self.tf, self)
        self.create_subscription(PointCloud2, self.topic, self.on_cloud, qos_profile_sensor_data)

    def log(self, text):
        self.log_file.write(f"{datetime.now().astimezone().isoformat(timespec='milliseconds')} {text}\n")
        self.get_logger().info(text)

    def on_cloud(self, msg):
        if len(self.clouds) < self.frames:
            self.clouds.append(msg)

    def run(self):
        self.log(f"시작 topic={self.topic} frames={self.frames} tcp={self.tcp} handeye={self.handeye} z_max={self.z_max}")
        if len(self.tcp) != 6 or not any(self.tcp):
            raise ValueError("tcp 에 촬영 자세 6개 값을 넣어야 함")
        T_tcp_color = np.load(self.handeye)
        area = sites.load(self.site, self.area_name)
        if self.bed:
            with open(self.bed) as f:
                area = sites.register(area, json.load(f))
        self.log(f"구역 {self.area_name} 위치={'카메라 측정' if self.bed else '1차 배치값 (미확인)'} {area}")
        end = time.monotonic() + self.timeout
        T_color_cloud = None
        while time.monotonic() < end and (len(self.clouds) < self.frames or T_color_cloud is None):
            rclpy.spin_once(self, timeout_sec=0.1)
            if self.clouds and T_color_cloud is None:
                try:
                    T_color_cloud = tf_to_matrix(self.tf.lookup_transform(
                        self.color_frame, self.clouds[0].header.frame_id, Time(), Duration()).transform)
                except TransformException:
                    pass
        if len(self.clouds) < self.frames:
            raise RuntimeError(f"포인트클라우드 {len(self.clouds)}/{self.frames}장만 받음")
        if T_color_cloud is None:
            raise RuntimeError(f"TF 없음: {self.clouds[0].header.frame_id} -> {self.color_frame}")

        pts = np.concatenate([structured_to_unstructured(
            point_cloud2.read_points(m, ("x", "y", "z"), skip_nans=True)).astype(float) for m in self.clouds])
        pts = pts[pts[:, 2] > 0] * 1000.0
        T = hmap.posx_to_matrix(self.tcp) @ T_tcp_color @ T_color_cloud
        hm = hmap.build(area.to_local(hmap.transform(pts, T)), area.length, area.width, z_max=self.z_max)
        grid = None
        try:
            if not self.bed:
                raise ValueError("인도 경계를 카메라로 확인하지 않음 (bed 없음)")
            grid = hmap.plan_grid(hm, sim.SHAPE, sim.CELL)
            ready, why = True, ""
        except ValueError as e:
            ready, why = False, str(e)
        stamps = [m.header.stamp.sec + m.header.stamp.nanosec * 1e-9 for m in self.clouds]
        info = {"valid": hm.valid, "known": hm.known, "plan_ready": ready, "reason": why,
                "missing": float((hm.state == hmap.MISSING).mean()),
                "occluded": float((hm.state == hmap.OCCLUDED).mean()),
                "points": len(pts), "frames": len(self.clouds), "stamp": [min(stamps), max(stamps)],
                "cloud_frame": self.clouds[0].header.frame_id, "tcp": self.tcp, "handeye": self.handeye,
                "T_base_cloud": T.tolist(), "area_name": self.area_name, "placed_by": "bed" if self.bed else "site",
                "size": [area.length, area.width], "center": area.center, "yaw": area.yaw, "cell_mm": hm.cell, "z_max": self.z_max}
        save(hm, area, self.out, info, grid)
        self.log(f"완료 유효={hm.valid} 확인={hm.known:.1%} 계획가능={ready} {why} 저장={self.out}")


def main():
    rclpy.init()
    node = HeightMapNode()
    code = 0
    try:
        node.run()
    except Exception as e:
        node.log(f"오류 {type(e).__name__}: {e}")
        code = 1
    finally:
        node.log(f"종료 code={code}")
        node.destroy_node()
        rclpy.try_shutdown()
    return code
