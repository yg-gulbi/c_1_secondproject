"""포인트클라우드 몇 장으로 높이 지도를 한 번 만들어 저장한다. 로봇을 움직이지 않는다.

ros2 run paving_flatten height_map --ros-args -p handeye:=/경로/T_gripper2camera.npy
bed: paving_vision.bed.find_bed 결과를 저장한 json. 없으면 1차 배치값으로 지도만 만들고 계획에는 넘기지 않는다.
tcp: 촬영할 때의 그리퍼 자세 [x, y, z, a, b, c] (mm, 도). 비우면 로봇에서 플랜지 자세를 읽어 그리퍼 기준으로 바꾼다.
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
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from realsense2_camera_msgs.msg import Extrinsics
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from tf2_ros import Buffer, TransformException, TransformListener

from . import gripper
from . import height_map as hmap
from . import sand_sim as sim
from . import site as sites


def tf_to_matrix(t):
    T = np.eye(4)
    T[:3, :3] = Rotation.from_quat([t.rotation.x, t.rotation.y, t.rotation.z, t.rotation.w]).as_matrix()
    T[:3, 3] = np.array([t.translation.x, t.translation.y, t.translation.z]) * 1000.0
    return T


def extrinsics_to_matrix(m):
    """드라이버의 공장 보정값(깊이 -> 색). 회전은 열 순서로 들어 있고 위치는 m 이다."""
    T = np.eye(4)
    T[:3, :3] = np.array(m.rotation).reshape(3, 3).T
    T[:3, 3] = np.array(m.translation) * 1000.0
    return T


PAD = 30                                                            # 그림과 벽 확인에 쓰는 인도 둘레 (mm)


def save(hm, wide, area, out, info, grid):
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
    fig, ax = plt.subplots(figsize=(11, 4.6), layout="constrained")
    x0, x1, y0, y1 = np.array(wide.area) - PAD
    cmap = plt.get_cmap("viridis").copy()
    cmap.set_bad("#d9d9d9")
    im = ax.imshow(np.ma.masked_invalid(wide.z.T), origin="lower", extent=(x0, x1, y0, y1), cmap=cmap)
    occ = np.ma.masked_where(wide.state.T != hmap.OCCLUDED, np.ones(wide.z.T.shape))
    ax.imshow(occ, origin="lower", extent=(x0, x1, y0, y1), cmap="autumn", vmin=0, vmax=2)
    fig.colorbar(im, ax=ax, label="카메라 높이 (mm)", shrink=0.8)
    ax.add_patch(plt.Rectangle((0, 0), area.length, area.width, fill=False, ec="red", lw=1.5))
    ax.set(xlabel="인도 길이 방향 u (mm)", ylabel="폭 방향 v (mm)",
           title=f"{'유효' if hm.valid else '무효'} · 확인된 칸 {hm.known:.0%} · 회색 결측, 주황 {info['z_max']:.0f} mm 보다 높음 · 빨간 네모가 벽 안쪽과 맞아야 함")
    fig.savefig(os.path.join(out, "map.png"), dpi=130)
    plt.close(fig)


class HeightMapNode(Node):
    def __init__(self, out=None):
        super().__init__("height_map")
        p = lambda name, default: self.declare_parameter(name, default).value
        self.topic = p("topic", "/camera/depth/color/points")
        self.color_frame = p("color_frame", "camera_color_optical_frame")
        self.frames = p("frames", 10)
        self.timeout = p("timeout", 15.0)
        self.tcp = list(p("tcp", [0.0] * 6))
        self.robot = p("robot", "/dsr01/dsr_controller2")
        self.handeye = p("handeye", "")
        self.z_max = p("z_max", 45.0)
        self.site = p("site", "") or os.path.join(get_package_share_directory("paving_flatten"), "config", "site.json")
        self.area_name = p("area", "upper")
        self.bed = p("bed", "")
        self.out = out or os.path.join(os.path.expanduser(p("out", "~/workspace/00_프로젝트/03_도구와_자료/로봇_실습/c1_logs/height_map")),
                                       datetime.now().strftime("%Y%m%d_%H%M%S_%f"))
        os.makedirs(self.out)
        self.log_file = open(os.path.join(self.out, "run.log"), "a", buffering=1)
        self.clouds = []
        self.tf = Buffer()
        self.tf_listener = TransformListener(self.tf, self)
        self.create_subscription(PointCloud2, self.topic, self.on_cloud, qos_profile_sensor_data)
        # 로봇 모형(robot_state_publisher)도 같은 이름의 TF 를 도면값으로 내보내, TF 만 보면 실행마다 다른 값을 쓴다 (2026-12-24 실측 1.66도 차이)
        self.factory, self.factory_topic = None, p("extrinsics", "/camera/extrinsics/depth_to_color")
        self.create_subscription(Extrinsics, self.factory_topic, lambda m: setattr(self, "factory", m), QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))

    def log(self, text):
        self.log_file.write(f"{datetime.now().astimezone().isoformat(timespec='milliseconds')} {text}\n")
        self.get_logger().info(text)

    def on_cloud(self, msg):
        if len(self.clouds) < self.frames:
            self.clouds.append(msg)
            self.got = time.monotonic()

    def read_pose(self):
        """로봇의 지금 그리퍼 자세. 조회만 한다."""
        from dsr_msgs2.srv import GetCurrentToolFlangePosx
        c = self.create_client(GetCurrentToolFlangePosx, self.robot + "/aux_control/get_current_tool_flange_posx")
        if not c.wait_for_service(timeout_sec=self.timeout):
            raise RuntimeError(f"로봇 자세 서비스 없음: {c.srv_name}")
        f = c.call_async(GetCurrentToolFlangePosx.Request(ref=0))
        rclpy.spin_until_future_complete(self, f, timeout_sec=self.timeout)
        if not f.done() or not f.result().success:
            raise RuntimeError("로봇 자세를 읽지 못함")
        return gripper.from_flange(list(f.result().pos))

    skip = ()                                                          # 피할 블록 (BASE 네모). region_node 가 넣는다

    def run(self):
        """반환 (구역, 계획에 넘길 지도 또는 None, 기록)."""
        ask = not any(self.tcp)
        if ask:
            self.tcp = self.read_pose()
        self.log(f"시작 topic={self.topic} frames={self.frames} 그리퍼 자세={self.tcp} ({'로봇에서 읽음' if ask else '입력값'}) handeye={self.handeye} z_max={self.z_max}")
        T_tcp_color = np.load(self.handeye)
        area = sites.load(self.site, self.area_name)
        if self.bed:
            with open(self.bed) as f:
                area = sites.register(area, json.load(f))
        self.log(f"구역 {self.area_name} 위치={'카메라 측정' if self.bed else '1차 배치값 (미확인)'} {area}")
        end = time.monotonic() + self.timeout
        T_color_cloud, source = None, "TF"
        while time.monotonic() < end and (len(self.clouds) < self.frames or T_color_cloud is None):
            rclpy.spin_once(self, timeout_sec=0.1)
            if len(self.clouds) < self.frames:
                continue
            if self.count_publishers(self.factory_topic):               # 카메라 드라이버가 켜져 있으면 TF 로 대신하지 않는다
                if self.factory is not None:
                    T_color_cloud, source = extrinsics_to_matrix(self.factory), "카메라 공장 보정값"
            else:
                try:
                    T_color_cloud = tf_to_matrix(self.tf.lookup_transform(
                        self.color_frame, self.clouds[0].header.frame_id, Time(), Duration()).transform)
                except TransformException:
                    pass
        if len(self.clouds) < self.frames:
            raise RuntimeError(f"포인트클라우드 {len(self.clouds)}/{self.frames}장만 받음")
        if T_color_cloud is None:
            raise RuntimeError(f"깊이 -> 색 카메라 변환 없음: {self.clouds[0].header.frame_id} -> {self.color_frame}")
        self.log(f"깊이 -> 색 카메라 변환: {source} {np.round(T_color_cloud[:3], 4).tolist()}")
        if ask:
            a, b = ((hmap.posx_to_matrix(q) @ T_tcp_color)[:3, 3] for q in (self.tcp, self.read_pose()))
            if np.linalg.norm(a - b) > 0.5:
                raise RuntimeError(f"찍는 동안 카메라가 {np.linalg.norm(a - b):.1f} mm 움직임")

        pts = np.concatenate([structured_to_unstructured(
            point_cloud2.read_points(m, ("x", "y", "z"), skip_nans=True)).astype(float) for m in self.clouds])
        pts = pts[pts[:, 2] > 0] * 1000.0
        T = hmap.posx_to_matrix(self.tcp) @ T_tcp_color @ T_color_cloud
        local = area.to_local(hmap.transform(pts, T))
        near = ((local[:, :2] > -30) & (local[:, :2] < (area.length + 30, area.width + 30))).all(1)
        np.savez_compressed(os.path.join(self.out, "raw.npz"), points=pts[near].astype(np.float32))      # 인도 둘레 30 mm 까지의 원본
        hm = hmap.build(local, area.length, area.width, z_max=self.z_max)
        wide = hmap.build(local + [PAD, PAD, 0], area.length + 2 * PAD, area.width + 2 * PAD, margin=0, cell=1.0, z_max=self.z_max)      # 벽 자리는 1 mm 칸으로 본다
        faces = hmap.bed_faces(wide, PAD, area.length, area.width)
        shift = (faces[:, 0] - faces[:, 1]) / 2
        grid = None
        try:
            if not self.bed:
                raise ValueError("인도 경계를 카메라로 확인하지 않음 (bed 없음)")
            grid = hmap.plan_grid(hm, sim.SHAPE, sim.CELL, hmap.under(hm, area, self.skip) if self.skip else None)
            ready, why = True, ""
        except ValueError as e:
            ready, why = False, str(e)
        stamps = [m.header.stamp.sec + m.header.stamp.nanosec * 1e-9 for m in self.clouds]
        info = {"valid": hm.valid, "known": hm.known, "plan_ready": ready, "reason": why,
                "missing": float((hm.state == hmap.MISSING).mean()),
                "occluded": float((hm.state == hmap.OCCLUDED).mean()),
                "points": len(pts), "frames": len(self.clouds), "stamp": [min(stamps), max(stamps)],
                "cloud_frame": self.clouds[0].header.frame_id, "tcp": self.tcp, "handeye": self.handeye,
                "T_base_cloud": T.tolist(), "T_color_cloud": T_color_cloud.tolist(), "T_color_cloud_from": source, "area_name": self.area_name, "placed_by": "bed" if self.bed else "site",
                "size": [area.length, area.width], "center": area.center, "yaw": area.yaw, "cell_mm": hm.cell, "z_max": self.z_max, "bed_shift": shift.tolist(), "bed_faces": faces.tolist()}
        save(hm, wide, area, self.out, info, grid)
        self.log(f"완료 유효={hm.valid} 확인={hm.known:.1%} 계획가능={ready} {why} 벽이 네모에서 옮겨진 양 {np.round(shift, 1).tolist()} mm 저장={self.out}")
        return area, grid, info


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
