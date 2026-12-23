#!/usr/bin/env python3
"""블록 위치 서비스. 로봇을 움직이지 않는다.

  ros2 run paving_vision block_locator
  ros2 service call /paving/locate_blocks std_srvs/srv/Trigger
  ros2 service call /paving/inspect_rack std_srvs/srv/Trigger     # 적재대 칸마다 맨 위 블록의 층수·불량
응답 message 는 JSON: {"frame": "base", "tcp_posx": [...], "blocks": [{x, y, top_z, angle, ...}]}
단위 mm, deg. angle 은 블록 긴 축과 BASE +X 사이 각도 (0~180).
"""
import json
import threading
from collections import deque
from pathlib import Path

import cv2
import numpy as np
import rclpy
from ament_index_python.packages import get_package_share_directory
from cv_bridge import CvBridge
from dsr_msgs2.srv import GetCurrentPosx, GetCurrentTcp, GetCurrentToolFlangePosx
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo, Image
from std_srvs.srv import Trigger

from paving_vision.detector import find_blocks
from paving_vision.geometry import locate, merge_frames, posx_to_matrix
from paving_vision.rack import inspect_slot, vote


class BlockLocator(Node):
    def __init__(self):
        super().__init__("block_locator")
        default = Path(get_package_share_directory("paving_vision")) / "config/T_gripper2camera.npy"
        self.g2c = np.load(self.declare_parameter("hand_eye", str(default)).value)
        self.tcp = self.declare_parameter("tcp_name", "GripperDA_v1").value
        self.tcp_length = self.declare_parameter("tcp_length", 228.0).value
        self.n_frames = self.declare_parameter("frames", 10).value
        self.length = self.declare_parameter("block_length", 75.0).value
        self.width = self.declare_parameter("block_width", 24.0).value
        self.size_tol = self.declare_parameter("size_tolerance", 8.0).value

        # 적재대 값은 1차 block_place_stock.py 의 SLOTS, BLOCK_H, MAX_STACK
        # 바닥 높이는 1차 값(-38.39, TCP 280 기준)이 아니라 카메라로 잰 BASE 높이 (2026-12-23 빈 적재대)
        self.slots_x = self.declare_parameter("slots_x", [280.01, 280.01, 229.01, 229.01]).value
        self.slots_y = self.declare_parameter("slots_y", [152.38, 40.01, 152.38, 40.01]).value
        self.rack_z = self.declare_parameter("rack_base_z", 9.0).value
        self.layer = self.declare_parameter("block_height", 15.0).value
        self.max_stack = self.declare_parameter("max_stack", 6).value

        self.bridge, self.K = CvBridge(), None
        self.depths = deque(maxlen=5)
        self.pairs, self.want = [], 0
        self.lock, self.ready = threading.Lock(), threading.Event()
        g = ReentrantCallbackGroup()
        self.create_subscription(Image, "/camera/color/image_raw", self.on_color, 5, callback_group=g)
        self.create_subscription(Image, "/camera/aligned_depth_to_color/image_raw", self.on_depth, 5, callback_group=g)
        self.create_subscription(CameraInfo, "/camera/color/camera_info", self.on_info, 5, callback_group=g)
        pre = "/dsr01/dsr_controller2/"
        self.cli_pos = self.create_client(GetCurrentPosx, pre + "aux_control/get_current_posx", callback_group=g)
        self.cli_tcp = self.create_client(GetCurrentTcp, pre + "tcp/get_current_tcp", callback_group=g)
        self.cli_flange = self.create_client(GetCurrentToolFlangePosx, pre + "aux_control/get_current_tool_flange_posx",
                                             callback_group=g)
        self.create_service(Trigger, "/paving/locate_blocks",
                            lambda _, res: self.answer(self.measure, res), callback_group=g)
        self.create_service(Trigger, "/paving/inspect_rack",
                            lambda _, res: self.answer(self.inspect_rack, res), callback_group=g)
        self.busy = threading.Lock()
        self.get_logger().info("준비됨: /paving/locate_blocks, /paving/inspect_rack")

    @staticmethod
    def stamp(m): return m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
    def on_info(self, m): self.K = np.array(m.k).reshape(3, 3)
    def on_depth(self, m):
        with self.lock:
            self.depths.append(m)

    def on_color(self, m):
        with self.lock:
            if self.want <= 0 or not self.depths:
                return
            d = min(self.depths, key=lambda x: abs(self.stamp(x) - self.stamp(m)))
            if abs(self.stamp(d) - self.stamp(m)) > 0.05:
                return
            self.pairs.append((m, d))
            self.want -= 1
            if self.want == 0:
                self.ready.set()

    def call(self, client, req):
        if not client.wait_for_service(timeout_sec=2.0):
            raise RuntimeError(f"서비스 없음: {client.srv_name}")
        done = threading.Event()
        f = client.call_async(req)
        f.add_done_callback(lambda _: done.set())
        if not done.wait(3.0) or f.result() is None or not f.result().success:
            raise RuntimeError(f"서비스 실패: {client.srv_name}")
        return f.result()

    def posx(self):
        return list(self.call(self.cli_pos, GetCurrentPosx.Request()).task_pos_info[0].data)[:6]

    def answer(self, work, res):
        if not self.busy.acquire(blocking=False):
            res.success, res.message = False, "이미 측정 중"
            return res
        try:
            res.message = json.dumps(work(), ensure_ascii=False)
            res.success = True
        except RuntimeError as e:
            res.success, res.message = False, str(e)
            self.get_logger().warn(str(e))
        finally:
            with self.lock:
                self.want = 0
            self.busy.release()
        return res

    def capture(self):
        """멈춰 있는 동안 찍은 (컬러, 깊이) 목록, BASE->카메라, posx."""
        tcp = self.call(self.cli_tcp, GetCurrentTcp.Request()).info
        if tcp != self.tcp:
            raise RuntimeError(f"TCP 가 {self.tcp} 가 아님: {tcp!r} (손-눈 보정과 기준이 달라짐)")
        before = self.posx()
        # 이름이 같아도 길이가 바뀔 수 있음 (1차 280 -> 2차 228 mm)
        flange = list(self.call(self.cli_flange, GetCurrentToolFlangePosx.Request()).pos)
        offset = (np.linalg.inv(posx_to_matrix(flange)) @ posx_to_matrix(before))[:3, 3]
        if np.linalg.norm(offset - [0, 0, self.tcp_length]) > 0.5:
            raise RuntimeError(f"TCP 길이가 {self.tcp_length} mm 가 아님: 플랜지 기준 {offset.round(1).tolist()}")
        with self.lock:
            self.pairs, self.want = [], self.n_frames
            self.ready.clear()
        if not self.ready.wait(5.0):
            raise RuntimeError("카메라 영상이 들어오지 않음")
        after = self.posx()
        T0, T1 = posx_to_matrix(before), posx_to_matrix(after)
        turn = np.degrees(np.arccos(np.clip((np.trace(T0[:3, :3].T @ T1[:3, :3]) - 1) / 2, -1, 1)))
        if np.linalg.norm(T0[:3, 3] - T1[:3, 3]) > 0.5 or turn > 0.2:
            raise RuntimeError("측정 중 로봇이 움직임")
        if self.K is None:
            raise RuntimeError("camera_info 없음")
        pairs = [(self.bridge.imgmsg_to_cv2(c, "bgr8"), self.bridge.imgmsg_to_cv2(d, "passthrough"))
                 for c, d in self.pairs]
        return pairs, T1 @ self.g2c, after

    def measure(self):
        pairs, T, posx = self.capture()
        frames = []
        for bgr, dep in pairs:
            found = [locate(d, dep, self.K, T) for d in find_blocks(bgr)]
            frames.append([b for b in found if b and abs(b["length"] - self.length) < self.size_tol
                           and abs(b["width"] - self.width) < self.size_tol])
        return {"frame": "base", "tcp_posx": posx, "blocks": merge_frames(frames)}

    def inspect_rack(self):
        pairs, T, posx = self.capture()
        labs = [cv2.cvtColor(bgr, cv2.COLOR_BGR2LAB) for bgr, _ in pairs]
        slots = []
        for i, xy in enumerate(zip(self.slots_x, self.slots_y)):
            r = vote([inspect_slot(a, dep, self.K, T, xy, self.rack_z, self.layer, self.max_stack)
                      for a, (_, dep) in zip(labs, pairs)])
            slots.append({"slot": i + 1, **r})
        return {"frame": "base", "tcp_posx": posx, "slots": slots}


def main():
    rclpy.init()
    node = BlockLocator()
    ex = MultiThreadedExecutor(num_threads=4)
    ex.add_node(node)
    try:
        ex.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
