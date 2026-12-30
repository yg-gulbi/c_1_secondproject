"""받침에 걸린 스크래퍼를 카메라로 찾아 잡는다. pick_test 와 flatten 이 함께 쓴다 (docs/parts/flatten/pick-test.md).

멀리서는 깊이로 대략적인 자리만 찾는다. 손잡이 바로 위로 가서 다시 찍고, 색 영상으로 자리와 각도를 정한 뒤 곧게 내려가 잡는다.
찾지 못하거나 두 번 찾은 자리가 다르면 내려가지 않는다. 정해진 자리에서 대신 잡지 않는다.
"""
import json
import os
import time
from datetime import datetime

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image

from . import grasp
from .gap_node import STILL, picture
from .height_map import posx_to_matrix
from .height_map_node import HeightMapNode
from .stroke_node import HELD, PICK, TRAVEL, OneStroke

NOT_YET = 45.0                   # 잡는 높이에서 이만큼 위까지는 빠르게 내린다. 손가락 끝이 손잡이 윗면에 닿는 높이는 34 위
LOOSE = 2.0                      # 잡은 폭이 HELD 와 이보다 다르면 잘못 잡은 것이다
TOUCH = 15.0                     # 힘이 이만큼 넘게 변하면 닿은 것이다 (N). 2026-12-26 에 정상으로 잡을 때도 4.6~4.8 이 나와 5 에서 올림
TRIES = 3                        # 찾지 못하면 이만큼까지 찍는다 (팀 노션 03-11)


def check_speed(speed, top=10.0):
    if not np.isfinite(speed) or not 5.0 <= speed <= top:
        raise ValueError(f"descent_speed는 5.0~{top} mm/s 범위의 실수여야 함")
    return speed


class FindScraper(Node):
    log, read_pose = HeightMapNode.log, HeightMapNode.read_pose

    def __init__(self, out=None):
        super().__init__("find_scraper")
        p = lambda name, default: self.declare_parameter(name, default).value
        self.frames, self.timeout = p("frames", 10), p("timeout", 15.0)
        self.robot, self.handeye, self.pick = p("robot", "/dsr01/dsr_controller2"), p("handeye", ""), [float(v) for v in p("pick", PICK)]
        self.out = out or os.path.join(os.path.expanduser(p("out", "~/workspace/00_프로젝트/03_도구와_자료/로봇_실습/c1_logs/find_scraper")), datetime.now().strftime("%Y%m%d_%H%M%S_%f"))
        os.makedirs(self.out)
        self.log_file = open(os.path.join(self.out, "run.log"), "a", buffering=1)
        self.images, self.depths, self.stamps, self.depth_stamps, self.K = [], [], [], [], None
        self.create_subscription(CameraInfo, p("info", "/camera/color/camera_info"), lambda m: setattr(self, "K", np.array(m.k).reshape(3, 3)), qos_profile_sensor_data)
        self.topics = p("image", "/camera/color/image_raw"), p("depth", "/camera/aligned_depth_to_color/image_raw")

    def on_image(self, msg):
        if len(self.images) < self.frames:
            self.images.append(picture(msg))
            self.stamps.append(msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9)

    def on_depth(self, msg):
        if msg.encoding != "16UC1":
            raise RuntimeError(f"깊이 영상 형식 {msg.encoding} 은 쓸 수 없음")
        if len(self.depths) < self.frames:
            self.depths.append(np.frombuffer(msg.data, np.uint16).reshape(msg.height, msg.step // 2)[:, :msg.width].copy())
            self.depth_stamps.append(msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9)

    def run(self, last=True, *, sample=None):
        """지금 자세에서 찍어 스크래퍼를 찾는다. last 가 False 면 대략적인 자리만 구한다. 반환 design.md 의 잡을 자세. 찾지 못하면 found 가 False 이고 reason 에 이유가 있다."""
        out = self.out
        if sample is not None:
            out = os.path.join(self.out, f"sample_{sample}")
            os.makedirs(out)
            self.images, self.depths, self.stamps, self.depth_stamps, self.K = [], [], [], [], None
        tcp = self.read_pose()
        self.log(f"시작 영상={self.topics} 그리퍼 자세={np.round(tcp, 2).tolist()} handeye={self.handeye} pick={self.pick}")
        cameras = [self.create_subscription(Image, t, f, qos_profile_sensor_data) for t, f in zip(self.topics, (self.on_image, self.on_depth))]
        end, enough = time.monotonic() + self.timeout, lambda: min(len(self.images), len(self.depths)) >= self.frames and self.K is not None
        while time.monotonic() < end and not enough():
            rclpy.spin_once(self, timeout_sec=0.1)
        for c in cameras:
            self.destroy_subscription(c)                                 # 계산하는 동안에는 영상을 받지 않는다
        if not enough():
            raise RuntimeError(f"색 영상 {len(self.images)}/{self.frames}장, 깊이 영상 {len(self.depths)}/{self.frames}장, 카메라 정보 {'있음' if self.K is not None else '없음'}")
        end_tcp = self.read_pose()
        moved = np.linalg.norm(np.subtract(end_tcp[:3], tcp[:3]))
        if moved > STILL:
            raise RuntimeError(f"찍는 동안 그리퍼가 {moved:.2f} mm 움직임")
        np.savez_compressed(os.path.join(out, "raw.npz"), depth=np.array(self.depths), K=self.K, tcp=tcp)
        for i, image in enumerate(self.images):
            cv2.imwrite(os.path.join(out, f"color_{i}.png"), image)
        T = posx_to_matrix(tcp) @ np.load(self.handeye)
        result = {"pose": None, "approach": None, "open_width": 450, "stamp": max(self.stamps), "found": False, "reason": "", "tcp": tcp, "pick": self.pick, "handeye": self.handeye}
        if sample is not None:
            result.update(end_tcp=end_tcp, color_stamps=self.stamps, depth_stamps=self.depth_stamps)
        try:
            pose, info = grasp.find(self.images, self.depths, self.K, T, self.pick, last=last)
            result |= {"pose": pose, "approach": posx_to_matrix(pose)[:3, 2].tolist(), "found": True, "picture": os.path.join(out, "found.png")} | info
            cv2.imwrite(result["picture"], grasp.show(self.images[0], self.K, T, self.pick, info["face_at"], info.get("face_high", info["top"]), info.get("at", ())))
            self.log(f"찾음. 원래 자리에서 {np.round(info['moved_mm'], 2).tolist()} mm. 잡을 자세 {np.round(pose, 2).tolist()}. 깊이 {info['near']} -> {info['high']} -> {info['face']}점, 크기 {np.round(info['size'], 1).tolist()}, 윗면 {info['top']:.1f} mm")
            if last:
                self.log(f"색 영상 {info['used']}/{self.frames}장에서 윗면을 찾음. {info['turned_deg']:+.2f}도 돌아감, 사진마다 차이 {np.round(info['spread'], 2).tolist()} (mm, mm, 도), 깊이와의 차이 {info['apart_mm']:.1f} mm, 어긋남 {info['miss_px']:.2f} 화소")
        except ValueError as e:
            result["reason"] = str(e)
            self.log(f"찾지 못함. {e}")
        with open(os.path.join(out, "grasp.json"), "w") as f:
            json.dump(result, f, ensure_ascii=False, indent=1)
        return result


class CameraPick(OneStroke):
    def search(self, name, last=True):
        """지금 자리에서 찍어 잡을 자세를 구한다. 못 찾으면 TRIES 번까지 찍는다. 다른 방법으로 찾게 바꿀 때 여기만 바꾼다."""
        for k in range(1, TRIES + 1):
            node = FindScraper(os.path.join(self.out, name if k == 1 else f"{name}_{k}"))
            self.aim(node)
            try:
                got = node.run(last)
            finally:
                node.destroy_node()
            if got["found"]:
                break
        return got

    def above(self, spot, name):
        """spot 의 바로 위로 가서 다시 찾는다. 못 찾거나 spot 과 APART 넘게 다르면 내려가지 않고 RuntimeError."""
        self.stage = "바로 위로"
        self.go([*spot[:2], TRAVEL, *spot[3:]])
        time.sleep(0.5)
        near = self.search(name)
        apart = np.hypot(*np.subtract(near["pose"][:2], spot[:2])) if near["found"] else np.inf
        if apart > grasp.APART:
            raise RuntimeError("잡지 않고 멈춤. " + (f"두 번 찾은 자리가 {apart:.1f} mm 다름" if near["found"] else near["reason"]))
        return near

    def descend(self, pose, speed, rest, *, vertical_from=None):
        """마지막 45 mm. 속도를 비교할 때도 기존 가속도와 힘 정지 기준을 유지한다."""
        return self.move(pose, speed, rest, stop=TOUCH, accel=20.0, vertical_from=vertical_from)

    def grab(self, pose, *, descent_speed=10.0, lift_speed=10.0):
        """pose 로 곧게 내려가 잡고 3 cm 들어 올린다. 반환 (잡은 폭, 들어 올린 뒤의 폭)."""
        self.stage, self.pick_pose = "잡기", list(pose)
        self.grip("450")
        self.go(self.dock(70))
        self.move(self.dock(NOT_YET), 50)
        self.descend(self.dock(0), descent_speed, self.still())
        width = self.grip("c")
        if abs(width - HELD) > LOOSE:
            raise RuntimeError(f"스크래퍼를 제대로 잡지 못해 들어 올리지 않음: 폭 {width:.1f} mm (정상 {HELD})")
        self.move(self.dock(30), lift_speed)
        self.still()                                                      # 그리퍼 신호를 새로 받는다
        if abs(self.width - HELD) > LOOSE:
            raise RuntimeError(f"들어 올리는 동안 놓침: 폭 {self.width:.1f} mm")
        return width, self.width
