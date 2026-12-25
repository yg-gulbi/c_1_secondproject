"""받침에 걸린 스크래퍼를 카메라로 찾아 잡고, 3 cm 들어 올려 확인한 뒤 돌려놓는다 (docs/parts/flatten/pick-test.md).

ros2 run paving_flatten pick_test --ros-args -p handeye:=T_gripper2camera.npy -p pick:="[573.4, -222.3, 55.92, 170.6, 179.02, 82.32]"
로봇과 카메라가 연결된 PC 의 터미널에서 실행한다. y 라고 답해야만 움직인다.
찾기만 하고 로봇을 움직이지 않으려면 pick_test 대신 find_scraper 를 실행한다. 파라미터는 같다.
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

from . import grasp, stroke_node
from .gap_node import STILL, picture
from .height_map import posx_to_matrix
from .height_map_node import HeightMapNode
from .lower_node import TOUCH, LowerTest
from .stroke_node import HELD, PICK, TRAVEL, OneStroke

NOT_YET = 45.0                   # 잡는 높이에서 이만큼 위까지는 빠르게 내린다. 손가락 끝이 손잡이 윗면에 닿는 높이는 34 위
LOOSE = 2.0                      # 잡은 폭이 HELD 와 이보다 다르면 잘못 잡은 것이다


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
        self.images, self.depths, self.stamps, self.K = [], [], [], None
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

    def run(self, last=True):
        """지금 자세에서 찍어 스크래퍼를 찾는다. last 가 False 면 대략적인 자리만 구한다. 반환 design.md 의 잡을 자세. 찾지 못하면 found 가 False 이고 reason 에 이유가 있다."""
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
        moved = np.linalg.norm(np.subtract(self.read_pose()[:3], tcp[:3]))
        if moved > STILL:
            raise RuntimeError(f"찍는 동안 그리퍼가 {moved:.2f} mm 움직임")
        np.savez_compressed(os.path.join(self.out, "raw.npz"), depth=np.array(self.depths), K=self.K, tcp=tcp)
        for i, image in enumerate(self.images):
            cv2.imwrite(os.path.join(self.out, f"color_{i}.png"), image)
        T = posx_to_matrix(tcp) @ np.load(self.handeye)
        result = {"pose": None, "approach": None, "open_width": 450, "stamp": max(self.stamps), "found": False, "reason": "", "tcp": tcp, "pick": self.pick, "handeye": self.handeye}
        try:
            pose, info = grasp.find(self.images, self.depths, self.K, T, self.pick, last=last)
            result |= {"pose": pose, "approach": posx_to_matrix(pose)[:3, 2].tolist(), "found": True, "picture": os.path.join(self.out, "found.png")} | info
            cv2.imwrite(result["picture"], grasp.show(self.images[0], self.K, T, self.pick, info["face_at"], info.get("face_high", info["top"]), info.get("at", ())))
            self.log(f"찾음. 원래 자리에서 {np.round(info['moved_mm'], 2).tolist()} mm. 잡을 자세 {np.round(pose, 2).tolist()}. 깊이 {info['near']} -> {info['high']} -> {info['face']}점, 크기 {np.round(info['size'], 1).tolist()}, 윗면 {info['top']:.1f} mm")
            if last:
                self.log(f"색 영상 {info['used']}/{self.frames}장에서 윗면을 찾음. {info['turned_deg']:+.2f}도 돌아감, 사진마다 차이 {np.round(info['spread'], 2).tolist()} (mm, mm, 도), 깊이와의 차이 {info['apart_mm']:.1f} mm, 어긋남 {info['miss_px']:.2f} 화소")
        except ValueError as e:
            result["reason"] = str(e)
            self.log(f"찾지 못함. {e}")
        with open(os.path.join(self.out, "grasp.json"), "w") as f:
            json.dump(result, f, ensure_ascii=False, indent=1)
        return result


class PickTest(OneStroke):
    answer, agree = LowerTest.answer, LowerTest.agree

    def __init__(self):
        super().__init__("pick_test")

    def look(self, name, last=True):
        """잡을 자세를 구한다. 다른 방법으로 찾게 바꿀 때 여기만 바꾼다."""
        node = FindScraper(os.path.join(self.out, name))
        try:
            return node.run(last)
        finally:
            node.destroy_node()

    def grab(self, pose):
        """pose 로 곧게 내려가 잡고 3 cm 들어 올린다. 반환 (잡은 폭, 들어 올린 뒤의 폭)."""
        self.stage, self.pick_pose = "잡기", list(pose)
        self.grip("450")
        self.go(self.dock(70))
        self.move(self.dock(NOT_YET), 50)
        self.move(self.dock(0), 10, self.still(), stop=TOUCH)
        width = self.grip("c")
        if abs(width - HELD) > LOOSE:
            raise RuntimeError(f"스크래퍼를 제대로 잡지 못해 들어 올리지 않음: 폭 {width:.1f} mm (정상 {HELD})")
        self.move(self.dock(30), 10)
        self.still()                                                      # 그리퍼 신호를 새로 받는다
        if abs(self.width - HELD) > LOOSE:
            raise RuntimeError(f"들어 올리는 동안 놓침: 폭 {self.width:.1f} mm")
        return width, self.width

    def run(self):
        view = self.check()
        first = self.look("far", last=False)
        if not first["found"]:
            raise RuntimeError(f"스크래퍼를 찾지 못해 움직이지 않음. {first['reason']}")
        if not self.agree(f"file://{first['picture']} 에서 초록 네모가 손잡이에 걸쳐 있으면 바로 위로 감 (5 mm 쯤 어긋나 보일 수 있음). 비상정지에 손을 둘 것"):
            return self.log("작업자가 승인하지 않음. 로봇은 움직이지 않음")
        self.stage = "바로 위로"
        self.go([*first["pose"][:2], TRAVEL, *first["pose"][3:]])
        time.sleep(0.5)
        near = self.look("near")
        apart = np.hypot(*np.subtract(near["pose"][:2], first["pose"][:2])) if near["found"] else np.inf
        if apart > grasp.APART:
            raise RuntimeError("잡지 않고 멈춤. " + (f"두 번 찾은 자리가 {apart:.1f} mm 다름" if near["found"] else near["reason"]))
        if not self.agree(f"file://{near['picture']} 에서 초록 네모가 손잡이 윗면의 네 변에 맞으면 내려가 잡음. 원래 자리에서 {np.round(near['moved_mm'], 1).tolist()} mm, {near['turned_deg']:+.1f}도"):
            return self.log("작업자가 승인하지 않음. 스크래퍼 위에 멈춰 있음")
        width, lifted = self.grab(near["pose"])
        with open(os.path.join(self.out, "result.json"), "w") as f:
            json.dump({"far": first, "near": near, "width": width, "width_lifted": lifted}, f, ensure_ascii=False, indent=1)
        self.log(f"잡기 통과. 폭 {width:.1f} mm, 들어 올린 뒤 {lifted:.1f} mm")
        if not self.agree("스크래퍼를 받침에 돌려놓음"):
            return self.log("스크래퍼를 쥔 채 끝냄")
        self.put()
        self.stage = "복귀"
        self.go(view)


def main():
    return stroke_node.main(PickTest)


def look():
    """로봇을 움직이지 않고 한 번 찾는다."""
    rclpy.init()
    node, code = FindScraper(), 1
    try:
        code = 0 if node.run()["found"] else 1
    except Exception as e:
        node.log(f"오류 {type(e).__name__}: {e}")
    finally:
        node.log(f"종료 code={code} 저장={node.out}")
        node.destroy_node()
        rclpy.try_shutdown()
    return code
