"""지금 자세에서 찍어 쥔 날과 벽의 간격을 잰다. 로봇을 움직이지 않는다.

ros2 run paving_flatten measure_gap --ros-args -p area:=lower -p bed:=bed.json -p handeye:=T_gripper2camera.npy [-p plan:="[u, v, yaw]"]
스크래퍼를 쥐고 날끝이 벽보다 약 13 mm 위에 있을 때 쓴다. plan 을 주면 그 자리로 가는 데 필요한 이동량도 보여 준다.
무선으로 연결된 PC 에서는 image:=/camera/color/image_raw/compressed 를 준다. 원본 영상은 초당 약 80 MB 라 팀 네트워크가 막힌다.
"""
import json
import os
import time
from datetime import datetime

import cv2
import numpy as np
import rclpy
from ament_index_python.packages import get_package_share_directory
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, CompressedImage, Image

from . import blade, rim, site as sites, walkway
from .height_map import posx_to_matrix
from .height_map_node import HeightMapNode

STILL = 0.1                                                              # 찍는 동안 그리퍼가 이보다 많이 움직이면 쓰지 않는다 (mm)
SAME = 0.5                                                               # 앞에서 벽을 쟀을 때와 지금 보이는 옆벽 경계선이 이 안에서 같아야 앞의 자리를 쓴다 (mm)
WALLS = ("로봇 쪽", "먼 쪽", "-Y 쪽", "+Y 쪽")


class WallNotFound(ValueError):
    """날 각도나 카메라 오류와 구별해야 하는 벽 인식 실패."""


class ImageUnavailable(RuntimeError):
    """간격을 잴 색 영상을 받지 못함. 로봇 자세 조회 실패와 구분한다."""


def picture(msg):
    """색 영상 메시지 -> BGR 배열."""
    if isinstance(msg, CompressedImage):
        return cv2.imdecode(np.frombuffer(msg.data, np.uint8), cv2.IMREAD_COLOR)
    if msg.encoding not in ("rgb8", "bgr8"):
        raise ImageUnavailable(f"색 영상 형식 {msg.encoding} 은 쓸 수 없음")
    a = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)[:, :msg.width * 3].reshape(msg.height, msg.width, 3)
    return a[..., ::-1].copy() if msg.encoding == "rgb8" else a.copy()


def sides(image, K, T, area, hide):
    """옆벽 두 개의 경계선이 area 에서 안쪽으로 들어온 거리 (-Y, +Y). 4 mm 구간 12개 이상, 보이는 구간의 절반 이상에서 0.5 mm 안으로 이어지지 않으면 nan."""
    out = []
    for side in (0, 1):
        at, seen = rim._profiles(image, K, T, area, 1, side, hide)
        mid = np.median(at[:, 1]) if len(at) else np.nan
        out.append(mid if (np.abs(at[:, 1] - mid) <= 0.5).sum() >= max(12, seen / 2) else np.nan)
    return np.array(out)


def again(image, K, T, last, hide):
    """돌기가 모자랄 때 조금 전에 잰 벽의 자리 last (구역, 기록, 경계선) 를 다시 쓴다. 지금 보이는 옆벽 경계선이 그때와 같지 않으면 ValueError.

    2026-12-28 실기 사진: 이어서 잰 35쌍의 벽 자리는 0.12 mm 안에서 같았고, 돌기가 모자란 8장 모두 +Y 경계선이 보였다.
    """
    off = np.abs(sides(image, K, T, last[0], hide) - last[2])
    if np.isnan(off).all():
        raise ValueError("앞에서 잰 벽과 견줄 옆벽 경계선도 보이지 않음")
    if np.nanmax(off) > SAME:
        raise ValueError(f"옆벽 경계선이 앞에서 쟀을 때와 {np.nanmax(off):.2f} mm 다름 ({SAME} mm 까지)")
    return last[0], float(np.nanmax(off))


class GapNode(Node):
    log, read_pose = HeightMapNode.log, HeightMapNode.read_pose

    def __init__(self, out=None):
        super().__init__("measure_gap")
        p = lambda name, default: self.declare_parameter(name, default).value
        self.frames, self.timeout = p("frames", 5), p("timeout", 15.0)
        self.robot, self.handeye = p("robot", "/dsr01/dsr_controller2"), p("handeye", "")
        self.site = p("site", "") or os.path.join(get_package_share_directory("paving_flatten"), "config", "site.json")
        self.area_name, self.bed, self.plan = p("area", "upper"), p("bed", ""), list(p("plan", [0.0] * 3))
        self.out = out or os.path.join(os.path.expanduser(p("out", "~/workspace/00_프로젝트/03_도구와_자료/로봇_실습/c1_logs/measure_gap")), datetime.now().strftime("%Y%m%d_%H%M%S_%f"))
        os.makedirs(self.out)
        self.log_file = open(os.path.join(self.out, "run.log"), "a", buffering=1)
        self.images, self.stamps, self.K = [], [], None
        self.topic = p("image", "/camera/color/image_raw")
        self.create_subscription(CameraInfo, p("info", "/camera/color/camera_info"), lambda m: setattr(self, "K", np.array(m.k).reshape(3, 3)), qos_profile_sensor_data)

    def on_image(self, msg):
        if len(self.images) < self.frames:
            self.images.append(picture(msg))
            self.stamps.append(msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec)

    def run(self, area=None, plan=None, held=True, *, wall_edges=False, last=None):
        """반환: 기록 (gap.json 과 같음). 찾은 인도와 날끝은 found, tip 에 남긴다. area: 인도의 대략적인 자리(없으면 site 와 bed 에서 읽음). held 가 False 면 날은 찾지 않는다.

        last: 같은 쓸기에서 조금 전에 잰 node.last. 돌기가 모자라면 그때의 벽 (again), 날을 재지 못하면 그때의 날끝을 쓴다. 무엇을 다시 썼는지는 reused. wall_edges 에서는 쓰지 않는다.
        """
        H, plan = np.load(self.handeye), self.plan if plan is None else plan
        if wall_edges and area is None:
            raise ValueError("경계선 측정에는 이번 정지 지도가 필요함")
        if area is None:
            area = sites.load(self.site, self.area_name)
            if self.bed:
                with open(self.bed) as f:
                    area = sites.register(area, json.load(f))
        tcp = self.read_pose()
        self.log(f"시작 영상={self.topic} 그리퍼 자세={np.round(tcp, 2).tolist()} handeye={self.handeye} 구역={area}")
        kind = CompressedImage if self.topic.endswith("/compressed") else Image
        camera, end = self.create_subscription(kind, self.topic, self.on_image, qos_profile_sensor_data), time.monotonic() + self.timeout
        while time.monotonic() < end and (len(self.images) < self.frames or self.K is None):
            rclpy.spin_once(self, timeout_sec=0.1)
        self.destroy_subscription(camera)                                # 계산하는 동안에는 영상을 받지 않는다
        after = self.read_pose()
        moved = np.linalg.norm(np.subtract(after[:3], tcp[:3]))
        # 첫 장의 인식이 실패해도 이번 묶음의 원본과 투영 조건을 모두 남긴다.
        for i, image in enumerate(self.images):
            if not cv2.imwrite(os.path.join(self.out, f"color_{i}.png"), image):
                self.log(f"원본 color_{i}.png 저장 실패")
        with open(os.path.join(self.out, "capture.json"), "w") as f:
            json.dump(dict(tcp=tcp, after=after, stamp_ns=self.stamps, handeye=H.tolist(),
                           K=None if self.K is None else self.K.tolist(), area=vars(area),
                           wall_edges=wall_edges), f, ensure_ascii=False, indent=1)
        if not np.isfinite(moved) or moved > STILL:
            raise RuntimeError(f"찍는 동안 그리퍼가 {moved:.2f} mm 움직임")
        if len(self.images) < self.frames or self.K is None:
            raise ImageUnavailable(f"색 영상 {len(self.images)}/{self.frames}장, 카메라 정보 {'있음' if self.K is not None else '없음'}")
        pose, each = posx_to_matrix(tcp), []
        hide = blade.cover(self.K, H) if held else None
        detect = rim.find if wall_edges else walkway.find
        self.last, self.reused = last, set()
        for i, image in enumerate(self.images):
            try:
                found, wall = detect(image, self.K, pose @ H, area, hide=hide)
                side = None if wall_edges else sides(image, self.K, pose @ H, found, hide)
            except ValueError as e:
                if last is None or not isinstance(e, walkway.Few):
                    self.log(f"{i + 1}장 벽 측정 실패 {e}")
                    raise WallNotFound(str(e)) from e
                try:
                    (found, off), wall, side = again(image, self.K, pose @ H, last, hide), last[1], last[2]
                except ValueError as bad:
                    self.log(f"{i + 1}장 벽 측정 실패 {bad}")
                    raise WallNotFound(str(bad)) from bad
                self.reused.add("벽")
                self.log(f"{i + 1}장: {e}. 조금 전에 잰 벽의 자리를 씀 (옆벽 경계선 차이 {off:.2f} mm)")
            detail = (f"경계 구간 {wall['support']}/{wall['visible']} 잔차 {wall['residual_mm']:.2f} mm" if wall_edges else
                      f"돌기 {wall['studs']}/{wall['seen']} 어긋남 {wall['miss']:.2f} mm")
            self.log(f"{i + 1}장: 인도 가운데 {np.round(found.center, 2).tolist()} 각도 {found.yaw:.2f}도, {detail}")
            if not held:
                each.append((np.array([*found.center, found.yaw]), found, None, wall, None))
                continue
            try:
                tip, edge = blade.find(image, self.K, H)
            except ValueError as e:
                if last is None:
                    raise
                tip, edge = last[3:]                                     # 공중에서 몇 초 사이에는 쥔 자리가 바뀌지 않는다
                self.reused.add("날")
                self.log(f"{i + 1}장: {e}. 조금 전에 잰 날끝을 씀")
            if not wall_edges:
                self.last = found, wall, side, tip, edge
            each.append((blade.gaps(tip, pose, found), found, tip, wall, edge))
            self.log(f"{i + 1}장: 간격 {np.round(each[-1][0], 2).tolist()} 날끝 {np.round(tip, 2).tolist()} 어긋남 {edge['miss_px']:.2f} 화소")
        gap, spread = np.median([e[0] for e in each], 0), np.ptp([e[0] for e in each], 0)
        self.tips = np.array([e[2] for e in each]) if held else None
        self.areas = [e[1] for e in each]
        selected = int(np.argmin([np.abs(e[0] - gap).max() for e in each]))
        _, found, tip, wall, edge = each[selected]
        self.found, self.tip = found, tip
        result = {"picture": os.path.join(self.out, "gap.png"), "spread_mm": spread.tolist(), "tcp": tcp, "K": self.K.tolist(), "handeye": self.handeye, "center": found.center, "yaw": found.yaw}
        if wall_edges:
            result.update(rim=wall, selected=selected, measurements=[
                dict(rim=w, center=a.center, yaw=a.yaw, tip=None if t is None else t.tolist())
                for _, a, t, w, _ in each])
        else:
            result.update(studs=[wall["studs"], wall["seen"]], walls=wall["walls"], stud_miss_mm=wall["miss"])
        if held:
            result |= {"gap_mm": dict(zip(WALLS, gap.tolist())), "tip": tip.tolist(), "blade_miss_px": edge["miss_px"]}
        if held and any(plan):
            new = blade.aim(tip, pose, found, plan[:2], plan[2])
            turn = np.degrees(np.arctan2(*(new[:2, :2] @ pose[:2, :2].T)[[1, 0], [0, 0]]))
            result |= {"plan": list(plan), "move_mm": (new[:2, 3] - pose[:2, 3]).tolist(), "turn_deg": float(turn)}
            self.log(f"계획한 자리까지 BASE X {result['move_mm'][0]:+.2f}, Y {result['move_mm'][1]:+.2f} mm, 회전 {turn:+.2f}도")
        with open(os.path.join(self.out, "gap.json"), "w") as f:
            json.dump(result, f, ensure_ascii=False, indent=1)
        cv2.imwrite(result["picture"], blade.show(self.images[selected], self.K, H, pose, found, tip, edge))
        if held:
            self.log("그대로 내렸을 때 벽과의 간격 " + ", ".join(f"{n} {g:.2f}" for n, g in zip(WALLS, gap)) + f" mm ({self.frames}장 사이 차이 최대 {spread.max():.2f}) 저장={self.out}")
        return result


def main():
    rclpy.init()
    node = GapNode()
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
