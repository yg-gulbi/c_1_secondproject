"""이동 중 관측과 선계획. 여기서 만든 지도와 후보는 로봇 명령으로 사용할 수 없다."""
import json
import threading
import time
from collections import deque
from itertools import product
from pathlib import Path

import numpy as np

from . import planner, sand_sim as sim
from .evaluate import WALLS
from .height_map import posx_to_matrix
from .moving_map import pose_at, TTL


def covers(area, tcp, handeye, camera):
    """들어 올린 자리에서 바닥과 벽까지 색 카메라 안에 있는지 보수적으로 예측한다.

    이것은 촬영 시도 조건이다. 실제 깊이 지도의 유효성·시각·벽은 촬영 후 따로 확인한다.
    """
    if camera is None:
        return False
    from . import blade
    K, (h, w) = camera
    box = np.array(list(product((-12, area.length + 12), (-12, area.width + 12), (0, 45))), float)
    box[:, :2] = area.to_base(box[:, :2])
    T = posx_to_matrix(tcp) @ handeye
    uvz = (box - T[:3, 3]) @ T[:3, :3] @ K.T
    if not np.isfinite(uvz).all() or np.min(uvz[:, 2]) <= 250:
        return False
    x, y = (uvz[:, :2] / uvz[:, 2:]).T
    left, top, right = blade.cover(K, handeye)
    clear = x.max() < left or x.min() > right or y.max() < top
    return bool(clear and x.min() >= 0 and x.max() < w and y.min() >= 0 and y.max() < h)


def full_measurement(info, last, stopped):
    """새 정지 촬영으로 전 구역과 벽을 확인해야 VIEW 촬영을 생략할 수 있다."""
    start, end = info["stamp"]
    return (info["valid"] and info["plan_ready"] and info["placed_by"] == "bed"
            and info["T_color_cloud_from"] == "카메라 공장 보정값"
            and info["cloud_frame"] == last[0]["cloud_frame"]
            and np.isfinite([start, end]).all() and start < end
            and start - last[0]["stamp"][1] >= stopped - last[1]
            and info["known"] == 1 and info["occluded"] == 0 and info["missing"] == 0
            and np.shape(info["bed_faces"]) == (3, 2) and np.shape(info["bed_shift"]) == (3,)
            and np.isfinite(info["bed_faces"]).all() and np.max(np.abs(info["bed_shift"])) <= 1.5)


def match(prediction, measured, old_dig, new_dig):
    """셀 평균 오차와 블록 단위 편차 모두 실기 평탄도 허용치 안이고 파임 변화가 한 보정 단위 이내."""
    if np.shape(prediction) != sim.SHAPE or np.shape(measured) != sim.SHAPE:
        return False
    error = prediction - measured
    return (np.isfinite(error).all() and abs(new_dig - old_dig) <= 0.5
            and np.mean(np.abs(error)) <= planner.LIMIT and planner.score(error)[1] <= planner.LIMIT)


def validated_action(act):
    a = np.asarray(act, float)
    if a.shape != (8,) or not np.isfinite(a).all():
        raise ValueError("후보 좌표 오류")
    if abs(a[4]) > 90 or abs(a[7]) > 3 or a[5:7].min() < 17 or a[5:7].max() > 45:
        raise ValueError("후보의 방향·기울기·높이 범위 오류")
    end = np.asarray(sim.SHAPE) * sim.CELL
    if (a[:4] < 0).any() or (a[:4].reshape(2, 2) > end).any():
        raise ValueError("구역 밖의 후보")
    return a


class LiveSweep:
    """쓸기 한 번의 작업만 소유한다. 이동 스레드에서는 시각과 자세를 덧붙이기만 한다."""

    def __init__(self, accelerator, out, step, area, info, z, act, p, topic, plan):
        self.accelerator, self.step, self.area, self.info = accelerator, step, area, info
        self.z, self.act, self.p, self.topic, self.plan = z, act, p, topic, plan
        self.folder = Path(out) / f"live_{step}"
        self.history = deque(maxlen=128)
        self.stop = threading.Event()
        self.observed = threading.Event()
        self.messages = deque()
        self.frames = 0
        self.partial = self.proposal = None
        self.camera_thread = None

    def start(self):
        self.folder.mkdir()
        if self.plan:
            threading.Thread(target=self._preview, daemon=True).start()
        if self.info["T_color_cloud_from"] == "카메라 공장 보정값":
            self.camera_thread = threading.Thread(target=self._camera, daemon=True)
            self.camera_thread.start()
        else:
            self.messages.append("공장 보정값이 없어 이동 촬영 생략")

    def close(self):
        self.stop.set()
        if self.camera_thread is not None and self.camera_thread.is_alive():
            self.camera_thread.join(timeout=1)

    def _preview(self):
        try:
            # 실제로 명령한 양 끝점은 벽 보정 때문에 plan 파일의 위치와 다를 수 있다.
            predicted = sim.Bed(self.z, WALLS, self.p).push(self.act).z
            self._rank(predicted, 0)
            # 날이 지난 곳만 최신 관측으로 덮는다. 관측하지 못한 곳은 예측값으로 구별해 둔다.
            while not self.stop.is_set():
                if not self.observed.wait(0.1):
                    continue
                stamp, grid, mask = self.partial
                self.observed.clear()
                if 0 <= time.time() - stamp <= TTL:
                    self._rank(np.where(mask, grid, predicted), int(mask.sum()))
                    break
        except Exception as e:
            self.messages.append(f"선계획 실패, 실측에서 재계획: {e}")

    def _rank(self, grid, count):
        start = time.monotonic()
        result = self.accelerator.call("preview", grid, self.step, self.p)
        elapsed = time.monotonic() - start
        with (self.folder / "candidates.jsonl").open("a") as f:
            print(json.dumps(dict(result, seconds=elapsed, observed=count)), file=f)
        np.save(self.folder / f"input_{count}.npy", grid)
        self.proposal = (grid, result)

    def candidates(self, n, z, p, log):
        while self.messages:
            log(self.messages.popleft())
        ready = self.proposal
        if n != self.step or ready is None:
            return {}
        grid, result = ready
        if not match(grid, z, self.p.dig, p.dig):
            log("선계획과 실측 지도 또는 파임 깊이가 달라 후보 폐기")
            return {}
        try:
            options = {i: validated_action(result["acts"][i]) for i in result["order"]
                       if type(i) is int and 0 <= i < 4 and np.isfinite(result["scores"][i])}
        except (ValueError, TypeError, KeyError, IndexError):
            return {}
        log(f"선계획 후보 {list(options)}. 최신 정지 지도로 재검사")
        return options

    def _camera(self):
        # 로봇의 서비스 응답·힘 감시와 다른 executor로 최신 한 장만 받는다.
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.node import Node
        from rclpy.qos import QoSProfile, ReliabilityPolicy
        from sensor_msgs.msg import PointCloud2
        from sensor_msgs_py import point_cloud2
        from numpy.lib.recfunctions import structured_to_unstructured

        executor, node = SingleThreadedExecutor(), None
        try:
            H = np.load(self.info["handeye"]) @ np.array(self.info["T_color_cloud"])
            latest = deque(maxlen=1)
            node = Node("flatten_motion_map", use_global_arguments=False, start_parameter_services=False)
            node.create_subscription(PointCloud2, self.topic, lambda msg: latest.append(msg),
                                     QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
            executor.add_node(node)
            while not self.stop.is_set():
                executor.spin_once(timeout_sec=0.1)
                if not latest:
                    continue
                msg = latest.pop()
                stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
                if msg.header.frame_id != self.info["cloud_frame"] or not 0 <= time.time() - stamp <= TTL:
                    continue
                # 서비스 응답이 아직 촬영 시각을 따라잡지 못했으면 다음 자세까지 기다린다.
                while not self.history or self.history[-1][0] < stamp:
                    if self.stop.wait(0.01) or time.time() - stamp > TTL:
                        break
                pose = pose_at(self.history.copy(), stamp)
                if pose is None or self.stop.is_set():
                    continue
                points = structured_to_unstructured(point_cloud2.read_points(msg, ("x", "y", "z")))
                self.update(points.astype(np.float32, copy=False) * 1000., pose @ H, stamp, pose)
                self.stop.wait(0.15)
        except Exception as e:
            self.messages.append(f"이동 지도 수집 중단: {e}")
        finally:
            executor.shutdown()
            if node is not None:
                node.destroy_node()

    def update(self, points, transform, stamp, pose):
        grid = self.accelerator.call("map", self.step, self.area, self.info["z_max"], points, transform, stamp, timeout=5)
        self.frames += 1
        # 날과 함께 움직이는 자갈을 제외하기 위해 지나온 쪽으로 날 폭의 절반을 더 뺀다.
        here = self.area.to_local(pose[None, :3, 3])[0, :2]
        direction = self.act[2:4] - self.act[:2]
        distance = np.linalg.norm(direction)
        u, v = (np.indices(sim.SHAPE) + 0.5) * sim.CELL
        behind = (here[0] - u) * direction[0] + (here[1] - v) * direction[1]
        mask = np.isfinite(grid) & (behind > distance * self.p.blade / 2)
        if mask.any() and (here - self.act[:2]) @ direction > distance ** 2 * 0.6:
            self.partial = stamp, grid, mask
            self.observed.set()
        # 디스크 사용량을 줄이기 위해 구역 안쪽의 원본 깊이 점만 함께 기록한다.
        xyz = points[np.isfinite(points).all(axis=1) & (points[:, 2] > 0)]
        local = self.area.to_local(xyz @ transform[:3, :3].T + transform[:3, 3])
        keep = ((local[:, :2] >= 0) & (local[:, :2] < [self.area.length, self.area.width])).all(1)
        np.savez(self.folder / f"cloud_{self.frames:04d}.npz", points=xyz[keep], stamp=stamp,
                 T_base_cloud=transform, z=grid, behind=mask)
