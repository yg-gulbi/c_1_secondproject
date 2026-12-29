"""학습한 정책이 고른 쓸기를 평평해질 때까지 이어서 쓴다. 이동과 반납은 one_stroke 와 같다.

찍기 → 평평하면 끝 → 정책이 쓸기 하나를 고름 → 많이 밀면 날끝을 올림 → 벽 간격을 재고 맞추기 → 쓸기 → 찍는 자리로 가서 다시 찍기 → 되풀이
한 번 쓸 때마다 자갈이 날끝보다 얼마나 더 파였는지 재서 다음 쓸기의 높이에 쓴다. 쥔 날이 손 안에서 돌아가도 다시 쥐지 않고, 잰 날끝 자리와 각도로 맞춘 뒤 벽 간격을 본다.
쥔 날의 기울기는 사진마다 흔들려 읽히므로 정확히 맞히려 하지 않는다. 가운데 값으로 맞추고, 벽 간격은 사진들 중 가장 좁은 값으로 본다.
스크래퍼는 첫 쓸기 전에 한 번 집고, 쥔 채로 찍고 판정하다가 다 끝나면 반납한다. 찍는 자리에서 쥔 스크래퍼는 화면 아래쪽에만 보여 인도를 가리지 않는다.
날을 내리기 전에 카메라로 벽과의 간격을 잰다. 벽에 바짝 붙은 쓸기는 안쪽으로 옮기고, 그래도 할 수 없으면 날을 내리지 않고 다른 쓸기를 고른다.
ros2 run paving_flatten flatten --ros-args -p area:=lower -p bed:=bed.json -p handeye:=T_gripper2camera.npy -p policy:=ppo.pt -p python:=PyTorch가_있는_python3 [-p go:=true]

go 를 주지 않으면 첫 쓸기만 골라 저장하고 로봇을 움직이지 않는다.
go:=true 여도 쓸 때마다 이 터미널에서 y 를 눌러야 움직인다. 한 번의 승인은 쓸기 하나에만 쓴다.
go:=true each:=false 면 묻지 않고 평평해질 때까지 이어서 쓴다 (2026-12-24 사용자 결정). 비상정지에 손을 두고 실행할 것.
find:=true 면 스크래퍼를 카메라로 찾아 잡는다 (camera_pick.py). 주지 않으면 one_stroke 처럼 정해진 자리 pick 에서 잡는다. each:=true 면 내려가기 전에 한 번 더 묻는다.
스크래퍼를 쥔 채 멈췄으면 held:=true 를 더해 이어서 한다. 집지 않고 시작하고, 끝나면 반납한다. 카메라로 잡았으면 run.log 의 잡을 자세를 pick 에 준다.
find:=true일 때 descent_speed는 잡기의 마지막 45 mm 하강 속도다 (실수 5.0~10.0 mm/s, 기본 10.0).
batch:=3 이면 한 번 찍은 지도로 쓸기 3번을 시뮬레이션 안에서 이어 골라, 다시 찍지 않고 3번 쓴 뒤 찍는다 (2026-12-29 사용자 결정). 기본 1 은 쓸 때마다 찍는다. wall_edges, absolute 와는 함께 쓰지 않는다.
max_strokes는 쓸기 횟수의 상한이다 (정수 1~15, 기본 15). 마지막 쓸기 뒤에도 다시 촬영하고 반납한다.
pipeline:=true 면 동작 전 상주 정책을 준비하고 쓸면서 다음 후보를 고른다. 들고 멈춘 곳에서 전 구역이 보이면 그 자리에서 다시 측정한다.
wall_edges:=true 면 이번 정지 지도와 색 영상의 양옆 경계선으로 간격을 잰다. 측정 실패 때는 다른 각도로 돌지 않는다.
absolute:=true 면 측정한 중심선에 맞춰 지도를 만들고 BASE 두 자세를 고정한다. 한 곳에서 양 끝 간격을 확인하고 쓴 뒤 VIEW로 돌아온다.
view:="[관절 각도 6개]" 를 주면 go:=true 일 때 먼저 곧게 위로 올라간 뒤 그 자리(찍는 자리)로 간다. 주지 않으면 찍는 자리에서 시작해야 한다.

그 자리에 멈추는 때 (스크래퍼를 쥔 채): 힘이 한도를 넘음, 로봇이 도착하지 못함, 스크래퍼를 찾거나 잡지 못함, 로봇이나 그리퍼가 대답하지 않음.
스크래퍼를 반납하고 끝내는 때: 평평함, 15번을 다 씀, 60초 동안 지도를 쓸 수 없음, 고른 쓸기 네 개를 모두 할 수 없음.
인도 위에 손이나 물건이 있으면 치워질 때까지 기다리고, 치워진 뒤 5초 동안 그대로면 이어서 한다.
나머지(벽이 옮겨져 찍힘, 벽 위에 자갈이 쌓임, 나아지지 않음, 그림이나 비교를 저장하지 못함)는 기록만 하고 이어서 쓴다 (2026-12-24 사용자 결정).
"""
import json
import os
import subprocess
import sys
import time
from dataclasses import replace

import numpy as np
from scipy import ndimage
from scipy.stats import binned_statistic_2d

from dsr_msgs2 import srv

from . import bed_reference, blade, gripper, height_map as hmap, lookahead, planner, rim, sand_sim as sim, stroke_node
from .accelerator import Accelerator
from .camera_pick import CameraPick, check_speed
from .choose import cut_depth, gentle
from .evaluate import WALLS
from .gap_node import GapNode, ImageUnavailable, WallNotFound
from .height_map import posx_to_matrix, transform
from .records import Records

LAST = 15                        # 쓸기 횟수의 한도. 학습과 같음
CLEAR = 2.4                      # 계획에서 날과 벽 사이 (mm). 폭 80 mm 인도에 날 75 mm 를 똑바로 두면 양쪽에 2.5 mm 남는다 (2026-12-24 사용자 결정)
NEAR, ROOM = 1.0, 2.0            # 내리기 전에 잰 간격이 NEAR 보다 좁으면 내리지 않는다. 벽에서 ROOM 보다 가까운 쓸기는 그만큼 안쪽으로 옮겨 쓴다 (mm)
FAR, SAME = 5.0, 1.0             # 계획한 자리에서 이보다 많이 옮겨야 하면 벽을 잘못 찾은 것이다 (옆 돌기까지 16). 이만큼 안으로 맞으면 더 옮기지 않는다 (mm)
ALIGN = 5                        # 날을 맞추려고 옮기는 횟수
WAIT, CALM = 60.0, 5.0           # 지도를 쓸 수 없으면 (사람 손 등) 이만큼 기다리며 다시 찍는다. 쓸 수 있게 된 뒤 이만큼 그대로여야 움직인다 (초)
DOWN = 10.0                      # 자리를 맞춘 뒤 자갈로 내려가는 속도 (mm/s). 힘이 force 넘게 변하면 멈춘다 (2026-12-28 사용자 결정, 전 2)
SWEEP = 30.0                     # 자갈을 쓸 때의 속도 (mm/s). v2 와 같다 (2026-12-29 사용자 결정, 전 10)
SPIN = 10.0                      # 처음에 찍는 자리로 도는 속도 (도/초)
DIG = 3.2                        # 날끝 아래로 더 파이는 깊이 (mm). 12월 24, 27일 실기에서 날이 자갈에 충분히 닿은 쓸기 12번의 가운데 값. 닿은 곳이 적으면 cut_depth 가 약 2 로 낮게 재므로 쓸 때마다 바꾸지 않는다
FRAMES = 5                       # 간격을 잴 때 찍는 최소 장수. 이 중 가장 좁은 벽 간격을 믿는다
LOOSE = 2.0                      # 한 번 옮긴 뒤에는 이만큼 안이면 더 맞추지 않는다 (mm). 날이 멈춰 있어도 읽은 자리가 이 정도 흔들린다. 벽 간격은 따로 NEAR 로 본다
DRIFT = (1.0, 0.5)               # 간격을 재기 전후로 그리퍼가 이만큼까지는 달라도 된다 (mm, 도). 멈춘 뒤 계산하는 몇 초 동안 0.3~0.46 mm 움직인다 (2026-12-26~27 실기 80번). 찍는 동안은 gap_node.STILL 이 0.1 mm 로 본다
LOOK = 50.0                      # 카메라가 보는 쪽 끝 벽이 시작 자리에서 이보다 가까우면 그만큼 물러나서 간격을 잰다 (mm)

FACE = 1.3                       # 벽이 제자리에 있을 때 마주 보는 두 벽이 안쪽으로 들어와 보이는 양의 합 (mm). 2026-12-24 실제 지도 39장의 가운데 값, 가장 큰 것 2.8
HEAP, CELLS = 1.5, 5             # 벽 위가 이만큼 높아진 2 mm 칸이 이만큼 붙어 있으면 넘친 것으로 본다 (mm, 칸)
AROUND = 14.0                    # 인도 안쪽 끝에서 이만큼 바깥까지 본다 (mm). 벽 폭 약 16 mm. 더 밖에는 스크래퍼 받침이 있다


def around(folder, area):
    """찍어 둔 지도 폴더에서 벽 윗면의 높이 지도 (2 mm 칸). 인도 안쪽과 벽 안쪽 모서리 2 mm 는 nan."""
    with open(os.path.join(folder, "result.json")) as f:
        T = np.array(json.load(f)["T_base_cloud"])
    points = area.to_local(transform(np.load(os.path.join(folder, "raw.npz"))["points"].astype(float), T))
    uv = points[:, :2]
    u, v = np.arange(-AROUND, area.length + AROUND + 1, 2), np.arange(-AROUND, area.width + AROUND + 1, 2)
    z = binned_statistic_2d(uv[:, 0], uv[:, 1], points[:, 2], "median", [u, v])[0]
    U, V = np.meshgrid(u[:-1] + 1, v[:-1] + 1, indexing="ij")
    z[(U > -2) & (U < area.length + 2) & (V > -2) & (V < area.width + 2)] = np.nan
    return z, U, V


def heaps(first, now, area):
    """처음보다 높아진 무더기들: [(u, v, 가장 높아진 양 mm, 부피 mL)]."""
    (a, U, V), (b, *_) = around(first, area), around(now, area)
    up = np.nan_to_num(b - a)
    mark, n = ndimage.label(up > HEAP, np.ones((3, 3)))
    return [(float(U[k].mean()), float(V[k].mean()), float(up[k].max()), float(up[k].sum() * 4 / 1000)) for k in (mark == i + 1 for i in range(n)) if k.sum() >= CELLS]


def settle(faces, last):
    """벽이 보인 자리 (height_map.bed_faces) → 인도가 옮겨진 양 (u, v). last: 앞에서 본 양.

    벽 옆에 쌓인 자갈은 벽이 안쪽으로 들어온 것처럼만 보이게 한다. 그래서 인도는 두 벽이 말하는 low 와 high 사이에 있고, 그 안에서는 앞에서 본 자리를 믿는다.
    """
    near, far = np.array(faces, float).T
    low, high = np.where(np.isnan(far), -np.inf, FACE / 2 - far), np.where(np.isnan(near), np.inf, near - FACE / 2)
    move = np.where(low > high, (np.nan_to_num(low) + np.nan_to_num(high)) / 2, np.clip(np.array(last)[[0, 1, 1]], low, np.maximum(low, high)))
    return np.array([move[0], move[1:].mean()])


def inward(room):
    """벽까지의 간격 (로봇 쪽, 먼 쪽, -Y 쪽, +Y 쪽) → 어느 벽에서도 ROOM 넘게 떨어지게 옮길 양 (u, v). 양쪽이 다 좁으면 가운데로."""
    low, high = np.array(room)[[0, 2]], np.array(room)[[1, 3]]
    return np.where(low + high < 2 * ROOM, (high - low) / 2, np.maximum(ROOM - low, 0) - np.maximum(ROOM - high, 0))


def back(act, length):
    """간격을 재려고 시작 자리에서 물러날 양 (길이 방향 mm). 날 각도가 0 이상이면 카메라가 로봇 쪽을, 음수면 먼 쪽을 본다 (gripper.from_stroke).

    그쪽 끝 벽이 가까우면 벽이 쥔 스크래퍼에 가려 보이지 않는다. 같은 자세로 옆으로만 옮기므로 거기서 잰 벽의 자리를 그대로 쓸 수 있다.
    """
    if abs(act[4]) > 45:                                                 # 폭 방향을 볼 때는 긴 벽이 늘 보인다
        return 0.0
    return max(LOOK - act[0], 0.0) if act[4] >= 0 else -max(LOOK - (length - act[0]), 0.0)


class Exhausted(RuntimeError):
    """이 지형에서 고른 쓸기 네 개를 모두 할 수 없다. 날은 내리지 않았다."""


class Refused(RuntimeError):
    """이 쓸기만 할 수 없다. 날을 내리지 않았으므로 다른 쓸기를 고르면 된다."""


def minimum_gaps(q, samples, *, guard=True):
    """각 사진의 날끝과 그 사진에서 찾은 벽으로 계산한 네 방향 최소 간격(mm)."""
    pose = posx_to_matrix(q)
    gaps = np.array([blade.gaps(tip, pose, area, guard=guard) for tip, area in samples])
    if not gaps.size or not np.isfinite(gaps).all():
        raise Refused("날과 벽 사이의 간격을 계산할 수 없음")
    return gaps.min(axis=0)


def overview_walls(reference, inset):
    """전체 영상에서 맞춘 두 벽의 폭과 방향. 방향 오차를 계산할 기준은 두 벽의 중앙이다."""
    return rim.Boundary(reference.length, reference.width, reference.center, reference.yaw,
                        (0., 0., inset, inset), (0., 0.))


def base_views(act, area, plan, side, reference, camera, handeye, *, inset=0.):
    """VIEW에서 양 끝과 도달 범위를 확인한다. 시작 쪽 공중 촬영 한 번으로 두 자세를 검사한다."""
    if np.shape(plan) != (2, 6) or not np.isfinite(plan).all() or camera is None:
        raise RuntimeError("BASE 계획 자세 또는 정지 카메라 정보 오류")
    K, shape = camera
    hide = blade.cover(K, handeye)
    nominal = np.array([*side, gripper.BLADE, 0., 0., 0.])
    walls = overview_walls(reference, inset)
    high = plan[0][2] + stroke_node.UP - act[5]
    gaps = []
    for name, q in zip(("시작", "끝"), plan):
        gap = minimum_gaps(q, [(nominal, walls)], guard=False)
        if gap.min() < NEAR:
            raise Refused(f"BASE {name} VIEW 예상 간격 {gap.min():.3f} mm 미달")
        if high > stroke_node.top(q):
            raise Refused(f"BASE {name} 상승 위치가 도달 범위 밖")
        gaps.append(gap.tolist())
    offset = area.to_base([back(act, area.length), 0.]) - area.to_base([0., 0.])
    view = (*np.add(plan[0][:2], offset).tolist(), high, *plan[0][3:])
    if high > stroke_node.top(view) or not rim.both_visible(shape, K, posx_to_matrix(view) @ handeye, reference, hide):
        raise Refused("BASE 시작 쪽에서 양옆 벽 촬영 불가")
    return (view,), gaps


class Flatten(CameraPick):
    force = 20.0                 # 힘이 이만큼 넘게 변하면 멈춘다 (N)

    def __init__(self):
        super().__init__("flatten")
        p = lambda name, default: self.declare_parameter(name, default).value
        self.policy, self.python = (os.path.expanduser(p(k, d)) for k, d in (("policy", ""), ("python", "python3")))
        self.start, self.each, self.clear = p("go", False), p("each", True), float(p("clear", CLEAR))
        self.find, self.picks = p("find", False), 0                     # 카메라로 찾아 잡을지, 그렇게 잡은 횟수
        self.holding, self.fault, self.shift = p("held", False), False, np.zeros(2)
        self.joints = np.array(p("view", [0.0] * 6), float)
        self.last_stamp, self.samples = 0, []                            # 마지막 사진의 시각, 사진별 (날끝, 벽)
        self.pipeline = p("pipeline", False)
        self.absolute = p("absolute", False)
        self.wall_edges = p("wall_edges", False) or self.absolute
        self.topic = p("topic", "/camera/depth/color/points")
        self.worker = self.live = self.records = self.pending = self.camera = None
        self.options = {}
        self.batch, self.queue = p("batch", 1), []                        # 한 번 찍고 쓸 횟수, 골라 두고 아직 쓰지 않은 쓸기 [(flip, 쓸기)]
        self.known, self.wall = {}, None                                 # 손목 방향 (90도 단위) 마다 앞 쓸기에서 잰 (인도의 자리, 날끝의 치우침), 이 쓸기에서 먼저 잰 벽과 날끝 (GapNode.last)

    def prepare(self):
        if not os.path.isfile(self.policy):
            raise RuntimeError(f"정책 파일 없음: {self.policy!r}")
        self.log("상주 정책과 시뮬레이션 준비 중. 준비한 뒤 로봇 상태를 다시 확인함")
        try:
            self.worker = Accelerator(self.python, self.policy, self.out)
        except Exception as e:
            self.log(f"가속기 준비 실패 ({e}), CPU로 재시도. accelerator.log 확인")
            self.worker = Accelerator(self.python, self.policy, self.out, "cpu")
        self.log(f"상주 정책 {self.worker.device} 준비 {self.worker.ready_time:.2f}초")
        if self.start:
            self.records = Records(self.out, self.worker.fit if self.worker.device == "cuda" else None)

    def enqueue_result(self):
        # 실측 후보 검사를 먼저 끝내야 지난 쓸기의 깊이 추정이 계산기를 붙잡고 있지 않는다.
        if self.pending is not None:
            self.note(self.records.compare, *self.pending)
            self.pending = None
        for message in self.records.poll():
            self.log(message)

    def close_pipeline(self, cancel):
        if self.live is not None:
            self.live.stop.set()
        if self.records is not None:
            if not cancel:
                self.enqueue_result()
            for message in self.records.close(cancel=cancel):
                self.log(message)
            self.records = None
        if self.worker is not None:
            self.worker.close()
            self.worker = None
        if self.live is not None:
            self.live.close()
            self.live = None

    def destroy_node(self):
        # 예외·중단이면 stroke_node.main의 MoveStop 다음에만 정리한다.
        self.close_pipeline(cancel=True)
        return super().destroy_node()

    def state(self):
        stamp = time.time()
        pose, force = super().state()
        if self.live is not None and not self.live.stop.is_set():
            self.live.history.append((stamp, pose))
        return pose, force

    # ---- 로봇: 움직이다 잘못되면 fault 가 남는다. 그때는 스크래퍼를 반납하러 움직이지 않는다
    def move(self, *a, **k):
        self.fault = True
        super().move(*a, **k)
        self.fault = False

    def ready(self):
        """어디에 있든 곧게 위로 올라간 뒤 찍는 자리로 돈다. 가는 동안 낮아지거나 기우는 길이면 돌지 않고 RuntimeError."""
        self.stage = "찍는 자리로"
        where = lambda q: list(self.ask(srv.Fkin, "motion/fkin", pos=[float(v) for v in q]).conv_posx)
        view, now = where(self.joints), self.state()[0]
        if max(stroke_node.gap(now, view)) < 0.5:
            return
        up = max(now[2], stroke_node.top(now))
        self.log(f"곧게 {up:.0f} mm 로 올라간 뒤 찍는 자리 {np.round(view, 1).tolist()} 로 감")
        self.move([*now[:2], up, *now[3:]], 50)
        first = np.array(self.ask(srv.GetCurrentPosj, "aux_control/get_current_posj").pos)
        way = [posx_to_matrix(where(first + (self.joints - first) * t)) for t in np.linspace(0, 1, 21)]
        low, down = min(T[2, 3] - stroke_node.top(T[:3, 3]) for T in way), max(T[2, 2] for T in way)       # 옆으로 움직이는 높이보다 얼마나 높은지, 공구 축의 위 방향 성분 (-1 이면 똑바로 아래)
        if low < -1 or down > -0.98:
            raise RuntimeError(f"찍는 자리까지 가는 길이 {-low:.0f} mm 낮아지거나 {np.degrees(np.arccos(-down)):.0f}도 기움. 찍는 자리로 옮긴 뒤 다시 실행할 것")
        rest, self.fault, self.moved = self.state()[1], True, True
        self.ask(srv.MoveJoint, "motion/move_joint", pos=self.joints.tolist(), vel=SPIN, acc=SPIN, sync_type=1)
        self.arrive(view, rest, 5 + 2 * float(np.abs(self.joints - first).max()) / SPIN)
        self.fault = False

    def grip(self, command):
        self.fault = True
        width = super().grip(command)
        self.fault = False
        return width

    def pick(self):
        """스크래퍼를 쥔다. 작업자가 잡지 말라고 하면 쥐지 않고 돌아온다."""
        if not self.find:
            super().pick()
        elif not self.hunt():
            return
        self.holding, self.known = True, {}

    def hunt(self):
        """카메라로 찾아 잡는다. 반환: 잡았는지. 못 찾거나 잘못 잡으면 RuntimeError."""
        self.picks, self.stage = self.picks + 1, "찾기"
        far = self.search(f"pick_{self.picks}_far", last=False)
        if not far["found"]:
            raise RuntimeError(f"스크래퍼를 찾지 못해 움직이지 않음. {far['reason']}")
        near = self.above(far["pose"], f"pick_{self.picks}_near")
        text = f"스크래퍼를 찾음. 원래 자리에서 {np.round(near['moved_mm'], 1).tolist()} mm, {near['turned_deg']:+.1f}도. 잡을 자세 {np.round(near['pose'], 2).tolist()}"
        self.log(text)
        if self.each and not self.approved(f"{text}\nfile://{near['picture']} 에서 초록 네모가 손잡이 윗면의 네 변에 맞으면 내려가 잡습니다.", high=False):
            self.log("작업자가 끝냄. 잡지 않고 스크래퍼 위에 멈춰 있음")
            return False
        width, lifted = self.grab(near["pose"], descent_speed=self.descent_speed)
        self.log(f"카메라로 잡음. 폭 {width:.1f} mm, 들어 올린 뒤 {lifted:.1f} mm")
        self.move(self.dock(70), 50)
        return True

    def put(self):
        super().put()
        self.holding = False

    # ---- 보기
    def look(self, name, last=None):
        """찍는 자리에서 멈춘 뒤 높이 지도를 찍는다. 쥔 채로는 쓸 수 있는 지도가 나오지 않으면 스크래퍼를 반납하고 찍는다. last: 앞 지도의 (info, got)."""
        try:
            return self.shoot(name, last)
        except RuntimeError as e:
            if not self.holding:
                raise
            self.log(f"{e}. 스크래퍼를 반납하고 다시 찍음")
        self.finish()
        return self.shoot(name + "_empty", last)

    def shoot(self, name, last, at_end=False):
        """높이 지도를 찍는다. 쓸 수 없으면 WAIT 초까지 다시 찍고, 그랬으면 CALM 초 동안 그대로일 때만 돌려준다. 반환 (구역, 지도, info, got, 폴더)."""
        stopped = time.monotonic()
        time.sleep(0.5)
        k, bad, why = 0, None, None
        while k == 0 or time.monotonic() < stopped + WAIT:
            k += 1
            folder = name if k == 1 else f"{name}_{k}"
            try:
                area, z, info, got = self.see(folder)
                if last and info["stamp"][0] - last[0]["stamp"][1] < stopped - last[1]:          # 카메라 시계끼리, 이 PC 시계끼리 비교한다
                    self.log("로봇이 멈추기 전에 찍힌 영상이라 다시 찍음")
                    continue
                if bad is None or time.monotonic() - bad >= CALM:
                    if at_end and not lookahead.full_measurement(info, last, stopped):
                        return None
                    if getattr(self, "absolute", False):
                        break  # 유효한 촬영 후의 중심선 오류를 가림으로 오인해 60초간 재시도하지 않는다.
                    return *self.follow(folder, area, z, info), info, got, folder
            except (RuntimeError, ValueError) as e:
                if at_end and bad is None and isinstance(e, stroke_node.PartialMap):
                    return None
                bad, why = time.monotonic(), e
                self.log(f"기다림: 인도 위에 손이나 물건이 있으면 치울 것. 치운 뒤 {CALM:.0f}초 동안 그대로면 이어서 움직임 ({e})")
            time.sleep(1)
        else:
            raise RuntimeError(f"{WAIT:.0f}초 동안 지도를 쓸 수 없음: {why}")
        return *self.follow(folder, area, z, info), info, got, folder

    def after_sweep(self, name, area, last):
        """시야가 부족하면 바로 VIEW로 간다. 끝 위치의 촬영에도 기존 정지·가림 확인을 적용한다."""
        self.stage = "상승 후 측정"
        self.fault = True
        tcp = self.state()[0]
        if self.width is None or not np.isfinite(self.width) or abs(self.width - stroke_node.HELD) > 2:
            raise RuntimeError(f"쓸기 후 스크래퍼 파지 확인 실패: {self.width}")
        self.fault = False
        fixed = getattr(self, "absolute", False)
        if not fixed and tcp[2] >= stroke_node.TRAVEL and lookahead.covers(area, tcp, np.load(last[0]["handeye"]), self.camera):
            result = self.shoot(name + "_end", last, at_end=True)
            if result is not None:
                self.log("상승한 자리에서 전체 지도와 벽 확인 완료. VIEW 이동 생략")
                return result
        self.log("BASE 계획 실행 후 VIEW에서 다음 지도 측정" if fixed else "상승한 자리에서 전체 구역과 벽을 확인할 수 없어 VIEW에서 측정")
        self.stage = "복귀"
        self.go(self.view)
        return self.look(name, last)

    def follow(self, folder, area, z, info):
        """정책 입력과 BASE 변환에 똑같은 작업 구역을 사용한다."""
        if self.absolute:
            self.set_reference(info, folder)
            # 도면의 벽은 그대로 두고 304 × 80 mm 정책 격자의 중심만 같은 곳에 맞춘다.
            area = replace(self.reference, length=sim.SHAPE[0] * sim.CELL, width=sim.SHAPE[1] * sim.CELL)
        else:
            move = settle(info["bed_faces"], self.shift)
            if not self.shift.any() and np.abs(move).max() <= stroke_node.MOVED:
                return area, z
            self.shift = move
            area = replace(area, center=tuple(area.to_base(np.array([area.length, area.width]) / 2 + move).tolist()))
            self.log(f"벽이 {np.round(info['bed_shift'], 1).tolist()} mm 옮겨져 찍힘. 구역을 {np.round(move, 1).tolist()} mm 옮겨 맞춤")
        points = np.load(os.path.join(self.out, folder, "raw.npz"))["points"].astype(float)
        local = area.to_local(transform(points, np.array(info["T_base_cloud"])))
        # 정책 칸 중심이 측정 칸 경계에 걸리지 않게 양쪽 두 칸씩 뺀다.
        margin = 2 * sim.CELL if self.absolute else 3.0
        grid = hmap.build(local, area.length, area.width, margin=margin, z_max=info["z_max"])
        return area, hmap.plan_grid(grid, sim.SHAPE, sim.CELL)

    def spilled(self, name, area):
        """벽 위에 새로 쌓인 자갈을 기록한다. 실제 쓸기 한 번에 0.05~0.09 mL 였다."""
        found = heaps(os.path.join(self.out, self.first), os.path.join(self.out, name), area)
        if found:
            self.log(f"벽 위에 쌓인 자갈 모두 {sum(h[3] for h in found):.2f} mL: " + ", ".join(f"길이 {u:.0f} 폭 {v:.0f} mm 자리 {h:.1f} mm 높아짐" for u, v, h, _ in found))

    def note(self, what, *a, **k):
        """기록만 하는 일. 실패해도 쓸기를 멈추지 않는다."""
        try:
            what(*a, **k)
        except Exception as e:
            self.log(f"기록하지 못함 ({what.__name__}): {type(e).__name__}: {e}")

    def measure(self):
        """한 번 촬영한 간격 측정 결과. 날끝과 벽을 같은 사진 순서로 보존한다."""
        node = GapNode()
        try:
            node.frames = max(node.frames, FRAMES)
            last = self.last_stamp
            if getattr(self, "wall_edges", False):
                last = max(last, round(self.observation[3]["stamp"][1] * 1e9))
                got = node.run(area=self.reference, wall_edges=True)
                K, shape = self.camera
                if not np.allclose(node.K, K) or any(image.shape[:2] != shape for image in node.images):
                    raise ValueError("전체 사진과 근접 사진의 카메라 보정 또는 해상도가 다름")
            else:
                got = node.run(last=getattr(self, "wall", None))
                self.wall = node.last
                if node.reused:
                    self.log(f"{', '.join(sorted(node.reused))}: 이 쓸기에서 먼저 잰 자리를 씀")
            if not (len(node.stamps) == len(node.tips) == len(node.areas) == node.frames) or not np.all(np.diff([last, *node.stamps]) > 0):
                raise ValueError("사진의 시각이 누락되거나 중복·역전됨")
            self.last_stamp = node.stamps[-1]
            if getattr(self, "pipeline", False) or getattr(self, "wall_edges", False):
                self.camera = node.K.copy(), node.images[-1].shape[:2]
            return got | {"tips": node.tips, "areas": node.areas}
        finally:
            node.destroy_node()

    def set_reference(self, info, folder):
        """이번 정지 지도의 위치와 같은 시간대에 찍힌 양옆 경계의 방향을 결합한다."""
        area = bed_reference.reference(info)
        image, K, stamp = self.wall_photo
        H = np.load(info["handeye"])
        hide = blade.cover(K, H) if self.holding else None
        self.reference, evidence = rim.heading(image, K, posx_to_matrix(info["tcp"]) @ H, area, hide,
                                               centerline=self.absolute)
        if self.absolute:
            self.side_inset = evidence["side_inset_mm"]
            self.log(f"BASE 지도 중심 {np.round(self.reference.center, 3).tolist()} mm, 양옆 폭 차감 각 {self.side_inset:.3f} mm")
        self.camera = K.copy(), image.shape[:2]
        with open(os.path.join(self.out, folder, "walls.json"), "w") as f:
            json.dump(dict(stamp_ns=stamp, area=vars(self.reference), **evidence), f, ensure_ascii=False, indent=1)
        self.log(f"정지 지도 양옆 경계 {evidence['support']}구간, 방향 {self.reference.yaw:.3f}도, "
                 f"잔차 {evidence['residual_mm']:.2f} mm")

    def grasp(self):
        """쥔 날끝과 벽을 잰다. 경계선 측정 실패는 방향을 바꿔 반복하지 않는다. 이동·파지 이상이면 그 자리에 멈춘다."""
        self.fault = True                  # 뜻밖의 예외가 나면 run()이 자동 반납하지 않게 한다.
        pose = self.state()[0]
        try:
            got = self.measure()
        except (ImageUnavailable, ValueError) as e:
            got, why = None, f"간격을 재지 못함: {e}"
        now = self.state()[0]
        if not all(v <= d for q in ([got["tcp"], now] if got else [now]) for v, d in zip(stroke_node.gap(pose, q), DRIFT)):
            raise RuntimeError("촬영 중 그리퍼 자세가 달라짐. 스크래퍼를 쥔 채 정지")
        if self.width is None or not np.isfinite(self.width) or abs(self.width - stroke_node.HELD) > 2:
            raise RuntimeError(f"스크래퍼를 놓침: 그리퍼 폭 {self.width}")
        self.fault = False
        if got is None:
            if getattr(self, "wall_edges", False):
                raise RuntimeError(f"{why}. 하강과 방향 재시도 중단")
            raise Refused(why)
        self.samples = list(zip(got["tips"], got["areas"], strict=True))
        if getattr(self, "absolute", False):
            self.log(f"간격 확인용 날끝·벽 {len(self.samples)}장 / {got['picture']}")
        else:
            self.log(f"날 기울기 {np.round(np.array(got['tips'])[:, 3], 1).tolist()}도, 쓴 값 {got['tip'][3]:.1f}도 / {got['picture']}")
        return np.array(got["tip"]), tuple(got["center"]), got["yaw"]

    # ---- 쓸기
    def choose(self, z, n, p, flip=0):
        """정책이 고른 쓸기 하나 [8]. flip: 지도를 길이(1), 폭(2), 둘 다(3) 뒤집어 묻는다. 같은 지도에서 다른 쓸기를 얻을 때 쓴다."""
        if not os.path.isfile(self.policy):
            raise RuntimeError(f"정책 파일 없음: {self.policy!r}")
        given = os.path.join(self.out, f"choose_{n + 1}{'abc'[flip - 1] if flip else ''}.npz")
        np.savez_compressed(given, z=z, n=n, clear=p.clear, dig=p.dig, flip=flip)
        if self.worker is not None and self.worker.enabled:
            if flip in self.options:
                try:
                    act = self.worker.call("verify", z, n, p, flip, self.options[flip])
                    return lookahead.validated_action(act)
                except Exception as e:
                    self.options.pop(flip)
                    self.log(f"선계획 후보 {flip} 폐기: {e}")
            try:
                return lookahead.validated_action(self.worker.call("pick", z, n, p, flip))
            except Exception as e:
                self.log(f"상주 정책 사용 불가, 별도 CPU 프로세스로 실측에서 재계획: {e}")
        self.options.pop(flip, None)
        env = {k: v for k, v in os.environ.items() if k != "PYTHONPATH"}
        env |= {"PYTHONPATH": os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "CUDA_VISIBLE_DEVICES": "", "OMP_NUM_THREADS": "2"}
        try:
            r = subprocess.run([self.python, "-m", "paving_flatten.choose", self.policy, given], env=env, capture_output=True, text=True, timeout=60)
        except subprocess.TimeoutExpired:
            raise Refused("정책이 60초 안에 답하지 않음") from None
        if r.returncode:
            raise Refused(f"정책 실행 실패: {r.stderr.strip()[-500:]}")
        return lookahead.validated_action(json.loads(r.stdout.strip().splitlines()[-1]))

    def approved(self, text, high=True):
        """터미널에서 y 를 눌러야 True. 답을 받을 수 없으면 False. 기다리는 동안 사람이 로봇을 옮겼으면 RuntimeError. high: check 와 같다."""
        spot = self.state()[0]
        print(f"\n{text}\n비상정지에 손을 두고, 움직이려면 y, 끝내려면 다른 키를 누르고 Enter{' (스크래퍼를 받침에 꽂고 끝남)' if self.holding else ''}: ", end="", flush=True)
        answer = sys.stdin.readline().strip().lower()
        self.log(f"승인 답 {answer!r}")
        self.fault = True
        if max(stroke_node.gap(self.check(self.holding, high), spot)) > 1:
            raise RuntimeError("승인을 기다리는 동안 로봇이 옮겨짐")
        self.fault = False
        return answer == "y"

    def sweep_base(self, act, area, plan, views):
        """시작 쪽에서 한 번 측정하고 같은 사진 묶음으로 확정된 두 자세를 검사한다."""
        self.stage = "간격 재기"
        view, = views
        self.fault = True
        self.go(view)
        time.sleep(0.5)
        self.grasp()
        if len(self.samples) < FRAMES or any(not isinstance(wall, rim.Boundary) for _, wall in self.samples):
            raise RuntimeError("BASE 양옆 경계 측정 부족")
        # 근접 사진에 보이는 일부 구간으로 전체 사진에서 측정한 통로 폭을 넓히지 않는다.
        samples = [(tip, replace(wall, inset=(*wall.inset[:2], *np.maximum(wall.inset[2:], self.side_inset))))
                   for tip, wall in self.samples]
        # 전체 사진에서 구한 방향은 벽 중심에서 멀수록 오차가 커진다.
        # 같은 날끝을 전체 도면에도 대입해 거리별 여유를 반영하고 두 계산 중 작은 값을 쓴다.
        walls = overview_walls(self.reference, self.side_inset)
        overview = [(tip, walls) for tip, _ in samples]
        gaps = np.minimum([minimum_gaps(q, samples, guard=False) for q in plan],
                          [minimum_gaps(q, overview) for q in plan])
        self.log(f"BASE 시작·끝 예상 간격 (로봇 쪽, 먼 쪽, -Y, +Y) {np.round(gaps, 3).tolist()} mm")
        if gaps.min() < NEAR:
            name = ("시작", "끝")[gaps.min(axis=1).argmin()]
            raise RuntimeError(f"BASE {name} 최소 간격 {gaps.min():.3f} mm, 기준 {NEAR} mm 미달. 하강·재정렬 없이 종료")
        self.move([*plan[0][:2], view[2], *plan[0][3:]], 30)
        return self.execute_stroke(plan, area, act)

    def sweep(self, act, area):
        """시작 자리 위에서 간격을 재고 옮겨 맞춘 뒤 내려서 쓴다. 반환: 벽을 피해 옮긴 것까지 넣은 실제 쓸기."""
        self.stage, self.wall = "간격 재기", None                        # 벽과 날의 자리는 같은 쓸기 안에서만 다시 쓴다
        plan = gripper.from_stroke(act, area, side=self.side)
        hand = posx_to_matrix(plan[0])[:2, 0]
        hand = round(np.degrees(np.arctan2(hand[1], hand[0])) / 90) % 4
        where, side = self.known.get(hand, (area, self.side))            # 처음부터 맞는 자리에서 시작하는 데만 쓰고, 벽과 날은 쓸기마다 다시 잰다
        ends, high = [list(q) for q in gripper.from_stroke(act, where, side=side)], plan[0][2] + 45 - act[5]              # 날끝이 벽보다 약 13 mm 위
        R, away = posx_to_matrix(ends[0])[:3, :3], np.subtract(*area.to_base([[back(act, area.length), 0.0], [0.0, 0.0]]))
        over = lambda q, off=(0.0, 0.0): [q[0] + off[0], q[1] + off[1], high, *q[3:]]
        if getattr(self, "wall_edges", False) and self.camera is not None:
            K, shape = self.camera
            H = np.load(self.observation[3]["handeye"])
            T = posx_to_matrix(over(ends[0], away)) @ H
            if not rim.both_visible(shape, K, T, self.reference, blade.cover(K, H)):
                raise Refused("촬영 위치에서 양옆 벽을 함께 볼 수 없어 이동 전에 제외")
        try:
            self.go(over(ends[0], away))
        except stroke_node.Late as e:                                    # 공중에서 닿지 못했다. 로봇이 멀쩡하면 다른 쓸기를 고른다
            self.check(self.holding, high=False)
            self.fault = False
            raise Refused(str(e)) from None
        for k in range(ALIGN):
            time.sleep(0.5)
            tip, center, yaw = self.grasp()
            real = replace(area, center=center, yaw=yaw)
            aim = lambda uv, q: [*(real.to_base(uv) - (R @ tip[:3])[:2]).tolist(), *q[2:]]             # 날끝이 uv 에 오는 그리퍼 자세
            room = lambda q: minimum_gaps(q, self.samples)
            spots, want = [], []
            for uv, q in ((act[:2], plan[0]), (act[2:4], plan[1])):
                moved = np.hypot(*np.subtract(aim(uv, q)[:2], q[:2]))
                if not moved <= FAR:
                    raise Refused(f"계획한 자리에서 {moved:.1f} mm 옮겨야 함 ({FAR} mm 까지)")
                spots.append(uv + inward(room(aim(uv, q))))
                want.append(aim(spots[-1], q))
            left, rooms = max(np.hypot(*np.subtract(w[:2], q[:2])) for w, q in zip(want, ends)), np.array([room(q) for q in ends])
            self.log(f"벽 간격 (로봇 쪽, 먼 쪽, -Y, +Y): 시작 {np.round(rooms[0], 1).tolist()}, 끝 {np.round(rooms[1], 1).tolist()} mm. 쓸 자리까지 {left:.2f} mm, "
                     f"벽을 피해 옮긴 양 {np.round(np.subtract(spots, [act[:2], act[2:4]]), 1).tolist()}")
            if left <= SAME or k and left <= LOOSE and rooms.min() >= NEAR:
                break
            if getattr(self, "wall_edges", False) and min(room(q).min() for q in want) < NEAR:
                raise Refused(f"보정해도 예상 간격이 {NEAR} mm 미만이라 추가 정렬 생략")
            ends = want
            self.move(over(ends[0], away), 10)
        else:
            raise Refused(f"{ALIGN}번 옮겨도 쓸 자리에 맞지 않음")
        if rooms.min() < NEAR:
            raise Refused(f"날과 벽 사이가 {rooms.min():.2f} mm 로 {NEAR} mm 보다 좁음")
        self.known[hand] = real, tip[:2].tolist()
        self.move(over(ends[0]), 30)
        # 허용 오차 안에서 다음 보정을 생략했다면 want가 아니라 명령한 ends로 날끝 경로를 추정한다.
        path = real.to_local(np.array(ends)[:, :3] + R @ tip[:3])[:, :2]
        return self.execute_stroke(ends, real, np.array([*path.ravel(), *act[4:]]))

    def execute_stroke(self, ends, real, command):
        """검사를 마친 시작·끝 자세로 하강, 쓸기, 상승한다."""
        self.stage = "쓸기"
        time.sleep(0.3)
        rest, end = [], time.monotonic() + 0.5
        while time.monotonic() < end:
            rest.append(self.state()[1])
        rest = np.mean(rest, 0)
        if getattr(self, "pipeline", False) and getattr(self, "batch", 1) == 1:     # 여러 번을 미리 골랐으면 쓰는 동안 다시 고르지 않는다
            step, z, p, info = self.observation
            self.live = None
            if self.worker.enabled:
                self.live = lookahead.LiveSweep(self.worker, self.out, step, real, info, z, command, p, self.topic,
                                                plan=step < self.max_strokes)
                try:
                    self.live.start()
                except Exception as e:
                    self.live.stop.set()
                    self.live = None
                    self.log(f"이동 지도 시작 실패, 정지 촬영 후 재계획: {e}")
        try:
            self.move(ends[0], DOWN, rest)
            self.move(ends[1], SWEEP, rest)
            self.move([*ends[1][:2], stroke_node.top(ends[1]), *ends[1][3:]], 50, rest)
        finally:
            if getattr(self, "live", None) is not None:
                self.live.stop.set()
        return command

    def checked(self, z, n, p, flip):
        """선계획도 실측에서 새로 고른 후보와 같은 검사를 거친다."""
        candidate = self.choose(z, n, p, flip)
        if self.absolute:
            # 학습 모형의 반두께는 2.5 mm, 간격 검사에 쓰는 실제 날 단면은 최대 3.4 mm다.
            # 계획을 확정하기 전에 같은 단면으로 범위를 제한하고 이 경로로 밀림·넘침을 검사한다.
            if np.abs(sim.limit(candidate, p=p)[0] - candidate).max() > .01:
                raise Refused("정책 후보가 계획 범위를 벗어남")
            section = replace(p, half_thick=max(p.half_thick, blade.EDGE[-1][1]))
            candidate = sim.limit(candidate, p=section)[0]
        act, low, push, new = self.examine(z, candidate, p)
        if flip in self.options and planner.score(new.z)[1] >= planner.score(z)[1]:
            raise Refused("실측 지형에서 선계획의 예상 편차가 줄지 않음")
        return act, low, push, new

    def examine(self, z, candidate, p):
        """많이 밀면 날을 올리고, 한도와 넘침을 본다. 반환 (쓸기, 날끝의 가장 낮은 높이, 미는 양, 쓸고 난 Bed). 할 수 없으면 Refused."""
        act = lookahead.validated_action(gentle(z, candidate, p))
        try:
            low, push = self.allow(z, act, p)
        except RuntimeError as e:
            raise Refused(str(e)) from None
        bed = sim.Bed(z, WALLS, p)
        new = bed.push(act)
        spill = new.amount()[1] - bed.amount()[1]
        if not np.isfinite([low, push, spill]).all() or not np.isfinite(new.z).all():
            raise Refused("쓸기 검사 결과가 유한하지 않음")
        if spill > 0.11:
            raise Refused(f"밖으로 {spill:.2f} mL 흘릴 것으로 계산됨")
        return act, low, push, new

    def ahead(self, n, z, p, count):
        """지형 z 에서 이어 쓸 쓸기 count 개를 시뮬레이션 안에서 하나씩 고른다. 반환 [(flip, 쓸기)]. 예상 지형이 평평하거나 고를 것이 없으면 거기까지."""
        out, text, started = [], [f"{planner.score(z)[1]:.2f}"], time.monotonic()
        for k in range(count):
            for flip in range(4):
                try:
                    act, _, _, new = self.checked(z, n + k, p, flip)
                    break
                except Refused as e:
                    self.log(f"{n + k + 1}번째 후보 {flip} 은 쓰지 않음: {e}")
            else:
                break
            out.append((flip, act))
            z = new.z
            text.append(f"{planner.score(z)[1]:.2f}")
            if planner.flat(z, planner.STOP):
                break
        self.log(f"{n + 1}번째부터 {len(out)}번을 미리 고름. 최대 차이 예상 {' → '.join(text)} mm, {time.monotonic() - started:.1f}초")
        return out

    def one(self, n, z, area, p):
        """쓸기 하나를 골라 쓴다. 할 수 없는 쓸기면 지도를 뒤집어 다른 쓸기를 고른다. 반환: 실제로 쓴 쓸기. 계획만 하거나 작업자가 끝내면 None."""
        self.options = self.live.candidates(n, z, p, self.log) if self.live is not None and self.worker.enabled else {}
        first = self.queue.pop(0) if getattr(self, "queue", None) else None      # 미리 고른 쓸기
        order = list(self.options) + [i for i in range(4) if i not in self.options]
        if first is not None:
            order = [first[0]] + [i for i in order if i != first[0]]
        for flip in order:
            started = time.monotonic()
            locked = False
            try:
                try:
                    if first is not None:
                        (_, act), first = first, None
                        act, low, push, new = self.examine(z, act, p)    # 앞 쓸기가 벽을 피해 옮겨졌을 수 있어 지금 지형에서 다시 본다
                    else:
                        act, low, push, new = self.checked(z, n, p, flip)
                except Refused as e:
                    if flip not in self.options:
                        raise
                    self.log(f"선계획 {flip} 폐기 후 실측 재계획: {e}")
                    self.options.pop(flip)
                    act, low, push, new = self.checked(z, n, p, flip)
                plan = gripper.from_stroke(act, area, side=self.side)
                extra = {}
                if self.absolute:
                    plan = tuple(tuple(q) for q in plan)
                    views, gaps = base_views(act, area, plan, self.side, self.reference, self.camera,
                                             np.load(self.observation[3]["handeye"]), inset=self.side_inset)
                    locked = True
                    extra = dict(absolute=True, plan_area=vars(area), check_poses=views, view_gaps_mm=gaps)
                    self.log(f"BASE 절대좌표 확정 (mm, 도) 시작·끝 {np.round(plan, 3).tolist()}, "
                             f"VIEW 예상 최소 간격 {np.round(np.min(gaps, axis=1), 3).tolist()} mm")
                if self.pipeline:
                    source = "선계획 재검증" if flip in self.options else "실측 계획"
                    self.log(f"{source} 방향 {flip} 검사 완료 {time.monotonic() - started:.3f}초")
                if self.records is not None:
                    self.enqueue_result()
                save = self.records.plan if self.records is not None and not self.each else self.save
                self.note(save, f"plan_{n + 1}", {"act": act.tolist(), "gripper_poses": plan, "blade_side": self.side, "clear": p.clear, "dig": p.dig,
                                            "push_mL": push, "lowest_blade": low, "flip": flip, **extra}, area, act, before=z, expect=new.z)
                text = (f"{n + 1}번째 쓸기: 길이 {act[0]:.0f} → {act[2]:.0f} mm, 폭 {act[1]:.0f} → {act[3]:.0f} mm, 날 {act[4]:.0f}도, 날끝 높이 {act[5]:.1f} → {act[6]:.1f} mm, 미는 양 {push:.1f} mL. "
                        f"예상 최대 차이 {planner.score(z)[1]:.2f} → {planner.score(new.z)[1]:.2f} mm. 그림 {self.out}/plan_{n + 1}.png")
                self.log(text)
                if not self.start:
                    return self.log("로봇은 움직이지 않음. 그림을 확인한 뒤 움직이려면 -p go:=true")
                if self.each and not self.approved(text + f"\n{'' if self.holding else '스크래퍼를 집어 '}벽 간격을 재고, 한 번 쓸고, 쥔 채로 찍는 자리에서 다시 찍습니다."):
                    return self.log(f"작업자가 끝냄. 쓸기 {n}번")
                if not self.holding:
                    self.pick()
                    if not self.holding:
                        return None
                if self.width is None or not np.isfinite(self.width) or abs(self.width - stroke_node.HELD) > 2:
                    self.fault = True
                    raise RuntimeError(f"스크래퍼를 놓침: 그리퍼 폭 {self.width:.1f} mm")
                if locked:
                    return self.sweep_base(act, area, plan, views)
                return self.sweep(act, area)
            except Refused as e:
                if locked:
                    raise RuntimeError(f"확정한 BASE 경로를 실행할 수 없음. 재시도 없이 종료: {e}") from e
                self.queue = []                                          # 뒤의 쓸기는 이것을 쓴 지형에서 고른 것이라 버린다
                self.log(f"이 쓸기는 하지 않음: {e}. {'다른 쓸기를 고름' if flip != order[-1] else ''}")
        raise Exhausted("고른 쓸기 네 개를 모두 할 수 없음")

    # ---- 순서
    def loop(self):
        area, z, info, got, self.first = self.look("map_0")
        name = self.first
        p, worst = sim.Params(clear=self.clear, dig=DIG), [planner.score(z)[1]]
        for n in range(self.max_strokes + 1):
            self.log(f"{n}번 쓴 뒤 블록 폭으로 평균 낸 높이의 최대 차이 {worst[-1]:.2f} mm (합격 {planner.LIMIT} 이하)")
            if getattr(self, "wall_edges", False) and not self.absolute and not self.start:
                self.set_reference(info, name)
            if planner.flat(z, planner.STOP):
                return self.log(f"평평함. 쓸기 {n}번, 최대 차이 {' -> '.join(f'{w:.1f}' for w in worst)} mm")
            if n == self.max_strokes:
                return self.log(f"{n}번 쓸어도 평평하지 않음. 최대 차이 {' -> '.join(f'{w:.1f}' for w in worst)} mm")
            if len(worst) > 2 and min(worst[-2:]) >= min(worst[:-2]):
                self.log("주의: 두 번 이어서 나아지지 않음")
            self.observation = (n + 1, z, p, info)
            if getattr(self, "wall_edges", False) and not self.absolute and self.start:
                self.set_reference(info, name)
            act = self.one(n, z, area, p)
            if act is None:
                return
            before = z
            if getattr(self, "pipeline", False):
                area, z, info, got, name = self.after_sweep(f"map_{n + 1}", area, (info, got))
                if self.live is not None:
                    self.log(f"이동 지도 {self.live.frames}장, 선계획 준비 {self.live.proposal is not None}")
                    while self.live.messages:
                        self.log(self.live.messages.popleft())
            else:
                self.stage = "복귀"
                self.go(self.view)
                area, z, info, got, name = self.look(f"map_{n + 1}", (info, got))
            cut = cut_depth(before, z, act)
            self.log(f"추가 파임 {'근거 부족' if cut is None else f'{cut:.2f} mm'} (기록만 함). 계획에 쓰는 값 {p.dig:.2f} mm")
            if getattr(self, "records", None) is not None:
                self.pending = (f"result_{n + 1}", before, z, act, area, p)
            else:
                self.note(self.compare, f"result_{n + 1}", before, z, sim.Bed(before, WALLS, p).push(act).z, act, area, p)
            worst.append(planner.score(z)[1])
            self.note(self.spilled, name, self.reference if self.absolute else area)

    def loop_batch(self):
        """한 번 찍은 지도로 batch 번을 골라 이어 쓰고 다시 찍기를 되풀이한다. 합격은 찍은 지도로만 본다."""
        area, z, info, got, self.first = self.look("map_0")
        p, worst, n = sim.Params(clear=self.clear, dig=DIG), [planner.score(z)[1]], 0
        while True:
            self.log(f"{n}번 쓴 뒤 블록 폭으로 평균 낸 높이의 최대 차이 {worst[-1]:.2f} mm (찍은 지도) (합격 {planner.LIMIT} 이하)")
            if planner.flat(z, planner.STOP) or n == self.max_strokes:
                how = f"평평함. 쓸기 {n}번" if planner.flat(z, planner.STOP) else f"{n}번 쓸어도 평평하지 않음"
                return self.log(f"{how}, 최대 차이 {' -> '.join(f'{w:.1f}' for w in worst)} mm")
            seen, since, self.queue = z, [], []
            while len(since) < self.batch and n < self.max_strokes and not (since and planner.flat(z, planner.STOP)):
                if not self.queue:
                    self.queue = self.ahead(n, z, p, min(self.batch - len(since), self.max_strokes - n))
                self.observation = (n + 1, z, p, info)
                try:
                    act = self.one(n, z, area, p)
                except Exhausted as e:
                    if not since:
                        raise
                    self.log(f"{e}. 다시 찍고 고름")
                    break
                if act is None:
                    return
                since.append(act)
                z, n = sim.Bed(z, WALLS, p).push(act).z, n + 1
                self.log(f"{n}번 쓴 뒤 최대 차이 {planner.score(z)[1]:.2f} mm (예상, 찍지 않음)")
            expect = z
            if self.pipeline:
                area, z, info, got, name = self.after_sweep(f"map_{n}", area, (info, got))
            else:
                self.stage = "복귀"
                self.go(self.view)
                area, z, info, got, name = self.look(f"map_{n}", (info, got))
            worst.append(planner.score(z)[1])
            self.log(f"{len(since)}번을 이어 쓰고 찍음. 최대 차이 예상 {planner.score(expect)[1]:.2f}, 실제 {worst[-1]:.2f} mm. 높이 예상 오차 {np.sqrt(np.mean((z - expect) ** 2)):.2f} mm, 평균 높이 {np.mean(seen):.2f} → {np.mean(z):.2f} mm")
            self.note(np.savez_compressed, os.path.join(self.out, f"batch_{n}.npz"), before=seen, expect=expect, after=z, acts=np.array(since), dig=p.dig)
            self.note(self.spilled, name, area)

    def run(self):
        if self.holding and not self.start:
            raise ValueError("계획 전용 모드에서 held:=true를 사용할 수 없음")
        self.max_strokes = self.declare_parameter("max_strokes", LAST).value
        self.descent_speed = check_speed(self.declare_parameter("descent_speed", 10.0).value)
        if not 1 <= self.max_strokes <= LAST:
            raise ValueError(f"max_strokes는 1~{LAST} 범위의 정수여야 함")
        if not 1 <= self.batch <= 5:
            raise ValueError("batch는 1~5 범위의 정수여야 함")
        if self.batch > 1 and self.wall_edges:
            raise ValueError("batch는 wall_edges, absolute 와 함께 쓸 수 없음")
        if not self.find and self.descent_speed != 10.0:
            raise ValueError("descent_speed 변경은 카메라 잡기 find=true에서만 가능")
        if getattr(self, "wall_edges", False):
            self.log("벽 측정 방식은 정지 깊이 지도와 양옆 경계선")
        if getattr(self, "absolute", False):
            self.log("BASE 절대좌표 모드. 한 곳에서 시작·끝 간격 확인, 위치·각도 재정렬 없음")
        self.log(f"go={self.start} find={self.find} each={self.each} max_strokes={self.max_strokes} batch={self.batch} "
                 f"descent_speed={self.descent_speed} mm/s")
        ready = self.start and self.joints.any()
        if self.pipeline:
            before = self.check(self.holding, high=not ready)
            self.prepare()
        self.view = self.check(self.holding, high=not ready)
        if self.pipeline and max(stroke_node.gap(before, self.view)) > 1:
            raise RuntimeError("계산 준비 중 로봇 자세가 달라져 시작하지 않음")
        if ready:
            self.ready()
            self.view = self.check(self.holding)
        try:
            self.loop() if self.batch == 1 else self.loop_batch()
        except Exception as e:                       # Ctrl+C 는 여기로 오지 않고 바로 멈춘다
            if not self.holding or self.fault:
                raise
            self.log(f"이어서 할 수 없음: {e}. 스크래퍼를 반납함")
            self.finish()
            raise
        self.finish()
        self.close_pipeline(cancel=False)

    def finish(self):
        """쥐고 있으면 스크래퍼를 받침에 꽂고 찍는 자리로 돌아간다."""
        if self.holding:
            self.put()
            self.stage = "복귀"
            self.go(self.view)


def main():
    return stroke_node.main(Flatten)
