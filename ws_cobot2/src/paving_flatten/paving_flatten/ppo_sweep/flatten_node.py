"""평탄화 실행. 이동과 반납은 one_stroke 와 같다.

edges:=true 면 rolling에서 벽 옆 4 mm 에 안쪽 값을 복사하지 않고, 섞여 찍힌 벽 높이를 뺀 실측을 넣는다 (기본 false).
measure:=true 면 rolling에서 날을 내리기 전에 색 영상으로 벽 간격을 재고 맞춘다 (approach.py, 기본 false).
mode:=robust는 정책 파일 없이 한 지도에서 12조건 평균 비용으로 쓸기 순서를 담금질한다. go:=false면 묶음 전체를 저장한다.
묶음 중간에는 재측정과 손·물체 가림 판정이 없다. 묶음 끝에 재측정하고 남은 횟수 안에서만 다시 계획한다.
mode:=rolling은 PPO로 한 번씩 다시 고른다. 상한 기본 10회, 5회마다 및 종료 시 전체 촬영.
이동 중 예측을 갱신하고 날을 든 자리에서 새로 관측한 부분을 반영한다. 관측이 부족하면 조기에 전체 촬영한다.
pipeline은 adaptive 전용이다. 승인·파지·힘 정지는 모든 모드에 적용한다.

mode:=adaptive (기본값)

찍기 → 평평하면 끝 → 정책이 쓸기 하나를 고름 → 많이 밀면 날끝을 올림 → BASE 절대좌표로 바로 쓸기 → 찍는 자리로 가서 다시 찍기 → 되풀이
한 번 쓸 때마다 자갈이 날끝보다 얼마나 더 파였는지 재서 다음 쓸기의 높이에 쓴다.
스크래퍼는 첫 쓸기 전에 한 번 집고, 쥔 채로 찍고 판정하다가 다 끝나면 반납한다. 찍는 자리에서 쥔 스크래퍼는 화면 아래쪽에만 보여 인도를 가리지 않는다.
날을 내리기 전에 벽 간격, 날끝, 날 기울기를 재지 않고 자리도 다시 맞추지 않는다 (2026-12-28 사용자 결정). 계획한 시작·끝 자세를 그대로 보낸다.
쥔 날끝이 기준점에서 벗어난 양은 고정값 blade_side 로만 고친다. 날이 벽에 닿는 것은 힘 한도로만 알 수 있다.
ros2 run paving_flatten flatten --ros-args -p area:=lower -p bed:=bed.json -p handeye:=T_gripper2camera.npy -p policy:=ppo.pt -p python:=PyTorch가_있는_python3 [-p go:=true]

adaptive에서 go 를 주지 않으면 첫 쓸기만 골라 저장하고 로봇을 움직이지 않는다.
go:=true 여도 쓸 때마다 이 터미널에서 y 를 눌러야 움직인다. 한 번의 승인은 쓸기 하나에만 쓴다.
go:=true each:=false 면 묻지 않고 평평해질 때까지 이어서 쓴다 (2026-12-24 사용자 결정). 비상정지에 손을 두고 실행할 것.
find:=true 면 스크래퍼를 카메라로 찾아 잡는다 (camera_pick.py). 주지 않으면 one_stroke 처럼 정해진 자리 pick 에서 잡는다. each:=true 면 내려가기 전에 한 번 더 묻는다.
스크래퍼를 쥔 채 멈췄으면 held:=true 를 더해 이어서 한다. 집지 않고 시작하고, 끝나면 반납한다. 카메라로 잡았으면 run.log 의 잡을 자세를 pick 에 준다.
find:=true일 때 descent_speed는 잡기의 마지막 45 mm 하강 속도다 (실수 5.0~20.0 mm/s, 기본 10.0). 잡은 뒤 30 mm 는 30 mm/s 로 올린다 (2026-12-29 사용자 결정).
sweep_speed는 날을 내린 뒤 시작에서 끝까지 쓰는 속도다 (실수 10.0~30.0 mm/s, 기본 30.0).
rolling의 날 하강·상승은 10·200 mm/s, 쓸기 시작점 위와 전체 촬영 위치로 가는 공중 이동은 200 mm/s다.
adaptive·robust는 하강 2, 상승 50, 공중 이동 100 mm/s다. 잡기·반납 속도는 기존 설정을 쓴다.
max_strokes는 쓸기 횟수의 상한이다 (정수 1~15, 기본 15). 마지막 쓸기 뒤에도 다시 촬영하고 반납한다.
pipeline:=true 면 동작 전 상주 정책을 준비하고 쓸면서 다음 후보를 고른다. 다음 지도는 늘 VIEW로 돌아와 찍는다.
인도의 중심과 방향은 지도를 찍을 때 색 영상의 양옆 벽으로 맞춘다. 색 영상으로 구하지 못하면 멈추지 않고 깊이 지도의 벽 자리를 쓴다.
view:="[관절 각도 6개]" 를 주면 go:=true 일 때 먼저 곧게 위로 올라간 뒤 그 자리(찍는 자리)로 간다. 주지 않으면 찍는 자리에서 시작해야 한다.

그 자리에 멈추는 때 (스크래퍼를 쥔 채): 힘이 한도를 넘음, 로봇이 도착하지 못함, 스크래퍼를 찾거나 잡지 못함, 로봇이나 그리퍼가 대답하지 않음.
스크래퍼를 반납하고 끝내는 때: 평평함, 15번을 다 씀, 60초 동안 지도를 쓸 수 없음, 고른 쓸기 네 개를 모두 할 수 없음.
지도를 촬영할 때 인도 위에 손이나 물건이 있으면 치워질 때까지 기다리고, 치워진 뒤 5초 동안 그대로면 이어서 한다.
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

from . import bed_reference, blade, gripper, height_map as hmap, lookahead, planner, rim, robust, rolling, sand_sim as sim, stroke_node
from .accelerator import Accelerator
from ..regrasp import Regrasp
from .approach import Adrift, Approach, Refused
from .camera_pick import CameraPick, check_speed
from .choose import cut_depth, gentle
from .evaluate import WALLS
from .height_map import posx_to_matrix, transform
from .records import Records

LAST = 15                        # 쓸기 횟수의 한도. 학습과 같음
CLEAR = 2.4                      # 계획에서 날과 벽 사이 (mm). 폭 80 mm 인도에 날 75 mm 를 똑바로 두면 양쪽에 2.5 mm 남는다 (2026-12-24 사용자 결정)
WAIT, CALM = 60.0, 5.0           # 지도를 쓸 수 없으면 (사람 손 등) 이만큼 기다리며 다시 찍는다. 쓸 수 있게 된 뒤 이만큼 그대로여야 움직인다 (초)
SPIN = 10.0                      # 처음에 찍는 자리로 도는 속도 (도/초)
MAX_DIG = 3.8                    # 날끝 아래로 더 파이는 깊이의 추정 상한 (mm)
PICK_LIFT = 30.0                 # 스크래퍼를 잡은 뒤 들어 올리는 속도 (mm/s)
ROLLING_DOWN, ROLLING_UP, ROLLING_AIR = 10.0, 200.0, 200.0  # mm/s. 잡기용 descent_speed와 별개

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


class Flatten(Regrasp, Approach, CameraPick):
    wall_edges = True            # 지도를 찍을 때 색 영상도 받는다 (stroke_node.see)
    force = 20.0                 # 힘이 이만큼 넘게 변하면 멈춘다 (N)
    sweep_speed = 30.0           # 쓰는 속도 (mm/s). 1차의 마지막 실기 설정과 같음 (2026-12-28 사용자 요청. 이전 10)

    def __init__(self):
        super().__init__("flatten")
        p = lambda name, default: self.declare_parameter(name, default).value
        self.policy, self.python = (os.path.expanduser(p(k, d)) for k, d in (("policy", ""), ("python", "python3")))
        self.start, self.each, self.clear = p("go", False), p("each", True), float(p("clear", CLEAR))
        self.find, self.picks = p("find", False), 0                     # 카메라로 찾아 잡을지, 그렇게 잡은 횟수
        self.holding, self.fault, self.shift = p("held", False), False, np.zeros(2)
        self.joints = np.array(p("view", [0.0] * 6), float)
        self.pipeline = p("pipeline", False)
        self.rolling = False
        self.edges = p("edges", False)                                   # rolling에서 벽 옆 4 mm 도 실측으로 넣을지 (rolling.unmix)
        self.measuring, self.known, self.wall = p("measure", False), {}, None      # rolling에서 내리기 전에 벽 간격을 잴지 (approach.py)
        self.topic = p("topic", "/camera/depth/color/points")
        self.worker = self.live = self.records = self.pending = self.reference = None
        self.options = {}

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
            if self.rolling:
                self.live.advance(stamp, pose)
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
        self.holding = True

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
        width, lifted = self.grab(near["pose"], descent_speed=self.descent_speed, lift_speed=PICK_LIFT)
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

    def shoot(self, name, last):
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
                    return *self.follow(folder, area, z, info), info, got, folder
            except (RuntimeError, ValueError) as e:
                bad, why = time.monotonic(), e
                self.log(f"기다림: 인도 위에 손이나 물건이 있으면 치울 것. 치운 뒤 {CALM:.0f}초 동안 그대로면 이어서 움직임 ({e})")
            time.sleep(1)
        raise RuntimeError(f"{WAIT:.0f}초 동안 지도를 쓸 수 없음: {why}")

    def follow(self, folder, area, z, info):
        """정책 입력과 BASE 변환에 똑같은 작업 구역을 사용한다."""
        self.reference = None
        try:
            self.set_reference(info, folder)
        except (KeyError, ValueError) as e:
            self.log(f"색 영상으로 인도 중심을 구하지 못해 깊이 지도의 벽 자리를 씀: {e}")
        if self.reference is not None:
            # 도면의 벽은 그대로 두고 304 × 80 mm 정책 격자의 중심만 같은 곳에 맞춘다.
            area = replace(self.reference, length=sim.SHAPE[0] * sim.CELL, width=sim.SHAPE[1] * sim.CELL)
        else:
            move = settle(info["bed_faces"], self.shift)
            if not self.shift.any() and np.abs(move).max() <= stroke_node.MOVED:
                if not getattr(self, "rolling", False):
                    return area, z
                move = self.shift
            self.shift = move
            area = replace(area, center=tuple(area.to_base(np.array([area.length, area.width]) / 2 + move).tolist()))
            self.log(f"벽이 {np.round(info['bed_shift'], 1).tolist()} mm 옮겨져 찍힘. 구역을 {np.round(move, 1).tolist()} mm 옮겨 맞춤")
        if getattr(self, "rolling", False):
            area = replace(area, length=sim.SHAPE[0] * sim.CELL, width=sim.SHAPE[1] * sim.CELL)
            grid = rolling.stopped(os.path.join(self.out, folder), info, area)
            self.measured = rolling.measured(grid)
            z = hmap.plan_grid(grid, sim.SHAPE, sim.CELL)
            if self.edges:
                copied, z = z, rolling.to_walls(os.path.join(self.out, folder), info, area, z)
                self.log(f"벽 옆 4 mm 실측 사용. 복사한 값보다 평균 {(z - copied)[z != copied].mean() if (z != copied).any() else 0:+.2f} mm, "
                         f"최대 편차 {planner.score(copied)[1]:.3f} → {planner.score(z)[1]:.3f} mm")
            return area, z
        points = np.load(os.path.join(self.out, folder, "raw.npz"))["points"].astype(float)
        local = area.to_local(transform(points, np.array(info["T_base_cloud"])))
        # 정책 칸 중심이 측정 칸 경계에 걸리지 않게 양쪽 두 칸씩 뺀다.
        margin = 2 * sim.CELL if self.reference is not None else 3.0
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

    def set_reference(self, info, folder):
        """이번 정지 지도의 위치와 같은 시간대에 찍힌 양옆 경계의 방향을 결합한다."""
        if self.wall_photo is None:
            raise ValueError("깊이 지도와 함께 찍힌 색 영상이 없음")
        area = bed_reference.reference(info)
        image, K, stamp = self.wall_photo
        H = np.load(info["handeye"])
        hide = blade.cover(K, H) if self.holding else None
        self.reference, evidence = rim.heading(image, K, posx_to_matrix(info["tcp"]) @ H, area, hide, centerline=True)
        with open(os.path.join(self.out, folder, "walls.json"), "w") as f:
            json.dump(dict(stamp_ns=stamp, area=vars(self.reference), **evidence), f, ensure_ascii=False, indent=1)
        self.log(f"정지 지도 양옆 경계 {evidence['support']}구간, 중심 {np.round(self.reference.center, 3).tolist()} mm, 방향 {self.reference.yaw:.3f}도, "
                 f"잔차 {evidence['residual_mm']:.2f} mm")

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
        env |= {"PYTHONPATH": os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))), "CUDA_VISIBLE_DEVICES": "", "OMP_NUM_THREADS": "2"}
        try:
            r = subprocess.run([self.python, "-m", "paving_flatten.ppo_sweep.choose", self.policy, given], env=env, capture_output=True, text=True, timeout=60)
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

    def sweep(self, act, area, plan):
        """계획한 시작·끝 자세를 그대로 보낸다. 내리기 전에 재거나 옮겨 맞추지 않는다. 반환: 쓸기."""
        self.stage, start = "시작 자리 위로", plan[0]
        try:
            above = [*start[:2], start[2] + stroke_node.UP - act[5], *start[3:]]
            if self.rolling:
                if self.measuring:
                    return self.measured_sweep(act, area, plan)
                self.go(above, speed=ROLLING_AIR)
            else:
                self.go(above)
        except stroke_node.Late as e:                                    # 공중에서 닿지 못했다. 로봇이 멀쩡하면 다른 쓸기를 고른다
            self.expected = self.check(self.holding, high=False)
            self.fault = False
            raise Refused(str(e)) from None
        return self.execute_stroke(plan, area, act)

    def measured_sweep(self, act, area, plan):
        """벽 간격을 재고 맞춘 자리에서 쓴다. 취소하면 지금 자리를 다음 쓸기의 출발 자리로 삼는다."""
        step, z, p, _ = self.observation
        try:
            real, ends = self.approach(act, area, plan, ROLLING_AIR)
            if np.abs(real - act).max() > .1:                            # 옮긴 쓸기로 예측 지도를 다시 만든다
                bed, self.stages = sim.Bed(z, WALLS, p), [z]
                new = bed.push(real, see=lambda s, _: self.stages.append(s.z.copy()))
                self.stages[-1] = new.z
                spill = new.amount()[1] - bed.amount()[1]
                if not np.isfinite(new.z).all() or not spill <= 0.11:
                    raise Refused(f"벽을 피해 옮기면 밖으로 {spill:.2f} mL 흘릴 것으로 계산됨")
        except Refused:
            self.expected = self.state()[0]
            raise
        self.log(f"실제로 쓸 자리 (mm, 도) 시작·끝 {np.round(ends, 3).tolist()}, 계획에서 옮긴 양 {np.round(real[:4] - act[:4], 1).tolist()}")
        plan[:] = ends                                                   # 다음 출발 자리 확인에도 쓴다
        return self.execute_stroke(ends, area, real)

    def execute_stroke(self, ends, real, command):
        """시작·끝 자세로 하강, 쓸기, 상승한다."""
        self.stage = "쓸기"
        time.sleep(0.3)
        rest, end = [], time.monotonic() + 0.5
        while time.monotonic() < end:
            rest.append(self.state()[1])
        rest = np.mean(rest, 0)
        down, up = 2.0, 50.0
        if getattr(self, "rolling", False):
            down, up = ROLLING_DOWN, ROLLING_UP
            step, z, p, info = self.observation
            self.live = rolling.RollingSweep(self.out, step, real, info, z, command, p, self.topic, ends, self.stages)
            try:
                self.live.start()
            except Exception as e:
                self.live.messages.append(f"이동 관측 시작 실패: {e}")
                self.live.close()
        elif getattr(self, "pipeline", False):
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
            self.move(ends[0], down, rest)
            self.move(ends[1], self.sweep_speed, rest)
            if getattr(self, "rolling", False):
                self.live.advance(time.time(), ends[1])
            self.move([*ends[1][:2], stroke_node.top(ends[1]), *ends[1][3:]], up, rest)
            if getattr(self, "rolling", False) and self.live.camera_thread is not None:
                # 상승 후 촬영 시각 앞뒤로 자세를 계속 공급한다. 이동 중에는 기다리지 않는다.
                self.live.raised = time.time()
                deadline = time.monotonic() + 0.5
                self.fault = True
                while (self.live.camera_thread.is_alive() and time.monotonic() < deadline
                       and not self.live.observed.wait(.01)):
                    _, force = self.state()
                    if not np.isfinite(force).all() or np.linalg.norm(force - rest) > self.force:
                        raise stroke_node.Touch("상승 뒤 관측 중 힘 이상")
                self.fault = False
        finally:
            if getattr(self, "live", None) is not None:
                self.live.stop.set()
        return command

    def checked(self, z, n, p, flip):
        """선계획도 실측에서 새로 고른 후보와 같은 검사를 거친다."""
        candidate = self.choose(z, n, p, flip)
        # 학습 모형의 반두께는 2.5 mm, 실제 날 단면은 최대 3.4 mm다. 실제 단면으로 범위를 제한한 경로로 밀림·넘침을 검사한다.
        if np.abs(sim.limit(candidate, p=p)[0] - candidate).max() > .01:
            raise Refused("정책 후보가 계획 범위를 벗어남")
        candidate = sim.limit(candidate, p=replace(p, half_thick=max(p.half_thick, blade.EDGE[-1][1])))[0]
        act = lookahead.validated_action(gentle(z, candidate, p))
        try:
            low, push = self.allow(z, act, p)
        except RuntimeError as e:
            raise Refused(str(e)) from None
        bed = sim.Bed(z, WALLS, p)
        if getattr(self, "rolling", False):
            self.stages = [z]
            new = bed.push(act, see=lambda step, _: self.stages.append(step.z.copy()))
            self.stages[-1] = new.z
        else:
            new = bed.push(act)
        spill = new.amount()[1] - bed.amount()[1]
        if not np.isfinite([low, push, spill]).all() or not np.isfinite(new.z).all():
            raise Refused("쓸기 검사 결과가 유한하지 않음")
        if spill > 0.11:
            raise Refused(f"밖으로 {spill:.2f} mL 흘릴 것으로 계산됨")
        if flip in self.options and planner.score(new.z)[1] >= planner.score(z)[1]:
            raise Refused("실측 지형에서 선계획의 예상 편차가 줄지 않음")
        return act, low, push, new

    def one(self, n, z, area, p):
        """쓸기 하나를 골라 쓴다. 할 수 없는 쓸기면 지도를 뒤집어 다른 쓸기를 고른다. 반환: 실제로 쓴 쓸기. 계획만 하거나 작업자가 끝내면 None."""
        self.options = self.live.candidates(n, z, p, self.log) if not self.rolling and self.live is not None and self.worker.enabled else {}
        order = list(self.options) + [i for i in range(4) if i not in self.options]
        while order:
            flip, started = order.pop(0), time.monotonic()
            try:
                try:
                    act, low, push, new = self.checked(z, n, p, flip)
                except Refused as e:
                    if flip not in self.options:
                        raise
                    self.log(f"선계획 {flip} 폐기 후 실측 재계획: {e}")
                    self.options.pop(flip)
                    act, low, push, new = self.checked(z, n, p, flip)
                plan = gripper.from_stroke(act, area, side=self.side)
                if self.rolling and (not np.isfinite(plan).all() or any(
                        stroke_node.top(q) < q[2] + stroke_node.UP - act[5+i] for i, q in enumerate(plan))):
                    raise Refused("쓸기 경로의 공중 이동 높이 부족 또는 자세 오류")
                self.log(f"BASE 절대좌표 (mm, 도) 시작·끝 {np.round(plan, 3).tolist()}")
                if self.pipeline:
                    source = "선계획 재검증" if flip in self.options else "실측 계획"
                    self.log(f"{source} 방향 {flip} 검사 완료 {time.monotonic() - started:.3f}초")
                if self.records is not None:
                    self.enqueue_result()
                save = self.records.plan if self.records is not None and not self.each else self.save
                self.note(save, f"plan_{n + 1}", {"act": act.tolist(), "gripper_poses": plan, "blade_side": self.side, "clear": p.clear, "dig": p.dig,
                                            "push_mL": push, "lowest_blade": low, "flip": flip, "plan_area": vars(area)}, area, act, before=z, expect=new.z)
                text = (f"{n + 1}번째 쓸기: 길이 {act[0]:.0f} → {act[2]:.0f} mm, 폭 {act[1]:.0f} → {act[3]:.0f} mm, 날 {act[4]:.0f}도, 날끝 높이 {act[5]:.1f} → {act[6]:.1f} mm, 미는 양 {push:.1f} mL. "
                        f"예상 최대 차이 {planner.score(z)[1]:.2f} → {planner.score(new.z)[1]:.2f} mm. 그림 {self.out}/plan_{n + 1}.png")
                self.log(text)
                if not self.start:
                    return self.log("로봇은 움직이지 않음. 그림을 확인한 뒤 움직이려면 -p go:=true")
                if self.rolling:
                    self.fault = True
                    high = self.expected is self.view
                    actual = self.check(self.holding, high=high)
                    if not np.isfinite(actual).all() or max(stroke_node.gap(actual, self.expected)) > 1:
                        raise RuntimeError("쓸기 전 로봇 자세가 달라짐")
                    self.fault = False
                    if self.each and not self.approved(text + "\n부분 관측으로 이어서 쓸 수 있습니다. 작업 구역을 확인하세요.", high=high):
                        return self.log(f"작업자가 끝냄. 쓸기 {n}번")
                elif self.each and not self.approved(text + f"\n{'' if self.holding else '스크래퍼를 집어 '}벽 간격을 재지 않고 바로 한 번 쓸고, 쥔 채로 찍는 자리에서 다시 찍습니다."):
                    return self.log(f"작업자가 끝냄. 쓸기 {n}번")
                if not self.grasp_ready():
                    return None
                command = self.sweep(act, area, plan)
                if self.rolling:
                    end = plan[1]
                    self.expected = [*end[:2], stroke_node.top(end), *end[3:]]
                return command
            except Refused as e:
                self.log(f"이 쓸기는 하지 않음: {e}. {'다른 쓸기를 고름' if flip < 3 else ''}")
                if isinstance(e, Adrift) and self.regrasp(n, e):
                    self.expected, order = self.state()[0], [flip, *(i for i in range(4) if i != flip)]      # 같은 쓸기부터 다시 해 본다
        raise RuntimeError("고른 쓸기 네 개를 모두 할 수 없음")

    def rolling_loop(self):
        """전체 촬영 간에도 최신 지도로 한 번씩 선택한다. 실측과 예측을 구분한다."""
        area, z, info, got, self.first = self.look("map_0")
        self.expected = self.view
        p, depth = sim.Params(clear=self.clear), []
        full = True
        for n in range(self.max_strokes + 1):
            source = "전체 실측" if full else "부분 실측과 예측"
            self.log(f"rolling {n}회 후 {source} 최대 편차 {planner.score(z)[1]:.3f} mm, 8 mm 칸 {np.abs(rolling.small(z)).max():.3f} mm")
            if full and rolling.finished(z):
                return self.log(f"평평함. 쓸기 {n}번 실측 합격 (기준 {rolling.STOP} mm, 8 mm 칸 {rolling.SMALL} mm)")
            if n == self.max_strokes:
                return self.log(f"쓸기 {n}번 상한 도달. 실측 미달")

            step, before = n + 1, self.measured
            self.observation = (step, z, p, info)
            started = time.monotonic()
            act = self.one(n, z, area, p)
            if act is None:
                return
            partial = self.live.finish()
            for message in self.live.messages:
                self.log(message)
            predicted = self.live.prediction
            fused = rolling.merge(predicted, partial, act)
            reason = ("종료" if step == self.max_strokes else "정기" if step % rolling.EVERY == 0
                      else "부분 관측 부족" if fused is None else "평탄 확인" if rolling.finished(fused) else "")
            full = bool(reason)
            if full:
                self.stage = "복귀"
                self.log(f"rolling {step}회 전체 촬영 ({reason})")
                self.go(self.view, speed=ROLLING_AIR)
                self.expected = self.view
                previous = area
                area, z, info, got, folder = self.look(f"map_{step}", (info, got))
                # 새 중심과 방향은 다음 계획에 쓰고, 파임은 명령할 때의 좌표로 비교한다.
                after = rolling.measured(rolling.stopped(os.path.join(self.out, folder), info, previous))
                self.note(self.spilled, folder, self.reference or area)
            else:
                z, after = fused, partial
                self.measured = partial

            # before와 after는 미관측 칸이 NaN이다. 예측과 보간은 추정기에 전달하지 않는다.
            cut = cut_depth(before, after, act)
            estimated = rolling.fit(before, after, act, MAX_DIG) if cut is not None else None
            old = p.dig
            if estimated is not None:
                depth.append(estimated)
                p = replace(p, dig=min(float(np.mean(depth)), MAX_DIG))
            less = rolling.shallow(before, after, act, p.dig) if estimated is None else None
            if less is not None:                                         # 앞의 값과 맞지 않으므로 평균하지 않고, 다음에 제대로 파이면 그 값부터 새로 모은다
                depth.clear()
                p = replace(p, dig=less)
            pairs = int((np.isfinite(before) & np.isfinite(after)).sum())
            value = "예상보다 덜 파임, 줄임" if less is not None else "근거 부족, 유지" if estimated is None else f"{estimated:.3f} mm"
            self.log(f"rolling {step}회 {time.monotonic()-started:.2f}초, 이동 {self.live.frames}장, "
                     f"전후 실측 {pairs}칸, 추가 파임 {value}, 보정 {old:.3f} → {p.dig:.3f} mm")
            self.note(np.savez_compressed, os.path.join(self.out, f"rolling_{step}.npz"),
                      before=before, observed=after, expect=predicted, next_map=z, act=act, reason=reason,
                      dig_before=old, dig_after=p.dig, cut=np.nan if cut is None else cut,
                      estimated=np.nan if estimated is None else estimated, full=full,
                      progress=np.asarray(self.live.timeline))

    def robust_loop(self):
        """촬영 한 번당 한 묶음. 실제 결과를 확인한 뒤에만 다음 묶음을 계획한다."""
        p = sim.Params(clear=self.clear, half_thick=blade.EDGE[-1][1])

        def allowed(before, act, case):
            try:
                low, push = self.allow(before, lookahead.validated_action(act), case)
            except (ValueError, RuntimeError):
                return False
            return np.isfinite([low, push]).all()

        area, z, info, got, self.first = self.look("map_0")
        n = 0
        while True:
            if z.shape != sim.SHAPE or not np.isfinite(z).all():
                raise ValueError("실측 지도 오류")
            worst = float(planner.score(z)[1])
            self.log(f"robust 실측 {n}회 후 최대 편차 {worst:.3f} mm")
            if planner.flat(z, planner.LIMIT):
                return self.log(f"평평함. 쓸기 {n}번 실측 합격")
            if n == self.max_strokes:
                return self.log(f"쓸기 {n}번 상한 도달. 실측 미달")

            self.stage = "일괄 계획"
            started = time.monotonic()
            path, search = robust.plan(z, p, self.max_strokes - n, allowed, seed=0)
            poses = [gripper.from_stroke(a, area, side=self.side) for a in path.actions]
            for (start, end), act in zip(poses, path.actions):
                if (not np.isfinite([start, end]).all() or stroke_node.top(start) < start[2] + stroke_node.UP - act[5]
                        or stroke_node.top(end) < end[2] + stroke_node.UP - act[6]):
                    raise RuntimeError("쓸기 경로의 공중 이동 높이 부족 또는 자세 오류")
            name = os.path.join(self.out, f"robust_{n}")
            summary = dict(seed=0, measured_mm=worst, plan_area=vars(area), clear=p.clear, blade_side=self.side,
                           actions=[a.tolist() for a in path.actions], gripper_poses=poses, cases=path.metrics(),
                           travel_mm=path.travel, sweep_mm=path.distance, score=path.cost(),
                           seconds=time.monotonic() - started, search=search)
            with open(name + ".json", "w") as f:
                json.dump(summary, f, allow_nan=False)
            np.savez_compressed(name + ".npz", before=z, predictions=np.stack([b.z for b in path.beds]))
            prediction = max(r["worst_mm"] for r in summary["cases"])
            self.log(f"robust 담금질 {search.get('evaluated', 0)}개 평가, J={summary['score']:.4f}, "
                     f"{len(poses)}회 쓸기, 최악 예상 {prediction:.2f} mm, "
                     f"계산 {summary['seconds']:.2f}초, 계획 {name}.json")
            if not poses:
                raise RuntimeError("개선 가능한 일괄 경로 없음. 실측 미달")
            if not self.start:
                return self.log("계획 전용. 일괄 경로만 저장하고 로봇은 움직이지 않음")

            expected = self.view
            for i, (act, plan) in enumerate(zip(path.actions, poses)):
                self.fault = True
                actual = self.check(self.holding, high=i == 0)
                if not np.isfinite(actual).all() or max(stroke_node.gap(actual, expected)) > 1:
                    raise RuntimeError("일괄 쓸기 전 로봇 자세가 달라짐")
                self.fault = False
                text = f"{n + 1}번째 쓸기 (묶음 {i + 1}/{len(poses)}) BASE {np.round(plan, 2).tolist()}"
                self.log(text)
                if self.each and not self.approved(text + "\n중간 촬영 없이 진행합니다. 작업 구역을 확인하세요.", high=i == 0):
                    return self.log(f"작업자가 끝냄. 쓸기 {n}번")
                if not self.grasp_ready():
                    return
                self.sweep(act, area, plan)
                n += 1
                self.log(f"robust 쓸기 {n}번 완료")
                end = plan[1]
                expected = [*end[:2], stroke_node.top(end), *end[3:]]

            self.stage = "복귀"
            self.go(self.view)
            area, z, info, got, folder = self.look(f"map_{n}", (info, got))
            self.note(self.spilled, folder, self.reference or area)

    def grasp_ready(self):
        if not self.holding:
            self.pick()
            if not self.holding:
                return False
        if self.width is None or not np.isfinite(self.width) or abs(self.width - stroke_node.HELD) > 2:
            self.fault = True
            raise RuntimeError(f"스크래퍼를 놓침: 그리퍼 폭 {self.width} mm")
        return True

    # ---- 순서
    def loop(self):
        area, z, info, got, self.first = self.look("map_0")
        p, depth, worst = sim.Params(clear=self.clear), [], [planner.score(z)[1]]          # dig 는 학습(ppo.Env)과 같은 시작값에서 시작하고 쓸 때마다 잰 값으로 바꾼다
        for n in range(self.max_strokes + 1):
            self.log(f"{n}번 쓴 뒤 블록 폭으로 평균 낸 높이의 최대 차이 {worst[-1]:.2f} mm (합격 {planner.LIMIT} 이하)")
            if planner.flat(z, planner.STOP):
                return self.log(f"평평함. 쓸기 {n}번, 최대 차이 {' -> '.join(f'{w:.1f}' for w in worst)} mm")
            if n == self.max_strokes:
                return self.log(f"{n}번 쓸어도 평평하지 않음. 최대 차이 {' -> '.join(f'{w:.1f}' for w in worst)} mm")
            if len(worst) > 2 and min(worst[-2:]) >= min(worst[:-2]):
                self.log("주의: 두 번 이어서 나아지지 않음")
            self.observation = (n + 1, z, p, info)
            act = self.one(n, z, area, p)
            if act is None:
                return
            before, act_p = z, p
            self.stage = "복귀"
            self.go(self.view)
            area, z, info, got, name = self.look(f"map_{n + 1}", (info, got))
            if getattr(self, "live", None) is not None:
                self.log(f"이동 지도 {self.live.frames}장, 선계획 준비 {self.live.proposal is not None}")
                while self.live.messages:
                    self.log(self.live.messages.popleft())
            cut = cut_depth(before, z, act)
            if cut is not None:
                depth.append(cut)
                p = replace(p, dig=min(float(np.mean(depth)), MAX_DIG))
            measured = "근거 부족으로 갱신 안 함" if cut is None else f"{cut:.2f} mm"
            self.log(f"추가 파임 {measured} (유효 {len(depth)}회). 추정값 {act_p.dig:.2f} → {p.dig:.2f} mm")
            if getattr(self, "records", None) is not None:
                self.pending = (f"result_{n + 1}", before, z, act, area, act_p)
            else:
                self.note(self.compare, f"result_{n + 1}", before, z, sim.Bed(before, WALLS, act_p).push(act).z, act, area, act_p)
            worst.append(planner.score(z)[1])
            self.note(self.spilled, name, self.reference or area)

    def run(self):
        if self.holding and not self.start:
            raise ValueError("계획 전용 모드에서 held:=true를 사용할 수 없음")
        mode = self.declare_parameter("mode", "adaptive").value
        if mode not in ("adaptive", "rolling", "robust") or (mode != "adaptive" and self.pipeline):
            raise ValueError("mode는 adaptive, rolling 또는 robust. pipeline은 adaptive 전용")
        self.rolling = mode == "rolling"
        if mode in ("robust", "rolling"):
            if len(self.side) != 2 or not np.isfinite(self.side).all() or max(map(abs, self.side)) > 10:
                raise ValueError("blade_side는 ±10 mm 안의 두 값이어야 함")
            if not np.isfinite(self.clear) or self.clear < 0:
                raise ValueError("clear는 유한한 0 이상의 간격이어야 함")
        limit = rolling.LAST if self.rolling else LAST
        self.max_strokes = self.declare_parameter("max_strokes", limit).value
        self.descent_speed = check_speed(self.declare_parameter("descent_speed", 10.0).value, 20.0)
        if not 1 <= self.max_strokes <= limit:
            raise ValueError(f"max_strokes는 1~{limit} 범위의 정수여야 함")
        self.sweep_speed = self.declare_parameter("sweep_speed", Flatten.sweep_speed).value
        if not 10.0 <= self.sweep_speed <= 30.0:
            raise ValueError("sweep_speed는 10.0~30.0 mm/s 범위의 실수여야 함")
        if not self.find and self.descent_speed != 10.0:
            raise ValueError("descent_speed 변경은 카메라 잡기 find=true에서만 가능")
        if mode == "robust":
            self.log("mode=robust BASE 절대좌표. 묶음 중간에는 촬영과 손·물체 가림 판정이 없음. 작업 구역을 계속 확인할 것")
        elif self.rolling:
            self.log("mode=rolling 매회 PPO 선택, 상승 후 부분 관측, 5회마다 전체 촬영. 부분 시야 밖의 작업 구역을 확인할 것")
            self.log(f"내리기 전 벽 간격 측정 {'켬' if self.measuring else '끔'}. 날의 앞뒤 기울기는 재지 않음")
            self.log(f"rolling 속도(mm/s) 공중 {ROLLING_AIR}, 날 하강 {ROLLING_DOWN}, 쓸기 {self.sweep_speed}, 날 상승 {ROLLING_UP}")
        else:
            self.log("정책이 고른 쓸기를 BASE 절대좌표로 바로 실행. 내리기 전 벽 간격·날 측정과 재정렬 없음")
        self.log(f"go={self.start} find={self.find} each={self.each} max_strokes={self.max_strokes} "
                 f"descent_speed={self.descent_speed} mm/s sweep_speed={self.sweep_speed} mm/s")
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
            if mode == "robust":
                self.robust_loop()
            elif self.rolling:
                self.rolling_loop()
            else:
                self.loop()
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
