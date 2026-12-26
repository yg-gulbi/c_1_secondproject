"""학습한 정책이 고른 쓸기를 평평해질 때까지 이어서 쓴다. 이동과 반납은 one_stroke 와 같다.

찍기 → 평평하면 끝 → 정책이 쓸기 하나를 고름 → 많이 밀면 날끝을 올림 → 벽 간격을 재고 맞추기 → 쓸기 → 찍는 자리로 가서 다시 찍기 → 되풀이
한 번 쓸 때마다 자갈이 날끝보다 얼마나 더 파였는지 재서 다음 쓸기의 높이에 쓴다. 두 촬영에서 회전이 확인되면 받침에 꽂았다가 다시 쥔다.
쥔 날의 각도가 불확실하면 같은 자세에서 한 번 더 찍는다. 그래도 판단할 수 없으면 쥔 채 멈춘다.
스크래퍼는 첫 쓸기 전에 한 번 집고, 쥔 채로 찍고 판정하다가 다 끝나면 반납한다. 찍는 자리에서 쥔 스크래퍼는 화면 아래쪽에만 보여 인도를 가리지 않는다.
날을 내리기 전에 카메라로 벽과의 간격을 잰다. 벽에 바짝 붙은 쓸기는 안쪽으로 옮기고, 그래도 할 수 없으면 날을 내리지 않고 다른 쓸기를 고른다.
ros2 run paving_flatten flatten --ros-args -p area:=lower -p bed:=bed.json -p handeye:=T_gripper2camera.npy -p policy:=ppo.pt -p python:=PyTorch가_있는_python3 [-p go:=true]

go 를 주지 않으면 첫 쓸기만 골라 저장하고 로봇을 움직이지 않는다.
go:=true 여도 쓸 때마다 이 터미널에서 y 를 눌러야 움직인다. 한 번의 승인은 쓸기 하나에만 쓴다.
go:=true each:=false 면 묻지 않고 평평해질 때까지 이어서 쓴다 (2026-12-24 사용자 결정). 비상정지에 손을 두고 실행할 것.
find:=true 면 스크래퍼를 카메라로 찾아 잡는다 (camera_pick.py). 주지 않으면 one_stroke 처럼 정해진 자리 pick 에서 잡는다. each:=true 면 내려가기 전에 한 번 더 묻는다.
스크래퍼를 쥔 채 멈췄으면 held:=true 를 더해 이어서 한다. 집지 않고 시작하고, 끝나면 반납한다. 카메라로 잡았으면 run.log 의 잡을 자세를 pick 에 준다.
find:=true일 때 descent_speed는 잡기와 재파지의 마지막 45 mm 하강 속도다 (실수 5.0~10.0 mm/s, 기본 10.0).
max_strokes는 쓸기 횟수의 상한이다 (정수 1~15, 기본 15). 마지막 쓸기 뒤에도 다시 촬영하고 반납한다.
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

from . import blade, gripper, height_map as hmap, planner, sand_sim as sim, stroke_node
from .camera_pick import CameraPick, check_speed
from .choose import cut_depth, gentle
from .evaluate import WALLS
from .gap_node import GapNode, WallNotFound
from .height_map import posx_to_matrix, transform

LAST = 15                        # 쓸기 횟수의 한도. 학습과 같음
CLEAR = 2.4                      # 계획에서 날과 벽 사이 (mm). 폭 80 mm 인도에 날 75 mm 를 똑바로 두면 양쪽에 2.5 mm 남는다 (2026-12-24 사용자 결정)
NEAR, ROOM = 1.0, 2.0            # 내리기 전에 잰 간격이 NEAR 보다 좁으면 내리지 않는다. 벽에서 ROOM 보다 가까운 쓸기는 그만큼 안쪽으로 옮겨 쓴다 (mm)
FAR, SAME = 5.0, 0.5             # 계획한 자리에서 이보다 많이 옮겨야 하면 벽을 잘못 찾은 것이다 (옆 돌기까지 16). 이만큼 안으로 맞으면 더 옮기지 않는다 (mm)
ALIGN = 5                        # 날을 맞추려고 옮기는 횟수
WAIT, CALM = 60.0, 5.0           # 지도를 쓸 수 없으면 (사람 손 등) 이만큼 기다리며 다시 찍는다. 쓸 수 있게 된 뒤 이만큼 그대로여야 움직인다 (초)
SPIN = 10.0                      # 처음에 찍는 자리로 도는 속도 (도/초)
TURN = 5.0                       # 쥔 스크래퍼가 처음 쥐었을 때보다 이만큼 넘게 돌아갔으면 다시 쥔다 (도)
MAX_DIG = 3.8                    # 날끝 아래로 더 파이는 깊이의 추정 상한 (mm)
TILT_FRAMES, TILT_SPAN = 5, 1.5  # 최소 장수와 사진 80% 이상의 각도 범위 (도). 12월 26일 촬영 기준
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


class Refused(RuntimeError):
    """이 쓸기만 할 수 없다. 날을 내리지 않았으므로 다른 쓸기를 고르면 된다."""


class Turned(RuntimeError):
    """스크래퍼가 손 안에서 돌아갔다. 날을 내리지 않았으므로 받침에 꽂았다가 다시 쥐면 된다."""


def stable_tilt(angles, selected, reference):
    """벽 간격 대표 사진을 포함해 각도와 회전 판정이 일치하는 묶음의 중앙값. 불확실하면 None."""
    angles = np.asarray(angles, dtype=float)
    if angles.ndim != 1 or len(angles) < TILT_FRAMES or not np.isfinite(angles).all() or not np.isfinite(selected):
        return None
    near = np.sort(angles)
    if np.ptp(near) > TILT_SPAN:
        # 양 끝에 치우친 값이 있을 때만 가장 촘촘한 80%를 쓴다.
        groups = np.lib.stride_tricks.sliding_window_view(near, len(near) - len(near) // 5)
        near = groups[np.argmin(np.ptp(groups, axis=1))]
    if np.ptp(near) > TILT_SPAN or not near[0] <= selected <= near[-1]:
        return None
    if reference is not None:
        delta = near - reference
        if not (np.all(np.abs(delta) <= TURN) or np.all(delta > TURN) or np.all(delta < -TURN)):
            return None
    return float(np.median(near))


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
        self.fresh, self.tilt = False, None                              # 쥔 뒤 아직 쓸지 않았는지, 처음 쥐었을 때의 기울기
        self.last_angle_stamp = 0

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

    def pick(self, again=False):
        """스크래퍼를 쥔다. again: 방금 꽂은 자리를 알므로 멀리서 찾지 않는다. 작업자가 잡지 말라고 하면 쥐지 않고 돌아온다."""
        if not self.find:
            super().pick()
        elif not self.hunt(again):
            return
        self.holding, self.fresh, self.tilt = True, True, None

    def hunt(self, again):
        """카메라로 찾아 잡는다. 반환: 잡았는지. 못 찾거나 잘못 잡으면 RuntimeError."""
        self.picks, self.stage, spot = self.picks + 1, "찾기", self.pick_pose
        if not again:
            far = self.search(f"pick_{self.picks}_far", last=False)
            if not far["found"]:
                raise RuntimeError(f"스크래퍼를 찾지 못해 움직이지 않음. {far['reason']}")
            spot = far["pose"]
        near = self.above(spot, f"pick_{self.picks}_near")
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
        """벽이 bed 파일의 자리와 MOVED 넘게 다르게 찍혔으면 구역을 벽에 맞춰 옮기고 같은 사진으로 지도를 다시 만든다. 날은 내리기 전에 벽을 보고 따로 맞춘다."""
        move = settle(info["bed_faces"], self.shift)
        if not self.shift.any() and np.abs(move).max() <= stroke_node.MOVED:
            return area, z
        self.shift = move
        area = replace(area, center=tuple(area.to_base(np.array([area.length, area.width]) / 2 + move).tolist()))
        points = np.load(os.path.join(self.out, folder, "raw.npz"))["points"].astype(float)
        local = area.to_local(transform(points, np.array(info["T_base_cloud"])))
        self.log(f"벽이 {np.round(info['bed_shift'], 1).tolist()} mm 옮겨져 찍힘. 구역을 {np.round(move, 1).tolist()} mm 옮겨 맞춤")
        return area, hmap.plan_grid(hmap.build(local, area.length, area.width, z_max=info["z_max"]), sim.SHAPE, sim.CELL)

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
        """한 번 촬영한 간격 측정 결과와 사진별 날 기울기."""
        node = GapNode()
        try:
            node.frames = max(node.frames, TILT_FRAMES)
            got = node.run()
            if len(node.stamps) != len(node.tilts) or not np.all(np.diff([self.last_angle_stamp, *node.stamps]) > 0):
                raise ValueError("날 각도 사진의 시각이 누락되거나 중복·역전됨")
            self.last_angle_stamp = node.stamps[-1]
            return got, node.tilts
        finally:
            node.destroy_node()

    def grasp(self):
        """같은 자세에서 최대 두 번 촬영한다. 확인되지 않은 회전으로 반납하거나 내려가지 않는다."""
        suspect, wall_misses = None, 0
        self.fault = True                  # 판정 도중 예외가 나도 run()이 자동 반납하지 않게 한다.
        pose = self.state()[0]
        for attempt in range(2):
            if attempt:
                if not all(v <= 0.1 for v in stroke_node.gap(pose, self.state()[0])):
                    why = "재촬영 전에 그리퍼 자세가 달라짐"
                    break
                self.log("같은 자세에서 간격과 날 각도를 다시 촬영")
            try:
                got, angles = self.measure()
            except (RuntimeError, ValueError) as e:
                why = f"간격을 재지 못함: {e}"
                if isinstance(e, WallNotFound):
                    wall_misses += 1
                self.log(why)
                continue
            if not all(v <= 0.1 for q in (got["tcp"], self.state()[0]) for v in stroke_node.gap(pose, q)):
                why = "촬영 중 그리퍼 자세가 달라짐"
                break
            tip = np.array(got["tip"])
            angle = stable_tilt(angles, tip[3], self.tilt)
            self.log(f"날 기울기 {np.round(angles, 2).tolist()}도, 기준 {self.tilt}, 판정값 {angle} / {got['picture']}")
            if angle is None:
                why = "사진별 날 각도 또는 회전 판정 불일치"
                continue
            if self.tilt is None:
                self.tilt = angle
            change = angle - self.tilt
            if suspect is not None:
                if abs(change) > TURN and abs(angle - suspect) <= TILT_SPAN:
                    self.fault = False
                    raise Turned(f"스크래퍼가 손 안에서 {change:+.0f}도 돌아감 (두 번 확인)")
                why = "두 촬영의 회전 판정 불일치"
                break
            if abs(change) > TURN:
                suspect, why = angle, "회전 의심, 두 번 확인되지 않음"
                continue
            self.fault = False
            return tip, tuple(got["center"]), got["yaw"]
        if self.fresh and wall_misses == 2:  # 갓 잡은 뒤 벽만 못 읽으면 기존처럼 다른 쓸기를 고른다.
            self.fault = False
            raise Refused(why)
        raise RuntimeError(f"{why}. 날 각도를 확인할 수 없어 스크래퍼를 쥔 채 정지")

    # ---- 쓸기
    def choose(self, z, n, p, flip=0):
        """정책이 고른 쓸기 하나 [8]. flip: 지도를 길이(1), 폭(2), 둘 다(3) 뒤집어 묻는다. 같은 지도에서 다른 쓸기를 얻을 때 쓴다."""
        if not os.path.isfile(self.policy):
            raise RuntimeError(f"정책 파일 없음: {self.policy!r}")
        given = os.path.join(self.out, f"choose_{n + 1}{'abc'[flip - 1] if flip else ''}.npz")
        np.savez_compressed(given, z=z, n=n, clear=p.clear, dig=p.dig, flip=flip)
        env = {k: v for k, v in os.environ.items() if k != "PYTHONPATH"}
        env |= {"PYTHONPATH": os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "CUDA_VISIBLE_DEVICES": "", "OMP_NUM_THREADS": "2"}
        try:
            r = subprocess.run([self.python, "-m", "paving_flatten.choose", self.policy, given], env=env, capture_output=True, text=True, timeout=60)
        except subprocess.TimeoutExpired:
            raise Refused("정책이 60초 안에 답하지 않음") from None
        if r.returncode:
            raise Refused(f"정책 실행 실패: {r.stderr.strip()[-500:]}")
        return np.array(json.loads(r.stdout.strip().splitlines()[-1]))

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

    def sweep(self, act, area):
        """시작 자리 위에서 간격을 재고 옮겨 맞춘 뒤 내려서 쓴다. 반환: 벽을 피해 옮긴 것까지 넣은 실제 쓸기."""
        self.stage = "간격 재기"
        plan = gripper.from_stroke(act, area, side=self.side)
        ends, high = [list(q) for q in plan], plan[0][2] + 45 - act[5]              # 날끝이 벽보다 약 13 mm 위
        R, away = posx_to_matrix(ends[0])[:3, :3], np.subtract(*area.to_base([[back(act, area.length), 0.0], [0.0, 0.0]]))
        over = lambda q, off=(0.0, 0.0): [q[0] + off[0], q[1] + off[1], high, *q[3:]]
        try:
            self.go(over(ends[0], away))
        except stroke_node.Late as e:                                    # 공중에서 닿지 못했다. 로봇이 멀쩡하면 다른 쓸기를 고른다
            self.check(self.holding, high=False)
            self.fault = False
            raise Refused(str(e)) from None
        for _ in range(ALIGN):
            time.sleep(0.5)
            tip, center, yaw = self.grasp()
            real = replace(area, center=center, yaw=yaw)
            aim = lambda uv, q: [*(real.to_base(uv) - (R @ tip[:3])[:2]).tolist(), *q[2:]]             # 날끝이 uv 에 오는 그리퍼 자세
            room = lambda q: blade.gaps(tip, posx_to_matrix(q), real)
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
            if left <= SAME:
                break
            ends = want
            self.move(over(ends[0], away), 10)
        else:
            raise Refused(f"{ALIGN}번 옮겨도 쓸 자리에 맞지 않음")
        if rooms.min() < NEAR:
            raise Refused(f"날과 벽 사이가 {rooms.min():.2f} mm 로 {NEAR} mm 보다 좁음")
        self.move(over(ends[0]), 30)
        self.stage, self.fresh = "쓸기", False
        time.sleep(0.3)
        rest, end = [], time.monotonic() + 0.5
        while time.monotonic() < end:
            rest.append(self.state()[1])
        rest = np.mean(rest, 0)
        self.move(ends[0], 2, rest)
        self.move(ends[1], 10, rest)
        self.move([*ends[1][:2], stroke_node.top(ends[1]), *ends[1][3:]], 50, rest)
        return np.array([*spots[0], *spots[1], *act[4:]])

    def one(self, n, z, area, p):
        """쓸기 하나를 골라 쓴다. 할 수 없는 쓸기면 지도를 뒤집어 다른 쓸기를 고른다. 반환: 실제로 쓴 쓸기. 계획만 하거나 작업자가 끝내면 None."""
        for flip in range(4):
            try:
                act = gentle(z, self.choose(z, n, p, flip), p)
                try:
                    low, push = self.allow(z, act, p)
                except RuntimeError as e:
                    raise Refused(str(e)) from None
                bed = sim.Bed(z, WALLS, p)
                new = bed.push(act)
                spill = new.amount()[1] - bed.amount()[1]
                if spill > 0.11:
                    raise Refused(f"밖으로 {spill:.2f} mL 흘릴 것으로 계산됨")
                self.note(self.save, f"plan_{n + 1}", {"act": act.tolist(), "gripper_poses": gripper.from_stroke(act, area, side=self.side), "blade_side": self.side, "clear": p.clear, "dig": p.dig,
                                            "push_mL": push, "lowest_blade": low, "flip": flip}, area, act, before=z, expect=new.z)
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
                if abs(self.width - stroke_node.HELD) > 2:
                    self.fault = True
                    raise RuntimeError(f"스크래퍼를 놓침: 그리퍼 폭 {self.width:.1f} mm")
                try:
                    return self.sweep(act, area)
                except Turned as e:
                    self.log(f"{e}. 받침에 꽂았다가 다시 쥠")
                self.put()
                self.pick(again=True)
                return self.sweep(act, area) if self.holding else None
            except Refused as e:
                self.log(f"이 쓸기는 하지 않음: {e}. {'다른 쓸기를 고름' if flip < 3 else ''}")
        raise RuntimeError("고른 쓸기 네 개를 모두 할 수 없음")

    # ---- 순서
    def loop(self):
        area, z, info, got, self.first = self.look("map_0")
        p, depth, worst = sim.Params(clear=self.clear, dig=0.0), [], [planner.score(z)[1]]
        for n in range(self.max_strokes + 1):
            self.log(f"{n}번 쓴 뒤 블록 폭으로 평균 낸 높이의 최대 차이 {worst[-1]:.2f} mm (합격 {planner.LIMIT} 이하)")
            if planner.flat(z, planner.STOP):
                return self.log(f"평평함. 쓸기 {n}번, 최대 차이 {' -> '.join(f'{w:.1f}' for w in worst)} mm")
            if n == self.max_strokes:
                return self.log(f"{n}번 쓸어도 평평하지 않음. 최대 차이 {' -> '.join(f'{w:.1f}' for w in worst)} mm")
            if len(worst) > 2 and min(worst[-2:]) >= min(worst[:-2]):
                self.log("주의: 두 번 이어서 나아지지 않음")
            act = self.one(n, z, area, p)
            if act is None:
                return
            self.stage = "복귀"
            self.go(self.view)
            before, act_p = z, p
            area, z, info, got, name = self.look(f"map_{n + 1}", (info, got))
            cut = cut_depth(before, z, act)
            if cut is not None:
                depth.append(cut)
                p = replace(p, dig=min(float(np.mean(depth)), MAX_DIG))
            measured = "근거 부족으로 갱신 안 함" if cut is None else f"{cut:.2f} mm"
            self.log(f"추가 파임 {measured} (유효 {len(depth)}회). 추정값 {act_p.dig:.2f} → {p.dig:.2f} mm")
            self.note(self.compare, f"result_{n + 1}", before, z, sim.Bed(before, WALLS, act_p).push(act).z, act, area, act_p)
            worst.append(planner.score(z)[1])
            self.note(self.spilled, name, area)

    def run(self):
        self.max_strokes = self.declare_parameter("max_strokes", LAST).value
        self.descent_speed = check_speed(self.declare_parameter("descent_speed", 10.0).value)
        if not 1 <= self.max_strokes <= LAST:
            raise ValueError(f"max_strokes는 1~{LAST} 범위의 정수여야 함")
        if not self.find and self.descent_speed != 10.0:
            raise ValueError("descent_speed 변경은 카메라 잡기 find=true에서만 가능")
        self.log(f"go={self.start} find={self.find} each={self.each} max_strokes={self.max_strokes} "
                 f"descent_speed={self.descent_speed} mm/s")
        ready = self.start and self.joints.any()
        self.view = self.check(self.holding, high=not ready)
        if ready:
            self.ready()
            self.view = self.check(self.holding)
        try:
            self.loop()
        except Exception as e:                       # Ctrl+C 는 여기로 오지 않고 바로 멈춘다
            if not self.holding or self.fault:
                raise
            self.log(f"이어서 할 수 없음: {e}. 스크래퍼를 반납함")
            self.finish()
            raise
        self.finish()

    def finish(self):
        """쥐고 있으면 스크래퍼를 받침에 꽂고 찍는 자리로 돌아간다."""
        if self.holding:
            self.put()
            self.stage = "복귀"
            self.go(self.view)


def main():
    return stroke_node.main(Flatten)
