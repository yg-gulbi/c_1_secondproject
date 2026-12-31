"""영역 고르기(region_node)가 쓰는 로봇 동작: 스크래퍼 잡기와 반납, 찍기와 기다리기, 벽 간격 맞추기, 절대좌표 하강, 쓸기. 노드로 띄우지 않는다.

스크래퍼는 첫 쓸기 전에 한 번 집고, 쥔 채로 찍고 판정하다가 다 끝나면 반납한다.
날을 내리기 전에 카메라로 벽과의 간격을 잰다. 벽에 바짝 붙은 쓸기는 안쪽으로 옮기고, 재지 못하면 절대좌표로 내린다.

그 자리에 멈추는 때 (스크래퍼를 쥔 채): 힘이 한도를 넘음, 로봇이 도착하지 못함, 스크래퍼를 찾거나 잡지 못함, 로봇이나 그리퍼가 대답하지 않음, 정지 요청.
인도 위에 손이나 물건이 있으면 치워질 때까지 기다리고 (WAIT), 치워진 뒤 CALM 초 동안 그대로면 이어서 한다.
"""
import json
import os
import sys
import time
from dataclasses import replace

import numpy as np
from scipy import ndimage
from scipy.stats import binned_statistic_2d

from dsr_msgs2 import srv

from . import blade, gripper, height_map as hmap, sand_sim as sim, stroke_node
from .camera_pick import CameraPick
from .gap_node import GapNode
from .height_map import posx_to_matrix, transform
from .regrasp import Regrasp, slipped

CLEAR = 2.4                      # 계획에서 날과 벽 사이 (mm). 폭 80 mm 인도에 날 75 mm 를 똑바로 두면 양쪽에 2.5 mm 남는다 (2026-12-24 사용자 결정)
NEAR, ROOM = 1.0, 2.0            # 내리기 전에 잰 간격이 NEAR 보다 좁으면 내리지 않는다. 벽에서 ROOM 보다 가까운 쓸기는 그만큼 안쪽으로 옮겨 쓴다 (mm)
FAR, SAME = 5.0, 1.0             # 계획한 자리에서 이보다 많이 옮겨야 하면 벽을 잘못 찾은 것이다 (옆 돌기까지 16). 이만큼 안으로 맞으면 더 옮기지 않는다 (mm)
FREE, EDGE = 5.0, 4.0            # 날이 어느 벽에서도 FREE 넘게 떨어지는 쓸기는 재지 않고 절대좌표로 내린다. 재지 못한 쓸기도 절대좌표로 쓰되 미는 방향의 끝은 벽에서 EDGE 만큼 띄운다 (mm, 2026-12-29 사용자 결정)
FIXED = {2: (0.31, 1.59), 3: (-0.81, 1.74)}                              # 절대좌표 보정: 손목 방향 (90도 단위) 마다 날끝이 계획보다 벗어나는 만큼 더할 BASE X, Y (mm). 2026-12-28~29 실기 측정 102번과 132번의 가운데 값.
                                                                         # 옆으로는 1.6 mm, 미는 방향으로는 3.7 mm 까지 벗어났다. 카메라 장착값(handeye)이나 인도 자리(bed)를 바꾸면 다시 구한다
ODD, DEPTH = 1.2, 2.0            # 날끝이 이번에 쥔 뒤 잰 값과 옆으로 ODD, 높이로 DEPTH 넘게 다르면 인도 가운데 위에서 다시 잰다 (mm). 많이 밀렸어도 잰 날끝에 맞춰 쓴다
                                 # 2026-12-29 실기: 벽 옆에서는 잘못 읽히기도 하고 (y -1.9 를 +0.3), 쓸다가 정말로 2~5 mm 밀리기도 했다 (-1.9 → -3.8, -3.0 → +2.3). 벽 옆 사진만으로는 가릴 수 없다
LIFT = 40.0                      # 블록이 있으면 다시 재러 갈 때 이만큼 들고 옮긴다 (mm)
CLOSE = 1.5                      # ALIGN 번 뒤에도 이만큼 안이면 버리지 않고 쓴다. 벽 간격은 NEAR 로 따로 본다 (mm)
FIRST = 2.0                      # 쥐고 처음 잰 날끝이 blade_side 와 이만큼 안이면 믿는다. 쥘 때마다 1 mm 안팎으로 달라진다 (mm)
ALIGN = 5                        # 날을 맞추려고 옮기는 횟수
WAIT, CALM = 60.0, 5.0           # 지도를 쓸 수 없으면 (사람 손 등) 이만큼 기다리며 다시 찍는다. 쓸 수 있게 된 뒤 이만큼 그대로여야 움직인다 (초)
DOWN = 10.0                      # 간격을 맞춘 뒤 날을 내리는 속도 (mm/s). 2 mm/s 로 쓸기마다 8~10초 걸려 올렸다 (2026-12-28 사용자 결정)
SPIN = 10.0                      # 처음에 찍는 자리로 도는 속도 (도/초)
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


def inward(room, keep=ROOM):
    """벽까지의 간격 (로봇 쪽, 먼 쪽, -Y 쪽, +Y 쪽) → 어느 벽에서도 keep 넘게 떨어지게 옮길 양 (u, v). 양쪽이 다 좁으면 가운데로."""
    low, high = np.array(room)[[0, 2]], np.array(room)[[1, 3]]
    return np.where(low + high < 2 * keep, (high - low) / 2, np.maximum(keep - low, 0) - np.maximum(keep - high, 0))


def back(act, length):
    """간격을 재려고 시작 자리에서 물러날 양 (길이 방향 mm). 날 각도가 0 이상이면 카메라가 로봇 쪽을, 음수면 먼 쪽을 본다 (gripper.from_stroke).

    그쪽 끝 벽이 가까우면 벽이 쥔 스크래퍼에 가려 보이지 않는다. 같은 자세로 옆으로만 옮기므로 거기서 잰 벽의 자리를 그대로 쓸 수 있다.
    """
    if abs(act[4]) > 45:                                                 # 폭 방향을 볼 때는 긴 벽이 늘 보인다
        return 0.0
    return max(LOOK - act[0], 0.0) if act[4] >= 0 else -max(LOOK - (length - act[0]), 0.0)


class Refused(RuntimeError):
    """이 쓸기만 할 수 없다. 날을 내리지 않았으므로 다른 쓸기를 고르면 된다."""


class Unseen(Refused):
    """간격을 재지 못했다. 로봇과 스크래퍼는 멀쩡하므로 절대좌표로 쓴다."""


class Adrift(Refused):
    """날이 손 안에서 밀려 이 쓸기를 할 수 없다. 스크래퍼를 다시 잡으면 된다 (regrasp)."""


class Dropped(RuntimeError):
    """쥐고 있던 스크래퍼를 놓쳤다."""


class Flatten(Regrasp, CameraPick):
    keep, same = ROOM, SAME                                            # 벽에서 띄우는 간격, 더 맞추지 않는 오차 (mm). region_node (v2) 는 더 붙는다

    force = 20.0                 # 힘이 이만큼 넘게 변하면 멈춘다 (N)

    def __init__(self):
        super().__init__("flatten")
        p = lambda name, default: self.declare_parameter(name, default).value
        self.start, self.each, self.clear = p("go", False), p("each", True), float(p("clear", CLEAR))
        self.find, self.picks = p("find", False), 0                     # 카메라로 찾아 잡을지, 그렇게 잡은 횟수
        self.holding, self.fault, self.shift = p("held", False), False, np.zeros(2)
        self.joints = np.array(p("view", [0.0] * 6), float)
        self.fixed = None                                                # 이 인도의 절대좌표 보정. 비우면 FIXED
        self.known = {}                                                  # 손목 방향 (90도 단위) 마다 앞 쓸기에서 잰 (인도의 자리, 날끝의 치우침, 벽). 다음 쓸기를 처음부터 맞는 자리에서 시작하고, 벽 돌기를 못 찾을 때 대신 쓴다. 날은 쓸기마다 다시 잰다.
                                                                         # 손목이 돌면 카메라 장착 오차가 다른 쪽으로 나타나 방향을 섞으면 2~4 mm 어긋난다 (2026-12-28 실기)
        self.seen = []                                                   # 이번에 쥔 뒤 믿은 날끝 (공구 좌표)
        self.wall = None                                                 # 이 쓸기에서 먼저 잰 벽과 날끝 (GapNode.last)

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
        self.holding, self.known, self.seen = True, {}, []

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
        width, lifted = self.grab(near["pose"])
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
        hm, skip = hmap.build(local, area.length, area.width, z_max=info["z_max"]), getattr(self, "blocks", None)
        return area, hmap.plan_grid(hm, sim.SHAPE, sim.CELL, hmap.under(hm, area, skip) if skip else None)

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
        """지금 자세에서 찍어 (쥔 날끝, 인도의 자리) 를 잰다. 재지 못하면 한 번 더 잰다."""
        why = None
        for _ in range(2):
            node = GapNode()
            self.aim(node)
            try:
                got = node.run(last=self.wall)
                self.wall = node.last
                if "벽" in node.reused:
                    self.log("벽 돌기가 모자라 먼저 잰 벽의 자리를 씀. 옆벽 경계선으로 확인함")
                if "날" in node.reused:
                    self.log("날 윤곽을 재지 못해 이 쓸기에서 먼저 잰 날끝을 씀")
                    if abs(self.width - stroke_node.HELD) > 2:
                        self.fault = True
                        raise Dropped(f"스크래퍼를 놓침: 그리퍼 폭 {self.width:.1f} mm")
                return np.array(got["tip"]), tuple(got["center"]), got["yaw"]
            except Dropped:
                raise
            except (RuntimeError, ValueError) as e:
                why = e
                self.log(f"간격을 다시 잼: {e}")
            finally:
                node.destroy_node()
        if self.width is None or not abs(self.width - stroke_node.HELD) <= 2:      # 보지 못한 채 쓸 것이므로 쥐고 있는지는 폭으로 확인한다
            self.fault = True
            raise Dropped(f"스크래퍼를 놓침: 그리퍼 폭 {self.width}")
        raise Unseen(f"간격을 재지 못함: {why}")

    def odd(self, tip):
        """날끝이 이번에 쥔 뒤 잰 값과 크게 다른지. 처음에는 blade_side 와 옆으로만 견준다."""
        if not self.seen:
            return bool(np.abs(tip[:2] - np.array(self.side)).max() > FIRST)
        off = np.abs(tip - np.median(self.seen, 0))
        return bool(off[:2].max() > ODD or off[2] > DEPTH)

    def recheck(self, tip, area, pose):
        """벽에서 떨어진 인도 가운데 위에서 같은 높이와 손목으로 날을 다시 재어, 잘못 읽었는지 정말 밀렸는지 가린다. 반환: 믿을 날끝. 돌아오는 것은 부른 쪽이 한다."""
        self.log(f"날끝 {np.round(tip[:3], 1).tolist()} 을 {'앞서 잰 값과 달라' if self.odd(tip) else '재도 자리가 잡히지 않아'} 믿지 않음. 인도 가운데 위에서 다시 잼")
        spot = [*area.to_base((area.length / 2, area.width / 2)).tolist(), *pose[2:]]
        lift = lambda q: [*q[:2], q[2] + (LIFT if getattr(self, "blocks", None) else 0.0), *q[3:]]                  # 가운데에 블록이 있을 수 있다. 연석보다 8~12 mm 높아 그대로 옮기면 닿는다
        if getattr(self, "blocks", None):
            self.move(lift(pose), 30)
        self.move(lift(spot), 30)
        time.sleep(0.5)
        sure, why = None, ""
        for _ in range(2):
            node = GapNode()
            try:
                sure = node.blade_only()                                 # 벽은 보지 않는다. 벽 때문에 쓸기를 버린 적이 있다 (2026-12-29 21:37 실기)
                break
            except (RuntimeError, ValueError) as e:
                why = str(e)
                self.log(f"가운데에서 날을 읽지 못함: {e}")
            finally:
                node.destroy_node()
        if self.width is None or not abs(self.width - stroke_node.HELD) <= 2:
            self.fault = True
            raise Dropped(f"스크래퍼를 놓침: 그리퍼 폭 {self.width}")
        if getattr(self, "blocks", None):                                # 부른 쪽이 비스듬히 내려오며 블록을 지나지 않게 바로 위까지 먼저 간다
            self.move(lift(pose), 30)
        if sure is None and "쥘 수 있는 자리" in why:                    # 날이 blade.HELD (8 mm) 밖에 있다. 어디인지 모르고 옛 날끝으로 내리면 벽에 닿을 수 있다
            raise Adrift(f"날이 손 안에서 너무 많이 밀려 자리를 알 수 없음: {why}")
        if sure is None:                                                 # 쓸기를 버리지 않는다. 벽 간격 (NEAR) 과 힘 정지는 그대로 본다
            sure = np.median(self.seen, 0) if self.seen else tip
            self.log(f"쓸기는 그대로 하고, 앞서 믿은 날끝 {np.round(sure[:3], 1).tolist()} 을 씀")
            self.seen = self.seen or [sure]
            return sure
        if self.odd(sure):
            self.log(f"날이 손 안에서 밀린 것으로 봄. 이제부터 날끝 {np.round(sure[:3], 1).tolist()}")
            self.seen = [sure]
            self.known = {k: (where, sure[:2].tolist(), w) for k, (where, _, w) in self.known.items()}
        else:
            self.log(f"벽 옆에서 잘못 읽은 것으로 봄. 이 쓸기에는 날끝 {np.round(sure[:3], 1).tolist()} 을 씀")
            self.seen.append(sure)
        return sure

    def absolute(self, act, area, hand):
        """재지 않고 쓸 때의 (시작과 끝 (u, v), 두 그리퍼 자세, 인도의 자리, 벽까지의 가장 좁은 간격). 이번 실행에서 같은 손목 방향으로 잰 것이 있으면 그것으로, 없으면 FIXED 로 보정한다. 둘 다 없으면 None."""
        if hand in self.known:
            where, side, _ = self.known[hand]
        elif hand in (fixed := FIXED if self.fixed is None else self.fixed):
            where, side = replace(area, center=tuple(np.add(area.center, fixed[hand]).tolist())), self.side
        else:
            return None
        tip = np.array([*side, gripper.BLADE, blade.TILT, 0.0, 0.0])
        rooms = [blade.gaps(tip, posx_to_matrix(q), where) for q in gripper.from_stroke(act, where, side=side)]
        go = np.abs(act[2:4] - act[:2]) >= np.abs(act[2:4] - act[:2]).max()                        # 미는 방향만 더 띄운다. 옆은 계획이 CLEAR 만큼 띄웠다
        spots = [uv + inward(room, EDGE) * go for uv, room in zip((act[:2], act[2:4]), rooms)]
        return spots, [list(q) for q in gripper.from_stroke(np.array([*spots[0], *spots[1], *act[4:]]), where, side=side)], where, float(np.min(rooms))

    # ---- 쓸기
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
        hand = posx_to_matrix(plan[0])[:2, 0]
        hand = round(np.degrees(np.arctan2(hand[1], hand[0])) / 90) % 4
        where, side, self.wall = self.known.get(hand, (area, self.side, None))      # 돌기를 못 찾으면 앞 쓸기에서 잰 벽을 쓴다. 옆벽 경계선이 그때와 같을 때만 (gap_node.again)
        ends, high = [list(q) for q in gripper.from_stroke(act, where, side=side)], plan[0][2] + 45 - act[5]              # 날끝이 벽보다 약 13 mm 위
        R, away = posx_to_matrix(ends[0])[:3, :3], np.subtract(*area.to_base([[back(act, area.length), 0.0], [0.0, 0.0]]))
        over = lambda q, off=(0.0, 0.0): [q[0] + off[0], q[1] + off[1], high, *q[3:]]
        sure = self.absolute(act, area, hand)
        free = sure is not None and sure[3] >= FREE
        if free:
            ends, away = sure[1], np.zeros(2)
        try:
            self.go(over(ends[0], away))
        except stroke_node.Late as e:                                    # 공중에서 닿지 못했다. 로봇이 멀쩡하면 다른 쓸기를 고른다
            self.check(self.holding, high=False)
            self.fault = False
            raise Refused(str(e)) from None
        tips, sure_tip = [], None
        fixed = FIXED if self.fixed is None else self.fixed              # 벽이 있을 자리: 같은 손목 방향으로 앞에서 잰 벽, 없으면 설정에 그 방향의 보정을 더한 것.
        base = where if hand in self.known else replace(area, center=tuple(np.add(area.center, fixed.get(hand, (0.0, 0.0))).tolist()))      # 설정과는 늘 4.2~4.9 mm 달라 FAR 를 거의 다 썼고, 앞에서 잰 벽과는 2.2 mm 안이었다 (2026-12-29 실기 10번)
        if free:
            spots, ends, real, near = sure
            self.log(f"벽에서 {near:.1f} mm 넘게 떨어진 쓸기라 재지 않고 절대좌표로 내림")
        for _ in () if free else range(ALIGN):
            time.sleep(0.5)
            try:
                tip, center, yaw = self.measure()
            except Unseen as e:
                if tips:                                                 # 이 쓸기에서 한 번은 쟀고 그 자리로 옮겼다
                    rooms = np.array([room(q) for q in ends])
                    self.log(f"{e}. 앞서 재서 옮긴 자리에서 그대로 내림")
                    break
                if slipped(e):                                           # 앞서 믿은 날끝은 밀리기 전 값이다. 다시 잡는다 (2026-12-31 사용자 결정)
                    raise Adrift(str(e)) from None
                if sure is None:
                    raise
                spots, ends, real, _ = sure
                self.log(f"{e}. 취소하지 않고 절대좌표로 내림. 벽을 피해 옮긴 양 {np.round(np.subtract(spots, [act[:2], act[2:4]]), 1).tolist()}")
                break
            if sure_tip is None and (self.odd(tip) or len(tips) >= 2):     # 두 번 옮겨도 자리가 잡히지 않으면 뒤쪽 벽의 경계를 날로 읽는 것이다 (2026-12-29 실기: 그리퍼를 1 mm 옮길 때마다 날끝이 1 mm 반대로 나와 다섯 번을 다 썼다)
                sure_tip, tips = self.recheck(tip, area, over(ends[0], away)), []
                self.move(over(ends[0], away), 30)
            elif sure_tip is None:
                self.seen = [*self.seen[-4:], tip]
            tips.append(tip if sure_tip is None else sure_tip)
            tip = np.median(tips, 0)                                     # 한 번 튄 값에 끌려다니지 않게 이 쓸기에서 잰 것의 가운데 값을 쓴다
            real = replace(area, center=center, yaw=yaw)
            aim = lambda uv, q: [*(real.to_base(uv) - (R @ tip[:3])[:2]).tolist(), *q[2:]]             # 날끝이 uv 에 오는 그리퍼 자세
            room = lambda q: blade.gaps(tip, posx_to_matrix(q), real)
            spots, want = [], []
            for uv, q in zip((act[:2], act[2:4]), gripper.from_stroke(act, base, side=np.median(self.seen, 0)[:2].tolist())):      # 확인한 날끝의 치우침은 빼고, 벽이 있을 자리와 얼마나 다르게 보이는지만 FAR 로 본다
                moved = np.hypot(*np.subtract(aim(uv, q)[:2], q[:2]))
                if not moved <= FAR:
                    raise Adrift(f"계획한 자리에서 {moved:.1f} mm 옮겨야 함 ({FAR} mm 까지)")
                spots.append(uv + inward(room(aim(uv, q)), self.keep))
                want.append(aim(spots[-1], q))
            left, rooms = max(np.hypot(*np.subtract(w[:2], q[:2])) for w, q in zip(want, ends)), np.array([room(q) for q in ends])
            self.log(f"벽 간격 (로봇 쪽, 먼 쪽, -Y, +Y): 시작 {np.round(rooms[0], 1).tolist()}, 끝 {np.round(rooms[1], 1).tolist()} mm. 쓸 자리까지 {left:.2f} mm, "
                     f"벽을 피해 옮긴 양 {np.round(np.subtract(spots, [act[:2], act[2:4]]), 1).tolist()}")
            if left <= self.same:
                break
            ends = want
            self.move(over(ends[0], away), 10)
        else:
            if not free and left > CLOSE:
                raise Refused(f"{ALIGN}번 옮겨도 쓸 자리에 맞지 않음")
        if tips and rooms.min() < NEAR:
            raise Refused(f"날과 벽 사이가 {rooms.min():.2f} mm 로 {NEAR} mm 보다 좁음")
        if tips:
            self.known[hand] = real, tip[:2].tolist(), self.wall and (*self.wall[:3], None, None)      # 날은 쓸면서 손 안에서 움직일 수 있어 넘기지 않는다
        self.last_check(np.array([*spots[0], *spots[1], *act[4:]]), real)
        self.move(over(ends[0]), 30)
        self.stage = "쓸기"
        time.sleep(0.3)
        rest, end = [], time.monotonic() + 0.5
        while time.monotonic() < end:
            rest.append(self.state()[1])
        rest = np.mean(rest, 0)
        self.move(ends[0], DOWN, rest)
        self.move(ends[1], self.sweep_speed, rest)
        self.move([*ends[1][:2], stroke_node.top(ends[1]), *ends[1][3:]], 50, rest)
        return np.array([*spots[0], *spots[1], *act[4:]])

    def last_check(self, act, area):
        """내리기 직전에 더 볼 것 (region_node 의 블록 간격). 할 수 없으면 Refused. area: 방금 잰 인도의 자리."""

    def do(self, n, act, area, text):
        """고른 쓸기 하나를 로봇으로 쓴다. 반환: 실제로 쓴 쓸기. 계획만 하거나 작업자가 끝내면 None."""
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
        return self.sweep(act, area)

    # ---- 순서
    def run(self):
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
