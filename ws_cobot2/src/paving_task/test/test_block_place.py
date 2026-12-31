"""block_place_stock.py 를 로봇·카메라 없이 끝까지 돌려 봄. 벽·자갈·블록이 부딪히는 것만 간단히 흉내 낸다 (ROS 통신 안 함)."""
import json
import math
import os
import sys
import threading
import time
import types

import numpy as np
import pytest

from paving_task import cells as CL
from paving_task import level as LV
from paving_task import plan as PL
from paving_flatten import sand_sim as sim

GRAVEL, WALL, T = 23.2, 33.0, 15.0
YAW = math.radians(PL.YAW)


PLATE_ROOM = 1.3        # 다짐판을 홈에 넣었을 때 한쪽 여유


class World:
    """TCP 와 블록. 인도 좌표 u(길이), v(폭)."""
    def __init__(self, counts=(6, 6, 6, 6), defects=(), droop=0.0, tcp_len=228.0, slip=0, askew=0.0, off=0.0, stuck=False, extra=0, blind=0,
                 discard=False):
        self.t, self.p, self.out = 0.0, [400.0, 100.0, 300.0, 131.15, 179.97, 131.66], []
        self.cmd = None                     # (시작, 목표, 속도, 시작 시각)
        self.sag = 0.0
        self.stx, self.f, self.w, self.held = None, [0.0] * 3, 95.0, None
        self.beds = {"upper": CL.bed("upper", (356.5, 657.0), 0.6, GRAVEL), "lower": CL.bed("lower", (357.0, 658.5), -0.5, GRAVEL)}
        self.blocks, self.counts, self.defects = [], list(counts), set(defects)
        self.droop, self.tcp_len, self.slip, self.bad, self.top_speed = droop, tcp_len, slip, [], 0.0
        self.max_force = 0.0
        self.early, self.picked, self.tilted = [], [], []
        self.off, self.stuck = off, stuck       # off: 블록이 손 가운데에서 X 로 치우친 정도, stuck: 놓은 높이에 끼어 안 내려감
        self.extra, self.blind, self.held_photos = extra, blind, 0      # extra: 집을 때 같이 딸려 나온 장수(처음 한 번), blind: 든 채 찍은 사진 중 못 잰 장수
        self.front_err, self.fronts, self.looks = 0.0, 0, 0
        self.grips, self.off_v, self.held_err, self.side_seen = [], 0.0, 0.0, True
        self.jam, self.backs = 0, 0             # jam: 마지막 줄 첫 블록이 걸리는 횟수 (돌려놓을 때마다 하나씩 줄어듦)
        self.gap_seen, self.gap_err = True, 0.0
        self.sand, self.strokes, self.tool, self.press = {}, [], False, 0.0     # sand: 인도마다 땅 높이 지도 / press: 쓸 때 걸리는 힘
        self.shows = []                         # 스크래퍼를 든 채 찍은 사진 때마다 그때까지 쓴 횟수
        self.picks = 0
        self.ghost = 0.0
        self.taps, self.sink, self.plate_err, self.hard, self.no_plate, self.plates = 0, 0.0, 0.0, 1.0, False, 0
        self.above_groove = False               # 정해 둔 높이에서는 손잡이 홈 위를 묾 (12-30)
        self.no_tool = 0                        # 받침에 스크래퍼가 없는 횟수
        self.heals = []                         # 쓸 때마다 차례로 쓰는 값 (다 쓰면 heal)
        self.heal = 0.0                         # 한 번 쓸면 남는 높이 오차의 비율
        self.turns, self.prop = [], []          # turns: 민 뒤 틀어진 각 / prop: 놓은 블록이 자갈 위 이만큼에 끼는 높이 (가로만)
        self.slides = []                    # 가로 블록을 놓는 순간 Y 로 미끄러진 거리
        self.wedge = 0.0                    # 한번 걸친 블록은 벽 안쪽으로 이만큼 더 밀어야 떨어짐
        self.stud = 1.2                     # 경계석 윗면보다 이만큼은 떠야 옆으로 밀 때 안 걸림
        self.lag, self.grips_v, self.curb_note, self.false_curb = None, [], "", None
        self.end_seen = True
        self.end_stuck = 0                                      # 마지막 줄 블록이 끝 벽에 걸친 것으로 보이는 사진 수
        self.toppled, self.kind, self.fixes = None, "섬", 0     # grips: 블록마다 Y 로 치우쳐 잡힌 정도
        self.askew, self.photos = askew, 0       # askew: 첫 사진에서 적재대 위치가 틀린 정도
        self.discard, self.junk = discard, []    # 12-24 chan: 불량 버리기 켬 / 철판에 놓은 자리 (TCP)

    # ---- 좌표
    def uv(self, x, y):
        a = "upper" if y > 0 else "lower"
        b = self.beds[a]
        x0, y0 = CL.to_base(b, 0, 0)
        dx, dy = x - x0, y - y0
        return a, dx * math.cos(YAW) + dy * math.sin(YAW), -dx * math.sin(YAW) + dy * math.cos(YAW)

    def end(self, a):
        return (self.beds[a]["x"][1] - self.beds[a]["x"][0]) / math.cos(YAW)

    def support(self, a, u, v, hu, hv, skip=None):
        """그 넓이 아래 가장 높은 면."""
        z = GRAVEL
        if u - hu < -0.05 or u + hu > self.end(a) + .05 or abs(v) + hv > PL.HALF_WIDTH + .05:
            z = WALL
        for b in self.blocks:
            if b is not skip and b["a"] == a and abs(b["u"] - u) < b["hu"] + hu - .05 and abs(b["v"] - v) < b["hv"] + hv - .05:
                z = max(z, b["z"] + T)
        return z

    def tilt(self):
        return math.radians(180.0 - abs(self.p[4])) if abs(self.p[4]) < 179 else 0.0

    # ---- 움직임
    def settle(self):
        for b in self.blocks:               # 받치던 것이 없어지면 내려앉음
            if b.get("prop"):
                continue
            z = self.support(b["a"], b["u"], b["v"], b["hu"], b["hv"], skip=b)
            if z == WALL and abs(b["v"]) < PL.HALF_WIDTH and b["u"] - b["hu"] > -1 and b["u"] + b["hu"] < self.end(b["a"]) + 1:
                z = GRAVEL + 1.0                                # 한쪽 끝만 걸치고 기욺: 가운데는 1~2 mm 만 높음 (2026-12-24 실제 39.2)
            b["z"] = min(b["z"], z)

    def step(self):
        """명령 위치로 가되 부딪히면 막힘. 순응 제어면 밀린 거리 x 강성이 힘."""
        if self.cmd is None:
            return
        a0, b0, vel, t0 = self.cmd
        d = float(np.linalg.norm(np.subtract(b0[:3], a0[:3])))
        k = 1.0 if d < 1e-6 else min(1.0, (self.t - t0) * vel / d)
        want = [a0[i] + (b0[i] - a0[i]) * k for i in range(3)]
        want[2] -= self.sag                 # 순응 제어 중에는 내내 처짐
        old = self.p[:3]
        self.p[3:] = [b0[3], abs(a0[4]) + (abs(b0[4]) - abs(a0[4])) * k, b0[5]]       # 기울기는 가면서 서서히
        self.p[:3] = self.block_motion(old, want)
        if self.stx:
            self.f = [(self.p[i] - want[i]) * self.stx[i] / 1000.0 for i in range(3)]
        else:
            self.f = [0.0] * 3
            gap = max(abs(self.p[i] - want[i]) for i in range(3))
            if gap > 1.5:
                self.bad.append(f"순응 없이 {gap:.1f} mm 눌림 {np.round(want, 1)}")
        self.max_force = max(self.max_force, max(map(abs, self.f)))
        if self.tool == "tamp":
            self.plate_down()
        elif self.tool and self.p[2] < 75:
            self.blade(a0, b0, k >= 1.0)
        if k >= 1.0:
            self.cmd = None

    def plate_down(self):
        """다짐판: 땅에 닿으면 막히고, 25 N 넘게 눌릴 때마다 조금 가라앉음."""
        if abs(self.p[0] - LV.PLATE_PICK[0]) < 5:
            return
        a, u, v = self.uv(*self.p[:2])
        h = self.p[2] - LV.PLATE_TCP
        if h > 40:
            return
        c, over = self.p[1] - LV.PLATE_Y[a] + self.plate_off, 0.0      # 홈 가운데 = 부분 보수가 다지는 Y (12-29)
        if h > GRAVEL + 9:                                      # 경계석 윗면보다 위: 다음에 내려올 때 다시 봄
            self.inside = None
        elif self.inside is None:
            self.inside = abs(c) <= PLATE_ROOM
        elif self.inside and abs(c) > PLATE_ROOM:               # 홈 안에서 옆으로: 경계석에 막힘
            over = c - math.copysign(PLATE_ROOM, c)
            self.p[1] -= over
            self.f[1] = -over * (self.stx or [3000] * 3)[1] / 1000.0
            if not self.stx and abs(over) > .3:
                self.bad.append(f"순응 없이 판으로 경계석을 {over:.1f} mm 밂")
        push = min(u - 35, 0.0) + max(u + 35 - self.end(a), 0.0)       # 줄 끝 경계석: 홈 안에서 옆으로 가면 막힘 (12-30)
        if self.inside and push:
            self.p[0] -= push
            self.f[0] = -push * (self.stx or [3000] * 3)[0] / 1000.0
            if not self.stx and abs(push) > .3:
                self.bad.append(f"순응 없이 판으로 끝 경계석을 {push:.1f} mm 밂")
            u -= push
        assert abs(v) + 38 < 45 and u - 35 > -.05 and u + 35 < self.end(a) + .05, "판이 벽에 닿음"
        assert all(b["a"] != a or u - 35 > b["u"] + b["hu"] for b in self.blocks), "판이 놓인 블록에 닿음"
        m = LV.box(u - 35, u + 35, 0, 90)
        ground = float(np.mean(self.sand.setdefault(a, np.full(sim.SHAPE, GRAVEL))[m])) + self.plate_err + (2.4 if self.inside is False else 0.0)      # 2.4: 12-29 14:39 경계석에 걸친 높이
        if h < ground:
            assert self.stx, "순응 없이 누름"
            self.on_curb += self.inside is False and self.stx[2] > 5000      # 경계석 위에서 두드림
            self.f = [self.f[0], self.f[1], (ground - h) * self.stx[2] / 1000.0 * self.hard]
            self.p[2] = ground + LV.PLATE_TCP
            self.max_force = max(self.max_force, 0.0)
            if self.f[2] > 0.5:
                self.taps += 1
                self.sand[a][m] -= self.sink
                self.sink = 0.0

    def blade(self, a0, b0, done):
        """쓰는 중: 날이 벽·놓인 블록에 안 닿는지 보고, 다 쓸면 땅이 고르게 됨."""
        a, u, v = self.uv(*self.p[:2])
        if abs(v) > 60:                                         # 받침
            return
        self.f = [self.press, 0.0, 0.0]
        t = math.radians(self.p[3] - self.p[5] - PL.YAW)        # 날 방향 (공구 x)
        du, dv = abs(37.5 * math.cos(t)) + 2.5 * abs(math.sin(t)), abs(37.5 * math.sin(t)) + 2.5 * abs(math.cos(t))
        if self.p[2] - 47.3 + 9.7 < 33:
            assert self.p[2] - 47.3 + 9.7 >= LV.LOWEST - .1, "날이 너무 낮음"
            assert abs(v) + dv < PL.HALF_WIDTH + 4 and -4 < u - du and u + du < self.end(a) + 4, "날이 벽에 닿음"        # 4: 쥔 날끝이 벗어난 만큼
            assert all(b["a"] != a or u - du > b["u"] + b["hu"] for b in self.blocks), "날이 놓인 블록에 닿음"
        if done and math.dist(a0[:2], b0[:2]) > 5:
            self.strokes.append((a, "H" if abs(b0[0] - a0[0]) > abs(b0[1] - a0[1]) else "V", round(u), len(self.blocks)))
            self.sand[a] = GRAVEL + (self.sand[a] - GRAVEL) * (self.heals.pop(0) if self.heals else self.heal)

    def ground(self, ar):
        a = "upper" if ar.center[1] > 0 else "lower"
        return self.sand.setdefault(a, np.full(sim.SHAPE, GRAVEL)).copy()

    plate_off, inside, on_curb, line = 0.0, None, 0, None

    def side_line(self, area):
        return self.line

    def curb_top(self, ar):
        return self.curb

    curb = GRAVEL + 9.0

    def dent(self, area, code, k, h):
        """k번(0부터) 칸의 땅을 h 만큼 높이거나 낮춤."""
        bed = self.beds[area]
        self.sand[area] = np.full(sim.SHAPE, GRAVEL)
        self.sand[area][LV.cell_box(LV.area_of(bed), CL.cells(CL.CODES[code], bed)[k], 0.0)] += h

    def block_motion(self, old, want):
        x, y, z = want
        if x < 330 and self.askew and self.photos == 2 and z < 100:      # 어긋난 자리: 손가락이 블록 윗면에 얹힘
            return [x, y, max(z, 100.0)]
        if z > 110 or x < 330:
            return want
        a, u, v = self.uv(x, y)
        _, uo, vo = self.uv(*old[:2])
        if self.held:
            u, uo, v, vo = u + self.off, uo + self.off, v + self.off_v, vo + self.off_v
            h, t = self.held, self.tilt()
            if t:                                       # 기울임: 뒤쪽 모서리가 받침
                ru = h["hu"] * math.cos(t) + h["b"] * math.sin(t)
                rz = -h["hu"] * math.sin(t) + h["b"] * math.cos(t)
                z = max(z, self.support(a, u + ru - 1, v, 1, h["hv"]) - rz)
                return [x, y, z]
            if abs(z - old[2]) < .05 and abs(u - uo) + abs(v - vo) > 1e-6:      # 쥔 채 옆으로: 벽·블록에 막힘
                bot, near = z + h["b"], .3
                umin, umax, vmin, vmax = -99, 999, -99, 99
                if bot < WALL:
                    umin, umax = h["hu"], self.end(a) - h["hu"]
                    vmax = PL.HALF_WIDTH - h["hv"]
                    vmin = -vmax
                for b in self.blocks:
                    if b["a"] != a or bot >= b["z"] + T:
                        continue
                    gu, gv = b["hu"] + h["hu"], b["hv"] + h["hv"]
                    if abs(b["v"] - vo) < gv - .05:
                        if b["u"] < uo and b["u"] + gu < uo + near:
                            umin = max(umin, b["u"] + gu)
                    if abs(b["u"] - uo) < gu - .05:
                        if b["v"] > vo and b["v"] - gv > vo - near:
                            vmax = min(vmax, b["v"] - gv)
                        if b["v"] < vo and b["v"] + gv < vo + near:
                            vmin = max(vmin, b["v"] + gv)
                nu, nv = min(max(u, min(umin, uo)), max(umax, uo)), min(max(v, min(vmin, vo)), max(vmax, vo))
                x += (nu - u) * math.cos(YAW) - (nv - v) * math.sin(YAW)
                y += (nu - u) * math.sin(YAW) + (nv - v) * math.cos(YAW)
                u, v = nu, nv
            z = max(z, self.support(a, u, v, h["hu"], h["hv"]) - h["b"])
            if self.jam and len(self.blocks) == 9 and abs(x - self.slot_xy(0)[0]) > 150:
                z = max(z, GRAVEL + 19.0 - h["b"])              # 앞줄이 벌어져 손가락이 앞 블록에 걸림
            return [x, y, z]
        if self.w > 10:                                  # 벌린 손: 블록 사이로만 다님
            return want
        tip = z - 2.77
        if self.stx and max(abs(v), abs(vo)) + 1 > PL.HALF_WIDTH and tip < WALL + self.stud and abs(v - vo) > 1e-6:
            return [*old[:2], max(z, self.support(a, uo, vo, 1, 1) + 2.77)]      # 레고 돌기에 걸림 (2026-12-24 실제 5번)
        if abs(z - old[2]) < .05 and abs(u - uo) + abs(v - vo) > 1e-6:       # 다문 손끝으로 옆으로 밀기
            near = sorted(self.blocks, key=lambda b: -(b["u"] + b["hu"]) if u < uo else b["v"])     # 손끝에 가까운 블록부터
            for b in near:
                if b["a"] != a or tip > b["z"] + T:
                    continue
                if u < uo and abs(b["v"] - v) < b["hv"] and uo - 12.5 >= b["u"] + b["hu"] - .6 and u - 12.5 < b["u"] + b["hu"]:
                    goal = u - 12.5 - b["hu"]
                    lim = b["hu"]
                    for c in self.blocks:
                        if c is not b and c["a"] == a and c["u"] < b["u"] and abs(c["v"] - b["v"]) < c["hv"] + b["hv"] - .05:
                            lim = max(lim, c["u"] + c["hu"] + b["hu"])
                    b["u"] = min(b["u"], max(goal, lim))
                    self.settle()
                    x += (b["u"] + b["hu"] + 12.5 - u) / math.cos(YAW)
                    return [x, y, z]
                if v > vo and abs(b["u"] - u) < b["hu"] and vo + 10.2 <= b["v"] - b["hv"] + .6 and v + 10.2 > b["v"] - b["hv"]:
                    lim = PL.HALF_WIDTH - b["hv"]
                    for c in self.blocks:
                        if c is not b and c["a"] == a and c["v"] > b["v"] and abs(c["u"] - b["u"]) < c["hu"] + b["hu"] - .05:
                            lim = min(lim, c["v"] - c["hv"] - b["hv"])
                    b["v"] = max(b["v"], min(v + 10.2 + b["hv"], lim))
                    self.settle()
                    y += (b["v"] - b["hv"] - 10.2 - v) / math.cos(YAW)
                    return [x, y, z]
                if v < vo and abs(b["u"] - u) < b["hu"] and vo - 10.2 >= b["v"] + b["hv"] - .6 and v - 10.2 < b["v"] + b["hv"]:
                    lim = b["hv"] - PL.HALF_WIDTH
                    for c in self.blocks:
                        if c is not b and c["a"] == a and c["v"] < b["v"] and abs(c["u"] - b["u"]) < c["hu"] + b["hu"] - .05:
                            lim = max(lim, c["v"] + c["hv"] + b["hv"])
                    b["v"] = min(b["v"], max(v - 10.2 - b["hv"], lim))
                    self.settle()
                    y += (b["v"] + b["hv"] + 10.2 - v) / math.cos(YAW)
                    return [x, y, z]
        return [x, y, max(z, self.support(a, u, v, 1, 1) + 2.77)]

    def sleep(self, s):
        while s > 1e-9:
            d = min(s, .02)
            self.t += d
            s -= d
            self.step()

    def go(self, pos, vel):
        assert not (pos[0] > 600 and pos[2] > 200), f"팔이 닿지 않는 높이 {pos[:3]}"
        self.cmd = (list(self.p), [float(v) for v in pos], vel, self.t)

    def run(self):
        while self.cmd:
            self.sleep(.02)

    # ---- 그리퍼·카메라 (eyes 대신)
    def ready(self):
        pass

    def width(self):
        return self.w

    def slot_xy(self, i):
        return [(280.0, 152.4), (280.0, 40.0), (229.0, 152.4), (229.0, 40.0)][i]

    def open_start(self, w):
        assert self.held is None, "블록을 든 채 벌림"
        self.early.append(w)

    def grip(self, w):
        self.sleep(.5)
        at = math.dist(self.p[:2], LV.PICK[:2]) < 1
        if math.dist(self.p[:2], LV.PLATE_PICK[:2]) < 1 and self.p[2] < 60:
            if w == "close":
                assert self.w == LV.PLATE_OPEN and self.held is None and abs(self.p[2] - LV.PLATE_PICK[2]) < 1
                self.tool, self.w = False if self.no_plate else "tamp", 1.4 if self.no_plate else 19.0      # 스크래퍼 폭과 겹쳐도 됨
                self.plates += not self.no_plate
            else:
                assert not self.tool or abs(self.p[2] - LV.PLATE_PICK[2] - 1) < 1, "다짐판을 떨어뜨림"
                self.tool, self.w = False, float(w)
            return self.w
        assert self.tool != "tamp", "다짐판을 떨어뜨림"
        if self.tool and w != "close":
            assert at and abs(self.p[2] - LV.PICK[2] - 5) < 1, "스크래퍼를 떨어뜨림"
            self.tool, self.w = False, float(w)
            return self.w
        if w == "close" and at and abs(self.p[2] - LV.PICK[2]) < 1.2:
            assert self.w == 45 and self.held is None
            if self.above_groove and self.p[2] > LV.PICK[2] - .5:
                self.w = 22.6
                return self.w
            self.picks += 1
            self.tool, self.w = not self.no_tool, 1.4 if self.no_tool else 19.6
            self.no_tool = max(self.no_tool - 1, 0)
            return self.w
        if w != "close":
            if self.held and self.held.get("junk"):          # 12-24: 불량 블록은 인도가 아니라 철판에
                self.junk.append(tuple(round(v, 1) for v in self.p[:3]))
                self.held = None
                self.w = float(w)
                return self.w
            back = next((i for i in range(4) if self.held and math.dist(self.p[:2], self.slot_xy(i)) < 3), None)
            if back is not None:                                # 적재대에 돌려놓음
                assert abs(self.p[2] + self.held["b"] - (11.0 + T * self.counts[back])) < 3, "돌려놓는 높이"
                self.counts[back] += 1
                self.picked.pop()
                self.held, self.w, self.jam, self.backs = None, float(w), max(self.jam - 1, 0), self.backs + 1
                return self.w
            if self.held:
                h, (a, u, v), t = self.held, self.uv(*self.p[:2]), self.tilt()
                if t:
                    finger = self.p[2] + h["hu"] * math.sin(t) + (h["b"] + 11) * math.cos(t)        # 앞 손끝 (블록 윗면 아래 4 mm)
                    front = u - h["hu"] * math.cos(t) + h["b"] * math.sin(t)
                    tops = [b["z"] + T for b in self.blocks if b["a"] == a and front - 15 < b["u"] + b["hu"] <= front + 3 and abs(b["v"] - v) < b["hv"]]
                    self.tilted.append((h["d"], finger - max(tops, default=0.0), self.p[2] - h["hu"] * math.sin(t) + h["b"] * math.cos(t) - GRAVEL))
                    u = u + h["hu"] * math.cos(t) + h["b"] * math.sin(t) - h["hu"]
                b = {"a": a, "u": u + self.off, "v": v + self.off_v + (self.slides.pop(0) if self.slides and h["d"] == "H" else 0.0), "hu": h["hu"], "hv": h["hv"], "z": self.p[2] + h["b"] if self.stuck else 99.0, "d": h["d"]}
                self.blocks.append(b)
                if h["d"] == "H" and self.prop and (p := self.prop.pop(0)):
                    b["z"], b["prop"] = GRAVEL + p, True
                elif not self.stuck:
                    self.settle()
                self.held = None
            self.w = float(w)
            return self.w
        for b in self.blocks:                                   # 솟은 블록을 다시 집음
            x, y = CL.to_base(self.beds[b["a"]], b["u"], b["v"])
            if b.get("prop") and self.w > 40 and math.hypot(self.p[0] - x, self.p[1] - y) < 4 and self.p[2] - 2.77 < b["z"] + T - 3:
                assert self.p[2] - 2.77 > GRAVEL + T, "손끝이 옆 블록에 닿음"
                self.blocks.remove(b)
                self.held = {"d": b["d"], "hu": b["hu"], "hv": b["hv"], "b": b["z"] - self.p[2]}
                self.off, self.off_v = 0.0, b["v"] - self.uv(*self.p[:2])[2]
                self.lifted = getattr(self, "lifted", 0) + 1
                self.w = 74.5 if b["d"] == "H" else 23.7
                return self.w
        for i in range(4):
            x, y = self.slot_xy(i)
            if math.hypot(self.p[0] - x, self.p[1] - y) < 3 and self.counts[i]:
                axis = (self.p[3] - self.p[5]) % 180            # 벌어지는 방향. 적재대 블록의 긴 변은 90°
                d = "H" if abs(axis - 90) < 5 else "V" if min(axis, 180 - axis) < 5 else None
                top = 11.0 + T * self.counts[i]
                depth = top - self.p[2]
                assert d and self.w == {"H": 95, "V": 45}[d], (axis, self.w)
                assert {"H": 15 < depth < 27, "V": 2 < depth < 5}[d], depth
                if self.slip:
                    self.slip -= 1
                    self.w = 3.0
                    return self.w
                if i in self.defects:                           # 12-24: 버리기가 켜져 있을 때만 맨 위 불량을 집어도 됨
                    assert self.discard and d == "H", "불량을 집음"
                    self.defects.discard(i)
                    self.counts[i] -= 1
                    self.held = {"d": d, "junk": True}
                    self.w = 74.5
                    return self.w
                assert self.counts[i] == max(c for k, c in enumerate(self.counts) if k not in self.defects), "더 높은 칸이 있음"
                self.picked.append((i, round(depth, 1)))
                self.counts[i] -= 1 + self.extra
                self.extra = 0
                self.held = {"d": d, "hu": CL.HALF[d], "hv": 12.0 if d == "H" else 37.5, "b": top - T - self.p[2]}
                g = self.grips if d == "H" else self.grips_v
                self.off_v = (g.pop(0) if g else 0.0) + (-1.4 if d == "H" else 0.0)      # 가로는 늘 1.4 mm 치우쳐 잡힘 (12-24 실제). grips 는 거기서 흩어진 정도
                self.w = 74.5 if d == "H" else 23.7
                return self.w
        self.w = 1.4
        return self.w

    def rack(self, tcp):
        from paving_task.eyes import judge
        assert np.allclose(tcp[:3], (320, 15, 275), atol=.5)
        self.photos += 1
        self.held_photos += self.held is not None
        if self.held and self.blind:
            self.blind -= 1
            return [judge({"slot": i + 1, "count": 0, "ok": False, "why": "안 보임", "defect": None, "pick": None}) for i in range(4)]
        out = []
        for i, n in enumerate(self.counts):
            top = 11.0 + T * n
            out.append(judge({"slot": i + 1, "count": n, "ok": True, "why": "", "defect": i in self.defects,
                              "pick": [*self.slot_xy(i), top, 90.0] if n else None}))
        return out

    def shoot(self, tcp):
        self.shots = getattr(self, "shots", 0) + 1

    def plate(self):
        """12-24: 보라 판 빈 자리 (가짜). 버린 블록마다 Y 로 40 mm 옆."""
        return {"x": 150.0, "y": 260.0 + 40.0 * len(self.junk), "z": 10.0}, ""

    def bed(self, area, code, tcp):
        assert np.allclose(tcp[:2], PL.BEDS[area]["view"], atol=.5)
        return self.beds[area], sum(b["a"] == area for b in self.blocks)

    def held_offset(self, d, b):
        assert self.held is not None
        return None if self.held_err is None else self.off_v + self.held_err

    def side_angle(self, job):
        assert self.held is None
        return self.turns.pop(0) if self.turns else 0.0

    def side_gap(self, job):
        """맞추는 쪽 벽·옆 블록과의 실제 빈틈 + gap_err. gap_seen False 면 못 잼."""
        assert self.held is None and np.allclose(self.p[:2], PL.BEDS[job["area"]]["view"], atol=.5)      # 방금 찍은 사진
        if not self.gap_seen:
            return None
        x, y = job.get("at") or (job["x"], job["y"])
        a, u, v = self.uv(x, y)
        mine = [b for b in self.blocks if b["a"] == job["area"]]
        b = min(mine, key=lambda b: abs(b["u"] - u) + abs(b["v"] - v))
        s = job["pack"]
        lim = min([PL.HALF_WIDTH] + [s * c["v"] - c["hv"] for c in mine if c is not b and s * c["v"] > s * b["v"] + 5 and abs(c["u"] - b["u"]) < c["hu"] + b["hu"] - .05])
        return lim - s * b["v"] - b["hv"] + self.gap_err

    def end_short(self, job):
        """벽에 맞추는 블록의 끝이 벽에 붙인 자리에서 모자란 거리."""
        assert self.held is None
        x, y = job.get("at") or (job["x"], job["y"])
        a, u, v = self.uv(x, y)
        b = min((b for b in self.blocks if b["a"] == job["area"]), key=lambda b: abs(b["u"] - u) + abs(b["v"] - v))
        return PL.HALF_WIDTH - job["pack"] * b["v"] - b["hv"] if self.end_seen else None

    def look(self, job, placed, tcp, near=None):
        if self.tool:
            self.shows.append(len(self.strokes))
        self.looks += not placed
        if not placed:
            return None, [], None
        area = placed[0]["area"]
        assert self.held is None and np.allclose(tcp[:2], PL.BEDS[area]["view"], atol=.5)
        self.looks += 1
        bad = [(i, self.kind) for i in range(len(placed)) if i == self.toppled]
        if self.kind == "기욺" and bad:
            self.fixes -= 1
            if self.fixes < 0:
                self.toppled, bad = None, []
        for i, j in enumerate(placed):                          # 옆 경계석에 걸친 블록
            x, y = j.get("at") or (j["x"], j["y"])
            _, u, v = self.uv(x, y)
            b = min((b for b in self.blocks if b["a"] == area), key=lambda b: abs(b["u"] - u) + abs(b["v"] - v))
            if abs(b["v"]) + b["hv"] > PL.HALF_WIDTH + .05 - (self.wedge if b.get("stuck") else 0.0):
                b["stuck"] = True
                bad.append((i, ("걸침+Y" if b["v"] > 0 else "걸침-Y") + self.curb_note))
            else:
                b["stuck"] = False                              # 떨어졌으면 벽에 다시 붙여도 걸침이 아님
            if self.false_curb and self.false_curb in j["tag"] and not any("닿을 때까지 밂" in m for m in self.out):     # 바르게 놓였는데 걸침으로 잘못 봄
                bad.append((i, "걸침-Y" if area == "upper" else "걸침+Y"))
            if self.end_stuck and b["u"] == max(q["u"] for q in self.blocks if q["a"] == area) and j["last"]:      # 끝 벽에 걸친 마지막 줄
                self.end_stuck -= 1
                bad.append((i, "걸침+X"))
        edge = None
        if near and self.side_seen:
            x, y = near.get("at") or (near["x"], near["y"])
            _, u, v = self.uv(x, y)
            b = min((b for b in self.blocks if b["a"] == area), key=lambda b: abs(b["u"] - u) + abs(b["v"] - v))
            edge = y + (b["v"] - v) * math.cos(YAW) - near["pack"] * 12.25     # 실제 폭 24.5 로 봄
        return (self.front(job) if job else None), bad, edge

    def front(self, job):
        """앞 블록 뒷면 X (front_err: 카메라 오차, None 이면 못 잼)."""
        self.fronts += 1
        if self.front_err is None:
            return None
        a, u, v = self.uv(job["x"], job["y"])
        rear = max(b["u"] + b["hu"] for b in self.blocks if b["a"] == a and b["u"] < u - 5 and abs(b["v"] - v) < b["hv"] + (12 if job["dir"] == "H" else 37.5) - 1)
        return job["x"] - (u - rear) * math.cos(YAW) + self.front_err


class Param:
    def __init__(self, v):
        self.value = v


def run(monkeypatch, world, link=None, **params):
    """main() 을 가짜 두산 함수로 실행. link: HMI 대신 쓸 것 (없으면 HMI 없이)."""
    W = world
    edge = params.pop("edge", None)                             # 카메라로 붙여 다지기 (plate_edge.yaml). 안 주면 전 방식
    touch = params.pop("touch", None)                           # 살살 대 보고 맞추기
    monkeypatch.setattr(LV, "plate_method", lambda log: ("touch", touch) if touch else ("camera", edge) if edge else ("fixed", None))
    import os
    import tempfile
    home = tempfile.gettempdir() + "/paving_test_home"          # 크래시 기록이 실제 ~/.ros/log 에 섞이지 않게
    os.makedirs(home + "/.ros/log", exist_ok=True)
    monkeypatch.setenv("HOME", home)
    if not params.pop("keep_progress", False):                  # 12-29 chan (P-4): 진행 기록 파일이 다른 시험으로 넘어가지 않게
        fd, pf = tempfile.mkstemp(prefix="progress_", suffix=".json", dir=home)
        os.close(fd)
        os.remove(pf)
        monkeypatch.setenv("PAVING_PROGRESS_FILE", pf)
    log = types.SimpleNamespace(**{k: (lambda m, k=k: W.out.append(f"{W.t:7.1f} {k} {m}")) for k in ("info", "warn", "error", "debug")})
    cli = types.SimpleNamespace(srv_name="x", wait_for_service=lambda timeout_sec=0: True,
                                call_async=lambda r: types.SimpleNamespace(done=lambda: True, cancel=lambda: None,
                                                                           result=lambda: types.SimpleNamespace(robot_mode=1, success=True)))
    node = types.SimpleNamespace(get_logger=lambda: log, clients=[], destroy_node=lambda: None,
                                 declare_parameter=lambda n, v: Param(params.get(n, v)))

    def stop_client(t, name):
        def call(r):
            if "move_stop" in name:
                W.cmd = None
            return cli.call_async(r)
        return types.SimpleNamespace(srv_name=name, wait_for_service=cli.wait_for_service, call_async=call)
    node.create_client = stop_client
    D = types.ModuleType("DSR_ROBOT2")
    D.posx = lambda *a: list(a)
    D.wait = W.sleep
    def movel(p, vel, acc, ref, mod):
        """순응 제어 중에는 실제처럼 끝나기 전에 돌아오고, 가속 때문에 천천히 감 (2026-12-24: 12 mm 하강인데 0.3 s 뒤 1.2 mm 만 내려감)."""
        if not W.stx:
            W.go(p, vel)
            return W.run()
        d = float(np.linalg.norm(np.subtract(p[:3], W.p[:3])))
        W.go(p, min(vel, max(d, .1) / (2 * math.sqrt(max(d, .1) / acc))))
        W.lag = (p[2], W.cmd)
    D.movel = movel
    D.amovel = lambda p, vel, acc, ref, mod: W.go(p, vel)
    D.movej = lambda *a, **k: None
    D.check_motion = lambda: 2 if W.cmd else 0
    D.change_operation_speed = D.set_robot_mode = D.set_tool = D.set_ref_coord = lambda *a: None
    D.get_current_posx = lambda ref=0: (list(W.p), 2)

    def flange(ref=0):
        from paving_stock.stock_depth import posx_to_T
        M = posx_to_T(W.p)
        return [*(M[:3, 3] - M[:3, 2] * W.tcp_len), *W.p[3:]]
    D.get_current_tool_flange_posx = flange

    def force(ref=0):
        W.sleep(.005)
        s = -1 if ref == 1 else 1
        g = W.ghost if W.stx and W.held is not None and W.p[0] > 600 and W.p[2] < 40 else 0.0      # 내려가는 도중부터 안 닿았는데 느끼는 옆 힘
        return [s * v for v in (W.f[0] + g, W.f[1] + g / 4, W.f[2])] + [0.0] * 3
    D.get_tool_force = force
    plain = D.get_tool_force

    def tool_force(*a):
        """가는 중에 읽으면 아직 못 간 거리 x 강성이 힘으로 나옴 (실제: 10.77 mm 남았을 때 -10.88 N, 강성 1000)."""
        f = plain(*a)
        if W.stx and W.lag and W.cmd is W.lag[1] and f != -1:
            f = [*f[:2], f[2] - (W.p[2] - W.lag[0]) * W.stx[2] / 1000.0, *f[3:]]
        return f
    D.get_tool_force = tool_force
    D.set_tcp, D.get_tcp = (lambda n: None), (lambda: "GripperDA_v1")

    def comply(stx):
        W.stx = list(stx)
        W.sag = W.droop * 500.0 / stx[2]                        # droop: 강성 500 N/m 일 때 처지는 거리
        W.p[2] -= W.sag
    D.task_compliance_ctrl = comply

    def release():
        W.stx, W.f = None, [0.0] * 3
        W.sag = 0.0                                             # 풀면 그 자리에서 다시 버팀
    D.release_compliance_ctrl = release
    for k, v in dict(ROBOT_MODE_MANUAL=0, ROBOT_MODE_AUTONOMOUS=1, DR_BASE=0, DR_TOOL=1, DR_MV_MOD_ABS=0, DR_QSTOP=1, DR_SSTOP=2).items():
        setattr(D, k, v)
    C = types.ModuleType("DR_common2")
    C.posx = D.posx
    srv = types.SimpleNamespace(Request=lambda: types.SimpleNamespace())
    msgs = types.ModuleType("dsr_msgs2.srv")
    msgs.MoveStop = msgs.GetRobotMode = srv
    init = types.ModuleType("DR_init")
    for n, m in {"DSR_ROBOT2": D, "DR_common2": C, "dsr_msgs2": types.ModuleType("dsr_msgs2"), "dsr_msgs2.srv": msgs, "DR_init": init}.items():
        monkeypatch.setitem(sys.modules, n, m)
    monkeypatch.delitem(sys.modules, "paving_task.block_place_stock", raising=False)
    import importlib
    B = importlib.import_module("paving_task.block_place_stock")
    monkeypatch.setattr(B, "rclpy", types.SimpleNamespace(init=lambda args=None: None, create_node=lambda *a, **k: node, shutdown=lambda: None, ok=lambda: True,
                                                          spin_until_future_complete=lambda *a, **k: None))
    monkeypatch.setattr(B, "time", types.SimpleNamespace(monotonic=lambda: W.t, sleep=W.sleep, strftime=lambda *a: "",))
    monkeypatch.setattr(B, "Eyes", lambda log: W)
    if link:
        monkeypatch.setattr(B, "HmiLink", lambda *a, **k: link)
    B.main()
    return B


def no_hmi(monkeypatch, w, **p):
    return run(monkeypatch, w, hmi=False, wait_hmi=False, **p)


def check(w, area, code, gap=1.0):
    """모두 자갈 위에 평평하게, 겹치지 않고, 앞으로 붙어 있는지."""
    bs = sorted((b for b in w.blocks if b["a"] == area), key=lambda b: (b["u"], -b["v"]))
    assert "".join(b["d"] for b in bs) == code
    assert all(b["z"] == GRAVEL for b in bs), [round(b["z"], 1) for b in bs]
    assert not w.bad, w.bad[:3]
    for b in bs:
        ahead = [c["u"] + c["hu"] for c in bs if c["u"] < b["u"] - 1 and abs(c["v"] - b["v"]) < c["hv"] + b["hv"] - .05]
        assert abs(b["u"] - b["hu"] - max(ahead, default=0.0)) < gap, b


@pytest.mark.parametrize("pid", ["1", "3"])
@pytest.mark.parametrize("area", ["upper", "lower"])
@pytest.mark.parametrize("old", [True, False])
def test_pattern(monkeypatch, pid, area, old):
    w = World()
    try:
        no_hmi(monkeypatch, w, pattern=pid, area=area, old_way=old)
        check(w, area, PL.CODES[pid], 1.0 if old else 1.6)
    except AssertionError:
        print("\n".join(w.out[-60:]))
        raise
    assert w.max_force < 25 and sum(w.counts) == 12


@pytest.mark.parametrize("area", ["upper", "lower"])
@pytest.mark.parametrize("kw", [{}, {"droop": 4.6}, {"off": -2.0}, {"off": 1.5}])
def test_pattern_2_fits(monkeypatch, area, kw):
    """가로 12장: 남는 틈이 0.5~1.5 mm 뿐이라 줄마다 밀어 붙여야 마지막 줄이 들어감."""
    w = World(**kw)
    no_hmi(monkeypatch, w, pattern="2", area=area)
    check(w, area, PL.CODES["2"], .3)
    assert w.max_force < 25


@pytest.mark.parametrize("err", [-1.5, 1.5])
def test_pattern_2_with_bed_measured_wrong(monkeypatch, err):
    """카메라가 끝 벽을 1.5 mm 짧거나 길게 재도 놓음."""
    w = World()
    real = w.beds["upper"]
    monkeypatch.setattr(w, "bed", lambda area, code, tcp: (dict(real, x=(real["x"][0], real["x"][1] + err)), len(w.blocks)))
    no_hmi(monkeypatch, w, pattern="2", area="upper")
    check(w, "upper", PL.CODES["2"], .3)


def test_both_beds(monkeypatch):
    w = World()
    no_hmi(monkeypatch, w, pattern="1", area="both")
    check(w, "upper", PL.CODES["1"], 1.6)
    check(w, "lower", PL.CODES["1"], 1.6)


def test_defect_top_discarded_to_plate(monkeypatch):
    """12-24 chan: 버리기를 켜면 1번 칸 맨 위 불량 한 장을 철판에 놓고, 그 칸 나머지는 평소처럼 씀."""
    w = World(defects=[0], discard=True)
    no_hmi(monkeypatch, w, pattern="3", area="lower")          # 자리는 사진(가짜 plate)에서
    check(w, "lower", PL.CODES["3"], 1.6)
    assert len(w.junk) == 1 and abs(w.junk[0][0] - 150.0) < 1 and abs(w.junk[0][1] - 260.0) < 1
    assert abs(w.junk[0][2] - (10.0 + 2.77 + 4.0)) < 1          # 손끝이 판 위 4 mm 에서 벌림
    assert 0 not in w.defects and sum(w.counts) == 24 - 1 - 12


def test_defect_is_never_picked(monkeypatch):
    w = World(defects=[0])
    no_hmi(monkeypatch, w, pattern="3", area="lower", discard=False)     # 12-24: 버리기를 끄면 예전처럼 그 칸은 안 건드림
    check(w, "lower", PL.CODES["3"], 1.6)
    assert w.counts[0] == 6


@pytest.mark.parametrize("kw,text", [({"tcp_len": 280.0}, "TCP 길이"), ({"droop": 15.0}, "순응 제어")])
def test_wrong_setup_stops_before_picking(monkeypatch, kw, text):
    w = World(**kw)
    no_hmi(monkeypatch, w, pattern="3")
    assert sum(w.counts) == 24 and not w.blocks and any(text in m for m in w.out)


def test_blocked_pick_takes_a_new_photo(monkeypatch):
    w = World(askew=5.0)
    no_hmi(monkeypatch, w, pattern="3", area="lower")
    check(w, "lower", PL.CODES["3"], 1.6)
    assert w.photos - w.held_photos == 14 and w.held_photos == 12 and any("걸림" in m for m in w.out)


@pytest.mark.parametrize("droop", [0.0, 10.56])
def test_does_not_rise_before_gripping(monkeypatch, droop):
    """처지는 만큼 덜 내려가라고 해서, 잡는 높이보다 깊이 갔다가 올라와 잡지 않음 (2026-12-24 실제: 약 3 mm)."""
    w = World(droop=droop)
    low, rise, step, grip = [999.0], [], w.step, w.grip

    def watch():
        step()
        if w.p[0] < 330 and w.held is None and w.w > 40:
            low[0] = min(low[0], w.p[2])

    def close(v):
        if v == "close" and w.p[0] < 330:
            rise.append(w.p[2] - low[0])
        low[0] = 999.0
        return grip(v)
    w.step, w.grip = watch, close
    no_hmi(monkeypatch, w, pattern="1", area="lower")
    check(w, "lower", PL.CODES["1"], 2.0)
    assert len(rise) == 12 and max(rise) < 0.3, rise


@pytest.mark.parametrize("pid", ["1", "3"])
@pytest.mark.parametrize("err", [-2.5, -1.5])
def test_shifts_like_before_when_it_touches(monkeypatch, pid, err):
    """사진이 앞 블록 쪽으로 틀려 닿으면, 1차처럼 들어 올려 5 mm 옮겨 내리고 쥔 채 밀어 붙임."""
    w = World(droop=10.56)
    w.front_err = err
    no_hmi(monkeypatch, w, pattern=pid, area="lower")
    check(w, "lower", PL.CODES[pid], 3.5)
    assert any("에서 걸림 (비킴 X +0.0" in m for m in w.out) and w.max_force < 25


OFFS = [1.9, -1.5, 1.2, -0.9, 0.8, -0.8]      # 실제로 흩어진 만큼


@pytest.mark.parametrize("pid", ["1", "3"])
@pytest.mark.parametrize("err", [-0.5, 0.0, 0.5])
def test_off_centre_grip_is_corrected(monkeypatch, pid, err):
    """가로 블록이 블록마다 다르게 치우쳐 잡혀도 줄이 맞음."""
    w = World(droop=10.56)
    w.grips, w.held_err = list(OFFS), err
    no_hmi(monkeypatch, w, pattern=pid, area="lower")
    check(w, "lower", PL.CODES[pid], 2.0)
    v = sorted(round(b["v"], 1) for b in w.blocks if b["d"] == "H")
    assert all(min(abs(x - c) for c in (-26.9, -2.9, 21.1)) < 0.8 for x in v), v       # -Y 벽부터 셋이 붙음 (폭 24)


def test_toppled_block_stops_the_job(monkeypatch):
    """놓인 블록이 서 있으면 다음을 놓지 않고 멈춤 (2026-12-24 실제: 11번이 10번을 넘어뜨림)."""
    w = World()
    w.toppled = 2
    no_hmi(monkeypatch, w, pattern="1", area="lower")
    assert len(w.blocks) == 3 and any("놓인 블록 이상" in m for m in w.out)


@pytest.mark.parametrize("fixes,ok", [(1, True), (2, True), (3, False)])
def test_tilted_block_is_fixed_by_robot(monkeypatch, fixes, ok):
    """기울기만 한 블록은 누르고, 그래도 안 되면 뒤에서 밀고 눌러 봄. 두 번 해도 안 되면 멈춤."""
    w = World()
    w.toppled, w.kind, w.fixes = 2, "기욺", fixes
    no_hmi(monkeypatch, w, pattern="1", area="lower")
    n = sum("기울어 있음 ->" in m for m in w.out)
    assert n == min(fixes, 2) and any("뒤에서 밀고" in m for m in w.out) == (fixes >= 2)
    if ok:
        check(w, "lower", PL.CODES["1"], 2.0)
    else:
        assert len(w.blocks) == 3


@pytest.mark.parametrize("pid", ["1", "3"])
def test_pushes_neighbour_to_make_room(monkeypatch, pid):
    """쥔 치우침을 못 재서 비뚤게 놓여도, 누른 뒤 밀어서 줄이 맞음."""
    w = World(droop=10.56)
    w.grips, w.held_err = [-1.4, 0.0, 0.0, -1.4, 0.0, 0.0], None
    no_hmi(monkeypatch, w, pattern=pid, area="upper")
    check(w, "upper", PL.CODES[pid], 2.0)
    v = [b["v"] for b in w.blocks if b["d"] == "H"]
    assert all(v[k] + 12 > PL.HALF_WIDTH - 0.3 and v[k] - v[k + 1] < 24.3 and v[k + 1] - v[k + 2] < 24.3 for k in (0, 3)), v
    assert w.max_force < 25


@pytest.mark.parametrize("pid", ["1", "3"])
def test_pushes_front_row_to_make_room(monkeypatch, pid):
    """줄마다 틈이 벌어져 남은 길이가 모자라면 앞줄을 뒤에서 밀어 틈을 없앰."""
    w = World(droop=10.56)
    w.front_err = 1.0
    no_hmi(monkeypatch, w, pattern=pid, area="lower")
    check(w, "lower", PL.CODES[pid], 3.5)
    assert any("앞줄을 뒤에서 밀어 자리 만들기" in m for m in w.out) and w.max_force < 25


def test_push_goes_down_beside_the_block(monkeypatch):
    """밀기 전에 손끝이 정말 블록 옆 높이까지 내려감 (실제: 10.8 mm 위에서 밀어 윗면 위로 지나감)."""
    w = World(droop=10.56)
    w.front_err = 1.0
    no_hmi(monkeypatch, w, pattern="1", area="lower")
    downs = [float(m.split("목표보다 ")[1].split(" mm")[0]) for m in w.out if "밀기 하강: 목표보다" in m]
    assert downs and all(abs(d) < 1.5 for d in downs), downs
    assert not any("벽 못 찾음" in m and "-X" in m for m in w.out)


@pytest.mark.parametrize("off", [2.5, -2.5])
def test_block_on_side_curb_is_pushed_in(monkeypatch, off):
    """세로 블록 끝이 옆 경계석에 걸치면 (치우침을 못 잰 경우) 바깥에서 밀어 넣고 이어서 함."""
    w = World(droop=10.56)
    w.grips_v, w.held_err = [0.0, off, 0.0], None
    no_hmi(monkeypatch, w, pattern="1", area="lower")
    assert sum("경계석에 걸침 -> 바깥에서" in m for m in w.out) == 1
    check(w, "lower", PL.CODES["1"], 2.0)
    assert all(abs(b["v"]) + b["hv"] <= PL.HALF_WIDTH + .05 for b in w.blocks) and w.max_force < 25


@pytest.mark.parametrize("area", ["upper", "lower"])
@pytest.mark.parametrize("prop", [[0, 0, 0, 0, 7.0], [7.0], [0, 7.0, 7.0]])
def test_block_left_high_is_lifted_and_placed_again(monkeypatch, area, prop):
    """덜 들어가 솟은 블록: 다시 집어 돌려놓고, 옆을 정리한 뒤 새로 놓음 (2026-12-24 실제 위쪽 11번)."""
    w = World(droop=10.56)
    w.prop = list(prop)
    no_hmi(monkeypatch, w, pattern="1", area=area)
    assert w.lifted == w.backs == sum(p > 0 for p in prop) and w.max_force < 25
    check(w, area, PL.CODES["1"], 2.0)


def test_block_left_high_three_times_calls_person(monkeypatch):
    w = World(droop=10.56)
    w.prop = [7.0] * 3
    no_hmi(monkeypatch, w, pattern="1", area="upper")
    assert w.lifted == 2 and len(w.blocks) == 4, w.out[-3:]


@pytest.mark.parametrize("area", ["upper", "lower"])
def test_turned_block_is_pushed_at_its_lagging_end(monkeypatch, area):
    """민 뒤 틀어진 가로 블록은 처진 쪽 끝을 두 번까지 더 밂."""
    w = World(droop=10.56)
    s = 1 if area == "upper" else -1
    w.grips, w.held_err, w.turns = [-s * 2.5], None, [-2.0 * s, 1.5 * s]
    no_hmi(monkeypatch, w, pattern="1", area=area)
    said = [m for m in w.out if "틀어짐" in m]
    assert len(said) == 2 and "뒤쪽 끝" in said[0] and "앞쪽 끝" in said[1], said
    check(w, area, PL.CODES["1"], 2.0)


@pytest.mark.parametrize("area", ["upper", "lower"])
@pytest.mark.parametrize("wedge,tries", [(0.0, 1), (2.5, 2), (5.0, 3)])
def test_horizontal_block_stuck_on_curb_is_pushed_further_each_time(monkeypatch, area, wedge, tries):
    """가로 블록이 바깥 경계석에 걸침: 안 떨어지면 더 멀리 밀고, 떨어지면 벽에 다시 붙여 이어서 함 (2026-12-24 실제 위쪽 6번)."""
    w = World(droop=10.56)
    s = 1 if area == "upper" else -1
    w.slides, w.wedge = [s * 5.0], wedge
    no_hmi(monkeypatch, w, pattern="1", area=area)
    assert sum("경계석에 걸침 -> 바깥에서" in m for m in w.out) == tries, [m for m in w.out if "걸침" in m]
    check(w, area, PL.CODES["1"], 2.0)
    assert w.max_force < 25 and all(abs(b["v"]) + b["hv"] <= PL.HALF_WIDTH + .05 for b in w.blocks)


@pytest.mark.parametrize("area", ["upper", "lower"])
def test_flat_block_taken_for_stuck_is_pushed_to_its_neighbour(monkeypatch, area):
    """12-28 실제 위쪽 6번: 걸침으로 봤지만 경계석 쪽에서 밀어도 안 닿음 -> 사람을 부르기 전에 옆 블록까지 밀어 붙이고 이어서 함."""
    w = World(droop=10.56)
    w.false_curb, w.slides = "6번", [(1 if area == "upper" else -1) * -3.0]
    no_hmi(monkeypatch, w, pattern="1", area=area)
    assert sum("경계석에 걸침 -> 바깥에서" in m for m in w.out) == 3 and sum("닿을 때까지 밂" in m for m in w.out) == 1
    check(w, area, PL.CODES["1"], 2.0)
    assert w.max_force < 25


def test_block_on_curb_with_equipment_outside_calls_person(monkeypatch):
    w = World()
    w.grips_v, w.held_err, w.curb_note = [0.0, -2.5], None, " (바깥이 막힘)"
    no_hmi(monkeypatch, w, pattern="1", area="lower")
    assert len(w.blocks) == 2 and not any("바깥에서 안으로" in m for m in w.out)


@pytest.mark.parametrize("pid", ["1", "2", "3"])
def test_blocks_line_up_with_the_outer_wall(monkeypatch, pid):
    """아래쪽 인도는 -Y 벽, 위쪽 인도는 +Y 벽에 세로·가로 모두 맞춤. 가로는 그 벽 쪽 칸부터 놓음."""
    for area, s in (("lower", -1), ("upper", 1)):
        w = World(droop=10.56)
        no_hmi(monkeypatch, w, pattern=pid, area=area)
        check(w, area, PL.CODES[pid], 1.6)
        h = [b for b in w.blocks if b["d"] == "H"]
        for i in range(0, len(h), 3):
            v = [s * b["v"] for b in h[i:i + 3]]
            assert v[0] > v[1] > v[2]                           # 붙이는 벽 쪽부터 놓음
            assert v[0] + 12.0 > PL.HALF_WIDTH - 0.3 and v[0] - v[1] < 24.75 and v[1] - v[2] < 24.75     # 셋이 서로 붙음 (폭 24, 0.7 mm 까지는 안 밂)
        assert w.max_force < 25
        assert sum("경계석에서 붙이기" in m and "처음 힘" in m for m in w.out) <= len(h) // 3 + len(w.blocks) - len(h)     # 헛밀지 않음
        assert all(s * b["v"] + 37.5 > PL.HALF_WIDTH - 0.3 for b in w.blocks if b["d"] == "V")          # 세로도 같은 벽에 맞음


def test_only_blocks_with_a_gap_are_pushed(monkeypatch):
    """사진에서 빈틈이 없으면 안 밀고, 있으면 밂. 못 재면 전처럼 밂 (2026-12-24 사용자)."""
    n = {}
    for name, seen, err in (("보통", True, 0.0), ("늘 붙어 보임", True, -9.0), ("못 잼", False, 0.0)):
        w = World(droop=10.56)
        w.gap_seen, w.gap_err, w.end_seen = seen, err, name == "보통"       # 블록 끝을 못 재면 빈틈으로만 판단
        no_hmi(monkeypatch, w, pattern="1", area="lower")
        assert len(w.blocks) == 12 and w.max_force < 25
        n[name] = sum("옆에서 붙이기" in m and "밀기 시작" in m or "경계석에서 붙이기" in m and "밀기 시작" in m for m in w.out)
        assert sum("안 밂" in m or "밀어 붙임" in m for m in w.out if "빈틈" in m) == 12        # 한 장에 한 번씩 판단
    assert n["늘 붙어 보임"] <= 2 and n["못 잼"] >= 12 and n["늘 붙어 보임"] < n["보통"] < n["못 잼"], n      # 옆 블록이 자리로 들어와 있으면 그래도 밂


@pytest.mark.parametrize("area", ["upper", "lower"])
def test_side_push_is_near_the_top(monkeypatch, area):
    """가로 블록을 옆에서 밀 때 손끝은 누를 때 잰 윗면 3 mm 아래 (2026-12-28 사용자: 너무 내려서 밂. 전에는 약 7.5)."""
    w = World(droop=10.56)
    w.gap_seen = w.end_seen = False                             # 빈틈을 못 재면 모두 밂
    no_hmi(monkeypatch, w, pattern="1", area=area)
    deep = [float(m.split("윗면보다 ")[1].split(" mm")[0]) for m in w.out if "옆에서 밀 높이" in m]
    assert len(w.blocks) == 12 and w.max_force < 25 and deep and all(abs(d - 3.0) < .06 for d in deep), deep
    assert any("옆에서 붙이기" in m and "밀기 시작" in m for m in w.out) and not any("옆에서 밀 높이까지 못" in m for m in w.out)


def gap_photo(gap, wall):
    """빈틈 gap 인 가로 블록 (벽 또는 옆 블록 앞)을 위에서 본 그림."""
    K, T = np.array([[900., 0, 640], [0, 900, 360], [0, 0, 1]]), np.eye(4)
    T[:3, :3], T[:3, 3] = np.diag([1., -1, -1]), (520, -140, 340)
    img = np.zeros((720, 1280, 3), np.uint8)
    Z = 340 - (22.0 + 15.8)
    yy = -140 - (np.arange(720) - 360) * Z / 900
    xx = 520 + (np.arange(1280) - 640) * Z / 900
    Y = yy[:, None] - (xx - 520)[None] * math.tan(YAW)
    img[:] = (30, 190, 240)                                     # 자갈
    img[Y < -150] = (30, 30, 30)                                # 빈틈
    img[(Y >= -150) & (Y < -125.5)] = (170, 190, 205)           # 나무
    img[Y < -150 - gap] = (170, 60, 20) if wall else (165, 185, 200)
    return img, K, T, {"x": 520.0, "y": -137.75, "dir": "H", "pack": -1, "gravel": 22.0}


@pytest.mark.parametrize("gap", [0.0, 1.0, 2.0, 4.0])
def test_side_gap_is_measured_from_photo(gap):
    img, K, T, job = gap_photo(gap, True)
    assert abs(PL.side_gap(img, K, T, job, wall=-150 - gap) - gap) < .4
    img, K, T, job = gap_photo(gap, False)
    assert abs(PL.side_gap(img, K, T, job) - gap) < .4


def test_caught_on_curb_studs_is_raised_and_retried(monkeypatch):
    """돌기가 예상보다 높아 걸리면 조금 높여 다시 밀고, 줄이 맞음."""
    w = World(droop=10.56)
    w.stud = 2.7
    no_hmi(monkeypatch, w, pattern="1", area="lower")
    assert any("블록에 닿기 전에 걸림" in m for m in w.out) and not any("밀지 못함" in m for m in w.out)
    check(w, "lower", PL.CODES["1"], 1.6)
    assert all(b["v"] - 37.5 < 0.3 - PL.HALF_WIDTH for b in w.blocks if b["d"] == "V") and w.max_force < 25


@pytest.mark.parametrize("area", ["upper", "lower"])
@pytest.mark.parametrize("jam", [1, 2, 3])
def test_blocked_block_goes_back_to_rack_and_row_is_pushed(monkeypatch, area, jam):
    """모두 걸리면 적재대에 돌려놓고, 앞줄을 밀어 자리를 만든 뒤 다시 집음. 두 번 해도 안 되면 든 채 멈춤 (2026-12-24 실제 12번)."""
    w = World(droop=10.56)
    w.jam = jam
    no_hmi(monkeypatch, w, pattern="3", area=area)
    assert w.backs == min(jam, 2) and w.max_force < 25
    k = [i for i, m in enumerate(w.out) if "에 돌려놓음" in m]
    for i in k:
        nxt = next(m for m in w.out[i:] if "붙여 밀기 -X 밀기 시작" in m or "잡기 (" in m)
        assert "붙여 밀기" in nxt                               # 다시 집기 전에 밂
    if jam < 3:
        check(w, area, PL.CODES["3"], 1.6)
        assert sum(w.counts) == 12
    else:
        assert len(w.blocks) == 9 and w.held


def test_upset_blocks_are_found():
    """높이 그림에서 서 있거나 없는 블록만 골라냄."""
    X, Y = np.meshgrid(np.arange(350, 660, 1.0), np.arange(-165, -65, 1.0))
    jobs = CL.cells(PL.CODES["1"], CL.bed("lower", gravel=22.5))[:6]
    Z = np.full(X.shape, 22.5) + np.random.default_rng(1).normal(0, 1.0, X.shape)
    t = math.radians(PL.YAW)
    for k, j in enumerate(jobs):
        hx, hy = CL.HALF[j["dir"]], 37.5 if j["dir"] == "V" else 12.0
        a, b = (X - j["x"]) * math.cos(t) + (Y - j["y"]) * math.sin(t), (Y - j["y"]) * math.cos(t) - (X - j["x"]) * math.sin(t)
        m = (abs(a) < hx) & (abs(b) < hy)
        Z[m] += {4: 24.5, 5: 0.0}.get(k, 15.8)                  # 4: 옆으로 섬, 5: 없음
    P = np.stack([X, Y, Z], -1)
    assert PL.upset(P, np.ones(X.shape, bool), jobs, 22.5) == [(4, "섬"), (5, "빠짐")]
    k = jobs[3]
    a, b = (X - k["x"]) * math.cos(t) + (Y - k["y"]) * math.sin(t), (Y - k["y"]) * math.cos(t) - (X - k["x"]) * math.sin(t)
    m = (abs(a) < 37.5) & (abs(b) < 12)
    P[..., 2][m] = 22.5 + 15.8 + 7 + b[m] * math.tan(math.radians(35))      # 3: 옆 블록에 걸쳐 기욺
    assert PL.upset(P, np.ones(X.shape, bool), jobs, 22.5)[0] == (3, "기욺")
    k = jobs[1]
    a, b = (X - k["x"]) * math.cos(t) + (Y - k["y"]) * math.sin(t), (Y - k["y"]) * math.cos(t) - (X - k["x"]) * math.sin(t)
    m = (abs(a) < 12) & (abs(b) < 37.5)
    P[..., 2][m] = 22.5 + 17.1 - b[m] * 6.6 / 75                            # 1: 실제로 경계석에 걸친 2번과 같은 기울기
    ok = np.ones(X.shape, bool)
    assert PL.upset(P, ok, jobs, 22.5)[0] == (1, "걸침-Y")
    w = CL.wall_at(k, "+Y")
    Y2 = np.meshgrid(np.arange(350, 660, 1.0), np.arange(-90, 30, 1.0))
    Q = np.stack([*Y2, np.full(Y2[0].shape, 22.5)], -1)
    ok = np.ones(Y2[0].shape, bool)
    assert PL.outside_clear(Q, ok, k, "+Y", w, 22.5)
    Q[(Q[..., 1] > w + 30) & (abs(Q[..., 0] - k["x"]) < 20), 2] = 80.0       # 바깥에 높은 장비
    assert not PL.outside_clear(Q, ok, k, "+Y", w, 22.5)


def test_no_sideways_push_by_default(monkeypatch):
    w = World()
    no_hmi(monkeypatch, w, pattern="1", area="upper")
    assert not any("기울여 놓기" in m or "올라와서" in m for m in w.out)
    assert sum("-X 밀기 시작" in m for m in w.out) == 1          # 마지막 줄 앞에서 한 번만 (손가락 자리)


def test_block_held_off_centre_still_fits(monkeypatch):
    """블록이 X 로 2 mm 치우쳐 잡혀도 앞 블록에 닿으면 순응으로 멈추고 들어감."""
    w = World(off=-2.0)
    no_hmi(monkeypatch, w, pattern="3", area="lower")
    check(w, "lower", PL.CODES["3"], 3.5)
    assert w.max_force < 15


def test_stuck_block_is_reported(monkeypatch):
    """누른 뒤에도 윗면이 높으면 다음 블록으로 넘어가지 않음."""
    w = World(stuck=True)
    no_hmi(monkeypatch, w, pattern="3", area="lower")
    assert len(w.blocks) == 1 and any("덜 들어감" in m for m in w.out)


def test_more_than_six_in_a_slot(monkeypatch):
    """한 칸에 6개 넘게 쌓아도 다 씀."""
    w = World(counts=(11, 1, 0, 0), droop=10.56)
    no_hmi(monkeypatch, w, pattern="1", area="lower")
    assert len(w.blocks) == 12 and sum(w.counts) == 0 and not w.bad


def test_pick_takes_the_tallest_stack(monkeypatch):
    """많이 쌓인 칸부터, 가면서 미리 벌리고, 얕게 잡아 처음은 천천히 올림."""
    w = World(counts=(3, 6, 4, 5))
    no_hmi(monkeypatch, w, pattern="1", area="lower")
    check(w, "lower", PL.CODES["1"], 1.6)
    assert [i for i, _ in w.picked[:4]] == [1, 1, 3, 1] and len(w.early) == 11      # 첫 번째는 시작할 때 이미 벌어져 있음
    assert {d for _, d in w.picked} == {17.5, 3.2}              # 윗면에서 손끝 기준점까지 (가로 20.3, 세로 6 에서 2.77 을 뺀 값)


@pytest.mark.parametrize("pid", ["1", "3"])
def test_measured_droop_still_works(monkeypatch, pid):
    """실제 로봇에서 잰 처짐(강성 500 에서 4.6 mm)이면 지금 강성으로는 통과하고 끝까지 놓음."""
    w = World(droop=4.6)
    no_hmi(monkeypatch, w, pattern=pid, area="lower")
    check(w, "lower", PL.CODES[pid], 1.6)
    assert w.max_force < 25


@pytest.mark.parametrize("pid", ["1", "3"])
def test_lays_block_down_tilted(monkeypatch, pid):
    """가로만 기울여서, 바닥에 닿은 뒤, 앞 손끝이 앞 블록 위에 있을 때 놓음. 세로와 마지막 줄은 기울이지 않음."""
    w = World(droop=9.6)                                        # 강성 2000 에서 2.4 mm (실측)
    no_hmi(monkeypatch, w, pattern=pid, area="lower", place_tilt=True)
    check(w, "lower", PL.CODES[pid], 1.6)
    assert [d for d, _, _ in w.tilted] == ["H"] * 3
    assert all(clear > 1.5 and up < 1.5 for _, clear, up in w.tilted), w.tilted


@pytest.mark.parametrize("pid", ["1", "3"])
def test_release_height_is_kept_with_droop(monkeypatch, pid):
    """순응 제어로 손이 처져도 놓는 높이를 지킴. 낮으면 앞쪽 손끝이 앞 블록을 밂 (2026-12-24 실제: 9.3 대신 2.3~4.7 mm)."""
    import re
    w = World(droop=10.56)                                      # 강성 2000 에서 2.64 mm (실측)
    no_hmi(monkeypatch, w, pattern=pid, area="lower")
    check(w, "lower", PL.CODES[pid], 1.6)
    ups = [float(m.group(1)) for t in w.out for m in [re.search(r"밑면 자갈 위 (-?[0-9.]+) mm 에 놓음", t)] if m]
    assert len(ups) == 12 and min(ups) > 8.0 and max(ups) < 11.5, ups


@pytest.mark.parametrize("pid,done", [("1", 7), ("1", 3), ("3", 3)])
@pytest.mark.parametrize("err", [-5.0, -2.0, 2.0])
def test_front_block_is_found_by_pushing(monkeypatch, pid, done, err):
    """이미 놓인 블록이 있고 계산한 자리가 틀려도, 떨어져 내려서 쥔 채 밀어 앞 블록에 붙임 (2026-12-24 실제: 자리가 5 mm 당겨짐)."""
    w, code = World(droop=10.56), PL.CODES[pid]
    real, u, i = w.beds["lower"], 0.5, 0
    while i < done:
        d = code[i]
        for v in ((0.0,) if d == "V" else (24.7, 0.0, -24.7)):
            w.blocks.append({"a": "lower", "u": u + CL.HALF[d], "v": v, "hu": CL.HALF[d], "hv": 37.5 if d == "V" else 12.0, "z": GRAVEL, "d": d})
        u, i = u + 2 * CL.HALF[d] + .5, i + (1 if d == "V" else 3)
    before = [(b["u"], b["v"]) for b in w.blocks]
    monkeypatch.setattr(w, "bed", lambda area, code, tcp: (dict(real, x=(real["x"][0] + err, real["x"][1])), done))
    no_hmi(monkeypatch, w, pattern=pid, area="lower")
    check(w, "lower", code, 2.2)                                # 마지막 줄은 남은 틈의 가운데에 놓음 (그 앞줄은 밀어 붙여 틈이 여기로 모임)
    assert [(b["u"], b["v"]) for b in w.blocks[:done]] == before and w.max_force < 25


@pytest.mark.parametrize("pid", ["1", "3"])
@pytest.mark.parametrize("err", [-1.0, -0.5, 0.0, 0.5, 1.0])
def test_photo_of_front_block_places_without_pushing(monkeypatch, pid, err):
    """사진이 1 mm 까지 틀려도 다 들어가고, 정확하면 앞으로 밀지 않음 (땅이 안 흐트러지게)."""
    w = World(droop=10.56)
    w.front_err = err
    no_hmi(monkeypatch, w, pattern=pid, area="lower")
    check(w, "lower", PL.CODES[pid], 3.5)
    pushes = [m for m in w.out if "붙이기 X 밀기 시작" in m]
    first = 1 if pid == "1" else 3                              # 첫 줄은 벽에 붙임
    assert w.fronts >= 12 - first and w.max_force < 25          # 자리를 만들면 한 번 더 찍음
    if err == 0:
        pushed = sum("밀어 붙임" in m for m in w.out)
        assert 12 - first < w.fronts <= 12 - first + 1 + pushed         # 마지막 줄 앞에서 한 번, 빈틈을 밀었을 때마다 한 번 다시 찍음
        assert len(pushes) == first, pushes


@pytest.mark.parametrize("pid", ["1", "3"])
def test_pushes_when_front_block_is_not_seen(monkeypatch, pid):
    w = World(droop=10.56)
    w.front_err = None
    no_hmi(monkeypatch, w, pattern=pid, area="lower")
    check(w, "lower", PL.CODES[pid], 1.6)
    assert any("사진으로 못 잼" in m for m in w.out)


@pytest.mark.parametrize("cam_x", [480.0, 620.0])
@pytest.mark.parametrize("d", ["H", "V"])
def test_measure_front_edge(cam_x, d):
    """그린 사진에서 앞 블록 뒷면을 0.7 mm 안으로 잼. 카메라가 앞·뒤 어느 쪽에 있어도."""
    import cv2
    K, T0 = np.array([[909.5, 0, 654.1], [0, 908.8, 367.8], [0, 0, 1.0]]), np.eye(4)
    T0[:3, :3], T0[:3, 3] = np.diag([1.0, -1.0, -1.0]), (cam_x, -116.0, 482.0)
    img = np.full((720, 1280, 3), (20, 170, 240), np.uint8)
    img = np.clip(img + np.random.default_rng(0).normal(0, 15, img.shape), 0, 255).astype(np.uint8)
    rear, y, g = 551.3, -118.0, 23.0

    def face(pts):
        c = (np.array(pts, float) - T0[:3, 3]) @ T0[:3, :3]
        q = np.stack([K[0, 0] * c[:, 0] / c[:, 2] + K[0, 2], K[1, 1] * c[:, 1] / c[:, 2] + K[1, 2]], 1)
        cv2.fillPoly(img, [np.round(q * 16).astype(np.int32)], (150, 180, 200), cv2.LINE_AA, 4)
    t = math.tan(YAW)
    X = lambda x, yy: x - (yy - y) * t
    lo, hi = y - 37.5, y + 37.5
    face([(X(rear, lo), lo, g), (X(rear, hi), hi, g), (X(rear, hi), hi, g + 15.8), (X(rear, lo), lo, g + 15.8)])
    face([(X(rear - 24, lo), lo, g + 15.8), (X(rear, lo), lo, g + 15.8), (X(rear, hi), hi, g + 15.8), (X(rear - 24, hi), hi, g + 15.8)])
    for guess in (-5, 0, 5):
        got = PL.measure_front(img, K, T0, rear + guess, y, d, g)
        assert got is not None and abs(got - rear) < 0.7, (guess, got)
    assert PL.measure_front(np.full_like(img, 128), K, T0, rear, y, d, g) is None


def test_near_wall_is_not_measured_behind_blocks():
    """블록이 놓여 있으면 가까운 쪽 벽이 5 mm 틀리게 재지므로 전에 잰 값을 씀."""
    from paving_task.eyes import trusted_ends
    assert trusted_ends("lower", (351.8, 658.4), 7) == (PL.BEDS["lower"]["x"][0], 658.4)
    assert trusted_ends("lower", (356.8, 658.6), 0) == (356.8, 658.6)


def test_no_tilt_by_default(monkeypatch):
    """기울이지 않고 놓는 것이 기본 (2026-12-24 사용자)."""
    w = World()
    no_hmi(monkeypatch, w, pattern="1", area="lower")
    check(w, "lower", PL.CODES["1"], 1.6)
    assert not w.tilted


def test_missed_grip_stops_without_hmi(monkeypatch):
    w = World(slip=1)
    no_hmi(monkeypatch, w, pattern="3")
    assert not w.blocks and any("잡기 실패" in m for m in w.out)


def test_two_blocks_lifted_are_not_placed(monkeypatch):
    """폭은 정상인데 적재대가 두 장 줄면 놓지 않음."""
    w = World(extra=1)
    no_hmi(monkeypatch, w, pattern="3", area="lower")
    assert w.held and not w.blocks and w.held_photos == 2 and any("2.0층 낮아짐" in m for m in w.out)


def test_unclear_photo_is_taken_again(monkeypatch):
    w = World(blind=1)
    no_hmi(monkeypatch, w, pattern="3", area="lower")
    check(w, "lower", PL.CODES["3"], 1.6)
    assert w.held_photos == 13


def test_pick_check_can_be_turned_off(monkeypatch):
    w = World()
    no_hmi(monkeypatch, w, pattern="3", area="lower", pick_check=False)
    check(w, "lower", PL.CODES["3"], 1.6)
    assert w.held_photos == 0


def test_layers_gone(monkeypatch):
    w = World()
    B = no_hmi(monkeypatch, w, pattern="3", area="lower")
    r = lambda n, layers, ok=True: {"count": n, "layers": layers, "ok": ok}
    assert B.layers_gone(r(6, 6.02), r(5, 4.98, ok=False)) == pytest.approx(1.04)     # 크기만 안 맞음: 높이는 씀
    assert B.layers_gone(r(1, 1.0), r(0, 0.0)) == 1 and B.layers_gone(r(1, 1.0), r(0, 0.0, ok=False)) is None


class Answers:
    """HMI 대신: 물으면 차례로 답하고 재고 표시를 기억함. "stop" 이면 멈춘 뒤 한 번 더 시작."""
    def __init__(self, *answers):
        self.answers, self.asked, self.counts, self.starts = list(answers), [], [], 0

    def __getattr__(self, name):
        return lambda *a, **k: None

    def codes(self):
        return {"lower": PL.CODES["3"]}

    def area(self):
        return "lower"

    def wait_start(self, manual):
        self.starts += 1
        if self.starts > 2:
            raise KeyboardInterrupt

    def serve_controls(self, manual):
        raise KeyboardInterrupt             # 다 끝난 뒤 명령을 기다리는 곳에서 끝냄

    def stock(self, i=None, count=None, failed=None, **k):
        if i is not None:
            self.counts.append((i, count))

    def ask(self, code, msg, actions):
        from paving_task.hmi_link import StopJob
        self.asked.append((code, self.counts[-1], actions))
        a = self.answers.pop(0)
        assert a in actions
        if a == "stop":
            raise StopJob("정지")
        return a


def test_worker_decides_when_pick_is_unclear(monkeypatch):
    """재고는 답할 때까지 비워 둠. 정지했다 이어서 하면 놓지 않고 확인부터 다시."""
    w, k = World(extra=1), Answers("redo", "stop", "use")
    run(monkeypatch, w, link=k, hmi=True, wait_hmi=True, area="lower")
    assert [a[0] for a in k.asked] == ["GRIP_FAIL"] * 3 and all(a[1] == (0, None) for a in k.asked), k.asked
    check(w, "lower", PL.CODES["3"], 1.6)
    assert len(w.picked) == 12


class Notices(Answers):
    """12-24 chan: 알림(notice)을 기억하는 HMI."""
    def __init__(self, *answers):
        super().__init__(*answers)
        self.notices = []

    def update(self, **kw):
        if "notice" in kw:
            self.notices.append(kw["notice"])


def test_defect_auto_discard_only_notifies(monkeypatch):
    """12-24 chan: 묻지 않고 알림만 띄운 뒤 보라 판 빈 자리에 자동으로 버림."""
    w, k = World(defects=[0], discard=True), Notices()
    run(monkeypatch, w, link=k, hmi=True, wait_hmi=True, area="lower")
    check(w, "lower", PL.CODES["3"], 1.6)
    assert not k.asked and len(w.junk) == 1
    assert len(k.notices) == 1 and "1번 칸" in k.notices[0]["msg"] and "5개" in k.notices[0]["msg"]


def test_stop_while_carrying_defect_still_discards_it(monkeypatch):
    """불량을 든 채 정지했다 이어서 해도 인도에 놓지 않고 판에 버림."""
    from paving_task.hmi_link import StopJob
    w = World(defects=[0], discard=True)

    class K(Notices):
        stopped = False

        def checkpoint(self):
            if w.held and w.held.get("junk") and w.p[2] > 200 and not self.stopped:
                self.stopped = True
                raise StopJob("정지")
    k = K()
    run(monkeypatch, w, link=k, hmi=True, wait_hmi=True, area="lower")
    assert k.stopped and len(w.junk) == 1 and abs(w.junk[0][0] - 150.0) < 1
    check(w, "lower", PL.CODES["3"], 1.6)


def test_plate_is_looked_for_again_from_the_wide_view(monkeypatch):
    w = World(defects=[0], discard=True)
    real = w.plate
    w.plate = lambda: real() if getattr(w, "shots", 0) else (None, "연보라 판을 못 찾음")
    no_hmi(monkeypatch, w, pattern="3", area="lower")
    assert w.shots == 1 and len(w.junk) == 1
    check(w, "lower", PL.CODES["3"], 1.6)


def test_defect_without_plate_asks_to_remove_top_only(monkeypatch):
    """12-24 chan: 보라 판을 못 찾으면 물음. 작업자가 맨 위 한 장만 치우면 그 칸 나머지도 씀."""
    w = World(defects=[0])
    w.plate = lambda: (None, "연보라 판을 못 찾음")

    class K(Answers):
        def ask(self, code, msg, actions):
            if "못 찾음" in msg:                      # 작업자가 맨 위만 치움
                w.defects.discard(0)
                w.counts[0] -= 1
            return super().ask(code, msg, actions)
    k = K("retry")
    run(monkeypatch, w, link=k, hmi=True, wait_hmi=True, area="lower")
    check(w, "lower", PL.CODES["3"], 1.6)
    assert [a[0] for a in k.asked] == ["STOCK_SHORT"] and not w.junk


@pytest.mark.parametrize("ghost, jam", [(3.3, False), (7.0, True)])
def test_small_side_force_without_contact_does_not_stop_the_drop(monkeypatch, ghost, jam):
    """12-28 실제: 위쪽 11번이 아무것도 안 닿았는데 옆 힘 2.1~3.4 N 으로 계속 들어 올림. 큰 옆 힘에는 그대로 멈춤."""
    w = World()
    w.ghost = ghost
    k = Answers(*["stop"] * 3)
    run(monkeypatch, w, link=k, hmi=True, wait_hmi=True, area="lower")
    assert any("위에서 걸림" in m for m in w.out) == jam and any("높이별 힘 변화" in m for m in w.out)
    if not jam:
        assert not k.asked
        check(w, "lower", PL.CODES["3"], 1.6)


def restarted(monkeypatch, n, counts):
    """n장 놓은 뒤 노드를 다시 켠 상태."""
    w = World()
    run(monkeypatch, w, link=Answers(), hmi=True, wait_hmi=True, area="lower")
    v = World(counts=counts)
    v.blocks, v.beds = w.blocks[:n], w.beds
    return v


def test_restart_counts_placed_blocks_before_asking_for_stock(monkeypatch):
    """12-28 실제: 4장 놓고 다시 켜니 남은 8개가 있는데도 4개 부족하다고 물음."""
    w, k = restarted(monkeypatch, 4, (6, 2, 0, 0)), Answers()
    run(monkeypatch, w, link=k, hmi=True, wait_hmi=True, area="lower")
    assert not k.asked and len(w.blocks) == 12
    check(w, "lower", PL.CODES["3"], 1.6)


def test_restart_still_asks_when_stock_is_really_short(monkeypatch):
    w, k = restarted(monkeypatch, 4, (5, 0, 0, 0)), Answers("partial")
    said = []
    ask = k.ask
    k.ask = lambda code, msg, actions: (said.append(msg), ask(code, msg, actions))[1]
    try:
        run(monkeypatch, w, link=k, hmi=True, wait_hmi=True, area="lower")
    except (IndexError, AssertionError):                         # 다 쓴 뒤의 두 번째 물음은 여기서 안 봄
        pass
    assert "5개로 남은 칸 8개보다 3개 부족" in said[0]


def test_plan_applied_before_node_is_ready(monkeypatch):
    """노드가 준비되기 전에 HMI 에서 기본값(위쪽)과 다른 인도로 계획을 적용해도 죽지 않음 (2026-12-24 실기)."""
    w = World()
    run(monkeypatch, w, link=Answers(), hmi=True, wait_hmi=True)
    check(w, "lower", PL.CODES["3"], 1.6)


# ---- HMI 연결
def make_link():
    import threading
    from paving_task import hmi_link as H
    got = types.SimpleNamespace(pub=[])
    k = H.HmiLink.__new__(H.HmiLink)
    k.log = types.SimpleNamespace(info=lambda m: None, warn=lambda m: None, error=lambda m: None)
    k.lock, k.started = threading.Lock(), threading.Event()
    k.can_reset = k.on_reset = k.stop_reason = k.ask_answer = k.area_codes = k.hb = k.speed_req = k.on_speed = None
    k.reset_req = k.waiting = k.area_locked = False
    k.controls, k.steps, k.alarm_id, k.cells_per_area = [], [True] * 4, 0, 12
    k.tamp_cmd_pub = None
    k._pub = lambda pub, d: got.pub.append(d)
    k.pub = types.SimpleNamespace(publish=lambda m: got.pub.append(json.loads(m.data)))
    k.plan = {"area": "upper", "rows": 4, "cols": 3, "passes": 4, "flat_force": 20.0, "tol": 1.5, "flat_mode": "fast"}
    k.st = {"state": H.IDLE, "plan": None, "stock": {"counts": [None] * 4}, "flat": {}, "place": {}, "inspect": {}, "alarm": None,
            "action": "", "stage": -1, "stage_st": [0] * 4}
    k._set_area("upper")
    k.send = lambda **c: k.on_cmd(types.SimpleNamespace(data=json.dumps(c)))
    return k


PLAN = {"cmd": "plan", "area": "both", "rows": 4, "cols": 3, "pattern": "1", "passes": 4, "flat_force": 20.0, "tol": 1.5,
        "patterns": {"upper": {"id": "1", "code": PL.CODES["1"]}, "lower": {"id": "3", "code": PL.CODES["3"]}}, "steps": [True, False, True, False]}


def test_hmi_plan_and_start():
    k = make_link()
    k.send(cmd="start")
    assert not k.started.is_set() and "계획" in k.st["action"]
    k.send(**PLAN)
    assert k.st["plan_result"]["accepted"] and k.codes() == {"upper": PL.CODES["1"], "lower": PL.CODES["3"]}
    assert k.st["state"] == "READY" and len(k.order) == 24 and not k.step_on(1)
    k.send(cmd="run_stage", stage=0)
    assert k.controls == ["stock_measure"]
    k.send(cmd="run_stage", stage=2)
    assert k.started.is_set() and k.st["state"] == "RUNNING"


def test_hmi_rejects_bad_pattern():
    k = make_link()
    for code in ("HHV" * 4, "V" * 11, "HHH" * 5, "V" * 12, "HHHVVVHHHVVV"):
        k.send(**dict(PLAN, area="upper", patterns={"upper": {"id": "custom", "code": code}}))
        assert not k.st["plan_result"]["accepted"] and k.st["state"] == "IDLE"


def test_hmi_old_patterns_refused():
    """없앤 패턴 2 와, 새로 빌드하지 않은 HMI 의 예전 순서는 받지 않음."""
    k = make_link()
    for p in ({"id": "2", "code": "V" * 12}, {"id": "1", "code": "HHHVVVHHHVVV"}):
        k.send(**dict(PLAN, area="upper", patterns={"upper": p}))
        assert not k.st["plan_result"]["accepted"]


def test_hmi_accepts_pattern_2():
    k = make_link()
    k.send(**dict(PLAN, area="upper", patterns={"upper": {"id": "2", "code": PL.CODES["2"]}}))
    assert k.st["plan_result"]["accepted"] and k.codes() == {"upper": "H" * 12}


def test_hmi_plan_locked_while_holding():
    k = make_link()
    k.send(**PLAN)
    k.area_locked, k.can_reset, k.st["state"] = True, lambda: "블록을 들고 있음", "STOPPED"
    k.send(**dict(PLAN, area="upper"))
    assert not k.st["plan_result"]["accepted"] and len(k.order) == 24


def test_hmi_plan_request_number_comes_back():
    """HMI 는 요청 번호가 돌아와야 시작함. 같은 계획을 다시 보내도, 거절해도 답해야 함."""
    k = make_link()
    for req in (1, 2):
        k.send(**dict(PLAN, req=req))
        assert k.st["plan_result"]["accepted"] and k.st["plan_result"]["req"] == req
    k.st["state"] = "RUNNING"
    k.send(**dict(PLAN, req=3))
    assert not k.st["plan_result"]["accepted"] and k.st["plan_result"]["req"] == 3


def test_hmi_answer_to_old_alarm_is_ignored():
    k = make_link()
    k.st.update(state="ALARM", alarm={"id": 2, "actions": ["retry", "stop"]})
    k.send(cmd="action", name="retry", id=1)
    assert k.st["state"] == "ALARM" and k.ask_answer is None
    k.send(cmd="action", name="retry", id=2)
    assert k.st["state"] == "RUNNING" and k.ask_answer == "retry"


def test_hmi_silence_pauses():
    import time
    k = make_link()
    k.send(cmd="heartbeat")
    k.st["state"], k.hb = "RUNNING", time.monotonic() - 5
    k.publish()
    assert k.st["state"] == "PAUSED"


def test_start_position_from_photo():
    """cells: 벽이 옮겨지면 자리도 같은 만큼 옮겨짐."""
    a, b = CL.cells("V" * 12, CL.bed("upper")), CL.cells("V" * 12, CL.bed("upper", (358.0, 658.5), 1.0))
    assert a[0]["x"] + 3 == pytest.approx(b[0]["x"], abs=.05) and b[0]["y"] - a[0]["y"] == pytest.approx(1.0, abs=.1)


@pytest.mark.parametrize("ground,ok", [(22.5, True), (26.5, False)])
def test_ground_height_comes_from_placed_blocks(monkeypatch, ground, ok):
    """남은 두 칸의 자갈만 솟았으면 고르라고 함. 전에는 그 높이를 인도 전체에 써서 멀쩡한 1번을 기울었다고 봄 (2026-12-24 실제)."""
    from paving_task import eyes as E
    x, y = np.meshgrid(np.arange(340, 680, .5), np.arange(90, 215, .5))      # 실제 사진과 비슷한 간격
    P = np.stack([x, y, np.full(x.shape, 32.0)], -1)
    g = CL.cells(PL.CODES["1"], CL.bed("upper"))
    for i, k in enumerate(CL.put_order(g)):
        hx, hy = (12.3, 37.5) if g[k]["dir"] == "V" else (37.5, 12.3)
        P[(abs(x - g[k]["fx"]) < hx) & (abs(y - g[k]["fy"]) < hy), 2] = 38.0 if i < 10 else ground
    monkeypatch.setattr(PL, "measure_bed_x", lambda *a: None)
    read = lambda: E.read_bed("upper", PL.CODES["1"], None, P, np.ones(x.shape, bool), None, None)
    if ok:
        bed, done = read()
        assert done == 10 and abs(bed["gravel"] - 22.2) < .1
    else:
        with pytest.raises(E.EyeError, match="4.3 mm 높음"):
            read()


def bed_photo(tall):
    """위쪽 인도 깊이 사진. tall: 놓는 순서 -> 그 자리의 높이 (수 또는 칸 안 x, y 의 함수). 나머지는 자갈 22.2."""
    x, y = np.meshgrid(np.arange(340, 680, .5), np.arange(90, 215, .5))
    P = np.stack([x, y, np.full(x.shape, 22.2)], -1)
    g = CL.cells(PL.CODES["1"], CL.bed("upper"))
    for i, k in enumerate(CL.put_order(g)):
        if i in tall:
            hx, hy = (12.3, 37.5) if g[k]["dir"] == "V" else (37.5, 12.3)
            m = (abs(x - g[k]["fx"]) < hx) & (abs(y - g[k]["fy"]) < hy)
            P[m, 2] = 22.2 + (tall[i]((x - g[k]["fx"])[m], (y - g[k]["fy"])[m]) if callable(tall[i]) else tall[i])
    return P


def read_photo(monkeypatch, tall, relevel=True):
    from paving_task import eyes as E
    monkeypatch.setattr(PL, "measure_bed_x", lambda *a: None)
    P, said = bed_photo(tall), []
    return E.read_bed("upper", PL.CODES["1"], None, P, np.ones(P.shape[:2], bool), None, None, relevel, said.append)[1], said


PILE = lambda x, y: 4.5 + x / 37.5 * 6.5                         # 12-28 실제와 비슷하게: 가운데 4, 높은 곳 9 mm


@pytest.mark.parametrize("at", [4, 11])
def test_gravel_heap_is_not_a_block(monkeypatch, at):
    """솟은 자갈은 놓인 블록 바로 다음 칸이든 떨어진 칸이든 블록으로 세지 않음 (2026-12-28 실제: 10번 자리)."""
    done, said = read_photo(monkeypatch, {**{i: 15.8 for i in range(4)}, at: PILE})
    assert done == 4 and len(said) == 1 and "솟은" in said[0]


@pytest.mark.parametrize("what,relevel,msg", [(15.8, True, "앞이 비어"), (9.5, True, "알 수 없음"), (PILE, False, "솟아 있음"),
                                              (lambda x, y: np.where(x > 5, 15.8, 0.0), True, "알 수 없음")])
def test_block_or_unsure_still_stops(monkeypatch, what, relevel, msg):
    """떨어져 놓인 진짜 블록, 애매한 높이, 비켜 놓인 블록은 쓸지 않고 사람에게 알림. 스크래퍼를 안 쓰면 솟은 자갈도."""
    from paving_task import eyes as E
    with pytest.raises(E.EyeError, match=msg):
        read_photo(monkeypatch, {**{i: 15.8 for i in range(4)}, 11: what}, relevel)


@pytest.mark.parametrize("k", [9, 10, 11])
def test_heap_in_last_row_is_spread_early(monkeypatch, k):
    """마지막 줄에 솟은 자갈은 그 앞 줄을 놓기 전(6장 놓았을 때)에 함께 폄."""
    w = World()
    w.dent("lower", "1", k, 5)
    no_hmi(monkeypatch, w, area="lower")
    assert w.strokes and all(s[3] == 6 for s in w.strokes) and len(w.blocks) == 12 and not w.tool, (w.strokes, w.out[-4:])


def curb_pile(w, area, k, side, h, code="1"):
    """k번(0부터) 칸 옆 경계석을 따라 폭 12 mm 로 돌이 h 만큼 쌓임. 칸 안쪽은 평평."""
    bed = w.beds[area]
    ar = LV.area_of(bed)
    j = CL.cells(CL.CODES[code], bed)[k]
    u, half = LV.spot(ar, j)[0], LV.HALF[j["dir"]][0]
    w.sand[area] = np.full(sim.SHAPE, GRAVEL)
    v = (-1, 12) if side < 0 else (LV.N[1] - 12, LV.N[1] + 1)
    w.sand[area][LV.box(u - half, u + half, *v)] += h
    return ar, j


@pytest.mark.parametrize("k,side,sees", [(1, -1, True), (1, 1, True), (3, 1, True), (3, -1, False), (4, 1, False), (5, -1, True), (8, -1, True)])
def test_pile_beside_the_curb_is_seen_where_it_is(k, side, sees):
    """경계석 옆에만 쌓인 돌을 그 옆 칸에서만 봄 (2026-12-28 사용자: 경계석 쪽에 돌이 쌓였는데 합격으로 넘어감)."""
    w = World()
    ar, j = curb_pile(w, "upper", k, side, 4)
    c = LV.check(w.sand["upper"], ar, j)
    assert (abs(c["rim"] - 4) < .5 and c["bad"]) if sees else c["rim"] < .5, c
    far = CL.cells(CL.CODES["1"], w.beds["upper"])[7 if k < 6 else 1]
    assert LV.check(w.sand["upper"], ar, far)["rim"] < .5


@pytest.mark.parametrize("area,k", [("upper", 1), ("lower", 5), ("lower", 8)])
def test_curb_pile_is_swept(monkeypatch, area, k):
    w = World()
    curb_pile(w, area, k, -1, 4)
    no_hmi(monkeypatch, w, area=area)
    assert w.strokes and len(w.blocks) == 12 and not w.tool


def test_curb_pile_that_stays_calls_person(monkeypatch):
    """쓸어도 남으면 놓지 않고 멈춤."""
    w = World()
    w.heal = 1.0
    curb_pile(w, "upper", 1, -1, 4)
    no_hmi(monkeypatch, w, area="upper")
    assert not w.blocks and not w.tool and any("경계석 옆 4.0" in o for o in w.out) and any("작업 멈춤" in o for o in w.out)


def test_plan_moves_the_pile_away_from_the_curb():
    """쓸기 계산이 날을 경계석과 나란히 두고 쌓인 돌을 실제로 걷어 냄."""
    w = World()
    ar, _ = curb_pile(w, "upper", 1, -1, 4)
    js, z, rng = CL.cells(CL.CODES["1"], w.beds["upper"])[:3], w.sand["upper"], np.random.default_rng(0)
    for n in range(3):
        act, out = LV.plan(z, ar, js, 0.0, rng)
        assert n or abs(act[4] - 90) < 15 and act[3] > act[1], act      # 첫 쓸기: 나란히, -Y 쪽 경계석에서 안으로
        z = z if act is None else out
    assert max(LV.rim(z, ar, j) for j in js) < 2.5


# ---- 05-8: 놓을 자리만 다시 평탄화
@pytest.mark.parametrize("k,h", [(1, -6), (4, -7), (5, 6), (6, -8), (8, 5)])
def test_relevel(monkeypatch, k, h):
    """땅이 파이거나 솟은 칸 앞에서만 스크래퍼로 쓸고, 돌려놓고, 그대로 이어서 다 놓음."""
    w = World()
    w.dent("lower", "1", k, h)
    no_hmi(monkeypatch, w, area="lower")
    check(w, "lower", CL.CODES["1"], 2.5)                       # 끝줄은 남은 틈을 나눠 가짐
    assert w.strokes and not w.tool and all(s[0] == "lower" for s in w.strokes)
    assert all(s[3] <= k for s in w.strokes)                    # 그 줄에 놓기 전에


def test_relevel_keeps_sweeping_while_holding(monkeypatch):
    """한 번 집은 채로 쓸고 재기를 만족할 때까지 되풀이하고, 한 번만 내려놓음."""
    w = World()
    w.heal = 0.6
    w.dent("lower", "1", 4, -8)
    no_hmi(monkeypatch, w, area="lower")
    assert len(w.strokes) >= 3 and w.picks == 1 and w.shows == list(range(1, len(w.strokes) + 1))
    assert len(w.blocks) == 12 and not w.tool


def test_relevel_stops_when_it_passes_and_no_longer_improves(monkeypatch):
    """합격 기준에 든 뒤 한 번 더 쓸어도 그대로면 그만둠 (2026-12-24 실제 9번: 계속 쓸다가 +2.2 를 +3.0 으로 망침)."""
    w = World()
    w.heals, w.heal = [0.73, 1.0], 1.5                          # +3.0 -> +2.2 -> 그대로 -> 더 쓸면 나빠짐
    w.dent("lower", "1", 4, 3.0)
    no_hmi(monkeypatch, w, area="lower", tamp=False)
    assert len(w.strokes) == 2 and len(w.blocks) == 12 and not w.tool, (w.strokes, w.out[-4:])


def test_scraper_gripped_above_the_groove_is_retried_lower(monkeypatch):
    """12-30 실제: 폭 22.6 으로 6번 이어서 못 쥠. 사람에게 묻기 전에 1 mm 낮춰 다시 집음."""
    w = World()
    w.above_groove = True
    w.dent("lower", "1", 4, -6)
    no_hmi(monkeypatch, w, area="lower")
    assert w.picks == 1 and w.strokes and not w.tool and len(w.blocks) == 12, w.out[-6:]
    assert sum("낮춰 다시" in m for m in w.out) == 1


def test_relevel_flat_ground_no_tool(monkeypatch):
    w = World()
    no_hmi(monkeypatch, w, area="upper")
    assert not w.strokes and len(w.blocks) == 12


def test_relevel_off(monkeypatch):
    w = World()
    w.dent("lower", "1", 4, -7)
    no_hmi(monkeypatch, w, area="lower", relevel=False)
    assert not w.strokes and len(w.blocks) == 12


@pytest.mark.parametrize("kw", [{"heal": 1.0}, {"press": 40.0}, {"no_tool": 1}])
def test_relevel_gives_up(monkeypatch, kw):
    """몇 번 쓸어도 안 되거나, 힘이 걸리거나, 스크래퍼가 없으면 놓지 않고 멈춤. 스크래퍼는 돌려놓음."""
    w = World()
    for n, v in kw.items():
        setattr(w, n, v)
    w.dent("lower", "1", 4, -7)
    no_hmi(monkeypatch, w, area="lower")
    assert len(w.blocks) == 3 and not w.tool and w.held is None
    assert any("고르지 않음" in o or "못 쥠" in o for o in w.out)


def test_relevel_last_block_in_row_asks(monkeypatch):
    """줄에 이미 놓은 블록이 있으면 날이 안 들어가므로 쓸지 않고 멈춤."""
    w = World()
    w.dent("lower", "1", 3, -7)                                 # 아래쪽은 6, 5, 4 순서
    grid = w.ground
    monkeypatch.setattr(w, "ground", lambda ar: grid(ar) if len(w.blocks) == 5 else np.full(sim.SHAPE, GRAVEL))
    no_hmi(monkeypatch, w, area="lower")
    assert len(w.blocks) == 5 and not w.strokes


def test_last_one_of_a_stack_counts_as_one():
    from paving_task.block_place_stock import layers_gone
    assert layers_gone({"count": 1, "ok": True, "layers": 1.0}, {"count": 0, "ok": True, "layers": 0.6}) == 1.0


@pytest.mark.parametrize("heal,strokes", [(0.0, True), (1.0, True)])
def test_relevel_small_dent(monkeypatch, heal, strokes):
    """작은 자국도 쓸어 보고, 안 메워져도 높이가 정상이면 멈추지 않고 놓음."""
    w = World()
    w.heal = heal
    bed = w.beds["lower"]
    u, v = LV.spot(LV.area_of(bed), CL.cells(CL.CODES["1"], bed)[4])
    w.sand["lower"] = np.full(sim.SHAPE, GRAVEL)
    w.sand["lower"][LV.box(u - 7, u + 7, v - 7, v + 7)] -= 6
    no_hmi(monkeypatch, w, area="lower")
    assert bool(w.strokes) == strokes and len(w.blocks) == 12 and not w.tool


def test_starts_with_scraper_in_hand(monkeypatch):
    """스크래퍼를 쥔 채 노드가 꺼졌다 켜지면 떨어뜨리지 않고 먼저 받침에 돌려놓음."""
    w = World()
    w.tool, w.w = True, 18.6
    no_hmi(monkeypatch, w, area="lower")
    assert not w.tool and len(w.blocks) == 12


def test_lying_high_block_is_not_standing():
    """누운 채 떠 있는 블록은 "섬" 이 아니라 스스로 고치는 쪽으로 (2026-12-24 실제: 12번이 자갈 위 20.8 mm, 오른쪽 끝이 3~4 mm 높음)."""
    X, Y = np.meshgrid(np.arange(560, 680, 1.0), np.arange(-175, -65, 1.0))
    j = CL.cells(PL.CODES["1"], CL.bed("lower", gravel=23.0))[11]
    t = math.radians(PL.YAW)
    a, b = (X - j["x"]) * math.cos(t) + (Y - j["y"]) * math.sin(t), (Y - j["y"]) * math.cos(t) - (X - j["x"]) * math.sin(t)
    ok = np.ones(X.shape, bool)

    def kind(up, half, lean=0.0, off=0.0):
        Z = np.where((abs(a) < 37.5) & (abs(b - off) < half), 23.0 + up + a * lean / 75, 23.0)
        return [k for _, k in PL.upset(np.stack([X, Y, Z], -1), ok, [j], 23.0)]
    assert kind(21.5, 12.25) == ["기욺"]
    assert kind(21.0, 12.25, lean=5.0) == ["걸침+X"]
    for off in (0.0, 1.0, -1.0):                                # 정말 선 블록 (폭 15): 낮게 재지거나 치우쳐 있어도 사람에게
        assert kind(24.5, 7.5, off=off) == ["섬"]
        assert kind(21.5, 7.5, off=off) == ["섬"]


@pytest.mark.parametrize("area", ["upper", "lower"])
@pytest.mark.parametrize("pid", ["1", "2", "3"])
def test_end_walls_are_known_for_every_cell(area, pid):
    """지금 방식의 모든 칸에서 네 벽을 알 수 있음 (2026-12-24 실제: +X 를 몰라 'end_x' 오류로 멈춤)."""
    b = CL.bed(area)
    for old in (False, True)[:1 if pid == "2" else 2]:          # 1차 방식은 패턴 2 가 길이에 안 들어감
        for j in CL.cells(PL.CODES[pid], b, old):
            j.setdefault("shift", 0.0)
            x0, x1, y0, y1 = (CL.wall_at(j, s) for s in ("-X", "+X", "-Y", "+Y"))
            assert abs(x1 - b["x"][1]) < 1 and x0 < j["x"] < x1 and y0 < j["y"] < y1


@pytest.mark.parametrize("area", ["upper", "lower"])
@pytest.mark.parametrize("n", [1, 2, 3])
def test_risen_last_row_block_is_pressed_again(monkeypatch, area, n):
    """옆으로 민 뒤 떠오른 마지막 줄 블록 (사진으로는 끝 벽에 걸친 것과 같음): 두 번까지 누르고 다시 찍음. 팔이 안 닿는 끝 벽 바깥으로는 안 감."""
    w = World(droop=10.56)
    w.end_stuck = n
    no_hmi(monkeypatch, w, pattern="1", area=area)
    assert sum("기울어 있음 -> 누름" in m for m in w.out) == min(n, 2), w.out[-8:]
    assert not any("X 쪽 경계석에 걸침" in m for m in w.out) and w.max_force < 25
    if n < 3:
        check(w, area, PL.CODES["1"], 2.0)
    else:
        assert len(w.blocks) == 10                              # 그래도 떠 있으면 다음 블록을 안 놓고 사람에게


@pytest.mark.parametrize("area", ["upper", "lower"])
def test_ends_line_up_even_when_the_gap_is_misread(monkeypatch, area):
    """빈틈을 0 으로 잘못 재도 블록 끝이 모자라면 밀어서 맞춤 (2026-12-24 실제 1·2번)."""
    for seen in (True, False):
        w = World(droop=10.56)
        w.gap_err, w.end_seen = -9.0, seen
        no_hmi(monkeypatch, w, pattern="1", area=area)
        short = [PL.HALF_WIDTH - abs(b["v"]) - b["hv"] for b in w.blocks if b["hv"] > 30]
        assert len(short) == 6 and (max(short) < .5) == seen, short


@pytest.mark.parametrize("off", [-1.0, 0.0, 1.5, 3.0])
@pytest.mark.parametrize("gap", [0.0, 2.0])
def test_end_short_is_measured_from_photo(off, gap):
    img, K, T, job = gap_photo(gap, True)                       # 나무 끝 Y = -150
    job.update(fx=520.0, fy=-150 - off + 12.25)
    assert abs(PL.end_short(img, K, T, job) - off) < .3


@pytest.fixture(autouse=True)
def mark(monkeypatch, tmp_path):
    """다짐판을 쥔 표시 파일이 사용자 폴더에 안 남게."""
    monkeypatch.setattr(LV, "MARK", str(tmp_path / "tamper"))


def test_tamp_after_sweeping(monkeypatch):
    """쓸어서 합격 기준에 들면 바로 그만 쓸고, 스크래퍼를 돌려놓고 두드린 뒤 다시 재서 놓음 (2026-12-24 사용자)."""
    w = World()
    w.heals, w.sink = [0.73], 1.0
    w.dent("lower", "1", 4, 3.0)
    no_hmi(monkeypatch, w, area="lower")
    assert len(w.strokes) == 1 and w.plates == 1 and w.taps > 0 and len(w.blocks) == 12 and not w.tool, w.out[-4:]
    assert not os.path.exists(LV.MARK) and w.max_force < 60


def test_tamp_can_be_turned_off(monkeypatch):
    w = World()
    w.dent("lower", "1", 4, 3.0)
    no_hmi(monkeypatch, w, area="lower", tamp=False)
    assert w.strokes and not w.plates and len(w.blocks) == 12


@pytest.mark.parametrize("kw", [{"no_plate": True}, {"plate_err": 8.0}, {"plate_err": -12.0}])
def test_tamp_trouble_goes_on_with_sweeping(monkeypatch, kw):
    """못 쥐거나, 걸치거나, 안 닿거나, 힘이 너무 크면 판을 돌려놓고 더는 안 다짐. 쓸기로 합격했으면 이어서 놓음."""
    w = World()
    w.dent("lower", "1", 4, 3.0)
    w.heals = [0.73]                                            # 설계보다 조금 높게 남아야 두드림
    for k, v in kw.items():
        setattr(w, k, v)
    no_hmi(monkeypatch, w, area="lower")
    assert len(w.blocks) == 12 and not w.tool and w.plates <= 1, w.out[-6:]
    assert any("다지지 않" in m for m in w.out)


def test_plate_on_curb_moves_sideways(monkeypatch):
    """12-28 사용자: 다지다가 가끔 경계석을 누름. 걸치면 두드리지 않고 옆으로 옮겨 다시 내림."""
    w = World()
    w.dent("lower", "1", 4, 3.0)
    w.heals, w.hard, w.plate_off = [0.73], 2.0, 1.8             # 땅이 실제처럼 단단해야 닿음을 느낌
    no_hmi(monkeypatch, w, area="lower")
    assert len(w.blocks) == 12 and not w.tool and w.taps > 0 and not w.on_curb, w.out[-6:]
    assert sum("경계석에 걸친 듯, 앞뒤 +0.0, 옆 +0.0" in m for m in w.out) == 1 and any("5번 두드림" in m for m in w.out), [m for m in w.out if "다지" in m or "걸친" in m]


def test_plate_moves_along_when_sideways_fails(monkeypatch):
    """12-29 사용자: 걸치면 건너뛰지 말고 옮겨서 다시 다짐. 옆으로 옮겨도 걸치면 앞뒤로."""
    class Curb(World):
        xs = []

        @property
        def plate_err(self):
            if self.tool == "tamp" and self.p[2] < 90 and self.p[0] > 330 and not self.xs:
                self.xs.append(self.p[0])
            return 2.4 if self.xs and abs(self.p[0] - self.xs[0]) < .5 else 0.0      # 14:39 실제로 두드려 버린 높이

        @plate_err.setter
        def plate_err(self, v):
            pass
    w = Curb()
    w.dent("lower", "1", 4, 3.0)
    w.heals, w.hard = [0.73], 2.0
    no_hmi(monkeypatch, w, area="lower")
    assert len(w.blocks) == 12 and not w.tool and w.taps > 0, w.out[-6:]
    assert sum("옮겨서 다시" in m for m in w.out) == 5 and any("5번 두드림" in m for m in w.out), [m for m in w.out if "다지" in m]


class PatchLink(Answers):
    """v2 메꾸기를 대신함. reply 가 None 이면 못 하는 것."""
    def __init__(self, w, reply, left=0.0):
        super().__init__()
        self.w, self.reply, self.left, self.got = w, reply, left, []

    def codes(self):
        return {"lower": PL.CODES["1"]}

    def run_patch(self, area, region, exclude, d, last, cells, row=None):
        self.row = row
        self.got.append((region, exclude, d, last, cells))
        assert self.w.p[2] > 200 and self.w.held is None and not self.w.tool and self.w.w == 45
        if self.reply and self.reply["strokes"]:
            self.w.sand[area] = GRAVEL + (self.w.sand[area] - GRAVEL) * self.left
        return self.reply


DONE = {"state": "done", "reason": "합격", "pass": True, "strokes": 2, "worst_mm": 1.2, "judged_mm2": 5000}


def test_hole_is_filled_by_v2(monkeypatch):
    """12-29 사용자: 메꾸기는 v2 로. 영역은 놓인 블록 뒤부터, 목표는 연석 윗면에서의 깊이. 우리 스크래퍼는 안 움직임."""
    w = World()
    w.dent("lower", "1", 4, -6)
    k = PatchLink(w, DONE)
    run(monkeypatch, w, link=k, hmi=True, wait_hmi=True, area="lower")
    assert len(w.blocks) == 12 and not w.strokes and len(k.got) == 1, w.out[-6:]
    region, exclude, d, last, cells = k.got[0]
    ar = LV.area_of(w.beds["lower"])
    lo = ar.to_local(np.array([[*region["center"], 0.0]]))[0][0] - region["length"] / 2
    back = max(b["u"] + b["hu"] for b in w.blocks[:3])
    x = exclude[0]
    end = ar.to_local(np.array([[*x["center"], 0.0]]))[0][0] + x["length"] / 2
    assert back + 3 < end <= lo + .1 < back + 8 and region["length"] >= 24, (back, end, lo)
    assert abs(lo + region["length"] - LV.N[0]) < .1 and last == LV.TRIES       # 12-30 사용자: 블록 안 놓은 곳 전체
    assert abs(d - 9.0) < 1.5 and "5" in cells
    assert 36 <= k.row["length"] < 80 and k.row["length"] < region["length"] - 50 and k.row["center"][0] < region["center"][0]      # 놓을 줄만 합격하면 끝내라고 알림


@pytest.mark.parametrize("k", [1, 9])
def test_first_and_last_row_go_to_v2_too(monkeypatch, k):
    """앞에 놓인 블록이 없는 첫 칸은 인도 처음부터, 마지막 줄은 좁아도 v2 가 받는 24 mm 이상으로."""
    w = World()
    w.dent("lower", "1", k, -6)
    p = PatchLink(w, DONE)
    run(monkeypatch, w, link=p, hmi=True, wait_hmi=True, area="lower")
    assert len(w.blocks) == 12 and not w.strokes and len(p.got) == 1, w.out[-6:]
    region, exclude, *_ = p.got[0]
    ar = LV.area_of(w.beds["lower"])
    u = ar.to_local(np.array([[*region["center"], 0.0]]))[0][0]
    assert region["length"] >= 24 and u - region["length"] / 2 > -.1 and u + region["length"] / 2 < LV.N[0] + .1 and bool(exclude) == (k == 9)
    assert abs(u + region["length"] / 2 - LV.N[0]) < .1 and (k == 9 or region["length"] > LV.N[0] - .1)


@pytest.mark.parametrize("reply,curb", [(None, 9.0), (DONE, None)])
def test_hole_v2_cannot_fill_asks(monkeypatch, reply, curb):
    """12-31 사용자 "예비쓸기는 하지마": v2 가 못 하거나 연석을 못 재면 직접 쓸지 않고 물음."""
    w = World()
    w.curb = curb and GRAVEL + curb
    w.dent("lower", "1", 4, -6)
    k, said = PatchLink(w, reply), []
    k.ask = lambda code, msg, actions: said.append(msg) or "use"
    run(monkeypatch, w, link=k, hmi=True, wait_hmi=True, area="lower")
    assert len(w.blocks) == 12 and not w.strokes and not w.tool and bool(k.got) == (curb is not None), w.out[-6:]
    assert any("v2 가 메꾸기를 못 함" in m for m in said), said


def test_refill_that_gets_worse_asks(monkeypatch):
    """12-30: v2 가 쓸수록 나빠져 멈췄고 놓을 칸도 불합격이면 되풀이하지 않고 물음."""
    w = World()
    w.dent("lower", "1", 4, -6)
    k, said = PatchLink(w, dict(DONE, state="failed", why="worse"), left=1.0), []

    def ask(code, msg, actions):
        said.append(msg)
        return "use"
    k.ask = ask
    run(monkeypatch, w, link=k, hmi=True, wait_hmi=True, area="lower")
    assert len(k.got) == 1 and not w.strokes and "쓸수록 나빠져" in said[0] and sum("쓸수록 나빠져" in m for m in said) == 1 and len(w.blocks) == 12, (said, w.out[-6:])


def test_small_dent_v2_passes_is_left_alone(monkeypatch):
    """12-30 19:42 실제: 자국 2.6 mm 를 v2 가 0번 쓸고 합격이라 했는데 우리 스크래퍼로 또 쓸었음. 사용자 "v2방식대로"."""
    w = World()
    w.hard = 2.0                                                # 실제처럼 단단해야 판이 닿음을 느낌
    bed = w.beds["lower"]
    u, v = LV.spot(LV.area_of(bed), CL.cells(CL.CODES["1"], bed)[4])
    w.sand["lower"] = np.full(sim.SHAPE, GRAVEL)
    w.sand["lower"][LV.box(u - 7, u + 7, v - 7, v + 7)] -= 6
    k = PatchLink(w, dict(DONE, strokes=0))
    run(monkeypatch, w, link=k, hmi=True, wait_hmi=True, area="lower")
    assert k.got and not w.strokes and not w.tool and len(w.blocks) == 12, w.out[-6:]
    assert w.plates == 1 and w.taps > 0                         # 12-31 사용자 "템핑은 무조건": 안 쓸어도 다짐


def two(k):
    k.codes = lambda: {"lower": PL.CODES["2"]}
    return k


@pytest.mark.parametrize("cell", [4, 7])
def test_pattern_2_is_tamped_after_filling(monkeypatch, cell):
    """12-31 실제: 패턴 2 는 앞줄 뒷면을 안 재서 메꾼 뒤 늘 안 다졌음. 놓인 블록은 안 건드림."""
    w = World()
    w.hard = 2.0                                                # 실제처럼 단단해야 판이 닿음을 느낌
    w.dent("lower", "2", cell, -6)
    k = two(PatchLink(w, DONE))
    run(monkeypatch, w, link=k, hmi=True, wait_hmi=True, area="lower")
    assert w.plates == 1 and w.taps > 0 and len(w.blocks) == 12 and not w.tool and not w.bad, w.out[-6:]
    assert not any("못 재서" in m for m in w.out)


def test_cannot_tamp_asks_then_tamps(monkeypatch):
    """다짐판을 못 쥐면 조용히 넘어가지 않고 묻고, [재시도]면 다시 다짐."""
    w = World()
    w.hard = 2.0                                                # 실제처럼 단단해야 판이 닿음을 느낌
    w.no_plate = True
    w.dent("lower", "1", 4, -6)
    k, said = PatchLink(w, DONE), []

    def ask(code, msg, actions):
        said.append(msg)
        w.no_plate = False
        return "retry"
    k.ask = ask
    run(monkeypatch, w, link=k, hmi=True, wait_hmi=True, area="lower")
    assert len(said) == 1 and "다지지 못함" in said[0] and w.taps > 0 and len(w.blocks) == 12 and not w.tool, (said, w.out[-6:])


def test_leveled_by_hand_is_tamped(monkeypatch):
    """v2 가 못 해서 손으로 고르고 [재시도]: 그 땅도 다진 뒤 놓음."""
    w = World()
    w.hard = 2.0                                                # 실제처럼 단단해야 판이 닿음을 느낌
    w.dent("lower", "1", 4, -6)
    k = PatchLink(w, None)

    def ask(code, msg, actions):
        w.sand["lower"] = np.full(sim.SHAPE, GRAVEL)
        return "retry"
    k.ask = ask
    run(monkeypatch, w, link=k, hmi=True, wait_hmi=True, area="lower")
    assert w.plates == 1 and w.taps > 0 and len(w.blocks) == 12, w.out[-6:]


def test_low_ground_is_tamped_too(monkeypatch):
    w = World()
    w.heals = [0.6]                                             # -3.0 -> -1.8
    w.dent("lower", "1", 4, -3.0)
    no_hmi(monkeypatch, w, area="lower")
    assert w.strokes and w.plates and w.taps > 0 and len(w.blocks) == 12


def test_starts_with_tamper_in_hand(monkeypatch):
    """다짐판을 쥔 채 꺼졌으면 폭이 스크래퍼와 같아도 거치대에 돌려놓음."""
    open(LV.MARK, "w").close()
    w = World()
    w.tool, w.w = "tamp", 19.0
    no_hmi(monkeypatch, w, area="lower")
    assert not w.tool and len(w.blocks) == 12 and not os.path.exists(LV.MARK)


@pytest.mark.parametrize("area", ["upper", "lower"])
def test_tamp_spots_fit(area):
    b = CL.bed(area)
    js = CL.cells(CL.CODES["1"], b)
    for group, back in ((js[:3], b["x"][0]), (js[8:9], js[7]["fx"] + 12.5), (js[9:], js[8]["fx"] + 12.5), (js[3:6], js[2]["fx"] + 12.5)):
        got = LV.tamp_spots(b, group, back)
        assert got and all(x - 35 >= back + 3.9 and x + 35 <= b["x"][1] - 2.9 for x, _ in got), (got, back)
        assert all(q[0] - p[0] <= 57.1 for p, q in zip(got, got[1:]))
    assert not LV.tamp_spots(b, js[9:], js[8]["fx"] + 20)


def test_plate_y_is_the_same_as_the_repair():
    """다지는 Y 는 두 인도 모두 부분 보수와 같음 (2026-12-29 사용자)."""
    import yaml
    from ament_index_python.packages import get_package_share_directory
    with open(os.path.join(get_package_share_directory("paving_inspect"), "config", "tamp_flat.yaml"), encoding="utf-8") as f:
        areas = yaml.safe_load(f)["areas"]
    for a in ("upper", "lower"):
        b = CL.bed(a)
        got = LV.tamp_spots(b, CL.cells(CL.CODES["1"], b), b["x"][0])
        assert len(got) == 5 and {y for _, y in got} == {areas[a]["y"]}


def test_tamp_spot_last_row_real_numbers():
    """2026-12-24 실제: 뒷면 579.5, 끝 벽 658.7. 두 번 나눠 대다 블록을 건드림 -> 가운데 한 번."""
    b = CL.bed("lower", (357.5, 658.7), -1.3, 22.5)
    got = LV.tamp_spots(b, CL.cells(CL.CODES["1"], b)[9:], 579.5)
    assert len(got) == 1 and got[0][0] - 35 - 579.5 >= 4 and 658.7 - got[0][0] - 35 >= 3
    assert LV.TAP_ABORT * 0.65 < 20                             # 2번 관절 한도 20 Nm


def test_tamp_uses_measured_rear(monkeypatch):
    """다짐판 자리는 계산값이 아니라 사진으로 잰 뒷면에서 잡음."""
    w, seen, real = World(), [], LV.tamp_spots
    w.dent("lower", "1", 6, 3.0)

    def spy(bed, group, back):
        a = [b["u"] + b["hu"] for b in w.blocks]
        if a:
            seen.append(back - CL.to_base(w.beds["lower"], max(a), 0)[0])
        return real(bed, group, back)
    monkeypatch.setattr(LV, "tamp_spots", spy)
    no_hmi(monkeypatch, w, area="lower")
    assert seen and max(map(abs, seen)) < 0.6 and len(w.blocks) == 12, seen


def test_tamp_too_hard_still_taps_five_times(monkeypatch):
    """2026-12-24 실제: 첫 타격 32 N 으로 그만둠 -> 덜 내려가며 5번을 채움 (사용자)."""
    w = World()
    w.dent("lower", "1", 4, 3.0)
    w.heals, w.hard = [0.73], 40.0
    no_hmi(monkeypatch, w, area="lower")
    text = [m for m in w.out if "번 두드림" in m]
    assert text and all("5번 두드림" in m for m in text) and any("덜 내려감" in m for m in text), text
    assert len(w.blocks) == 12 and not w.tool


def test_tap_low_from_sand_height():
    """2026-12-24 실제 세 자리 (설계 바닥 22.5 = TCP 57.5). 안 걸린 자리는 57.2 까지, 걸린 자리는 54.8 / 55.4 까지 내려가라고 했음."""
    assert LV.tap_low(60.23, 59.1, 22.5) == 57.5
    assert LV.tap_low(57.84, 59.1, 22.5) == 57.5
    assert LV.tap_low(58.43, 59.9, 22.5) == 57.5
    assert LV.tap_low(62.0, 62.5, 22.5) == 59.5                 # 많이 높으면 모래 높이에서 3 mm 까지만
    assert LV.tap_low(57.6, 59.0, 22.5) is None                 # 이미 바닥


@pytest.mark.parametrize("off", [0.0, 1.5, 3.0, 4.5])
def test_curb_check_uses_the_block_in_the_depth(off):
    """걸침은 계산한 자리가 아니라 깊이에서 찾은 블록 가운데에서 잼 (2026-12-28 실제: 평평한 6번, 12번이 계산보다 약 3 mm 벽 쪽에 나와 "걸침-Y" 로 봄)."""
    X, Y = np.meshgrid(np.arange(420, 520, 1.0), np.arange(-175, -100, 1.0))
    ok = np.ones(X.shape, bool)
    j = next(q for q in CL.cells(PL.CODES["1"], CL.bed("lower", gravel=21.0)) if q["dir"] == "H" and q["cell"] == 3)

    def depth(lean, beside=False):
        v = Y - (j["y"] - off)
        # 그날 깊이의 단면: 안쪽 모서리는 둥글게 떨어지고, 벽 쪽은 경계석(31)으로 이어짐
        Z = 36.8 - v * lean / 24.5 - (0 if beside else np.interp(v, [5.9, 7.9, 9.9, 11.9, 13.9, 16], [0, 1, 4, 8, 12, 15.8]))
        Z = np.where(v < -12.25, 31.0, np.maximum(Z, 21.0))
        return np.stack([X, Y, np.where(abs(X - j["x"]) < 37.5, Z, 21.0)], -1)

    def kinds(P, b):
        return [k for _, k in PL.upset(P, ok, [b], 21.0)]
    P = depth(0.0)
    if off >= 3:
        assert kinds(P, j) == ["걸침-Y"]                          # 계산한 자리로 재면 오판 (그날 그대로)
    assert kinds(P, PL.seen(P, ok, j)) == []
    assert PL.seen(P, ok, j)["at"][1] == pytest.approx(j["y"] - off, abs=1.5)
    for lean in (8.0, 10.0):
        P = depth(lean)
        assert kinds(P, PL.seen(P, ok, j)) == ["걸침-Y"]          # 정말 걸친 것은 그대로 잡음
    assert PL.seen(depth(0.0, beside=True), ok, j) is j          # 옆 블록이 붙어 있어 옆면이 없으면 계산한 자리 그대로


# ---- ④ 단차 검사를 이 노드가 직접 (12-28)
def inspect_link(others=0):
    from paving_inspect.hmi_state import InspectState
    k = make_link()
    k.insp, k.insp_pub, k.sent, k.stops = InspectState(4, 3), "insp", [], []
    k.node = types.SimpleNamespace(count_publishers=lambda t: 1 + others)
    k._pub = lambda pub, d: k.sent.append(json.loads(json.dumps(d))) if pub == "insp" else None
    k._call_move_stop = lambda: k.stops.append(1)
    k.ask4 = lambda **d: k._on_inspect_req(types.SimpleNamespace(data=json.dumps(d)))
    return k


def test_inspect_button_is_queued_and_finishes():
    k = inspect_link()
    k.send(**PLAN)
    k.ask4(area="lower", tol=1.8, no_offset=12)
    assert k.controls == [("inspect", "lower", PL.CODES["3"], 1.8, 12)]
    assert k.sent[-1]["state"] == "measuring" and k.sent[-1]["area"] == "lower" and k.sent[-1]["seq"] > 1e9
    k.ask4(area="lower")                                        # 재는 중 다시 누름
    k.send(cmd="run_stage", stage=2)                            # 재는 중 [시작]
    assert len(k.controls) == 1 and not k.started.is_set()
    from paving_inspect.hmi_state import J_FAIL, J_PASS
    cells = {n: {"dz": 0.1 * n, "judge": J_FAIL if n == 5 else J_PASS, "reason": None, "near": n == 5} for n in range(1, 13)}
    k.serve_controls(lambda what: (k.inspect_result({"cells": cells, "summary": "끝", "file": None}, 12), k.inspect_done()))
    m = k.sent[-1]
    assert k.sent[-2]["state"] == "measuring" and m["state"] == "done" and not m["error"]
    assert m["judge"][k.order[4]] == J_FAIL and m["judge"].count(J_PASS) == 11
    assert m["near"][k.order[4]] and sum(m["near"]) == 1
    assert k.st["inspect"]["judge"][k.order[12 + 4]] == J_FAIL and not any(k.st["inspect"]["judge"][:12])


def test_inspect_waits_for_the_ok():
    """12-29 사용자: 원점으로 가면 AR 로 결과를 못 보므로 [확인] 을 누를 때까지 기다림. 결과 파일은 기다리는 동안 이미 나가 있음."""
    from paving_task.hmi_link import StopJob
    k = inspect_link()
    k.send(**PLAN)
    out = {"cells": {}, "summary": "끝", "file": "/x/depth_1.json"}
    say = lambda **d: k._on_inspect_decision(types.SimpleNamespace(data=json.dumps(d)))

    def job(answer):
        def what(_):
            k.inspect_result(out, 0)
            t = threading.Thread(target=answer, daemon=True)
            t.start()
            k.inspect_confirm()
            ended.append(1)
            k.inspect_done()
        return what

    def ok():
        time.sleep(0.3)
        m = k.sent[-1]
        seen.append(m)
        say(id=m["ask"]["id"] - 1, choice="home")                # 지난 질문의 답
        say(id=m["ask"]["id"], choice="stop")
        time.sleep(0.3)
        seen.append(len(ended))
        k.ask4(area="lower")                                     # 기다리는 중 다시 눌러도 겹치지 않음
        say(id=m["ask"]["id"], choice="home")
    ended, seen = [], []
    k.ask4(area="lower")
    k.serve_controls(job(ok))
    m = seen[0]
    assert (m["state"], m["ask"]["code"], m["ask"]["actions"], m["csv"]) == ("deciding", "INSPECT_CHECK", ["home"], "/x/depth_1.json")
    assert seen[1] == 0 and ended == [1] and not k.controls and k.sent[-1]["state"] == "done" and k.sent[-1]["ask"] is None

    def cancel():
        time.sleep(0.2)
        k.ask4(cancel=True)

    def stopped(_):
        with pytest.raises(StopJob):
            job(cancel)(_)
        k.inspect_done("취소")
    k.ask4(area="lower")
    k.serve_controls(stopped)
    assert ended == [1] and k.sent[-1]["state"] == "done" and k.sent[-1]["ask"] is None


def test_inspect_refused_or_left_to_the_other_node():
    k = inspect_link()
    k.ask4(area="lower")                                        # 계획 없음
    assert not k.controls and k.sent[-1]["error"] and "계획" in k.sent[-1]["msg"]
    k.send(**PLAN)
    k.st["state"] = "RUNNING"
    k.ask4(area="lower")
    assert not k.controls and k.sent[-1]["error"]
    k = inspect_link(others=1)                                  # 롤러 검사 노드가 켜져 있음
    k.send(**PLAN)
    k.ask4(area="lower")
    k._pub_inspect()
    assert not k.controls and not k.sent


def test_inspect_refused_keeps_the_last_result():
    """12-30 (2차 점검 16): 거절이면 이전 단차·판정을 지우지 않고, 새 번호 + 거절 표시만 보냄."""
    k = inspect_link()
    k.send(**PLAN)
    k.insp.s.update(dz=[0.5] + [None] * (len(k.insp.s["dz"]) - 1), judge=[1] + [0] * (len(k.insp.s["judge"]) - 1),
                    area="upper", state="done")
    seq0 = k.insp.s["seq"]
    k.st["state"] = "RUNNING"
    k.ask4(area="upper")
    m = k.sent[-1]
    assert not k.controls and m["refused"] and m["error"] and m["seq"] > seq0
    assert m["dz"][0] == 0.5 and m["judge"][0] == 1 and m["area"] == "upper" and m["csv"] is None


def test_inspect_cancel_stops_the_robot():
    from paving_task.hmi_link import StopJob
    k = inspect_link()
    k.send(**PLAN)
    k.ask4(cancel=True)
    k.checkpoint()                                              # 재지 않을 때의 취소는 아무 일도 없음
    k.ask4(area="upper")
    k.ask4(cancel=True)                                         # 아직 시작 전
    assert not k.controls and k.sent[-1]["error"] and not k.stops
    k.ask4(area="upper")

    def moving(what):
        k.ask4(cancel=True)
        with pytest.raises(StopJob):
            k.checkpoint()
        k.inspect_done("취소")
    k.serve_controls(moving)
    k.checkpoint()                                              # 다음 작업까지 멈추면 안 됨
    assert k.stops == [1] and k.sent[-1]["state"] == "done"


class Inspecting(Answers):
    def __init__(self, stop_at=None, off=0):
        self.off = off
        super().__init__()
        self.got, self.n, self.stop_at, self.error = None, 0, stop_at, None

    def wait_start(self, manual):
        try:
            manual(("inspect", "lower", PL.CODES["1"], 2.0, self.off))
        except Exception as e:                                  # noqa: BLE001  실제로는 serve_controls 가 받음
            self.error = e
        raise KeyboardInterrupt

    def checkpoint(self):
        from paving_task.hmi_link import StopJob
        self.n += 1
        if self.n == self.stop_at:
            raise StopJob("단차 검사 취소")

    def inspect_placed(self, off):
        return set()

    def inspect_result(self, out, off):
        self.got = out

    def inspect_confirm(self):
        self.waited = list(self.w.p)

    def inspect_done(self, error=None):
        self.done = error


def inspect_world(monkeypatch):
    from paving_inspect import depth_hmi
    from paving_inspect.depth_step import posx_to_matrix
    w = World()
    w.g2c, w.at = np.load(os.path.dirname(__file__) + "/../../paving_vision/config/T_gripper2camera.npy"), []

    def shots(n, gap):
        w.at.append(list(w.p))
        return [np.zeros((4, 4), np.uint16)] * n, np.eye(3)
    w.depth_shots = shots
    D = depth_hmi.DepthInspect

    def start(self, area, code, *a):
        self.arg, self.n = (area, code, a[0]), []
        cells, frame, _ = depth_hmi.scene(self.insp, area, [], code, self.cfg["layout"])
        return self.cell_poses(cells, frame)
    monkeypatch.setattr(D, "start", start)
    monkeypatch.setattr(D, "add", lambda s, n, *a: s.n.append(n))
    monkeypatch.setattr(D, "finish", lambda s, placed: {"cells": {}, "lines": [], "summary": "끝", "file": None, "arg": s.arg, "n": s.n})
    return w


def test_inspect_goes_to_the_view_and_touches_nothing(monkeypatch):
    w, k = inspect_world(monkeypatch), Inspecting()
    k.w, k.waited = w, None
    run(monkeypatch, w, link=k, hmi=True, wait_hmi=True, area="lower")
    assert k.error is None and k.done is None and k.got["arg"][:3] == ("lower", PL.CODES["1"], 2.0)
    assert np.allclose(w.at[1], [542.8, -202.7, 170.2, 0, 180, 0], atol=1.0), w.at       # 12-28 실제로 간 자리 (전체 사진)
    assert k.waited is None and np.allclose(w.p[:3], w.at[1][:3], atol=.1)   # 12-29: [확인]·원점 없이 인도 전체가 보이는 자리에 그대로
    assert k.got["n"] == [2, 5, 8, 11] and len(w.at) == 6                                # 카메라 확인, 전체, 3개씩 4자리
    assert all(abs(p[2] - 170.2) < 0.5 and math.hypot(*p[:2]) < 650.5 for p in w.at[1:])  # 높이는 그대로, 팔이 다 펴지지 않음
    assert w.w == 95.0 and not w.bad and w.max_force == 0


def test_inspect_second_sidewalk_ends_where_both_are_seen(monkeypatch):
    """12-30 사용자 "양쪽 도로 나오는 시야로 가게해서": 양쪽 중 뒤 인도(번호 이어짐, off > 0)는 두 인도 가운데가 보이는 자리에서 끝냄."""
    w, k = inspect_world(monkeypatch), Inspecting(off=12)
    k.w, k.waited = w, None
    run(monkeypatch, w, link=k, hmi=True, wait_hmi=True, area="lower")
    assert k.error is None and k.got["n"] == [2, 5, 8, 11]
    assert np.allclose(w.p[:3], [542.5, -67.9, 340.2], atol=1.5), w.p        # y = 두 인도 가운데(15.4) - 카메라 치우침, 카메라 → 윗면 520 mm
    assert w.p[2] < 600 and math.hypot(*w.p[:3]) < 850                       # 작업 범위 (inspect.yaml workspace)


@pytest.mark.parametrize("short, ok", [(5.0, True), (40.0, False)])
def test_inspect_ends_well_a_little_short_of_the_both_view(monkeypatch, short, ok):
    """12-30 13:48 실제: 두 인도를 보는 자리 5 mm 앞에서 이동이 끝나 알람 -> [시작]이 안 켜졌음. 많이 모자라면 전처럼 알람."""
    w, k = inspect_world(monkeypatch), Inspecting(off=12)
    k.w, k.waited, real = w, None, w.go
    w.go = lambda p, vel: real([p[0] - short, *p[1:]] if abs(p[2] - 340.2) < 1 else p, vel)
    run(monkeypatch, w, link=k, hmi=True, wait_hmi=True, area="lower")
    assert (k.error is None) == ok, k.error


def test_inspect_stopped_before_the_view(monkeypatch):
    w, k = inspect_world(monkeypatch), Inspecting(stop_at=2)
    run(monkeypatch, w, link=k, hmi=True, wait_hmi=True, area="lower")
    assert k.error and k.got is None and "취소" in k.done and len(w.at) == 1


def test_cell_numbers_match_the_inspection():
    """놓는 칸 번호와 단차 칸 번호가 같은 자리 (블록 폭 24.5 의 절반 안). 아래쪽은 단차 설정의 경계가 추정값이라 8 mm 다르고, 잴 때 align 이 맞춤."""
    import yaml
    from paving_inspect.depth_step_node import scene
    d = os.path.dirname(__file__) + "/../../paving_inspect/config/"
    cfg, insp = (yaml.safe_load(open(d + f)) for f in ("depth_step.yaml", "inspect.yaml"))
    for area in ("upper", "lower"):
        for code in (PL.CODES["1"], PL.CODES["3"]):
            cells, frame, _ = scene(insp, area, [], code, cfg["layout"])
            for c, m in zip(CL.cells(code, CL.bed(area)), cells, strict=True):
                x, y = frame.to_base(*m.center_uv)
                assert math.hypot(c["x"] - x, c["y"] - y) < 11, (area, code, m.cell_id, c["x"] - x, c["y"] - y)


def curb_photo(sand, curb=(31.0, 31.0), tall={}, edge=0.0):
    """bed_photo 에 경계석 윗면을 넣은 것. curb: (+Y, -Y) 높이, sand: 자갈 높이, edge: 경계석 안쪽 모서리 6 mm 가 뭉개져 틀리는 양."""
    P = bed_photo(tall)
    off = P[..., 1] - PL.BEDS["upper"]["mid"][1] - (P[..., 0] - PL.BEDS["upper"]["mid"][0]) * np.tan(np.radians(PL.YAW))
    P[..., 2] += sand - 22.2
    for s, h in zip((1, -1), curb):
        P[s * off > PL.HALF_WIDTH, 2] = h
        P[(s * off > PL.HALF_WIDTH) & (s * off < PL.HALF_WIDTH + 5), 2] = h + edge
    return P


@pytest.mark.parametrize("sand,curb,tall,relevel,want", [
    (23.0, (31.0, 31.0), {}, True, 23.0),                       # 비슷하면 자갈 높이 그대로
    (26.0, (31.0, 31.0), {}, True, 22.1),                       # 자갈이 통째로 높음 -> 경계석 기준
    (19.0, (31.0, 31.0), {}, True, 22.1),                       # 통째로 낮음
    (26.0, (31.0, 31.0), {}, False, 26.0),                      # 고를 수 없으면 (스크래퍼 끔) 전처럼
    (26.0, (31.0, 34.0), {}, True, 26.0),                       # 양쪽 경계석이 서로 다르면 못 믿음
    (26.0, (31.0, 31.0), {0: 15.8, 1: 15.8}, True, 26.0)])      # 블록이 놓여 있으면 블록에 맞춤
def test_ground_target_from_the_curb(monkeypatch, sand, curb, tall, relevel, want):
    from paving_task import eyes as E
    P = curb_photo(sand, curb, tall, edge=2.5)
    monkeypatch.setattr(PL, "measure_bed_x", lambda *a: PL.BEDS["upper"]["x"])
    monkeypatch.setattr(CL, "side_shift", lambda *a: 0.0)
    bed, _ = E.read_bed("upper", PL.CODES["1"], None, P, np.ones(P.shape[:2], bool), None, None, relevel)
    assert bed["gravel"] == pytest.approx(want, abs=.15)


# ---- 12-29 chan (P-4): 진행 기록 파일 → 노드를 다시 켜도 이어서, 다시 찍은 인도 사진과 비교
def test_progress_file_roundtrip(tmp_path):
    from paving_task import block_place_stock as B
    f = str(tmp_path / "p.json")
    B.save_progress(f, "upper", {"upper": "VVVV"}, [True, True, False, False], holding=False)
    d, why = B.load_progress(f, "upper", {"upper": "VVVV"}, 4)
    assert d["done"] == [True, True, False, False] and why == ""
    assert B.load_progress(f, "lower", {"lower": "VVVV"}, 4)[0] is None           # 계획이 다르면 안 씀
    B.save_progress(f, "upper", {"upper": "VVVV"}, [True] * 4, finished=True)
    assert B.load_progress(f, "upper", {"upper": "VVVV"}, 4) == (None, "지난 작업은 끝났음")
    assert B.load_progress(str(tmp_path / "x.json"), "upper", {}, 4) == (None, "기록 없음")


def test_compare_photo():
    from paving_task import block_place_stock as B
    order = [2, 0, 1, 3]
    assert B.compare_photo([True, False, True, False], 2, order)[0] == []             # 놓는 순서 앞 2칸 = 2, 0
    undo, msg = B.compare_photo([True, True, True, False], 1, order)
    assert undo == [0, 1] and "기록 3개인데 사진에는 1개" in msg
    assert B.compare_photo([False] * 4, 2, order)[0] == [] 


def test_restart_resumes_from_file_and_trusts_photo(monkeypatch, tmp_path):
    """다 놓은 기록을 4칸만 끝난 것으로 바꿔 두고 새 노드(빈 인도)로 시작 → 사진 0개라 4칸도 다시 놓음."""
    import json as J
    f = str(tmp_path / "progress.json")
    monkeypatch.setenv("PAVING_PROGRESS_FILE", f)
    w = World()
    no_hmi(monkeypatch, w, pattern="1", area="upper", keep_progress=True)
    d = J.load(open(f))
    assert d["finished"] and all(d["done"]) and len(w.blocks) == 12
    d.update(finished=False, done=[k < 4 for k in range(d["n"])])
    J.dump(d, open(f, "w"))
    w2 = World()
    no_hmi(monkeypatch, w2, pattern="1", area="upper", keep_progress=True)
    log = "\n".join(w2.out)
    assert "진행 기록 불러옴" in log and "기록 4개인데 사진에는 0개" in log
    assert len(w2.blocks) == 12 and J.load(open(f))["finished"], "\n".join(l for l in w2.out if " warn " in l or " error " in l or "기록" in l)[-3000:]


class FlatLink(Answers):
    """[시작] 과 [② 바닥 평탄화만] 을 order 차례로 누름."""
    def __init__(self, *order, picks=("use",)):
        super().__init__()
        self.order, self.picks, self.did, self.ended, self.said = order, list(picks), [], [], []

    def wait_start(self, manual):
        super().wait_start(manual)
        if self.starts > len(self.order):
            raise KeyboardInterrupt
        self.flat_only = self.order[self.starts - 1] == "flat"

    def step_on(self, i):
        return True

    def run_flat(self, later=False):
        self.did.append("flat")

    def ask(self, code, msg, actions):
        if code != "FLAT_CHECK":
            return super().ask(code, msg, actions)
        self.said.append(msg)
        self.did.append("ask")
        pick = self.picks.pop(0)
        if pick == "stop":
            from paving_task.hmi_link import StopJob
            raise StopJob("작업자가 정지 선택")
        return pick

    def finish(self, state, text):
        self.ended.append((state, text, len(self.did)))


FLAT = dict(hmi=True, wait_hmi=True, flat=True)


def tamped(w):
    """로그에 남은 인도마다의 다진 뒤 결과."""
    return [m for m in w.out if "② 다진 뒤 " in m and "자리 중" in m and "묻지 않고" not in m]


def not_tamped():
    """모든 자리에서 판이 걸쳐 다지지 못하는 세계: 합격이 아니라 묻는다."""
    w = World(droop=10.56)
    w.plate_err = 8.0
    return w


@pytest.mark.parametrize("tamp", [False, True])
def test_flat_only_then_start(monkeypatch, tamp):
    """② 만 하면 블록은 안 놓고, 이어서 [시작] 하면 다시 평탄화하지 않고 놓는다."""
    w, k = World(), FlatLink("flat", "start")
    run(monkeypatch, w, link=k, area="lower", tamp=tamp, **FLAT)
    assert k.did == ["flat"] + ["ask"] * len(k.said) and w.plates == int(tamp)
    assert "② 바닥 평탄화 끝" in k.ended[0][1] and k.ended[1][0] == "DONE", k.ended
    check(w, "lower", PL.CODES["3"], 1.6)


def test_flat_only_refused_after_blocks(monkeypatch):
    """블록이 놓인 인도는 전체를 쓸지 않는다."""
    w, k = World(), FlatLink("start", "flat")
    run(monkeypatch, w, link=k, hmi=True, wait_hmi=True, area="lower")
    assert k.did == [] and "이미 놓은 블록" in k.ended[-1][1], k.ended


@pytest.mark.parametrize("area", ["upper", "lower", "both"])
def test_whole_sidewalk_is_tamped_before_blocks(monkeypatch, area):
    """이미 설계 높이여도 인도 전체를 5자리 x 5번 두드리고, 합격이면 묻지 않고 놓는다 (12-30 사용자). 힘은 안전 정지에 걸리지 않게 작다."""
    w, k = World(droop=10.56), FlatLink("start")
    monkeypatch.setattr(FlatLink, "area", lambda self: area)
    monkeypatch.setattr(FlatLink, "codes", lambda self: {a: PL.CODES["1"] for a in ("upper", "lower") if area in (a, "both")})
    monkeypatch.setattr(LV, "PROBE_STIFF", 500.0)               # 가짜 땅은 200 N/m 로 10 mm 눌러도 2 N 뿐. 실제로는 닿자마자 3.8 N (12-28)
    run(monkeypatch, w, link=k, area=area, **FLAT)
    text, n = [m for m in w.out if "번 두드림" in m], 2 if area == "both" else 1
    assert k.did == ["flat"] and w.plates == 1 and len(text) == 5 * n and all("5번 두드림" in m for m in text), text
    said = tamped(w)
    assert len(said) == n and all("5자리 중 5자리" in m and "불합격" not in m and "고르지 않은 칸 없음" in m for m in said), said
    assert k.ended[-1][0] == "DONE" and len(w.blocks) == 12 * n and not w.tool and not w.bad and w.max_force < 25, (k.ended, w.max_force)


@pytest.mark.parametrize("off", [0.0, 1.1, -2.0, 2.5])
def test_plate_finds_the_groove_without_touching_walls(monkeypatch, off):
    """12-29 사용자: 벽을 치지 말고 카메라로만. 걸치면 들어서 옮기고, 들어간 자리를 다음 자리에도 씀. 경계석은 안 두드림."""
    w, k = World(droop=10.56), FlatLink("start")
    w.plate_off = off
    monkeypatch.setattr(LV, "PROBE_STIFF", 500.0)
    run(monkeypatch, w, link=k, area="lower", **FLAT)
    assert "5자리 중 5자리" in tamped(w)[0] and not w.on_curb and not w.bad and w.max_force < 25, (tamped(w), w.bad, w.max_force)
    assert not any("다짐판" in m and "밀기" in m for m in w.out) and sum("옮겨서 다시" in m for m in w.out) <= 4


class Seen(World):
    """다짐판을 쥔 손목 카메라까지 흉내: ycs 의 가짜 깊이 영상 (plate_scene). 홈과 벽은 World 와 같은 자리."""
    dark, shots = False, 0

    def depth_shots(self, n, gap):
        import sys as _s
        _s.path.insert(0, os.path.dirname(__file__) + "/../../paving_inspect/test")
        import plate_scene as PS
        self.g2c = PS.HAND_EYE
        self.shots += 1
        self.sleep(.2)
        a = "upper" if self.p[1] > 0 else "lower"
        mid, half, (x0, x1) = LV.PLATE_Y[a] - self.plate_off - LV.CAM_DY, 38 + PLATE_ROOM, self.beds[a]["x"]
        at = (self.p[0], self.p[1] - LV.CAM_DY, self.p[2])
        T = PS.camera(at)
        d = PS.render(T, [(200., 800., -300., 300., -40., 0.)] + PS.sidewalk(mid - half, mid + half, x0, x1)[1:] + PS.plate_boxes(at))
        self.at_y.append(self.p[1])
        T_robot = PS.camera(self.p[:3])
        assert abs(T_robot[1, 3] - T[1, 3] - LV.CAM_DY) < 1e-6
        return [np.zeros_like(d) if self.dark else d] * n, PS.K


def edge_cfg():
    import yaml
    with open(os.path.dirname(__file__) + "/../../paving_inspect/config/plate_edge.yaml", encoding="utf-8") as f:
        return yaml.safe_load(f)


@pytest.mark.parametrize("area, off", [("lower", 0.0), ("upper", 0.0), ("lower", 1.1), ("lower", -1.5)])
def test_whole_tamping_against_both_curbs(monkeypatch, area, off):
    """12-30 ycs: 자리마다 카메라 쪽과 반대쪽 경계석에 붙여 두 번. 경계석은 안 두드리고, 판은 한 번만 집고, 다 다지면 묻지 않고 놓는다."""
    w, k = Seen(droop=1.0), FlatLink("start")
    w.plate_off, w.at_y = off, []
    monkeypatch.setattr(LV, "PROBE_STIFF", 500.0)
    monkeypatch.setattr(FlatLink, "area", lambda self: area)
    monkeypatch.setattr(FlatLink, "codes", lambda self: {area: PL.CODES["1"]})
    run(monkeypatch, w, link=k, area=area, edge=edge_cfg(), **FLAT)
    text = [m for m in w.out if "번 두드림" in m]
    assert "5자리 중 5자리" in tamped(w)[0] and len(text) == 10, [m for m in w.out if "다지기" in m or "자리" in m][-30:]
    assert not w.on_curb and not w.bad and w.max_force < 25 and w.plates == 1 and not w.tool, (w.on_curb, w.bad, w.max_force)
    ys = [float(m.split("Y ")[1].split(",")[0]) for m in text]
    mid = LV.PLATE_Y[area] - off
    assert max(ys) - mid > .3 and min(ys) - mid < -.3 and max(abs(y - mid) for y in ys) < PLATE_ROOM, (ys, mid)      # 양쪽으로 갔고 닿지 않음
    assert k.did == ["flat"] and k.ended[-1][0] == "DONE"


def test_whole_tamping_blind_camera_asks(monkeypatch):
    """아무것도 안 보이면 정해 둔 자리에서 한 번씩만 다지고, 다 다진 것이 아니므로 묻는다."""
    w, k = Seen(droop=1.0), FlatLink("start", picks=("use",))
    w.dark, w.at_y = True, []
    monkeypatch.setattr(LV, "PROBE_STIFF", 500.0)
    run(monkeypatch, w, link=k, area="lower", edge=edge_cfg(), **FLAT)
    assert "5자리 중 0자리" in k.said[0] and not w.tool and not w.on_curb and k.ended[-1][0] == "DONE", (k.said, k.ended)


def test_whole_tamping_far_off_curb_stops_and_returns_the_plate(monkeypatch):
    """경계석이 정한 자리에서 너무 멀게 보이면 멈추고 판을 돌려놓고 묻는다."""
    w, k = Seen(droop=1.0), FlatLink("start", picks=("use",))
    w.plate_off, w.at_y = 5.0, []
    run(monkeypatch, w, link=k, area="lower", edge=edge_cfg(), **FLAT)
    assert any("다지기를 그만둠" in m for m in w.out) and not w.tool and not w.on_curb and "0자리" in k.said[0], k.said


@pytest.mark.parametrize("area, off", [("lower", 0.0), ("upper", 0.0), ("lower", 1.0), ("lower", -0.8), ("lower", 2.5)])
def test_whole_tamping_feels_both_curbs(monkeypatch, area, off):
    """12-30 사용자 "다지는걸 할때 전부다 이 방식을": 자리마다 홈 안에서 양쪽 경계석을 살살 대 보고 두 번. 경계석은 안 두드린다."""
    w, k = World(droop=1.0), FlatLink("start")
    w.plate_off = off
    monkeypatch.setattr(LV, "PROBE_STIFF", 500.0)
    monkeypatch.setattr(FlatLink, "area", lambda self: area)
    monkeypatch.setattr(FlatLink, "codes", lambda self: {area: PL.CODES["1"]})
    run(monkeypatch, w, link=k, area=area, touch=edge_cfg()["touch"], **FLAT)
    text = [m for m in w.out if "번 두드림" in m]
    assert "5자리 중 5자리" in tamped(w)[0] and len(text) == 5 and all("10번 두드림" in m and "양쪽 경계석" in m for m in text), text
    assert not w.on_curb and not w.bad and w.max_force < 25 and w.plates == 1 and not w.tool, (w.on_curb, w.bad, w.max_force)
    mid = LV.PLATE_Y[area] - off
    for m in text:
        a, b = (float(q) for q in m.split("붙여 Y ")[1].split(")")[0].split(", "))
        assert abs(a - (mid - PLATE_ROOM + .3)) < .25 and abs(b - (mid + PLATE_ROOM - .3)) < .25, (a, b, mid)
    assert k.did == ["flat"] and k.ended[-1][0] == "DONE"


@pytest.mark.parametrize("area", ["lower", "upper"])
@pytest.mark.parametrize("wall", [True, False])
def test_whole_tamping_goes_up_to_the_end_curbs(monkeypatch, area, wall):
    """12-30 사용자: 줄 양 끝 자리는 X 로 밀어 경계석을 찾고 붙여서 두드린다. 가운데 자리는 그대로. 못 찾으면 처음 자리에서."""
    w, k = World(droop=1.0), FlatLink("start")
    monkeypatch.setattr(LV, "PROBE_STIFF", 500.0)
    monkeypatch.setattr(FlatLink, "area", lambda self: area)
    monkeypatch.setattr(FlatLink, "codes", lambda self: {area: PL.CODES["1"]})
    if not wall:
        monkeypatch.setitem(LV.END_TOUCH, "reach_mm", 1.0)
    run(monkeypatch, w, link=k, area=area, **FLAT)
    text = [m for m in w.out if "번 두드림" in m]
    assert "5자리 중 5자리" in tamped(w)[0] and len(text) == 5 and all("5번 두드림" in m for m in text), text
    assert ["경계석에 붙임" in m for m in text] == [wall, False, False, False, wall], text
    assert not w.on_curb and not w.bad and w.max_force < 25 and not w.tool, (w.on_curb, w.bad, w.max_force)
    if wall:
        xs = [float(m.split("X ")[1].split(",")[0]) for m in text]
        lo, hi = w.beds[area]["x"]
        assert xs[0] - 35 - lo < 1.5 and hi - xs[-1] - 35 < 1.5, (xs, lo, hi)


def test_tamping_between_blocks_feels_the_curbs_too(monkeypatch):
    """블록을 놓다가 그 자리만 고르고 다질 때도 같은 방식."""
    w = World(droop=1.0)
    monkeypatch.setattr(LV, "PROBE_STIFF", 500.0)
    w.plate_err = 1.0                                           # 땅이 설계보다 높아 두드려야 함
    w.heals, w.sink = [0.73], 1.0
    w.dent("lower", "1", 4, 3.0)
    no_hmi(monkeypatch, w, area="lower", touch=edge_cfg()["touch"])
    assert any("번 두드림" in m and "양쪽 경계석" in m for m in w.out) and not w.on_curb and not w.bad and len(w.blocks) == 12, [m for m in w.out if "다지기" in m]


def test_a_felt_place_that_sits_on_the_curb_is_not_tapped(monkeypatch):
    """대 본 값이 틀려 붙인 자리가 경계석에 얹히면 그 자리는 두드리지 않고 처음 자리에서 두드린다."""
    import paving_inspect.plate_touch as PT
    w, k = World(droop=1.0), FlatLink("start")
    monkeypatch.setattr(LV, "PROBE_STIFF", 500.0)
    monkeypatch.setattr(FlatLink, "area", lambda self: "lower")
    monkeypatch.setattr(FlatLink, "codes", lambda self: {"lower": PL.CODES["1"]})
    monkeypatch.setattr(PT, "find_ys", lambda robot, x, y, *a, **q: [y - 4.0, y + 4.0])
    run(monkeypatch, w, link=k, area="lower", touch=edge_cfg()["touch"], **FLAT)
    assert not w.on_curb and w.max_force < 25 and "5자리 중 5자리" in tamped(w)[0] and any("두드리지 않음" in m for m in w.out), (w.on_curb, tamped(w))


def test_edge_switch_reads_the_shared_config(monkeypatch, tmp_path):
    """plate_edge.yaml 의 use 한 줄로 전 방식으로 돌아감 (부분 보수와 같은 스위치)."""
    import ament_index_python.packages as A
    (tmp_path / "config").mkdir()
    monkeypatch.setattr(A, "get_package_share_directory", lambda n: str(tmp_path))
    said = []
    log = types.SimpleNamespace(warn=said.append)
    assert LV.plate_method(log) == ("fixed", None) and said                 # 파일이 없으면 전 방식
    for use in ("camera", "touch", "fixed"):
        (tmp_path / "config" / "plate_edge.yaml").write_text(f"method: {use}\ntouch: {{up_mm: 3.0}}\n")
        got = LV.plate_method(log)
        assert got[0] == use and (got[1] is None) == (use == "fixed") and (use != "touch" or got[1] == {"up_mm": 3.0})


def test_crooked_grip_is_redone(monkeypatch):
    """폭 22.4 로 쥐면 (12-29 실제, 비뚤게) 다지지 않음."""
    w, k = World(droop=10.56), FlatLink("start")
    monkeypatch.setattr(LV, "PLATE_GRIP", (10.0, 12.0))
    run(monkeypatch, w, link=k, area="lower", **FLAT)
    assert any("비뚤게" in m for m in w.out) and not w.taps and not w.tool and k.ended[-1][0] == "DONE", k.ended


@pytest.mark.parametrize("off, warned", [(0.5, False), (-3.0, True)])
def test_photo_only_checks_the_plate_y(monkeypatch, off, warned):
    """사진으로 잰 가운데가 달라도 부분 보수와 같은 Y 에 대고, 많이 다르면 알리기만 함 (12-29 17:12 에 3 mm 다르게 봄)."""
    w, k = World(droop=10.56), FlatLink("start")
    w.line = lambda x: LV.PLATE_Y["lower"] - LV.CAM_DY + off
    monkeypatch.setattr(LV, "PROBE_STIFF", 500.0)
    run(monkeypatch, w, link=k, area="lower", **FLAT)
    m = [m for m in w.out if "사진으로 본 가운데와의 차이" in m]
    assert len(m) == 1 and ("warn" in m[0]) == warned and "5자리 중 5자리" in tamped(w)[0] and not w.on_curb, m
    assert not any("옮겨서 다시" in q for q in w.out)


def test_side_line_follows_a_turned_sidewalk():
    X, Y = np.meshgrid(np.arange(350, 665, 1.0), np.arange(-185, -55, 1.0))
    mid = lambda x: PL.BEDS["lower"]["mid"][1] + (x - PL.BEDS["lower"]["mid"][0]) * math.tan(math.radians(PL.YAW)) + .8 + (x - 510) * .004
    P = np.dstack([X, Y, np.where(abs(Y - mid(X)) > 38.9, 31.0, 22.0)])
    f = CL.side_line(P, np.ones(X.shape, bool), "lower")
    assert all(abs(f(x) - mid(x)) < .4 for x in (395, 510, 620))
    assert CL.side_line(P, X < 420, "lower") is None


def test_retry_sweeps_and_tamps_again(monkeypatch):
    w, k = not_tamped(), FlatLink("start", picks=("retry", "use"))
    run(monkeypatch, w, link=k, area="lower", **FLAT)
    assert k.did == ["flat", "ask"] * 2 and w.plates == 2 and k.ended[-1][0] == "DONE", k.ended


@pytest.mark.parametrize("why", ["uneven", "one spot missed", "not measured"])
def test_asks_unless_everything_passed(monkeypatch, why):
    """고르지 않은 칸이 있거나, 한 자리라도 못 다졌거나, 다진 뒤 높이를 못 재면 전처럼 묻는다. 정지하면 블록을 안 놓는다."""
    w, k = World(droop=10.56), FlatLink("start", picks=("stop",))
    monkeypatch.setattr(LV, "PROBE_STIFF", 500.0)
    if why == "uneven":
        real, seen = LV.check, []
        monkeypatch.setattr(LV, "check", lambda *a, **q: (seen.append(1), dict(real(*a, **q), bad=len(seen) == 3))[1])
    elif why == "one spot missed":
        class High(World):                                      # 가운데 자리에서만 판이 높은 데 걸침
            plate_err = property(lambda self: 8.0 if self.tool == "tamp" and abs(self.p[0] - 508.4) < 15 else 0.0, lambda self, v: None)
        w = High(droop=10.56)
    else:
        real = w.ground
        w.ground = lambda ar: None if w.taps else real(ar)
    run(monkeypatch, w, link=k, area="lower", **FLAT)
    assert k.did == ["flat", "ask"] and not w.blocks, (k.did, k.said, k.ended)
    assert {"uneven": "불합격", "one spot missed": "5자리 중 4자리", "not measured": "5자리 중 5자리"}[why] in k.said[0], k.said


def test_stop_after_tamping_does_not_sweep_again(monkeypatch):
    """물었을 때 정지하면 블록을 안 놓고, 다시 [시작] 하면 쓸지 않고 다지기부터."""
    w, k = not_tamped(), FlatLink("start", "start", picks=("stop", "use"))
    run(monkeypatch, w, link=k, area="lower", **FLAT)
    assert k.did == ["flat", "ask", "ask"] and k.ended[0][0] != "DONE" and k.ended[-1][0] == "DONE", k.ended


@pytest.mark.parametrize("kw, said", [({"no_plate": True}, "못 쥐어"), ({"plate_err": 8.0}, "5자리 중 0자리"), ({"plate_err": -12.0}, "5자리 중 0자리")])
def test_whole_tamping_trouble_is_told(monkeypatch, kw, said):
    """못 쥐거나 모든 자리에서 걸치면 두드리지 않고, 판을 돌려놓고, 그렇게 됐다고 묻는다."""
    w, k = World(droop=10.56), FlatLink("start")
    for a, b in kw.items():
        setattr(w, a, b)
    run(monkeypatch, w, link=k, area="lower", **FLAT)
    assert said in k.said[0] and not w.tool and k.ended[-1][0] == "DONE", (k.said, k.ended)
