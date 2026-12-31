"""지정한 영역을 목표 높이로 고르는 쓸기를 하나씩 고른다. 길이 방향과 폭 방향으로만 민다. 로봇 명령은 만들지 않는다. docs/parts/flatten/design-v2.md
목표 높이는 처음 찍은 지도에서 영역의 평균이다. 요청에 d 가 있으면 연석 윗면 - d 를 쓴다.

2차원 옮길 양(flow)을 따르는 규칙 후보와 무작위 표본 후보를 함께 시뮬레이션해 고른다 (search). Job 은 지도 한 장으로 경로 전체를 고르고 (route.plan),
앞의 EVERY 번만 쓴 뒤 다시 찍는다. 불합격이면 남은 횟수로 다시 고른다.
찍어 둔 지도로 미리 해 보기: python3 -m paving_flatten.repair --request 요청.json --map 높이지도폴더 --out 폴더 [--robot robot.json] [--top 연석윗면] [--seed 0]
"""
import argparse
import json
import os
from concurrent.futures import ProcessPoolExecutor
from dataclasses import replace
from datetime import datetime
from multiprocessing import get_context

import numpy as np

from . import flow, region, sand_sim as sim
from .choose import gentle
from .planner import LIMIT, STOP
from .region import AROUND, LENGTH, WIDTH, apart

LAST = 10                                                              # 영역 보수 요청 하나의 전체 쓸기 한도 (2026-12-29 사용자 결정, 전 15)
PASS = 3.0                                                             # 찍은 지도의 합격 기준 (8 mm 네모, mm, 2026-12-31 사용자 결정, 전 24 mm 네모 2.5. 2026-12-29 사용자 결정, 전 1.5). 경로는 그대로 STOP 을 목표로 고른다. 실제가 예상보다 0.2~0.9 mm 나쁘게 나온다
MAX_LAST = 50                                                          # 요청의 "last" 로 줄 수 있는 쓸기 한도의 최대 (12-29 chan, 사용자 "1~50 으로 우선 설정")
EVERY = 1                                                              # 몇 번 쓸 때마다 찍을지. 한 번 찍고 한 번 쓴다 (2026-12-31 사용자 결정, 전 5). 고르는 쓸기도 하나다
FILLS = 2                                                              # 벽 옆 채우기(route.fill) 를 잇달아 하는 최대 수. 한 번씩 찍어도 채우기만 되풀이하지 않게 한다 (2026-12-31)
FINE = 2.4                                                             # 처음 쓸 파임 (mm). 가장 잘 맞는 값이 실행마다 달라 (12-29 오전 2.6~2.9, 오후 2.2) 그 사이에서 시작하고, 찍을 때마다 refit 으로 맞춘다 (2026-12-29 사용자 결정)
START = 2.4                                                            # 로봇의 첫 쓸기에 쓸 파임 (mm, 2026-12-31 사용자 결정, 요청의 2.2 는 쓰지 않는다). 그 뒤는 찍을 때마다 TURN 까지 맞춘다. 08:55 실기의 첫 쓸기는 2.2 로 보고 실제로 3.4 mm 파여 블록 앞에 10 mm 쌓았다
DEEP = (1.8, 2.0, 2.2, 2.4, 2.6, 2.8, 3.0, 3.2)                        # 맞출 파임의 후보 (mm). 작을수록 날이 더 내려간다
HOLD, TURN = 0.3, 0.3                                                  # FINE 에서 1 mm 벗어날 때 더하는 벌점 (mm^2), 한 번 찍고 바꾸는 최대량 (mm). 사진 한 장의 오차에 끌려다니지 않게 한다. 실기 52구간에서 0.2 가 0.4 나 제한 없음보다 잘 맞았다. 0.3 은 2026-12-31 사용자 결정 (전 0.2)
DROP, LEAST_DIG = 0.3, 1.8                                              # 헛쓸면 다음 날을 DROP mm 더 내린다. 거듭 헛쓸면 파임을 LEAST_DIG 로 볼 때까지 (mm, 2026-12-31 사용자 결정). 0.4, 1.4 로는 세 번 헛쓴 뒤 깊이 들어가 2.7 → 6.8 mm 가 됐다 (08:19 실기). 0.2 로는 09:06 실기의 마지막 다섯 번을 내리 헛쓸어 0.3 으로 (2026-12-31 사용자 결정)
ROUGH = 4.0                                                            # 처음 찍은 지도의 최대 차이가 이보다 크면 (mm) 벽 옆 채우기(route.fill) 보다 큰 더미를 먼저 옮긴다
WIDE = (11, 21)                                                        # 점수에서 둘레 평균을 보는 크기 22, 42 mm (칸)
AGAIN = 3                                                              # 좋은 후보 둘레를 다시 뽑는 횟수
OVER = 6.0                                                             # 후보를 뽑을 때 날 앞 더미가 연석이나 블록 윗면보다 높아도 되는 양 (mm). 실제로 넘치는 양은 정밀 계산에서 SPILL 로 센다
MORE, LOAD, SHORT = 1.0, 3.5, 45.0                                      # 날이 MORE (mm) 더 파면 LOAD (mL) 넘게 싣고, 날이 앞의 벽이나 블록에서 SHORT (mm) 안에 멈추는 쓸기는 하지 않는다 (2026-12-31 사용자 결정). 12-31 실기 40번 가운데 0.5 mm 넘게 나빠진 7번 중 6번이 여기 걸린다. 계획한 양은 0.8~7.8 mL 여서 그것으로는 가르지 못한다
TOUCH = 0.3                                                             # 날끝이 지나는 자리의 높은 자갈 (위 2 %) 보다 이만큼 (mm) 은 낮아야 쓴다. 계산은 날이 떠 있어도 파임만큼 파인다고 보아, 12-31 실기 4번에서 헛쓴 15번 중 14번이 자갈 위 0.1~2.2 mm 를 지나갔다 (2026-12-31)
SAME = 15.0                                                            # 자리와 각도가 모두 이만큼 (mm, 도) 안으로 비슷하면 같은 쓸기로 본다
SPILL = 10.0                                                           # 블록이나 연석 위, 밖으로 나간 자갈 1 mL 를 오차 몇 mm 로 볼지


# ---- 점수
class Score:
    """작업 높이와의 차이와, 목표에서 가장 크게 벗어난 양. 작을수록 좋다. 차이는 칸 하나, 22 mm 와 42 mm 평균, 연석·블록 옆 띠를 함께 본다."""

    def __init__(self, task, level):
        self.task, self.level, self.n = task, level, max(int(task.todo.sum()), 1)
        shape = task.todo.shape
        ends = lambda n, w: (np.minimum(np.arange(n) + w // 2 + 1, n), np.maximum(np.arange(n) - w // 2, 0))
        self.wide = [(*ends(shape[0], w), *ends(shape[1], w)) for w in WIDE]
        c = self.sums(task.todo.astype(float))
        self.count = [np.maximum(self.around(c, w), 1) for w in self.wide]
        self.sides = max(sum(int(s.sum()) for s in task.side), 1)

    @staticmethod
    def sums(e):
        return np.pad(e, [(0, 0)] * (e.ndim - 2) + [(1, 0), (1, 0)]).cumsum(-2).cumsum(-1)

    @staticmethod
    def around(c, w):
        """누적합 → 칸마다 둘레 네모의 합."""
        c = c.take(w[0], -2) - c.take(w[1], -2)
        return c.take(w[2], -1) - c.take(w[3], -1)

    def __call__(self, z):
        e = np.where(self.task.todo, z - self.level, 0.0)
        c = np.sqrt((e ** 2).sum((-2, -1)) / self.n)
        s = self.sums(e)
        for w, k in zip(self.wide, self.count):
            c = c + 3 * np.sqrt((np.where(self.task.todo, self.around(s, w) / k, 0.0) ** 2).sum((-2, -1)) / self.n)
        full, *side = self.task.means(z)
        off = self.task.target - self.level                            # 띠의 값은 목표에서 잰 것이라 작업 높이로 옮긴다
        c = c + 3 * np.sqrt(sum((np.where(ok, m + off, 0.0) ** 2).sum((-2, -1)) for ok, m in zip(self.task.side, side)) / self.sides)
        return c + np.max([np.abs(m).max((-2, -1), initial=0) for m in (full, *side)], 0)


# ---- 후보
def walls(bed):
    """칸마다 네 방향 (+u, -u, +v, -v) 으로 처음 만나는 연석이나 블록까지의 거리 (mm) 와 그 윗면 [4, u, v]."""
    far, top, hit = (np.zeros((4, *bed.floor.shape)) for _ in range(3))
    for k, (axis, way) in enumerate(((0, 1), (0, -1), (1, 1), (1, -1))):
        f, d, t = (np.moveaxis(x, axis, 0)[::-way] for x in (bed.floor, far[k], top[k]))      # 벽 쪽에서 거꾸로 훑는다
        wall = np.isfinite(f)
        for i in range(len(f)):
            d[i] = np.where(wall[i], -sim.CELL / 2, d[i - 1] + sim.CELL)
            t[i] = np.where(wall[i], f[i], t[i - 1])
    return far[(slice(None), *bed.inside)], top[(slice(None), *bed.inside)]


def lift(z, acts, p, push, near=None, bands=5):
    """push mL 넘게 밀거나 날 앞 더미가 옆의 연석이나 블록 위로 넘칠 쓸기는 날을 올리고, 앞의 벽과 날 사이에 더미가 들어가지 않으면 그 전에 멈추게 한다.

    날을 bands 개로 나눠, 나눈 폭마다 평균 높이의 자갈이 옆으로 섞이지 않고 밀린다고 본다. near: walls 가 낸 것. 더미는 p.moving 비탈로 보고, 벽 윗면보다 OVER 까지만 높게 둔다.
    """
    a, tan, wide = np.array(acts, float), np.tan(np.radians(p.moving)), p.blade / bands
    for way, k in ((LENGTH, 0), (WIDTH, 1)):
        m = np.flatnonzero(a[:, 4] == way)
        if not len(m):
            continue
        g = z if k == 0 else z.T
        s = np.pad(g, ((0, 0), (1, 0))).cumsum(1)                      # [줄, 칸 경계] 폭 방향으로 더한 높이
        x = np.clip((a[m, 1 - k][:, None] + np.linspace(-0.5, 0.5, bands + 1) * p.blade) / sim.CELL, 0, g.shape[1])      # [쓸기, 나눈 경계]
        i = np.minimum(x.astype(int), g.shape[1] - 1)
        q = s[:, i] + (s[:, i + 1] - s[:, i]) * (x - i)
        line = (np.diff(q, axis=-1) / np.maximum(np.diff(x, axis=-1), 1e-9)).transpose(1, 0, 2)                          # [쓸기, 줄, 폭] 평균 높이
        far, go = np.abs(a[m, k + 2] - a[m, k]), np.where(a[m, k + 2] < a[m, k], -1.0, 1.0)
        at = (np.arange(int(far.max() // sim.CELL) + 1) + 0.5) * sim.CELL                                                # 시작에서 잰 거리
        row = np.clip(((a[m, k][:, None] + go[:, None] * at) // sim.CELL).astype(int), 0, g.shape[0] - 1)
        tip = a[m, 5][:, None] + (a[m, 6] - a[m, 5])[:, None] * at / np.maximum(far, 1e-9)[:, None] - p.dig
        on = at <= far[:, None]                                        # [쓸기, 걸음]
        over = np.where(on[..., None], np.take_along_axis(line, row[..., None], 1) - tip[..., None], 0.0)                # 날끝보다 높은 만큼
        most, side, gap, ahead = push / (wide * sim.CELL / 1000), np.full(over.shape, np.inf), np.full(over.shape, np.inf), np.full(over.shape, np.inf)
        if near:
            d, t = ((e if k == 0 else e.transpose(0, 2, 1))[:, row[..., None], np.minimum(((x[:, 1:] + x[:, :-1]) / 2).astype(int), g.shape[1] - 1)[:, None]] for e in near)      # [방향, 쓸기, 걸음, 폭]
            t = t + OVER - tip[..., None]                              # 날끝에서 벽 윗면까지
            side = np.min([t[j] + np.maximum(d[j] - wide / 2, 0) * tan for j in ((2, 3) if k == 0 else (0, 1))], 0)      # 옆 벽에서 넘치지 않는 더미의 높이
            j = np.where(go > 0, 0, 1) + (0 if k == 0 else 2)
            gap, ahead = (e[j, np.arange(len(m))] for e in (np.maximum(d - p.shift, 0), t))      # 앞 벽까지의 거리와 높이

        def carry(up):
            """날을 up 올렸을 때 걸음마다 날 앞에 쌓인 높이의 합 [쓸기, 걸음, 폭]."""
            c, out = np.zeros((len(m), bands)), np.empty(over.shape)
            for i in range(len(at)):
                c = np.where(on[:, i, None], np.maximum(c + over[:, i] - up[:, None], 0), c)
                out[:, i] = c
            return out

        def fine(up):
            c, u = carry(up), up[:, None, None]
            return ((c.sum(2) <= most) & (~on | (2 * tan * sim.CELL * c <= np.maximum(side - u, 0) ** 2).all(2))).all(1)
        low, high = np.zeros(len(m)), np.maximum(over.max((1, 2)), 0)
        asis = fine(low)
        for _ in range(7):
            mid = (low + high) / 2
            ok = fine(mid)
            low, high = np.where(ok, low, mid), np.where(ok, mid, high)
        up = np.where(asis, 0, high)
        full = on & (sim.CELL * carry(up) > np.maximum(ahead - up[:, None, None], 0) * gap + gap ** 2 * tan / 2).any(2)  # 앞 벽과 날 사이에 다 들어가지 않는 걸음
        stop = np.where(full.any(1), at[full.argmax(1)] - sim.CELL / 2, far)
        a[m, 6] = a[m, 5] + (a[m, 6] - a[m, 5]) * stop / np.maximum(far, 1e-9)
        a[m, k + 2] = a[m, k] + go * stop
        a[m, 5:7] += up[:, None]
    return a


def dumps(z, acts, p, near):
    """자갈을 많이 싣고 앞의 벽이나 블록 바로 앞에서 멈춰 쏟을 쓸기인지. 벽과 블록에 똑같이 본다. near: walls 가 낸 것."""
    a = np.atleast_2d(acts)
    k = np.where(a[:, 4] == LENGTH, 0, 1)                              # 움직이는 축
    i = np.arange(len(a))
    way = np.where(a[i, k + 2] > a[i, k], 0, 1) + 2 * k
    gap = np.full(len(a), np.inf)
    for s in np.linspace(-0.45, 0.45, 5) * p.blade:                    # 날이 걸친 폭에서 가장 가까운 벽
        at = a[:, 2:4].copy()
        at[i, 1 - k] += s
        c = np.clip((at // sim.CELL).astype(int), 0, np.array(z.shape) - 1)
        gap = np.minimum(gap, near[0][way, c[:, 0], c[:, 1]] - p.half_thick)
    out = gap <= SHORT
    if out.any():
        out[out] = sim.sweep(z, a[out], replace(p, dig=p.dig + MORE))[1] > LOAD
    return out


def depth(z, acts, p):
    """날끝이 지나는 자리의 높은 자갈 (위 2 %) 보다 얼마나 낮은지 (mm). 음수면 자갈에 닿지 않고 지나간다. 파임은 넣지 않은 실제 날 높이로 본다."""
    out = []
    u, v = ((np.arange(n) + 0.5) * sim.CELL for n in z.shape)
    for a in np.atleast_2d(acts):
        k = 0 if a[4] == LENGTH else 1                                 # 움직이는 축
        go, side = (u, v) if k == 0 else (v, u)
        on, wide = (go >= min(a[k], a[k + 2])) & (go <= max(a[k], a[k + 2])), np.abs(side - a[1 - k]) <= p.blade / 2
        g = (z if k == 0 else z.T)[on][:, wide]
        tip = a[5] + (a[6] - a[5]) * (go[on] - a[k]) / (a[k + 2] - a[k] if abs(a[k + 2] - a[k]) > 1e-6 else 1.0)
        out.append(np.percentile(g - tip[:, None], 98) if g.size else -np.inf)
    return np.array(out)


def press(z, acts, p):
    """자갈에 닿지 않는 쓸기는 닿을 때까지 (TOUCH) 날을 내린다. 너무 낮거나 많이 미는 것은 allowed 와 미는 양이 다시 거른다."""
    a = np.array(acts, float)
    if len(a):
        d = depth(z, a, p)
        a[..., 5:7] -= np.where(np.isfinite(d), np.maximum(TOUCH - d, 0), 0).reshape(a.shape[:-1] + (1,))
    return a


def straight(a, way, shape, p):
    """날을 way 로 두고 그 방향으로만 움직이는 쓸기."""
    a = np.array(a, float)
    a[:, 4] = way
    k = 1 if way == LENGTH else 0                                      # 움직이지 않는 축
    a[:, k + 2] = a[:, k]
    return sim.limit(a, shape, p)


def candidates(rng, way, task, height, p, n=300):
    """영역 둘레의 무작위 쓸기. 시작과 끝은 영역 밖 AROUND 까지."""
    box = np.array([(np.nonzero(task.region.any(1 - k))[0][[0, -1]] + (0, 1)) * sim.CELL for k in (0, 1)])
    a, k = np.zeros((n, 8)), 0 if way == LENGTH else 1                 # 움직이는 축
    a[:, k], a[:, k + 2] = rng.uniform(box[k, 0] - AROUND, box[k, 1] + AROUND, (2, n))
    a[:, 1 - k] = rng.uniform(box[1 - k, 0] - 30, box[1 - k, 1] + 30, n)
    a[:, 5:7] = height + rng.uniform(-1, 3, (n, 1))
    a[:, 6] += rng.uniform(-1.5, 1.5, n) * (rng.random(n) < 0.5)
    a[:, 7] = rng.uniform(-1.5, 1.5, n) * (rng.random(n) < 0.5)
    return straight(a, way, task.region.shape, p)


def allowed(acts, task, p, avoid=()):
    """해도 되는 쓸기인지: 연석·블록과의 간격, 작업 범위, 날끝의 가장 낮은 높이, 끝난 구역 안에서 끝나지 않음, avoid 의 쓸기와 다름."""
    a, way = np.atleast_2d(acts), np.atleast_2d(acts)[:, 4]
    ok = sim.fits(a, task.region.shape, p)
    mid, far = (a[:, :2] + a[:, 2:4]) / 2, np.abs(a[:, 2:4] - a[:, :2]) / 2
    half = np.where(way[:, None] == LENGTH, [p.half_thick, p.blade / 2], [p.blade / 2, p.half_thick]) + p.clear
    for b in task.blocks:
        ok &= apart(*mid.T, *(far + half).T, b) >= -1e-6
    if not task.robot.moves:
        ok &= task.robot.reaches(task.area.to_base(a[:, None, :2] + np.linspace(0, 1, 9)[:, None] * (a[:, None, 2:4] - a[:, None, :2]))).all(1)
    ok &= a[:, 5:7].min(1) - p.blade / 2 * np.tan(np.radians(np.abs(a[:, 7]))) >= task.robot.low
    if task.room:
        ok &= (a[:, [0, 2]].min(1) >= task.room[0]) & (a[:, [0, 2]].max(1) <= task.room[1])
    if task.done:
        ok &= (a[:, 2] < task.done[0]) | (a[:, 2] >= task.done[1])
    for b in avoid:
        ok &= np.abs(a - b)[:, :5].max(1) > SAME
    return ok


def ground(z, task, top, p):
    """블록 윗면을 연석처럼 넣은 Bed. 블록 자리의 z 는 블록 윗면이다. top: 연석 윗면 (네 변이 다르면 넷). 연석이 아닌 변은 자갈이 이어지므로 높은 벽으로 막아 둔다.

    쓸지 않아도 무너질 자갈은 미리 무너뜨려, 어떤 쓸기의 탓으로도 세지 않게 한다.
    """
    bed = sim.Bed(z, np.where(task.curbs, top, z.max() + 50), p)
    m = ~task.ground
    bed.floor[bed.inside][m] = z[m]
    bed.map = sim.relax(bed.map, p, floor=bed.floor)
    return bed


def _after(job):
    """쓴 쓸기를 파임 하나로 차례로 다시 계산한 지형."""
    z, acts, task, top, p = job
    for act in acts:
        z = ground(z, task, top, p).push(act).z
    return z


def misses(before, after, acts, task, top, p, workers=1):
    """이어 쓴 쓸기를 DEEP 의 파임마다 다시 계산해 찍은 지도와의 제곱 오차 평균 {파임: mm^2}. 바뀐 칸이 적으면 None. acts: 실제로 쓴 쓸기."""
    jobs = [(before, acts, task, top, replace(p, dig=d)) for d in DEEP]
    if workers > 1:
        with ProcessPoolExecutor(workers, mp_context=get_context("spawn")) as ex:
            maps = list(ex.map(_after, jobs))
    else:
        maps = [_after(j) for j in jobs]
    m = (np.max([np.abs(z - before) for z in maps], axis=0) > 0.5) & np.isfinite(after) & task.ground
    return {d: float(((z - after)[m] ** 2).mean()) for d, z in zip(DEEP, maps)} if m.sum() >= 300 else None


def missed(before, after, acts, task, top, p):
    """헛쓸었는지: 바뀌었어야 할 칸들이 예상한 지형보다 쓸기 전 지형에 더 가까운지. 바뀌었어야 할 칸이 적으면 False."""
    z = _after((before, acts, task, top, p))
    m = (np.abs(z - before) > 0.5) & np.isfinite(after) & task.ground
    return bool(m.sum() >= 100 and ((before - after)[m] ** 2).mean() < ((z - after)[m] ** 2).mean())


def refit(past, now):
    """이번 실행에서 찍을 때마다 구한 misses 를 모두 더해 고른 다음 파임. 덜 파였으면 작아져 날이 더 내려간다. now: 지금 파임."""
    if not past:
        return now
    best = min(DEEP, key=lambda d: sum(m[d] for m in past) + HOLD * (d - FINE) ** 2)
    return round(float(np.clip(best, now - TURN, now + TURN)), 1)


# ---- 고르기
def off_blocks(acts, way, task, p):
    """블록에 걸리는 쓸기를 벽에서처럼 (sim.limit) p.clear 만큼 띄운 자리로 옮긴다. 할 수 있는지는 allowed 가 다시 본다.

    한쪽 끝만 걸리면 그 끝을 다른 끝 쪽으로, 지나는 길 전체가 걸리면 옆으로 옮긴다.
    2026-12-31 사용자 결정 (블록과 벽은 같은 조건). 전에는 버려서, 블록 앞에 쌓인 자갈을 미는 쓸기가 후보에 거의 없었다.
    """
    a = np.array(acts, float)
    k = 0 if way == LENGTH else 1                                      # 움직이는 축, 1 - k 는 옆
    half = np.array([p.half_thick, p.blade / 2] if way == LENGTH else [p.blade / 2, p.half_thick]) + p.clear + 0.01
    size = np.array(task.region.shape) * sim.CELL
    for u, v, x, y, yaw in task.blocks:
        c, s = abs(np.cos(np.radians(yaw))), abs(np.sin(np.radians(yaw)))
        r = np.array([x * c + y * s, x * s + y * c]) + half
        lo, hi = np.array([u, v]) - r, np.array([u, v]) + r            # 날 가운데가 들어가면 안 되는 네모
        side = (a[:, 1 - k] > lo[1 - k]) & (a[:, 1 - k] < hi[1 - k])
        at, to = a[:, k].copy(), a[:, k + 2].copy()
        i, j = (at > lo[k]) & (at < hi[k]), (to > lo[k]) & (to < hi[k])
        a[:, k] = np.where(side & i & ~j, np.where(to >= hi[k], hi[k], lo[k]), at)
        a[:, k + 2] = np.where(side & j & ~i, np.where(at >= hi[k], hi[k], lo[k]), to)
        over = side & ((i & j) | (np.minimum(at, to) <= lo[k]) & (np.maximum(at, to) >= hi[k]))
        q, m = a[:, 1 - k], half[1 - k]
        low, high = lo[1 - k] >= m, hi[1 - k] <= size[1 - k] - m       # 블록 옆에 날이 들어갈 자리가 있는 쪽
        near = np.where(low & (~high | (q - lo[1 - k] < hi[1 - k] - q)), lo[1 - k], hi[1 - k])
        a[:, 1 - k] = np.where(over & (low | high), near, q)
        a[:, 3 - k] = a[:, 1 - k]
    return a


def search(bed, task, plan, rng, score, avoid=(), look=6, rules=True, n=300):
    """좋은 쓸기들 [(점수, 쓸기, 쓸고 난 Bed, 어디서 나왔는지)] 을 점수 순서로. 날이 들어갈 자리가 하나도 없으면 None."""
    z, p, push, shape = bed.z, bed.p, task.robot.push, task.region.shape
    had, room, out, full = sum(bed.amount()), False, [], walls(bed)

    def rate(acts):
        nonlocal room
        c, ok = np.full(len(acts), np.inf), allowed(acts, task, p, avoid)
        room |= bool(ok.any())
        if ok.any():
            ok[ok] = ~dumps(z, acts[ok], p, full) & (depth(z, acts[ok], p) >= TOUCH - 0.05)
        if ok.any():
            new, peak = sim.sweep(z, acts[ok], p)
            c[ok] = np.where(peak <= push, score(new), np.inf)
        return c

    rule = flow.strokes(plan, task, p, push) if rules else np.zeros((0, 8))
    for way in (LENGTH, WIDTH):                                        # 두 방향을 모두 보고 더 나은 쪽을 고른다
        r = straight(rule[rule[:, 4] == way], way, shape, p)
        a = lift(z, press(z, off_blocks(np.concatenate([r, candidates(rng, way, task, plan.level + p.dig, p, n)]), way, task, p), p), p, push, full)
        c, kind = rate(a), np.array(["규칙"] * len(r) + ["표본"] * n)
        for k in range(AGAIN):
            best = np.argsort(c)[:10]
            b = lift(z, press(z, off_blocks(straight((a[best][:, None] + rng.normal(size=(len(best), 20, 8)) * np.array([15, 8, 15, 8, 0, 0.4, 0.4, 0.3]) / (k + 1)).reshape(-1, 8), way, shape, p), way, task, p), p), p, push, full)
            a, c, kind = np.concatenate([a, b]), np.concatenate([c, rate(b)]), np.concatenate([kind, np.repeat(kind[best], 20)])
        pick = []
        for i in np.argsort(c):                                        # 서로 다른 쓸기만 남긴다
            if not np.isfinite(c[i]) or len(pick) == look:
                break
            if all(np.abs(a[i] - a[k])[:5].max() > SAME for k in pick):
                pick.append(i)
        for i in pick:
            new = bed.push(a[i])
            out.append((float(score(new.z)) + SPILL * (sum(new.amount()) - had), a[i], new, str(kind[i])))
    return sorted(out, key=lambda o: o[0]) if room else None


def choose(bed, task, plan, rng, avoid=(), ahead=True, **how):
    """다음 쓸기 하나. 반환 (쓸기 또는 None, 설명 dict). avoid: 로봇이 할 수 없던 쓸기들."""
    score = Score(task, plan.level)
    now = float(score(bed.z))
    best = search(bed, task, plan, rng, score, avoid, **how)
    if best is None:
        return None, dict(why="no_room")
    if best and best[0][0] < now - 1e-3:
        w, act, _, kind = best[0]
        return act, dict(kind=kind, score=[round(now, 2), round(w, 2)])
    had, two = sum(bed.amount()), []                                   # 나아지는 것이 없으면 두 번 뒤까지 본다
    for w, act, new, kind in best[:6] if ahead else ():
        for v, *_ in (search(new, task, flow.plan(new.z, task), rng, score, look=2, n=100) or [])[:1]:
            two.append((v + SPILL * (sum(new.amount()) - had), act, kind))
    if two and (w := min(two, key=lambda t: t[0]))[0] < now - 1e-3:
        return w[1], dict(kind=w[2] + ", 두 번 앞", score=[round(now, 2), round(w[0], 2)])
    return None, dict(why="stuck")


class Job:
    """요청 하나를 끝까지 끌고 가는 순서: 계획, 구역마다 되풀이, 마지막 점검. 찍은 지도를 줄 때마다 다음 쓸기를 낸다. 로봇과 시뮬레이션이 같이 쓴다."""

    def __init__(self, task, z, top, rng, *, used=0, workers=1, last=None, every=None, ok=None, row=None, first=None, fills=0, **how):
        """z: 처음 찍은 지도, top: 연석 윗면, workers: 계산을 나눌 프로세스 수, how: search 에 넘기는 값.
        last: 이 요청의 쓸기 한도 (12-29 chan, 사용자 "평탄화 횟수 제한만 걸 수 있게", "1~50"). None 이면 LAST, 많아도 MAX_LAST 까지.
        ok: 쓰지 않는다. 포설이 보내는 2.5 는 24 mm 네모로 정한 값이라 늘 PASS (8 mm 네모) 로 본다, row: 이번에 블록을 놓을 자리 (길이 방향 시작, 끝 mm). 여기만 합격해도 끝내지 않고 영역 전체로 판정한다 (2026-12-31 사용자 결정), first: 쓰지 않는다. 시작할 때보다 나빠져도 멈추지 않고 last 번까지 쓴다 (2026-12-31 사용자 결정)."""
        self.ok, u = PASS, (np.arange(z.shape[0]) + 0.5) * sim.CELL
        self.row = None if row is None else task.part(((u >= row[0]) & (u < row[1]))[:, None])
        if self.row is not None and not self.row.full.any():           # 판정할 네모가 없으면 늘 합격으로 나온다
            self.row = None
        self.limit = LAST if last is None else max(1, min(int(last), MAX_LAST))
        self.every = EVERY if every is None else max(1, min(int(every), EVERY))      # 요청의 "every": 몇 번 쓸 때마다 찍을지. 작은 자리를 마무리할 때 줄인다
        self.way = dict(workers=workers)
        self.fills = self.fills_before = fills                         # 바로 앞까지 잇달아 고른 벽 옆 채우기 수, 이번 쓸기를 고르기 전의 수
        self.queue = []                                                # 고른 경로에서 아직 쓰지 않은 [(쓸기, 그 앞의 예상 지형)]
        self.task, self.top, self.rng, self.how, self.u = task, top, rng, how, (np.arange(z.shape[0]) + 0.5) * sim.CELL
        self.plan, self.zones, self.done, self.last, self.fixed, self.bad, self.why = flow.plan(z, task), [], None, False, 0, "limit", None
        self.used = self.shot = used                                   # shot: 마지막으로 찍었을 때까지 쓴 횟수
        if used >= self.limit:
            self.finish(z)
        elif task.flat(z, self.ok):
            self.why = "flat"
        elif abs(self.plan.level - task.target) > LIMIT:               # 다 옮겨도 평균이 합격 기준 밖
            self.why = "short" if self.plan.short > self.plan.extra else "extra"
        else:
            self.long, self.zones = flow.span(task) if task.robot.moves else None, flow.zones(self.plan, task)
            self.rest = list(self.zones)
            self.enter()

    def enter(self):
        """다음 구역 (길이 a~b mm) 으로. 옆의 끝난 구역도 점수에 넣어 망치지 않게 하고, 옮길 양은 안 끝난 곳만으로 다시 계산한다."""
        self.now, self.queue = self.rest.pop(0), []                    # 다른 구역의 경로는 이어 쓰지 않는다
        a, b = self.now
        here, over = (self.u >= a) & (self.u < b), np.zeros(len(self.u), bool)
        if self.done:
            over = (self.u >= self.done[0]) & (self.u < self.done[1])
        room = self.long and ((a + b - self.long) / 2, (a + b + self.long) / 2)
        self.part = self.task.part((here | over & (self.u >= a - AROUND) & (self.u < b + AROUND))[:, None], done=self.done, room=room)
        self.left, self.zone_start = self.task.part(~over[:, None]), self.used

    def finish(self, z):
        """한도에 도달하면 마지막 관측으로 요청 영역 전체의 합격 여부를 확정한다."""
        self.why = "flat" if self.task.flat(z, self.ok) else "limit"

    def leave(self, z, why):
        """구역을 끝냄. 구역이 여럿이면 다 끝난 뒤 불합격 자리와 둘레만 한 번씩 고친다."""
        self.bad, (a, b) = self.bad if why == "flat" else why, self.now
        self.fixed += self.last and self.used > self.zone_start
        if why == "limit":
            self.finish(z)
            return
        self.done = None if self.last else (min(a, self.done[0]), max(b, self.done[1])) if self.done else (a, b)
        if not self.rest and len(self.zones) > 1 and not self.last:
            self.last, self.done, spots = True, None, self.task.judge(z, self.ok)["spots"]
            at = self.task.area.to_local(np.array([[s["x"], s["y"], 0.0] for s in spots]).reshape(-1, 3))[:, 0]
            self.rest = [(u - AROUND, u + AROUND) for u in at]
        if self.rest:
            self.enter()
        else:
            self.why = "flat" if self.task.flat(z, self.ok) else self.bad

    @property
    def waiting(self):
        """고른 경로가 남아 있어 다시 찍지 않고 이어 쓸 차례인지."""
        return bool(self.queue) and self.why is None

    def next(self, z, p, avoid=()):
        """다음 쓸기와 설명. 다 끝났으면 (None, {}) 이고 이유는 self.why. avoid: 이 지도에서 로봇이 할 수 없던 쓸기들.

        경로가 남아 있으면 z 는 보지 않고 다음 쓸기를 낸다. 경로 (EVERY 번까지) 를 다 쓰면 다시 찍은 지도로 판정하고 새로 고른다. 도중에 못 한 쓸기가 있어 다시 골라도 찍지 않고 쓰는 것은 모두 EVERY 번까지다.
        """
        bed = lambda z, p: ground(z, self.task, self.top, p)
        if len(avoid) and self.why is None:                            # 앞에서 준 쓸기를 하지 못했으므로 횟수에서 빼고, 그 지형에서 다시 고른다
            self.used -= 1
            self.queue, self.fills = [], self.fills_before
        if self.waiting and self.used < self.limit:
            (act, zp), self.queue = self.queue[0], self.queue[1:]
            self.used += 1
            self.note = dict(self.note, kind=f"{self.note['kind'].split(' 경로 ')[0]} 경로 {self.k + 2}/{self.n}")
            self.k += 1
            return gentle(zp, act, p, bed), self.note
        self.queue = []
        if not len(avoid):                                             # 경로를 다 쓰고 새로 찍은 지도다
            self.shot = self.used
        while self.why is None:
            why = "limit" if self.used >= self.limit else "flat" if self.part.flat(z, STOP if len(avoid) else self.ok) else None      # avoid 가 있으면 z 는 예상 지도다
            if not why:
                from . import route
                self.plan = flow.plan(z, self.left)
                acts, note, zs = route.plan(bed(z, p), self.part, self.plan, self.rng, avoid, min(self.limit, self.shot + self.every) - self.used,
                                            wall=max(FILLS - self.fills, 0) if not len(avoid) and (self.used > 0 or self.part.worst(z) <= ROUGH) else 0, **self.way, **self.how)
                if acts:
                    self.queue, self.note, self.k, self.n = list(zip(acts[1:], zs[1:])), note, 0, len(acts)
                    self.used += 1
                    # 고를 때는 비탈을 무너뜨린 지도를 보므로, 찍은 지도에서도 닿게 마지막에 한 번 더 내린다
                    self.fills_before, self.fills = self.fills, self.fills + 1 if note["kind"].startswith("벽 옆 채우기") else 0
                    return press(z, gentle(z, acts[0], p, bed), p), dict(note, kind=f"{note['kind']} 경로 1/{len(acts)}")
                why = note["why"]
            self.leave(z, why)
        return None, {}

    def result(self, z):
        """요청에 답할 내용."""
        return dict(self.task.judge(z, self.ok), why=self.why, target=self.task.target, level=self.plan.level, short_mL=round(self.plan.short, 2), extra_mL=round(self.plan.extra, 2),
                    zones=[(round(a), round(b)) for a, b in self.zones], fixed=int(self.fixed))


def run(world, see, task, top, rng, **how):
    """시뮬레이션: 경로를 고르고 EVERY 번까지 이어 쓴 뒤 찍기를 되풀이한다. 로봇(region_node)과 같다. 반환 (쓸기 목록, 끝난 world, 결과).

    world.push(쓸기) 는 쓸고 난 뒤의 world, see(world) 는 찍은 높이 지도다. 자갈 성질은 모르는 채 시작한다. top: 연석 윗면.
    파임은 FINE 으로 본다. 찍을 때마다 맞추는 것 (refit) 은 로봇에서만 한다.
    """
    p, z, acts, steps = task.robot.params(), see(world), [], []
    job, first = Job(task, z, top, rng, **how), z
    while (got := job.next(z, p))[0] is not None:
        act, note = got
        world = world.push(act)
        acts.append(act)
        looked = not job.waiting
        if looked:
            z = see(world)
            p = replace(p, dig=FINE)
        steps.append(dict(note, act=np.round(act, 2).tolist(), worst=round(float(task.worst(world.z)), 2), looked=looked, dig=round(p.dig, 1)))
    return acts, world, dict(job.result(z), strokes=len(acts), steps=steps, before=float(task.worst(first)), after=float(task.worst(z)))


# ---- 그림과 미리 해 보기
def picture(path, task, z, plan, acts=(), after=None):
    """목표와의 차이에 옮길 양(화살표)이나 쓸기 순서를 얹은 그림. 회색: 블록, 빗금: 영역이 아니거나 닿지 않는 곳."""
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    plt.rcParams["font.family"] = ["Noto Sans CJK JP", "DejaVu Sans"]
    plt.rcParams["axes.unicode_minus"] = False
    size, shown = np.array(z.shape) * sim.CELL, [("옮길 양 (화살표: 방향과 양)", z)] + ([("쓸 순서", z), (f"쓸기 {len(acts)}번 뒤", after)] if after is not None else [])
    fig, ax = plt.subplots(len(shown), 1, figsize=(3 + size[0] / 40, len(shown) * (1.3 + size[1] / 40)), layout="constrained", squeeze=False)
    U, V = np.meshgrid(*((np.arange(n) + 0.5) * sim.CELL for n in z.shape), indexing="ij")
    for x, (title, m) in zip(ax[:, 0], shown):
        im = x.imshow(np.ma.masked_array(m - task.target, ~task.ground).T, origin="lower", extent=(0, size[0], 0, size[1]), cmap="RdBu_r", vmin=-6, vmax=6)
        x.set_facecolor("0.6")
        if not task.region.all():
            x.contour(U, V, task.region, [0.5], colors="k", linewidths=1.5)
            x.contourf(U, V, ~task.region & task.ground, [0.5, 1.5], colors="none", hatches=["//"])
        x.set(title=f"{title} · 목표 {task.target:.1f} mm 와의 최대 차이 {task.worst(m):.2f} mm", xlabel="길이 (mm)", ylabel="폭 (mm)")
    n, k = plan.u.shape[0] + 1, plan.v.shape[1] + 1
    u, v = np.pad(plan.u, ((0, 1), (0, 0)))[:n, :k], np.pad(plan.v, ((0, 0), (0, 1)))[:n, :k]
    at = np.meshgrid((np.arange(n) + 0.5) * flow.SIDE, (np.arange(k) + 0.5) * flow.SIDE, indexing="ij")
    big = np.hypot(u, v) > 0.05
    ax[0, 0].quiver(at[0][big], at[1][big], u[big], v[big], angles="xy", scale_units="xy", scale=0.12, width=0.0022, color="#191919")
    for i, a in enumerate(acts):
        ax[1, 0].annotate("", a[2:4], a[:2], arrowprops=dict(arrowstyle="->", lw=1.6))
        ax[1, 0].text(*a[:2], str(i + 1), fontsize=11, weight="bold")
    fig.colorbar(im, ax=ax, label="목표와의 차이 (mm)", shrink=0.8)
    fig.savefig(path, dpi=110)
    plt.close(fig)


def main():
    from .evaluate import NOISE
    from .height_map import transform
    from .site import Area
    ap = argparse.ArgumentParser(description="찍어 둔 높이 지도와 요청으로 쓸기를 시뮬레이션한다")
    ap.add_argument("--request", required=True, help="요청 JSON (region, exclude, d)")
    ap.add_argument("--map", required=True, help="height_map 이 저장한 폴더 (map.npz, raw.npz, result.json)")
    ap.add_argument("--out", required=True)
    ap.add_argument("--robot", help="로봇 설정 JSON. 비우면 기본값")
    ap.add_argument("--top", type=float, help="연석 윗면 (mm). 비우면 raw.npz 에서 잰다")
    ap.add_argument("--seed", type=int, default=0)
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    with open(os.path.join(a.out, "run.log"), "a", buffering=1) as log:
        def say(text):
            print(text, flush=True)
            log.write(f"{datetime.now().astimezone().isoformat(timespec='seconds')} {text}\n")
        say(f"시작 {vars(a)}")
        try:
            with open(a.request) as f:
                want, blocks, depth = region.request(json.load(f))
            m, robot = np.load(os.path.join(a.map, "map.npz")), region.robot(a.robot) if a.robot else region.Robot()
            area, z, top = Area(*(float(x) for x in m["size"]), tuple(m["center"].tolist()), float(m["yaw"])), m["plan_z"].astype(float), a.top
            if top is None:
                with open(os.path.join(a.map, "result.json")) as f:
                    T = np.array(json.load(f)["T_base_cloud"])
                top = region.curb_top(area.to_local(transform(np.load(os.path.join(a.map, "raw.npz"))["points"].astype(float), T)), area)
            task, rng = region.task(area, want, blocks, 0.0, robot), np.random.default_rng(a.seed)
            task.target = region.goal(task, z, top, depth)
            say(f"{robot} 연석 윗면 {top:.2f} mm, d {'없음 (영역 평균)' if depth is None else f'{depth:g} mm'}, 목표 {task.target:.2f} mm, 닿지 않는 넓이 {int(task.lost.sum() * sim.CELL ** 2)} mm²")
            acts, end, r = run(ground(z, task, top, robot.params()), lambda b: b.z + rng.normal(0, NOISE, z.shape), task, top, rng)
            for i, (s, note) in enumerate(zip(acts, r["steps"])):
                say(f"{i + 1}번 {'길이' if s[4] == LENGTH else '폭'} 방향 ({s[0]:.0f}, {s[1]:.0f}) → ({s[2]:.0f}, {s[3]:.0f}) mm, 날끝 높이 {s[5]:.1f} → {s[6]:.1f} mm, {note['kind']}, 점수 {note['score'][0]} → {note['score'][1]}, 뒤의 최대 차이 {note['worst']} mm")
            say(f"결과 { {k: v for k, v in r.items() if k != 'steps'} }")
            with open(os.path.join(a.out, "result.json"), "w") as f:
                json.dump(r, f, ensure_ascii=False, indent=1)
            picture(os.path.join(a.out, "result.png"), task, z, flow.plan(z, task), acts, end.z)
        except Exception as e:
            say(f"오류 {e!r}")
            raise
        finally:
            say("종료")


if __name__ == "__main__":
    main()
