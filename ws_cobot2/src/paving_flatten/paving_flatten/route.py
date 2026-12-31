"""영역 보수의 쓸기 경로 전체를 지도 한 장으로 고른다. 길이 방향과 폭 방향으로만 민다. 로봇 명령은 만들지 않는다. docs/parts/flatten/design-v2.md

자갈 성질을 모르므로 v1 robust.CASES 처럼 12가지 조건에서 모두 쓸어 보고 평균 점수로 견준다.
한 번씩 고르기를 시뮬레이션 안에서 되풀이해 경로를 만든다 (그리디).
로봇은 고른 경로를 다시 찍지 않고 끝까지 쓴 뒤 찍는다. 불합격이면 남은 횟수로 다시 고른다 (repair.Job).
"""
import copy
from concurrent.futures import ProcessPoolExecutor
from contextlib import nullcontext
from dataclasses import replace
from multiprocessing import get_context

import numpy as np

from . import flow, repair, sand_sim as sim
from .planner import STOP
from .region import N, WIDTH

CASES = ((0.0, sim.Params().moving, sim.Params().shift),)              # 견줄 자갈 조건 (파임 차이 mm, 옮긴 자갈의 비탈 도, 닿는 면이 날 중심보다 앞선 양 mm). 지금 믿는 값 하나 (2026-12-31 사용자 결정, 전에는 12조건 평균)
LOOK = 6                                                               # 한 번씩 고를 때 12조건으로 견주는 후보 수
COST = 0.5                                                             # 쓸기 한 번을 점수 얼마로 볼지. 비슷하게 평평하면 적게 쓴다 (12-28 1.5 → 0.5: 쓸기를 줄이려 합격선을 넘는 경로를 골랐다)
MISS = 20.0                                                            # 멈춤 기준(STOP)을 넘은 양 1 mm 를 점수 얼마로 볼지 (12-28 3 → 20: 합격이 쓸기 수보다 먼저)
LOW, FILL = 1.5, 3.0                                                   # 벽 옆 24 x 14 mm 의 평균이 LOW (mm) 넘게 낮으면 채우기 쓸기를 먼저 한다. 적어도 FILL mL 를 민다 (2026-12-29 실기: 1.6~1.9 mL 는 벽까지 가지 않았고 7.7 mL 는 채워졌다. 3 은 시작값)
REACH = 8.0                                                            # 채우기 쓸기의 날이 벽에서 이만큼 (mm) 안까지 가야 한다


def cases(bed):
    """같은 지형에 자갈 성질만 CASES 대로 바꾼 Bed 들."""
    out = []
    for d, m, s in CASES:
        b = copy.copy(bed)
        b.p = replace(bed.p, dig=bed.p.dig + d, moving=min(m, bed.p.repose), shift=s)
        out.append(b)
    return tuple(out)


def _push(job):
    bed, act = job
    return bed.push(act)


class Route:
    """acts: 고른 값, done: 그때의 예상 지형에 맞춰 날을 올린 실제 쓸기, beds: 처음과 쓸기마다의 조건별 지형, cost: 끝난 뒤의 평균 점수와 쓸기 비용."""

    def __init__(self, acts, done, beds, cost):
        self.acts, self.done, self.beds, self.cost = acts, done, beds, cost

    def z(self, k=-1):
        """k 번째 (처음은 0) 의 예상 지형. 조건별 지형의 평균."""
        return np.mean([b.z for b in self.beds[k]], 0)

    @property
    def gain(self):
        """쓸기 비용을 뺀 점수."""
        return self.cost - COST * len(self.acts)


class Planner:
    def __init__(self, bed, task, level, left, avoid=(), pool=None, **how):
        self.bed, self.task, self.left, self.avoid, self.pool, self.how = bed, task, left, avoid, pool, how
        self.p, self.most, self.shape, self.score = bed.p, task.robot.push, task.region.shape, repair.Score(task, level)
        self.level, self.walls, self.room = level, repair.walls(bed), True
        first = cases(bed)
        self.had = [sum(b.amount()) for b in first]
        self.empty = Route([], [], [first], self.value(first, 0))
        self.now = self.empty.cost

    def rate(self, z):
        """지형의 점수. 작을수록 좋다."""
        return self.score(z) + MISS * np.maximum(self.task.worst(z) - STOP, 0)

    def value(self, beds, n):
        """조건마다 점수와 넘친 자갈을 더해 평균 내고 쓸기 비용을 붙인다."""
        return float(np.mean([self.rate(b.z) + repair.SPILL * (sum(b.amount()) - h) for b, h in zip(beds, self.had)])) + COST * n

    def step(self, beds, act):
        """조건마다 act 를 정밀 계산으로 쓴다."""
        jobs = [(b, act) for b in beds]
        return tuple(self.pool.map(_push, jobs) if self.pool else map(_push, jobs))

    def middle(self, beds):
        """조건별 지형을 평균 낸, 지금 믿는 자갈 성질의 Bed. 후보를 뽑고 추릴 때 쓴다."""
        b = copy.copy(self.bed)
        b.map = np.mean([x.map for x in beds], 0)
        return b

    def fit(self, z, acts):
        """이 지형에서 한 번에 미는 양을 넘지 않게 날을 올린 쓸기."""
        return repair.lift(z, acts, self.p, self.most, self.walls)

    def usable(self, acts, first):
        """avoid 는 지금 지도에서 로봇이 못 한 쓸기라 첫 쓸기에만 적용한다."""
        return repair.allowed(acts, self.task, self.p, self.avoid if first else ()) & (np.abs(acts[:, 2:4] - acts[:, :2]).max(1) >= 5)

    def extend(self, start, acts):
        """Route start 뒤에 acts 를 차례로 쓴다. 하나라도 할 수 없으면 None."""
        r = Route(list(start.acts), list(start.done), list(start.beds), start.cost)
        for a in acts:
            z = r.z()
            b = self.fit(z, a[None])
            if len(r.acts) >= self.left or not self.usable(b, not r.acts)[0] or repair.dumps(z, b, self.p, self.walls)[0] or repair.depth(z, b, self.p)[0] < repair.TOUCH - 0.1 or sim.sweep(z, b, self.p)[1][0] > self.most:
                return None
            r.acts.append(a)
            r.done.append(b[0])
            r.beds.append(self.step(r.beds[-1], b[0]))
        r.cost = self.value(r.beds[-1], len(r.acts))
        return r

    def cut(self, r, n):
        """앞의 n 번만 남긴 순서."""
        return Route(r.acts[:n], r.done[:n], r.beds[:n + 1], self.value(r.beds[n], n))

    def careful(self, r, rng):
        """r 뒤에 붙일 쓸기를 repair.search 로 LOOK 개 추린 뒤 12조건 평균으로 고른 경로. 없으면 None."""
        bed = self.middle(r.beds[-1])
        found = repair.search(bed, self.task, flow.plan(bed.z, self.task), rng, self.score, self.avoid if not r.acts else (), **dict(dict(look=LOOK), **self.how))
        if found is None:
            self.room = bool(r.acts)
            return None
        got = [q for _, a, *_ in found for q in [self.extend(r, [a])] if q is not None]
        return min(got, key=lambda q: q.cost) if got else None

    def greedy(self, rng):
        """나아지는 동안 한 번씩 골라 붙인 경로. 예상 지형이 평평하면 멈춘다."""
        r = self.empty
        while len(r.acts) < self.left and not self.task.flat(r.z(), STOP):
            q = self.careful(r, rng)
            if q is None or q.gain >= r.gain - 1e-3:
                break
            r = q
        return r


def fill(planner):
    """폭 쪽 벽 옆의 가장 낮은 곳을 반대쪽에서 밀어 채우는 쓸기 하나의 Route. 낮은 곳이 없거나 할 수 있는 쓸기가 없으면 None.

    계산은 조금만 밀어도 벽까지 흘러 채워진다고 보지만 실제로는 가지 않는다. 그래서 점수에 맡기지 않고, FILL 넘게 밀며 벽 옆까지 가는 쓸기 가운데서 고른다.
    """
    task, p, z = planner.task, planner.p, planner.empty.z()
    ok, e = task.region & task.ground, planner.level - z
    found = []
    for side in (0, 1):                                                # v = 0 쪽 벽, 반대쪽 벽
        if not task.curbs[2 + side]:
            continue
        good, low = (m if side == 0 else m[:, ::-1] for m in (ok, e))
        mean = np.where(repair.region.boxes(good[:, 1:8], 12, 7)[:, 0] == 84, repair.region.boxes(low[:, 1:8], 12, 7)[:, 0] / 84, 0.0)
        if len(mean) and mean.max() > LOW:
            i = int(mean.argmax())
            found.append((float(mean[i]), side, (i + 6) * sim.CELL, np.where(good, np.maximum(low, 0), 0.0)[:, :8].sum(1) * sim.CELL ** 2 / 1000))
    size, half = np.array(z.shape) * sim.CELL, p.blade / 2
    for _, side, at, need in sorted(found, key=lambda f: -f[0]):
        u = (np.arange(len(need)) + 0.5) * sim.CELL
        spots = np.clip(at + np.arange(-24, 25, 6), half + p.clear, size[0] - half - p.clear)
        amount = np.array([need[np.abs(u - x) < half].sum() for x in spots])
        x, want = spots[amount.argmax()], min(max(FILL, 1.3 * float(amount.max())), planner.most)
        acts = []
        for much in sorted({FILL, (FILL + want) / 2, want}):
            for up in (0.0, 0.7, 1.4):                                 # 끝에서 날을 조금 들면 날 앞의 자갈이 벽 옆에 펴진다
                a = np.array([x, size[1], x, 0, WIDTH, 0, up, 0]) if side == 0 else np.array([x, 0, x, size[1], WIDTH, 0, up, 0])
                a = repair.straight(a[None], WIDTH, planner.shape, p)[0]
                high = z.max() + p.dig + 1
                lo, hi = task.robot.low, high                          # 미는 양이 much 가 되는 날 높이
                for _ in range(10):
                    mid = (lo + hi) / 2
                    lo, hi = (mid, hi) if sim.sweep(z, a + np.eye(8)[5] * mid + np.eye(8)[6] * mid, p)[1][0] > much else (lo, mid)
                a[5:7] += lo
                b = planner.fit(z, a[None])[0]
                end = b[3] if side == 0 else size[1] - b[3]
                if end - p.half_thick <= REACH and sim.sweep(z, b, p)[1][0] >= FILL - 0.1:
                    acts.append(a)
        got = [r for r in (planner.extend(planner.empty, [a]) for a in acts) if r is not None and task.worst(r.z()) <= task.worst(z) + 0.5]      # 다른 곳을 더 망치는 것은 뺀다
        if got:
            return min(got, key=lambda r: r.cost)
    return None


def plan(bed, task, plan, rng, avoid=(), left=1, workers=1, wall=0, **how):
    """경로 전체. 반환 (쓸기 목록, 설명 dict, 쓸기마다 그 앞의 예상 지형 목록). 쓸 것이 없으면 ([], dict(why=...), []).

    left: 남은 횟수, workers: 계산을 나눌 프로세스 수, wall: 벽 옆이 낮으면 먼저 할 채우기 쓸기의 최대 수 (fill), how: repair.search 에 넘기는 값.
    """
    if wall and left > 0:
        before = Planner(bed, task, plan.level, left, avoid, **how)
        r = fill(before)
        if r is not None:                                              # 보통 쓸기보다 점수가 나을 때만 채운다. 07:45 실기: 블록 앞에 4.7 mm 쌓인 것을 두고 낮은 가운데를 더 파서 벽으로 보냈다 (2026-12-31)
            other = before.careful(before.empty, rng)
            r = r if r.gain < min(before.now, other.gain if other else np.inf) - 1e-3 else None
        if r is not None:
            acts, note, zs = [], {}, []
            if left > 1 and not task.flat(r.z(), STOP):
                b = before.middle(r.beds[-1])
                acts, note, zs = globals()["plan"](b, task, flow.plan(b.z, task), rng, (), left - 1, workers, wall - 1, **how)
            if not acts:
                note = dict(cases=len(CASES), route=[], route_worst=round(float(task.worst(r.z())), 2), score=[0, round(r.cost, 2)])
            return [r.done[0], *acts], dict(note, kind="벽 옆 채우기", score=[round(before.now, 2), note["score"][1]], route=[np.round(r.done[0], 2).tolist(), *note["route"]]), [r.z(0), *zs]
    pool = ProcessPoolExecutor(workers, mp_context=get_context("spawn")) if workers > 1 and len(CASES) > 1 else nullcontext()      # 조건이 하나면 나눌 것이 없다
    with pool as ex:
        planner = Planner(bed, task, plan.level, left, avoid, ex, **how)
        best = planner.greedy(rng)
        if not best.acts and planner.room:                             # 하나도 고르지 않았으면 날이 들어갈 자리가 있는지 본다
            planner.careful(planner.empty, rng)
    if not planner.room:
        return [], dict(why="no_room"), []
    if not best.acts or best.gain >= planner.now - 1e-3:
        if task.size < N:                                              # 8 mm 로는 한 점이 튀는 것 때문에 전체를 고르는 쓸기까지 버린다. 24 mm 로 한 번 더 고른다 (2026-12-31)
            return globals()["plan"](bed, replace(task, size=N), plan, rng, avoid, left, workers, 0, **how)
        return [], dict(why="stuck"), []
    zs = [best.z(k) for k in range(len(best.acts))]
    note = dict(kind="한 번씩", score=[round(planner.now, 2), round(best.cost, 2)], cases=len(CASES), route=[np.round(a, 2).tolist() for a in best.done], route_worst=round(float(task.worst(best.z())), 2))
    return list(best.done), note, zs
