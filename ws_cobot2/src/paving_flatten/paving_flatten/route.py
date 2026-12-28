"""영역 보수의 쓸기 경로 전체를 지도 한 장으로 고른다. 길이 방향과 폭 방향으로만 민다. 로봇 명령은 만들지 않는다. docs/parts/flatten/design-v2.md

자갈 성질을 모르므로 v1 robust.CASES 처럼 12가지 조건에서 모두 쓸어 보고 평균 점수로 견준다.
greedy: 한 번씩 고르기를 시뮬레이션 안에서 되풀이해 경로를 만든다. anneal: 그 경로와 빈 경로에서 시작해 SECONDS 동안 경로 전체를 담금질로 바꿔 보고,
좋은 경로 몇 개를 다시 재서 고른다. 계산은 C 로 하고, NVIDIA GPU 를 쓸 수 있으면 함께 쓴다 (route_fast.py). C 를 쓸 수 없으면 파이썬의 빠른 계산(Fast)으로 담금질한다.
로봇은 고른 경로를 다시 찍지 않고 끝까지 쓴 뒤 찍는다. 불합격이면 남은 횟수로 다시 고른다 (repair.Job).
"""
import copy
import math
import time
from concurrent.futures import ProcessPoolExecutor, ThreadPoolExecutor
from contextlib import nullcontext
from dataclasses import replace
from itertools import product
from multiprocessing import get_context

import numpy as np

from . import flow, repair, route_fast, sand_sim as sim
from .planner import STOP
from .region import LENGTH, WIDTH

CASES = tuple(product((-0.3, 0.0, 0.3), (12.0, 16.0), (2.0, 3.0)))   # 파임 차이 (mm, 지금 믿는 깊이에 더함), 옮긴 자갈의 비탈 (도), 닿는 면이 날 중심보다 앞선 양 (mm). v1 robust.CASES 와 같은 12조건
SECONDS = 30.0                                                         # 담금질 시간 (s). 2026-12-28 사용자 결정
BATCH = 32                                                             # 파이썬 담금질이 한 번에 빠른 계산으로 견주는 바꾼 경로 수
KEEP = 3                                                               # 다시 잴 좋은 경로 수
LOOK = 6                                                               # 한 번씩 고를 때 12조건으로 견주는 후보 수
HOT, COLD = 0.6, 0.03                                                  # 처음과 마지막 온도 (점수의 단위)
COST = 1.5                                                             # 담금질에서 쓸기 한 번을 점수 얼마로 볼지. 비슷하게 평평하면 적게 쓴다
MISS = 3.0                                                             # 합격 기준을 넘은 양 1 mm 를 점수 얼마로 볼지


def cases(bed):
    """같은 지형에 자갈 성질만 CASES 대로 바꾼 Bed 들."""
    out = []
    for d, m, s in CASES:
        b = copy.copy(bed)
        b.p = replace(bed.p, dig=bed.p.dig + d, moving=min(m, bed.p.repose), shift=s)
        out.append(b)
    return tuple(out)


def _push(job):
    return route_fast.push(*job)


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
            if len(r.acts) >= self.left or not self.usable(b, not r.acts)[0] or sim.sweep(z, b, self.p)[1][0] > self.most:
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

    def shortest(self, r):
        """앞에서 끊은 것까지 견줘 가장 좋은 순서."""
        return min((self.cut(r, n) for n in range(len(r.acts) + 1)), key=lambda q: q.cost)

    def anneal(self, r, rng, seconds, workers, **fast):
        """r 과 빈 경로에서 시작해 seconds 동안 담금질하고, 좋은 경로 몇 개를 다시 재서 고른다. 반환 (경로, 통계). r 보다 나쁘지 않다. fast: route_fast.search 에 넘기는 값.

        합격 기준을 조금 넘었을 때는 쓸기 비용이 나아지는 점수보다 커서 빈 경로가 이긴다. 불합격인 채로 멈추지 않게 그때는 r 을 쓴다.
        """
        try:
            found, stats = route_fast.search(self, route_fast.rules(self, r.z(0)), [r.acts, []] if r.acts else [[]], rng, seconds, workers=workers, **fast)
        except route_fast.Unusable as e:
            if fast.get("device") == "gpu":                            # 꼭 GPU 로 하라고 했으면 넘어가지 않는다
                raise
            found, stats = self.slow(r, rng, seconds, workers)
            stats["no_c"] = str(e)
        best, seen = min(self.shortest(r), r, key=lambda q: q.cost), set()
        for _, acts in found:
            key = np.round(np.array(acts), 1).tobytes()
            if key in seen or not len(acts):
                continue
            seen.add(key)
            q = self.extend(self.empty, [np.array(a) for a in acts])
            if q is not None:
                best = min(best, self.shortest(q), key=lambda x: x.cost)
            if len(seen) >= KEEP:
                break
        stats["checked"] = len(seen)
        return best if best.acts else r, stats

    def slow(self, r, rng, seconds, workers):
        """C 를 쓸 수 없을 때 파이썬의 빠른 계산으로 하는 담금질. 반환 ([(점수, 쓸기들)] 좋은 순서, 통계)."""
        z = r.z(0)
        rule = flow.strokes(flow.plan(z, self.task), self.task, self.p, self.most)
        pool = np.concatenate([q for way in (LENGTH, WIDTH) for q in (repair.straight(rule[rule[:, 4] == way], way, self.shape, self.p), repair.candidates(rng, way, self.task, self.level + self.p.dig, self.p, 200))])
        pool = self.fit(z, pool)
        pool = pool[self.usable(pool, False)]
        fast = Fast(self.task, self.level, self.p, z, self.left, pool, self.avoid)
        seeds = [int(s) for s in rng.integers(2 ** 31, size=max(workers, 1))]
        if isinstance(self.pool, ProcessPoolExecutor):
            got = list(self.pool.map(_chain, [(fast, r.done, s, seconds) for s in seeds]))
        else:
            got = [_chain((fast, r.done, seeds[0], seconds))]
        stats = {k: sum(g[1][k] for g in got) for k in ("evaluated", "accepted", "uphill")}
        stats["chains"], stats["seconds"], stats["device"] = len(got), round(max(g[1]["seconds"] for g in got), 1), "python"
        return sorted((x for g in got for x in g[0]), key=lambda x: x[0]), stats


class Fast:
    """빠른 계산(sim.sweep)으로 12조건을 한꺼번에 쓰는 담금질. 프로세스로 보낼 수 있게 가볍게 둔다. 날을 올리는 계산(lift)은 하지 않고, 미는 양을 넘으면 버린다."""

    def __init__(self, task, level, p, z, left, pool, avoid):
        self.task, self.score, self.p, self.left, self.pool, self.avoid = task, repair.Score(task, level), p, left, pool, avoid
        self.shape, self.most, self.groups = task.region.shape, task.robot.push, {}
        for k, (d, m, s) in enumerate(CASES):                          # moving, shift 가 같은 조건끼리 한 번에 계산한다. 파임은 날 높이로 옮긴다
            self.groups.setdefault((m, s), []).append((k, d))
        self.z0 = np.repeat(z[None, None], len(CASES), 1)

    def step(self, Z, acts):
        """Z [M, 조건, u, v] 에 acts [M, 8] 를 조건마다 쓴다. 반환 (새 Z, 조건 평균 미는 양 [M])."""
        M, out, peak = len(acts), np.empty_like(Z), np.zeros(len(acts))
        for (m, s), ks in self.groups.items():
            idx, d = [k for k, _ in ks], np.array([d for _, d in ks])
            A = np.repeat(acts[:, None], len(ks), 1)
            A[..., 5:7] -= d[None, :, None]
            new, w = sim.sweep(Z[:, idx].reshape(-1, *self.shape), A.reshape(-1, 8), replace(self.p, moving=min(m, self.p.repose), shift=s))
            out[:, idx] = new.reshape(M, len(ks), *self.shape)
            peak += w.reshape(M, len(ks)).sum(1)
        return out, peak / len(CASES)

    def cost(self, Z, n):
        """경로마다 조건 평균 점수와 쓸기 비용 [M]."""
        flat = Z.reshape(-1, *self.shape)
        r = self.score(flat) + MISS * np.maximum(self.task.worst(flat) - STOP, 0)
        return r.reshape(len(Z), -1).mean(1) + COST * np.asarray(n)

    def states(self, acts, start=None, i=0):
        """acts 를 차례로 쓴 지형들 [처음, 1번 뒤, ...]. start 를 주면 i 번째 지형부터 다시 계산한다."""
        S = list(start[:i + 1]) if start is not None else [self.z0]
        for a in acts[len(S) - 1:]:
            S.append(self.step(S[-1], np.asarray(a)[None])[0])
        return S

    def ok(self, a, first):
        return bool((repair.allowed(a[None], self.task, self.p, self.avoid if first else ()) & (np.abs(a[2:4] - a[:2]).max() >= 5))[0])

    def propose(self, acts, rng):
        """바꾼 경로 (바뀐 첫 번호, 새 경로). 만들 수 없으면 None."""
        n, op = len(acts), rng.random()
        if not n or (op >= 0.85 and n < self.left):                    # 넣는다
            if not len(self.pool):
                return None
            i = int(rng.integers(n + 1))
            a = self.pool[rng.integers(len(self.pool))].copy()
            new = acts[:i] + [a] + acts[i:]
        elif op < 0.55:                                                # 쓸기 하나를 조금 바꾼다
            i = int(rng.integers(n))
            a, kind = acts[i].copy(), rng.integers(4)
            go = 0 if a[4] == LENGTH else 1                            # 움직이는 축
            if kind == 0:                                              # 한 끝을 민다
                a[go + 2 * int(rng.integers(2))] += rng.choice((-20.0, -10.0, -5.0, 5.0, 10.0, 20.0))
            elif kind == 1:                                            # 옆으로 옮긴다
                a[[1 - go, 3 - go]] += rng.choice((-8.0, -4.0, -2.0, 2.0, 4.0, 8.0))
            elif kind == 2:                                            # 날 높이
                a[5:7] += rng.choice((-0.5, -0.2, 0.2, 0.5))
            else:                                                      # 한쪽 끝의 날 높이
                a[5 + int(rng.integers(2))] += rng.choice((-0.5, -0.2, 0.2, 0.5))
            a = repair.straight(a[None], a[4], self.shape, self.p)[0]
            new = acts[:i] + [a] + acts[i + 1:]
        elif op < 0.7:                                                 # 뺀다
            i = int(rng.integers(n))
            new = acts[:i] + acts[i + 1:]
        else:                                                          # 이웃한 두 쓸기의 순서를 바꾼다
            if n < 2:
                return None
            i = int(rng.integers(n - 1))
            new = acts[:i] + [acts[i + 1], acts[i]] + acts[i + 2:]
        if i < len(new) and not self.ok(new[i], i == 0) or len(new) > self.left:
            return None
        return i, new


def _chain(job):
    """담금질 하나. 반환 ([(빠른 계산 점수, 경로)] 좋은 순서 KEEP 개, 통계)."""
    fast, start, seed, seconds = job
    rng, t0 = np.random.default_rng(seed), time.monotonic()
    acts = [np.asarray(a, float) for a in start]
    S = fast.states(acts)
    cur = float(fast.cost(S[-1], [len(acts)])[0])
    top, stats = [(cur, acts)], dict(evaluated=0, accepted=0, uphill=0)
    while (f := (time.monotonic() - t0) / seconds) < 1:
        props = [q for q in (fast.propose(acts, rng) for _ in range(BATCH)) if q is not None]
        if not props:
            continue
        Z = np.concatenate([S[i] for i, _ in props])
        L = np.array([len(new) - i for i, new in props])
        good = np.ones(len(props), bool)
        for k in range(int(L.max(initial=0))):
            on = np.nonzero(L > k)[0]
            Z[on], peak = fast.step(Z[on], np.array([props[j][1][props[j][0] + k] for j in on]))
            good[on] &= peak <= fast.most + 0.1
        c = np.where(good, fast.cost(Z, [len(new) for _, new in props]), np.inf)
        stats["evaluated"] += len(props)
        j = int(np.argmin(c))
        if not np.isfinite(c[j]) or c[j] >= cur and rng.random() >= math.exp((cur - c[j]) / (HOT * (COLD / HOT) ** f)):
            continue
        i, acts = props[j]
        stats["accepted"] += 1
        stats["uphill"] += int(c[j] > cur)
        S, cur = fast.states(acts, S, i), float(c[j])
        if cur < top[-1][0] or len(top) < KEEP:
            top = sorted(top + [(cur, [a.copy() for a in acts])], key=lambda x: x[0])[:KEEP]
    stats["seconds"] = time.monotonic() - t0
    return top, stats


def plan(bed, task, plan, rng, avoid=(), left=1, method="anneal", seconds=None, workers=1, device="auto", quick=None, steps=0, **how):
    """경로 전체. 반환 (쓸기 목록, 설명 dict, 쓸기마다 그 앞의 예상 지형 목록). 쓸 것이 없으면 ([], dict(why=...), []).

    left: 남은 횟수, method: greedy 또는 anneal, seconds: 담금질 시간 (비우면 SECONDS), workers: 계산을 나눌 수이자 CPU 로 할 때의 담금질 수,
    device, quick, steps: route_fast.search 를 본다, how: repair.search 에 넘기는 값.
    """
    if method not in ("greedy", "anneal"):
        raise ValueError(f"method 는 greedy 또는 anneal: {method!r}")
    pool = nullcontext() if workers <= 1 else ThreadPoolExecutor(workers) if route_fast.works(bed) else ProcessPoolExecutor(workers, mp_context=get_context("spawn"))      # C 는 스레드로도 나눠진다
    with pool as ex:
        planner = Planner(bed, task, plan.level, left, avoid, ex, **how)
        first = planner.greedy(rng)
        best, stats = (first, {}) if method == "greedy" else planner.anneal(first, rng, SECONDS if seconds is None else seconds, workers, device=device, quick=quick, steps=steps)
        if not best.acts and planner.room:                             # 하나도 고르지 않았으면 날이 들어갈 자리가 있는지 본다
            planner.careful(planner.empty, rng)
    if not planner.room:
        return [], dict(why="no_room"), []
    if not best.acts or best.gain >= planner.now - 1e-3:
        return [], dict(why="stuck", **stats), []
    zs = [best.z(k) for k in range(len(best.acts))]
    note = dict(kind="담금질" if method == "anneal" else "한 번씩", score=[round(planner.now, 2), round(best.cost, 2)], greedy_score=round(first.cost, 2), cases=len(CASES),
                route=[np.round(a, 2).tolist() for a in best.done], route_worst=round(float(task.worst(best.z())), 2), **stats)
    return list(best.done), note, zs
