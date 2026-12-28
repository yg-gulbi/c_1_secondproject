"""1차 anneal.c의 경로 수정, 접두부 재사용, 확률 채택을 XY 동작에 적용한다."""
import math
import time

import numpy as np

from . import sand_sim as sim

CUTS = (0., 1., 2., 3., 4.5)
DX = (-20., -10., -5., 5., 10., 20.)
TEMP = (0.1, 0.002)


def propose(history, limit, rng, p, insert):
    """수정 시작 번호와 그 뒤의 새 동작열. 거부된 제안은 기존 동작을 바꾸지 않는다."""
    actions = history[-1].actions
    n = len(actions)
    op = rng.random()
    if op < 0.65:
        i = int(rng.integers(n))
        a = actions[i].copy()
        if op < 0.5:
            # 한 끝점 이동, 전체 평행 이동, 날 방향 회전을 같은 비율로 제안한다.
            kind = rng.integers(3)
            if kind == 2:
                a[4] += rng.choice((-10., -5., 5., 10.))
                if abs(a[4]) > 90 or not sim.fits(a[None], p=p)[0]:
                    return None
            else:
                axis = int(rng.integers(2))
                step = rng.choice(DX)
                if kind == 0:
                    a[2 * rng.integers(2) + axis] += step
                else:
                    a[axis:4:2] += step
            a = sim.limit(a, p=p)[0]
            if kind == 1:  # 벽에서는 두 점이 이동할 수 있는 거리 중 짧은 쪽에 맞춘다.
                old = actions[i][axis:4:2]
                delta = a[axis:4:2] - old
                a[axis:4:2] = old + delta[np.argmin(np.abs(delta))]
            if np.linalg.norm(a[:2] - a[2:4]) < 20:
                return None
        else:
            kind = rng.integers(3)
            if kind == 0:
                a[5:7] = history[0].beds[0].z.mean() + p.dig + rng.choice(CUTS)
            elif kind == 1:
                a[5 + rng.integers(2)] += rng.choice((-1., -.5, .5, 1.))
            else:
                a[7] += rng.choice((-1., -.5, .5, 1.))
            low = min(a[5:7]) - p.blade / 2 * np.tan(np.radians(abs(a[7])))
            if abs(a[7]) > 3 or low < 17 or max(a[5:7]) > 45:
                return None
        if np.array_equal(a, actions[i]):
            return None
        return i, (a,) + actions[i + 1:]
    if op < 0.8:
        if n > 1:
            i = int(rng.integers(n))
            return i, actions[i + 1:]
    elif n < limit:
        i = int(rng.integers(n + 1))
        a = insert(history[i], rng)
        if a is not None:
            return i, (a,) + actions[i:]
    return None


def temperature(elapsed, seconds):
    """XY 지도의 12조건 평가 횟수는 경로 길이에 따라 달라져 경과 시간으로 냉각한다."""
    return TEMP[0] * (TEMP[1] / TEMP[0]) ** min(elapsed / seconds, 1.)


def search(history, limit, rng, p, insert, advance, iters, seconds):
    """history[k]는 채택한 경로의 k번 쓸기 직후 상태. 모든 조건을 끝까지 계산한 경로만 비교한다."""
    value = history[-1].cost()
    # 출발점은 공칭 조건의 완성 경로로 고정하고, 이미 12조건으로 검증한 짧은 묶음도 보존한다.
    best = min(reversed(history[1:]), key=lambda path: path.cost())
    minimum = best.cost()
    stats = dict(attempts=0, evaluated=0, accepted=0, uphill=0, best_at=0,
                 initial_J=value, temperature=TEMP[0], timed_out=False)
    start = time.monotonic()
    deadline = start + seconds
    for it in range(iters):
        now = time.monotonic()
        stats["temperature"] = temperature(now - start, seconds)
        if now >= deadline:
            stats["timed_out"] = True
            break
        stats["attempts"] += 1
        change = propose(history, limit, rng, p, insert)
        if change is None:
            continue
        i, tail = change
        trial = history[:i + 1]
        for act in tail:
            if time.monotonic() >= deadline:
                stats.update(timed_out=True, temperature=TEMP[1])
                return best, stats
            path = advance(trial[-1], act)
            if path is None:
                break
            trial.append(path)
        else:
            candidate = trial[-1]
            score = candidate.cost()
            stats["evaluated"] += 1
            if score >= value and rng.random() >= math.exp((value - score) / stats["temperature"]):
                continue
            stats["accepted"] += 1
            stats["uphill"] += int(score > value)
            history, value = trial, score
            if value < minimum:
                best, minimum = candidate, value
                stats["best_at"] = it + 1
    return best, stats
