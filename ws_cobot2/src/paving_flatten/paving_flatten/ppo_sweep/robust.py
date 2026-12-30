"""2차 XY 쓸기를 1차의 12조건 평균 비용과 경로 담금질로 고른다."""
from concurrent.futures import ProcessPoolExecutor
from contextlib import nullcontext
from dataclasses import dataclass, replace
from itertools import product, repeat
from multiprocessing import get_context
import os
import time

import numpy as np
from scipy.ndimage import uniform_filter

from . import anneal, planner, sand_sim as sim
from .evaluate import WALLS

# 파임(mm), 옮긴 자갈의 비탈(도), 날 중심에서 접촉면까지 거리(mm)
CASES = tuple(product((2.6, 2.9, 3.2), (12., 16.), (2., 3.)))
MAX_LOST = 0.1             # 묶음 전체의 외부 유실 한도 (mL)
ITERS = 1_200_000
SECONDS = 60.
WORKERS = min(6, os.cpu_count() or 1)


@dataclass
class Path:
    beds: tuple
    actions: tuple = ()

    @property
    def distance(self):
        return float(sum(np.linalg.norm(a[:2] - a[2:4]) for a in self.actions))

    @property
    def travel(self):
        """공중 이동까지 더한 기록용 거리. 시간 벌점은 쓸기 거리만 사용한다."""
        return self.distance + float(sum(np.linalg.norm(a[2:4] - b[:2])
                                         for a, b in zip(self.actions, self.actions[1:])))

    def metrics(self):
        seconds = self.distance / 10. + 20. * len(self.actions)
        rows = []
        for b in self.beds:
            rim, lost = b.amount()
            # Bed에 누적된 부피를 작업 폭으로 나눠 1차 단면적 단위로 환산한다.
            loss = (rim + lost) * 1000. / (sim.SHAPE[1] * sim.CELL)
            _, worst, sigma = planner.score(b.z)
            rows.append(dict(dig_mm=b.p.dig, moving_deg=b.p.moving, shift_mm=b.p.shift,
                             repose_deg=b.p.repose, worst_mm=float(worst), sigma_mm=float(sigma),
                             rim_mL=float(rim), lost_mL=float(lost), loss_mm2=float(loss),
                             cost=float(sigma + .02 * loss + .0005 * seconds)))
        return rows

    def cost(self):
        return float(np.mean([r["cost"] for r in self.metrics()]))


def _options(beds, rng):
    """빠른 계산으로 서로 다른 후보를 추린다. 실제 비교는 벽까지 포함한 Bed 위에서 한다."""
    z, p = beds[0].z, beds[0].p
    h = z.mean() + p.dig
    # 움푹 팬 곳 바로 앞에서 쓸기를 끝내는 길이 방향 후보를 함께 시험한다.
    smooth = uniform_filter(z[1:-1, 1:-1], 12)
    target = (np.unravel_index(smooth.argmin(), smooth.shape)[0] + 1.5) * sim.CELL
    directed = planner.candidates(rng, h, 48, free=False)
    sign = np.sign(target - directed[:, 0])
    directed[:, 2] = target - sign * rng.uniform(0, 32, len(directed))
    directed[:, 6] -= rng.uniform(0, 1, len(directed))
    # 낮은 곳이 양 끝이면 좁은 끝까지 채울 수 있도록 긴 직선 후보도 포함한다.
    directed[:8, 0] = 0. if target > z.shape[0] * sim.CELL / 2 else z.shape[0] * sim.CELL
    directed[:8, 2] = target
    directed[:8, 5] = h + np.tile([0., 0.5, 1., 1.5], 2)
    directed[:8, 6] = h + np.repeat([0., 0.6], 4)
    # 마무리에는 짧은 쓸기도 남겨 끝에 다시 큰 더미를 만들지 않게 한다.
    other = planner.candidates(rng, h, 168)
    if planner.score(z)[1] < 4:
        delta = other[:, 2:4] - other[:, :2]
        other[:, 2:4] = other[:, :2] + delta * np.minimum(1., 110 / np.maximum(1., np.linalg.norm(delta, axis=1)))[:, None]
    acts = np.vstack([other, directed])
    acts = sim.limit(acts, p=p)
    length = np.linalg.norm(acts[:, :2] - acts[:, 2:4], axis=1)
    low = acts[:, 5:7].min(1) - p.blade / 2 * np.tan(np.radians(np.abs(acts[:, 7])))
    valid = (sim.fits(acts, p=p) & (length >= 10) & (low >= 17) &
             (acts[:, 5:7].max(1) <= 45) & (np.abs(acts[:, 4]) <= 90))
    acts = acts[valid]
    if not len(acts):
        return
    after, push = sim.sweep(z, acts, p)
    scores = np.where(push <= 10., planner.cost(after) + 0.6 * planner.score(after)[1], np.inf)
    chosen = []
    for i in np.argsort(scores, kind="stable")[:24]:
        if not np.isfinite(scores[i]) or len(chosen) == 6:
            break
        if all(np.abs(acts[i, :5] - a[:5]).max() > 15 for a in chosen):
            chosen.append(acts[i])
            yield acts[i]


def _advance(path, act, check, pool=None):
    """모든 조건에서 같은 동작이 허용돼야 한다. 직전 벽 위·바깥 자갈도 그대로 이어간다."""
    if not all(check(b.z, act, b.p) for b in path.beds):
        return None
    # ROS 노드와 검사 함수는 부모 프로세스에만 둔다. map은 물성 조합 순서를 보존한다.
    beds = tuple((pool.map if pool else map)(sim.Bed.push, path.beds, repeat(act)))
    for new in beds:
        rim, lost = new.amount()
        if not np.isfinite(new.map).all() or not np.isfinite([rim, lost]).all() or lost > MAX_LOST:
            return None
    return Path(beds, path.actions + (act,))


def _start(z, p, limit, check, rng, empty, pool):
    """공칭 조건에서 한 번씩 가장 크게 개선하는 쓸기를 붙이고 12조건을 모두 통과한 상태를 저장한다."""
    nominal = Path((sim.Bed(z, WALLS, p),))
    history = [empty]
    for _ in range(limit):
        choices = [_advance(nominal, a, check) for a in _options(nominal.beds, rng)]
        current = nominal.cost()
        for choice in sorted((c for c in choices if c is not None), key=Path.cost):
            if len(history) > 1 and choice.cost() >= current - 1e-6:
                return history
            step = _advance(history[-1], choice.actions[-1], check, pool)
            if step is not None:
                history.append(step)
                if choice.cost() >= current - 1e-6:  # 한 번도 개선되지 않아도 담금질의 출발점은 남긴다.
                    return history
                nominal = choice
                break
        else:
            break
    return history


def plan(z, p, limit, check, *, seed=0):
    """초기해와 담금질을 거쳐 완전히 평가한 경로 중 최저 J를 무동작과 비교한다."""
    if z.shape != sim.SHAPE or not np.isfinite(z).all() or not 1 <= limit <= 15:
        raise ValueError("지도 크기·유한값 또는 쓸기 상한 오류")
    if not np.isfinite([p.clear, p.dig, p.half_thick]).all() or p.clear < 0:
        raise ValueError("계획 조건 오류")
    empty = Path(tuple(sim.Bed(z, WALLS, replace(p, dig=d, moving=m, shift=s, repose=32.))
                       for d, m, s in CASES))
    if planner.flat(z):
        return empty, {}

    def insert(prefix, rng):
        # 삽입 위치 직전의 예측 지도에서 XY 동작 한 개를 고른다.
        z_mean = np.mean([b.z for b in prefix.beds], axis=0)
        options = list(_options((sim.Bed(z_mean, WALLS, p),), rng))
        return options[rng.integers(len(options))] if options else None

    rng = np.random.default_rng(seed)
    started = time.monotonic()
    workers = ProcessPoolExecutor(WORKERS, mp_context=get_context("spawn")) if WORKERS > 1 else nullcontext()
    with workers as pool:
        history = _start(z, p, limit, check, rng, empty, pool)
        if len(history) == 1:
            return empty, {}
        ready = time.monotonic()
        best, stats = anneal.search(history, limit, rng, p, insert, lambda path, a: _advance(path, a, check, pool),
                                    ITERS, SECONDS)
        stats.update(empty_J=empty.cost(), best_J=best.cost(), initial_n=len(history) - 1,
                     workers=WORKERS, init_s=ready - started, search_s=time.monotonic() - ready)
    return (best if stats["best_J"] < stats["empty_J"] else empty), stats
