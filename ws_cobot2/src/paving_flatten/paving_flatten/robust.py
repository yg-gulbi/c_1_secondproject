"""한 높이 지도에서 여러 쓸기 순서를 비교한다. ROS와 학습 모델은 사용하지 않는다."""
from dataclasses import dataclass, replace

import numpy as np
from scipy.ndimage import uniform_filter

from . import planner, sand_sim as sim
from .evaluate import WALLS

# 실기 재생의 파임 변동 ±0.4 mm와 F4-5 안식각 범위. 첫 번째가 기준 조건이다.
CASES = ((0., 32.), (-0.4, 26.), (0.4, 38.))
MAX_LOST = 0.1             # 묶음 전체의 외부 유실 한도 (mL)
WIDTH = 2                  # 매 단계 남길 경로 수


@dataclass
class Path:
    beds: tuple
    actions: tuple = ()
    travel: float = 0.0    # 쓸기와 쓸기 사이의 공중 이동을 포함한 평면 거리 (mm)

    def metrics(self):
        rows = []
        for b in self.beds:
            rim, lost = b.amount()
            rows.append(dict(dig_mm=b.p.dig, repose_deg=b.p.repose, worst_mm=float(planner.score(b.z)[1]),
                             rim_mL=float(rim), lost_mL=float(lost)))
        return rows

    def rank(self):
        """모든 조건에서 목표에 도달하면 우선한다. 이후 최악 편차와 쓸기·이동·넘침 비용순."""
        rows = self.metrics()
        worst = max(r["worst_mm"] for r in rows)
        rough = max(float(planner.cost(b.z)) for b in self.beds)
        return (worst > planner.STOP, worst + 0.25 * rough + 0.02 * len(self.actions) + 0.00005 * self.travel
                + 0.15 * max(r["rim_mL"] for r in rows) + max(r["lost_mL"] for r in rows))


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
    # 빠른 근사에서는 흘림을 판정하지 않는다. 각 조건의 직전 지형에서 같은 동작을 시험한다.
    def score(bed, pool):
        after, push = sim.sweep(bed.z, pool, bed.p)
        return np.where(push <= 10., planner.cost(after) + 0.6 * planner.score(after)[1], np.inf)

    central = score(beds[0], acts)
    first = np.argsort(central, kind="stable")[:24]
    acts = acts[first]
    cost = np.max([central[first], *(score(b, acts) for b in beds[1:])], axis=0)
    chosen = []
    for i in np.argsort(cost, kind="stable"):
        if not np.isfinite(cost[i]) or len(chosen) == 6:
            break
        if all(np.abs(acts[i, :5] - a[:5]).max() > 15 for a in chosen):
            chosen.append(acts[i])
            yield acts[i]


def _advance(path, act, check):
    """모든 조건에서 같은 동작이 허용돼야 한다. 직전 벽 위·바깥 자갈도 그대로 이어간다."""
    next_beds = []
    for bed in path.beds:
        if not check(bed.z, act, bed.p):
            return None
        new = bed.push(act)
        rim, lost = new.amount()
        if not np.isfinite(new.map).all() or not np.isfinite([rim, lost]).all() or lost > MAX_LOST:
            return None
        next_beds.append(new)
    distance = np.linalg.norm(act[:2] - act[2:4])
    if path.actions:
        distance += np.linalg.norm(path.actions[-1][2:4] - act[:2])
    return Path(tuple(next_beds), path.actions + (act,), path.travel + float(distance))


def plan(z, p, limit, check, *, seed=0):
    """서로 다른 두 경로를 연장하며 중간 길이도 비교한다. 반환값은 최선의 경로와 심사한 경로들의 수치다. 개선이 없으면 빈 경로다."""
    if z.shape != sim.SHAPE or not np.isfinite(z).all() or not 1 <= limit <= 15:
        raise ValueError("지도 크기·유한값 또는 쓸기 상한 오류")
    if not np.isfinite([p.clear, p.dig, p.half_thick]).all() or p.clear < 0:
        raise ValueError("계획 조건 오류")
    best = Path(tuple(sim.Bed(z, WALLS, replace(p, dig=p.dig + d, repose=r)) for d, r in CASES))
    initial = planner.score(z)[1]
    beam, rows, rng = [best], [], np.random.default_rng(seed)
    for depth in range(1, limit + 1):
        if not beam or not best.rank()[0]:
            break
        # 두 갈래가 모두 남아 있으면 각각 한 단계씩 연장한다. 한 갈래가 막히면 다시 둘로 나눈다.
        branches = []
        for parent in beam:
            count = 0
            for act in _options(parent.beds, rng):
                path = _advance(parent, act, check)
                if path is None:
                    continue
                rows.append(dict(actions=[a.tolist() for a in path.actions], cases=path.metrics(),
                                 travel_mm=path.travel, score=path.rank()[1]))
                branches.append(path)
                count += 1
                if count == (WIDTH if len(beam) == 1 else 1):
                    break
        beam = branches
        improving = [path for path in branches if max(r["worst_mm"] for r in path.metrics()) < initial]
        best = min([best, *improving], key=Path.rank)
        if depth - len(best.actions) >= 3:     # 연속 세 단계 동안 더 좋은 묶음이 없을 때
            break
    return best, rows
