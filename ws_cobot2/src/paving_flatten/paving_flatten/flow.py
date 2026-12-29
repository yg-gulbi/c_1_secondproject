"""어디의 자갈을 어디로 얼마나 옮길지 (2차원 최소 비용 흐름), 구역 나누기, 흐름을 따르는 쓸기 후보 (ROS 의존 없음). docs/parts/flatten/design-v2.md

8 mm 칸 격자에서 이웃 칸 사이로만 흐르게 하고, 흐름 x 거리의 합이 가장 작은 답을 구한다. 날을 길이·폭 두 방향으로만 미는 것과 같은 거리다.
"""
from dataclasses import dataclass

import numpy as np
from scipy.optimize import linprog
from scipy.sparse import coo_matrix

from . import sand_sim as sim
from .region import AROUND, LENGTH, LIMIT, ML, WIDTH

BIG = 4                                                                # 계획에 쓰는 칸: 2 mm 칸 4개 = 8 mm
SIDE = BIG * sim.CELL


@dataclass
class Flow:
    level: float                                                       # 작업 높이. 자갈을 다 옮기고 나면 되는 높이
    u: np.ndarray                                                      # [i, j] 길이 방향으로 칸 i 에서 i + 1 로 넘는 양 (mL)
    v: np.ndarray                                                      # [i, j] 폭 방향으로 칸 j 에서 j + 1 로 넘는 양 (mL)
    work: float                                                        # 양 x 거리의 합 (mL mm)
    short: float                                                       # 허용 범위 안의 작업 높이에 모자란 양 (mL). 이만큼 넣으면 쓸어서 맞출 수 있다
    extra: float                                                       # 남는 양 (mL)


def total(a, big):
    """big x big 칸씩 더한 값. 딱 나누어지지 않으면 끝에 빈 칸을 채운다."""
    a = np.pad(np.asarray(a, float), [(0, -n % big) for n in a.shape])
    return a.reshape(a.shape[0] // big, big, a.shape[1] // big, big).sum((1, 3))


def solve(z, task, level, big=BIG):
    """영역을 level 로 고르는 가장 싼 흐름. 반환 (길이 방향, 폭 방향, 일, 칸마다 모자란 양, 칸마다 남는 양). 맞출 수 없는 양은 모자람과 남음으로 남긴다."""
    near, side = task.near(), big * sim.CELL
    need = total(np.where(task.region, z - level, 0.0) * ML, big)       # 영역 칸이 내보내야 하는 양 (음수면 받아야 하는 양)
    give = total(np.where(near, np.maximum(z - (task.target - LIMIT), 0.0), 0.0) * ML, big)      # 영역 밖 칸은 목표 ±LIMIT 을 벗어나지 않는 만큼만 주고받는다
    take = total(np.where(near, np.maximum(task.target + LIMIT - z, 0.0), 0.0) * ML, big)
    use = total(task.region | near, big) > 0
    go = [use & (total(lane, big) >= big * big / 2) for lane in task.lanes]
    no = np.arange(use.size).reshape(use.shape)
    a = [no[:-1][go[0][:-1] & go[0][1:]], no[:, :-1][go[1][:, :-1] & go[1][:, 1:]]]
    b = [no[1:][go[0][:-1] & go[0][1:]], no[:, 1:][go[1][:, :-1] & go[1][:, 1:]]]
    E, C = sum(map(len, a)), use.size
    a, b, n = np.concatenate(a), np.concatenate(b), len(a[0])
    # 변수: 앞으로 흐름, 뒤로 흐름, 영역 밖이 내놓는 양, 모자란 양, 남는 양.  식: 나가는 양 - 들어오는 양 = 가진 양
    e, c = np.arange(E), np.arange(C)
    A = coo_matrix((np.concatenate([np.ones(E), -np.ones(E), -np.ones(E), np.ones(E), -np.ones(C), -np.ones(C), np.ones(C)]),
                    (np.concatenate([a, b, a, b, c, c, c]), np.concatenate([e, e, E + e, E + e, 2 * E + c, 2 * E + C + c, 2 * E + 2 * C + c]))), shape=(C, 2 * E + 3 * C))
    far, room = 10.0 * side * sum(use.shape), np.where(task.region.any() and total(task.region, big) > 0, np.inf, 0.0).ravel()
    r = linprog(np.concatenate([np.full(2 * E, side), np.zeros(C), np.full(2 * C, far)]), A_eq=A.tocsr(), b_eq=need.ravel(), method="highs",
                bounds=np.column_stack([np.concatenate([np.zeros(2 * E), -take.ravel(), np.zeros(2 * C)]), np.concatenate([np.full(2 * E, np.inf), give.ravel(), room, room])]))
    if r.status:
        raise RuntimeError(f"옮길 양을 계산하지 못함: {r.message}")
    f, u, v = r.x[:E] - r.x[E:2 * E], np.zeros(use.size), np.zeros(use.size)
    u[a[:n]], v[a[n:]] = f[:n], f[n:]
    return u.reshape(use.shape)[:-1], v.reshape(use.shape)[:, :-1], float(side * r.x[:2 * E].sum()), r.x[2 * E + C:2 * E + 2 * C].reshape(use.shape), r.x[2 * E + 2 * C:].reshape(use.shape)


def plan(z, task):
    """작업 높이와 옮길 양. 작업 높이는 영역의 평균이고, 목표에서 (합격 기준 - 마무리 정확도) 넘게 벗어나면 그 한도까지 자갈을 주고받는다."""
    mean, a = float(z[task.region].mean()), LIMIT - task.robot.finish
    level = float(np.clip(mean, task.target - a, task.target + a))
    u, v, work, short, extra = solve(z, task, level)
    short, extra = float(short.sum()), float(extra.sum())
    if short + extra > 1e-6:                                           # 맞출 수 없으면 할 수 있는 높이로 다시 구한다
        level += (extra - short) / (task.region.sum() * ML)
        u, v, work, *_ = solve(z, task, level)
    return Flow(level, u, v, work, short, extra)


# ---- 구역
def span(task):
    """옮겨 다니는 로봇이 한 자리에서 닿는 길이 (mm). 영역의 폭 전체가 작업 범위 안인 가장 긴 구간."""
    j = np.nonzero(task.region.any(0))[0]
    base = task.area.to_local(np.zeros((1, 3)))[0, 0]                  # 지도에서 로봇 베이스의 길이 방향 자리
    s = np.arange(-task.robot.far, task.robot.far + 1, sim.CELL)
    ok = task.robot.reaches(task.area.to_base(np.stack(np.meshgrid(base + s, (j + 0.5) * sim.CELL, indexing="ij"), -1))).all(1)
    edge = np.flatnonzero(np.diff(np.concatenate([[0], ok, [0]])))
    return float((edge[1::2] - edge[::2]).max(initial=0) * sim.CELL)


def zones(flow, task):
    """구역 [(시작, 끝)] 길이 방향 mm, 나아갈 순서대로. 고정된 로봇은 영역 전체가 하나다.

    옮겨 다니는 로봇은 닿는 길이로 나눌 수 있는 가장 적은 수로 나누고, 경계를 넘는 양의 합이 가장 작은 자리에 경계를 둔다.
    한 구역이 날보다 좁아지면 같은 길이의 구역을 겹쳐 놓는다. 거꾸로 (끝난 쪽으로) 넘는 양이 적은 방향으로 나아간다.
    """
    i = np.nonzero(task.region.any(1))[0]
    lo, hi = i[0] // BIG, i[-1] // BIG + 1                             # 8 mm 칸으로 센 영역의 처음과 끝
    n, ends = hi - lo, (float(i[0] * sim.CELL), float((i[-1] + 1) * sim.CELL))
    if not task.robot.moves or ends[1] - ends[0] <= (long := span(task)):
        return [ends]
    least = int(np.ceil((task.robot.blade + 2 * task.robot.clear) / SIDE))
    most = int(long // SIDE)
    if most < least:
        raise ValueError(f"한 자리에서 닿는 길이 {long:.0f} mm 가 날보다 좁음")
    k = int(np.ceil(n / most))
    over = np.abs(flow.u[lo:hi - 1]).sum(1)                            # 경계마다 넘는 양 (양쪽 방향을 모두 더한 값)
    best = np.full((k + 1, n + 1), np.inf)
    best[0, 0], back = 0.0, np.zeros((k + 1, n + 1), int)
    for m in range(1, k + 1):
        for b in range(m * least, n + 1):
            a = np.arange(max(b - most, 0), b - least + 1)
            if len(a) and np.isfinite(c := best[m - 1, a] + (over[b - 1] if b < n else 0.0)).any():
                back[m, b], best[m, b] = a[c.argmin()], c.min()
    if np.isfinite(best[k, n]):
        cut = [n]
        for m in range(k, 0, -1):
            cut.append(back[m, cut[-1]])
        cut = cut[::-1]
        sides = [ends[0]] + [float((lo + c) * SIDE) for c in cut[1:-1]] + [ends[1]]
        out, net = list(zip(sides[:-1], sides[1:])), [flow.u[lo + c - 1].sum() for c in cut[1:-1]]
    else:
        start = np.linspace(ends[0], ends[1] - most * SIDE, k)
        out, net = [(float(s), float(s + most * SIDE)) for s in start], [flow.u[int(s // SIDE)].sum() for s in start[1:]]
    return out if sum(max(-x, 0) for x in net) <= sum(max(x, 0) for x in net) else out[::-1]


# ---- 규칙 후보
def strokes(flow, task, p, push, most=12):
    """흐름을 따르는 쓸기 [m, 8]. 날이 지날 줄마다 같은 방향으로 이어진 흐름을 쓸기 하나로 바꾸고, 방향마다 일이 많은 것부터 most 개를 고른다.

    한 번에 push mL 를 넘는 흐름은 처음부터 미는 것과, 넘지 않게 앞에서 시작하는 것을 둘 다 낸다. 높이는 작업 높이이고 너무 많이 밀면 repair.lift 가 올린다.
    """
    out, half, far = [], p.blade / 2, int(AROUND // SIDE)
    box = tuple(slice(max(k[0] - far, 0), k[-1] + far + 1) for k in np.nonzero(total(task.region, BIG)))      # 고를 칸과 둘레만 본다
    crop = lambda f: np.pad(f[box], [(k.start, max(n - k.stop, 0)) for k, n in zip(box, f.shape)])
    for way, f in ((LENGTH, crop(flow.u)), (WIDTH, crop(flow.v).T)):
        size = task.region.shape[1 if way == LENGTH else 0] * sim.CELL
        lo, hi = min(half + p.clear, size / 2), max(size - half - p.clear, size / 2)
        mid = list(np.linspace(lo, hi, int(np.ceil((hi - lo) / half)) + 1)) if hi - lo > sim.CELL else [(lo + hi) / 2]
        for u, v, a, b, yaw in task.blocks:                             # 블록 바로 옆을 지나는 줄
            c, s = abs(np.cos(np.radians(yaw))), abs(np.sin(np.radians(yaw)))
            x, r = (v, a * s + b * c) if way == LENGTH else (u, a * c + b * s)
            mid += [m for m in (x - r - half - p.clear - 0.1, x + r + half + p.clear + 0.1) if lo <= m <= hi]
        near = np.arange(f.shape[1]) * SIDE
        runs = []
        for m in mid:
            line = f @ np.clip((np.minimum(near + SIDE, m + half) - np.maximum(near, m - half)) / SIDE, 0, 1)      # 날이 덮은 칸의 흐름을 더한 값
            for g in (1.0, -1.0):
                w = np.maximum(line * g, 0)
                edge = np.flatnonzero(np.diff(np.concatenate([[0], w > 0.1 * w.max(initial=0) + 1e-9, [0]])))
                runs += [(w[a:b].sum(), g, m, a, b, w[a:b]) for a, b in zip(edge[::2], edge[1::2])]
        for _, g, m, a, b, w in sorted(runs, key=lambda r: -r[0])[:most]:
            w = w if g > 0 else w[::-1]                                # 미는 순서대로. w[k] 는 k + 1 번째 칸으로 넘는 양
            full, top = [0], int(w.argmax())
            if w[top] > push:                                          # 가장 많이 넘는 자리까지 push mL 만 모이게 앞에서 시작한다
                full.append(int(np.argmax(w[:top + 1] > w[top] - push)))
            for k in full:                                             # 앞 칸에서 떠서 마지막 칸까지 놓는다
                x0, x1 = ((a + k) * SIDE, (b + 1) * SIDE) if g > 0 else ((b + 1 - k) * SIDE, a * SIDE)
                act = [x0, m, x1, m] if way == LENGTH else [m, x0, m, x1]
                out.append([*act, way, flow.level + p.dig, flow.level + p.dig, 0.0])
    return np.array(out).reshape(-1, 8)
