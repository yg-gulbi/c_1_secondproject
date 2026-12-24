"""높이 지도 위의 모래 쓸기 시뮬레이션 (ROS 의존 없음).

지형 z[u 칸, v 칸] 은 mm. 쓸기 행동은 (시작 u, 시작 v, 끝 u, 끝 v, yaw, 시작 높이, 끝 높이, tilt), mm 와 도.
yaw: 0 이면 날이 폭(v) 방향, 90 이면 길이(u) 방향. +v 쪽 끝이 +u 로 나가는 쪽이 +.
tilt: 날의 +v 쪽 끝(yaw 90 이면 +u 쪽 끝)이 올라간 각도.
"""
import copy
from dataclasses import dataclass

import numpy as np

CELL = 2.0
SHAPE = (152, 40)                # 304 x 80 mm
NEXT = (np.s_[:-1], np.s_[1:]), (np.s_[:, :-1], np.s_[:, 1:])         # u 방향, v 방향으로 이웃한 칸
OUT = -1e4                       # 벽 바깥 칸의 높이. 아주 낮아서 넘어온 자갈이 되돌아오지 않는다
STEP = 1.25                      # 날이 한 번에 나아가는 거리. 한 칸을 건너뛰지 않으려면 1.41 이하


@dataclass(frozen=True)
class Params:                    # moving, shift, dig 는 2026-12-24 실제 쓸기 4번에 맞춘 시작값. slip, spread 는 재지 않은 임시값
    blade: float = 75.0
    half_thick: float = 2.5
    clear: float = 1.0           # 날과 벽 사이 최소 간격
    repose: float = 32.0         # 멈춰 있던 자갈의 안식각 (도)
    moving: float = 14.0         # 이번 쓸기로 옮겨진 자갈의 비탈 (도). repose 를 넘지 않는다
    shift: float = 2.5           # 자갈이 닿는 면이 날 중심보다 앞선 양
    slip: float = 0.5            # 비스듬한 날을 따라 옆으로 흐르는 비율 (1 = 마찰 없음)
    spread: float = 0.8          # 날 앞의 모래가 날을 따라 퍼지는 정도 (mm^2 / 나아간 mm)
    dig: float = 2.9             # 날이 제 높이보다 더 깊이 끌어내는 양. 쓸 때마다 다시 맞춘다 (planner.run)
    rim: float = 16.0            # 벽 윗면 폭 (벽돌 한 줄)


def relax(z, p=Params(), iters=300, floor=-np.inf, free=(1.0, 1.0), old=None):
    """안식각보다 가파른 곳을 무너뜨린다. 총량 유지.

    floor: 자갈이 그 아래로 내려가지 못하는 높이. free: 이웃 칸으로 지나갈 수 있으면 1, 막혔으면 0 (u 방향, v 방향).
    old: 쓸기 전 지형. 주면 그 위에 새로 쌓인 자갈은 p.moving 까지만 버틴다.
    """
    hi = np.tan(np.radians(p.repose)) * CELL
    lo = hi if old is None else np.tan(np.radians(min(p.moving, p.repose))) * CELL
    old, z = z if old is None else old, z.copy()
    for _ in range(iters):
        worst = 0.0
        for (a, b), ok in zip(NEXT, free):
            d, left, new = z[b] - z[a], z - floor, np.maximum(z - old, 0)
            s, up = np.abs(d), d > 0
            q = np.maximum(s - hi, 0) + np.minimum(np.maximum(np.minimum(s, hi) - lo, 0), np.where(up, new[b], new[a]))
            q = np.minimum(q, np.where(up, left[b], left[a])) / 4 * ok
            worst = max(worst, float(q.max()))
            q = np.copysign(q, d)
            z[a] += q
            z[b] -= q
        if worst < 0.01:
            break
    return z


def limit(acts, shape=SHAPE, p=Params()):
    """날이 벽에 닿지 않게 시작점과 끝점을 안쪽으로 옮긴 행동."""
    a = np.array(np.atleast_2d(acts), float)
    c, s = np.abs(np.cos(np.radians(a[:, 4]))), np.abs(np.sin(np.radians(a[:, 4])))
    for i, n, half in ((0, shape[0], p.blade / 2 * s + p.half_thick * c), (1, shape[1], p.blade / 2 * c + p.half_thick * s)):
        half = np.minimum(half + p.clear, n * CELL / 2)
        a[:, i], a[:, i + 2] = (np.clip(a[:, k], half, n * CELL - half) for k in (i, i + 2))
    return a


def fits(acts, shape=SHAPE, p=Params()):
    """날과 벽 사이를 p.clear 이상 띄울 수 있는 날 각도인지."""
    c, s = np.abs(np.cos(np.radians(acts[:, 4]))), np.abs(np.sin(np.radians(acts[:, 4])))
    half = np.column_stack([p.blade * s / 2 + p.half_thick * c, p.blade * c / 2 + p.half_thick * s]) + p.clear
    return (half <= np.array(shape) * CELL / 2).all(1)


def ahead(a):
    """날의 앞쪽 단위 벡터 (u, v)에 앞으로 미는 정도를 곱한 값. 날을 따라 미끄러지거나 움직이지 않으면 0."""
    yaw, move = np.radians(a[:, 4]), a[:, 2:4] - a[:, :2]
    n = np.column_stack([np.cos(yaw), -np.sin(yaw)])
    return n * ((n * move).sum(1) / np.maximum(np.linalg.norm(move, axis=1), 1e-9))[:, None]


def sweep(z, acts, p=Params()):
    """쓸기 B 개를 각각 적용. z 는 공통 지형 [u, v] 또는 행동마다 다른 [B, u, v].

    반환 (지형 [B, u, v], 밀린 최대량 mL [B]). relax 는 하지 않는다.
    """
    shape = z.shape[-2:]
    a = limit(acts, shape, p)
    a[:, :4] += np.tile(p.shift * ahead(a), 2)
    B = len(a)
    z = np.broadcast_to(z, (B, *shape))
    yaw = np.radians(a[:, 4])
    t = np.column_stack([np.sin(yaw), np.cos(yaw)])                    # 날 방향 (u, v)
    out, peak = np.empty((B, *shape)), np.empty(B)
    along_v = np.abs(t[:, 1]) >= np.abs(t[:, 0])
    for pick, (r, c) in ((along_v, (0, 1)), (~along_v, (1, 0))):       # c: 날이 걸친 칸을 하나씩 세는 축
        if pick.any():
            g = z[pick] if r == 0 else z[pick].transpose(0, 2, 1)
            q, w = _push(g, a[pick][:, [r, c]], a[pick][:, [r + 2, c + 2]], t[pick][:, [r, c]], a[pick][:, 5:7] - p.dig,
                         np.tan(np.radians(a[pick][:, 7])), p)
            out[pick] = q if r == 0 else q.transpose(0, 2, 1)
            peak[pick] = w
    return out, peak


def _push(z, start, end, t, height, slope, p):
    move = end - start
    dist = np.linalg.norm(move, axis=1)
    order = np.argsort(-dist, kind="stable")                           # 긴 것부터 두고 끝난 것은 계산에서 뺀다
    z, start, move, dist, t, height, slope = (x[order] for x in (z, start, move, dist, t, height, slope))
    sign = np.where(t[:, 1] < 0, -1.0, 1.0)
    slope, t = slope * sign, t * sign[:, None]
    B, R, W = z.shape
    d = move / np.maximum(dist, 1e-9)[:, None]
    n = np.column_stack([t[:, 1], -t[:, 0]])                           # 날의 앞쪽 (미는 쪽)
    push = (n * d).sum(1)
    n, push = n * np.where(push < 0, -1, 1)[:, None], np.abs(push)
    side = (p.slip * push * n[:, 1] + (1 - p.slip) * d[:, 1]) * STEP / CELL     # 한 걸음에 옆 칸으로 옮기는 비율
    var = 2 * p.spread * STEP * t[:, 1] ** 2 / CELL ** 2 + side ** 2    # 격자 계산이 더하는 퍼짐을 뺀 값
    right, left = (np.maximum(var + x, 0)[:, None] / 2 for x in (side, -side))
    steps = np.ceil(dist / STEP).astype(int)
    pos = (np.arange(W) + 0.5) * CELL
    out, carry, peak = z.astype(float).copy(), np.zeros((B, W)), np.zeros(B)
    row = np.zeros((B, W), int)
    b, j = np.arange(B)[:, None], np.arange(W)[None]
    for k in range(int(steps[0]) + 1):
        m = int(np.searchsorted(-steps, -k, side="right"))             # 아직 움직이는 행동 수
        f = (k / np.maximum(steps[:m], 1))[:, None]
        s = (pos - start[:m, 1:] - f * move[:m, 1:]) / t[:m, 1:]        # 날 가운데에서 잰 날 방향 거리
        i = np.clip(np.floor((start[:m, :1] + f * move[:m, :1] + s * t[:m, :1]) / CELL).astype(int), 0, R - 1)
        h = height[:m, :1] + f * (height[:m, 1:] - height[:m, :1]) + s * slope[:m, None]
        old = out[b[:m], i, j]
        total = old + carry[:m]
        f = np.clip((p.blade / 2 - np.abs(s)) * t[:m, 1:] / CELL + 0.5, 0, 1)    # 칸에서 날이 덮은 비율
        rest = np.where(f > 0, f * np.minimum(total, h) + (1 - f) * old, total)  # 날 밖으로 흐른 모래는 그 자리에 남는다
        out[b[:m], i, j], row[:m] = rest, i
        q = total - rest
        peak[:m] = np.maximum(peak[:m], q.sum(1))
        x, y = q * right[:m], q * left[:m]
        x[:, -1] = y[:, 0] = 0.0
        q -= x + y
        q[:, 1:] += x[:, :-1]
        q[:, :-1] += y[:, 1:]
        carry[:m] = q

    # 날 앞에 남은 모래를 p.moving 비탈의 쐐기로 내려놓는다
    tan = np.tan(np.radians(min(p.moving, p.repose)))
    far = (np.arange(1, 26) * CELL)[:, None, None]
    carry = np.maximum(carry, 0)                                      # 반올림으로 생긴 -1e-16 제거
    top = np.sqrt(2 * carry * CELL * t[:, 1:] * tan)
    w = np.maximum(top - far * tan, 0) + (far == CELL) * 1e-9
    w *= carry / w.sum(0)
    x, y = row + far * n[:, :1] / CELL, j + far * n[:, 1:] / CELL
    for i, j in ((0, 0), (0, 1), (1, 0), (1, 1)):                      # 둘레 네 칸에 거리 비율로 나눠 담는다
        x0, y0 = np.floor(x).astype(int) + i, np.floor(y).astype(int) + j
        part = w * (1 - np.abs(x - x0)) * (1 - np.abs(y - y0))
        cell = (b * R + np.clip(x0, 0, R - 1)) * W + np.clip(y0, 0, W - 1)
        out += np.bincount(cell.ravel(), part.ravel(), minlength=out.size).reshape(out.shape)
    back = np.argsort(order)
    return out[back], peak[back] * CELL * CELL / 1000


def step(z, act, p=Params()):
    """쓸기 한 번. 반환 (새 지형, 밀린 최대량 mL)."""
    out, peak = sweep(z, act, p)
    return relax(out[0], p, old=z), float(peak[0])


class Bed:
    """벽까지 넣은 인도. 벽보다 높은 자갈도 비탈이 버티면 그대로 있고, 벽 쪽으로 무너진 것만 벽 윗면에 얹힌다.

    벽의 바깥 모서리를 넘은 자갈은 밖으로 떨어진다. walls: 벽 윗면 높이 (u=0, u 끝, v=0, v 끝 쪽).
    """

    def __init__(self, z, walls, p=Params()):
        r = int(round(p.rim / CELL)) + 1                               # 벽 윗면과 바깥 한 칸
        self.p, self.inside = p, (slice(r, -r), slice(r, -r))
        self.floor = f = np.full(np.add(z.shape, 2 * r), -np.inf)
        f[:, :r], f[:, -r:] = walls[2], walls[3]
        f[:r], f[-r:] = np.maximum(f[:r], walls[0]), np.maximum(f[-r:], walls[1])
        f[[0, -1]] = f[:, [0, -1]] = OUT
        self.map = np.where(np.isfinite(f), f, 0.0)
        self.map[self.inside] = z

    @property
    def z(self):
        return self.map[self.inside]

    def amount(self):
        """(벽 위에 얹힌 양, 밖으로 떨어진 양) mL"""
        q = np.where(np.isfinite(self.floor), self.map - np.maximum(self.floor, OUT), 0)
        out = q[self.floor == OUT].sum()
        return (q.sum() - out) * CELL ** 2 / 1000, out * CELL ** 2 / 1000

    def push(self, act, seg=6.0, iters=40, see=None):
        """쓸기 한 번 뒤의 새 Bed. seg mm 나아갈 때마다 날 둘레의 더미를 무너뜨린다. see(bed, 날 자세): 단계마다 부른다."""
        p, r = self.p, self.inside[0].start
        a = limit(act, self.z.shape, p)[0]
        off = p.shift * ahead(a[None])[0]
        new = copy.copy(self)
        new.map = m = self.map.copy()
        yaw = np.radians(a[4])
        reach = p.blade / 2 * abs(np.sin(yaw)) + seg + 40               # 더미가 닿는 길이 방향 범위
        cut = np.linspace(0, 1, max(1, int(np.ceil(np.hypot(*(a[2:4] - a[:2])) / seg))) + 1)
        for k in zip(cut[:-1], cut[1:]):
            b = a.copy()
            b[:2], b[2:4] = (a[:2] + x * (a[2:4] - a[:2]) for x in k)
            b[5:7] = a[5] + np.array(k) * (a[6] - a[5])
            m[self.inside] = sweep(m[self.inside], b, p)[0][0]
            b[2:4] += off                                              # 자갈이 닿는 면
            w = slice(max(0, int((b[2] - reach) / CELL) + r), int((b[2] + reach) / CELL) + r + 1)
            u, v = np.ogrid[:m.shape[0], :m.shape[1]]
            du, dv = (u[w] - r + 0.5) * CELL - b[2], (v - r + 0.5) * CELL - b[3]
            front = du * np.cos(yaw) > dv * np.sin(yaw)                 # 자갈은 날을 통과하지 못한다
            near = np.abs(du * np.sin(yaw) + dv * np.cos(yaw)) <= p.blade / 2 + 1
            free = [~((front[i] != front[j]) & (near[i] | near[j])) for i, j in NEXT]
            m[w] = relax(m[w], p, iters, self.floor[w], free, self.map[w])
            if see:
                b[2:4] -= off
                see(new, b)
        new.map = relax(m, p, floor=self.floor, old=self.map)
        return new


def terrain(rng, mean=14.0, shape=SHAPE):
    """길이·폭 방향 경사와 굴곡이 섞인 지형. mean: 평균 높이."""
    from scipy.ndimage import gaussian_filter
    n = gaussian_filter(rng.normal(size=shape), rng.uniform(8, 30) / CELL)
    z = n / n.std() * rng.uniform(0.8, 2.0)
    u, v = (np.linspace(-1, 1, k) for k in shape)
    z = relax(z + rng.uniform(-3, 3) * u[:, None] + rng.uniform(-2, 2) * v[None])
    return z - z.mean() + mean
