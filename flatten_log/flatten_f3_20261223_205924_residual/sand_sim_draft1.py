"""높이 지도 위의 모래 쓸기 시뮬레이션 (ROS 의존 없음).

지형 z[u 칸, v 칸] 은 mm. 쓸기 행동은 (시작 u, 시작 v, 끝 u, 끝 v, yaw, 시작 높이, 끝 높이, tilt), mm 와 도.
yaw: 0 이면 날이 폭(v) 방향, 90 이면 길이(u) 방향. +v 쪽 끝이 +u 로 나가는 쪽이 +.
tilt: 날의 +v 쪽 끝(yaw 90 이면 +u 쪽 끝)이 올라간 각도.
"""
from dataclasses import dataclass

import numpy as np

CELL = 2.0
SHAPE = (152, 40)                # 304 x 80 mm
STEP = 1.25                      # 날이 한 번에 나아가는 거리. 한 칸을 건너뛰지 않으려면 1.41 이하


@dataclass(frozen=True)
class Params:                    # 실제 모래로 재지 않은 임시값
    blade: float = 75.0
    half_thick: float = 2.5
    clear: float = 1.0           # 날과 벽 사이 최소 간격
    repose: float = 32.0         # 안식각 (도)
    slip: float = 0.5            # 비스듬한 날을 따라 옆으로 흐르는 비율 (1 = 마찰 없음)
    spread: float = 0.8          # 날 앞의 모래가 날을 따라 퍼지는 정도 (mm^2 / 나아간 mm)
    dig: float = 0.0             # 날이 제 높이보다 더 깊이 끌어내는 양
    rim: float = 16.0            # 벽 윗면 폭 (벽돌 한 줄)


def relax(z, p=Params(), iters=300):
    """안식각보다 가파른 곳을 무너뜨린다. 총량 유지."""
    z = z.copy()
    limit = np.tan(np.radians(p.repose)) * CELL
    for _ in range(iters):
        worst = 0.0
        for ax in (0, 1):
            d = np.diff(z, axis=ax)
            over = np.sign(d) * np.maximum(np.abs(d) - limit, 0) / 4
            worst = max(worst, float(np.abs(over).max()))
            pad = [(0, 0), (0, 0)]
            pad[ax] = (0, 1)
            z += np.pad(over, pad)
            pad[ax] = (1, 0)
            z -= np.pad(over, pad)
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


def sweep(z, acts, p=Params()):
    """쓸기 B 개를 각각 적용. z 는 공통 지형 [u, v] 또는 행동마다 다른 [B, u, v].

    반환 (지형 [B, u, v], 밀린 최대량 mL [B]). relax 는 하지 않는다.
    """
    shape = z.shape[-2:]
    a = limit(acts, shape, p)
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

    # 날 앞에 남은 모래를 안식각 쐐기로 내려놓는다
    tan = np.tan(np.radians(p.repose))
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
    return relax(out[0], p), float(peak[0])


def settle(z, walls, pose=None, rim=None, p=Params(), iters=300):
    """벽 윗면까지 넣어 안식각으로 무너뜨린다. z [B, u, v].

    벽보다 높아도 비탈이 버티는 가운데 모래는 그대로 있다. 벽 쪽으로 무너진 모래는 벽 윗면에 얹히고,
    벽의 바깥 모서리를 넘은 것만 밖으로 떨어진다. walls: 벽 윗면 높이 (u=0, u 끝, v=0, v 끝 쪽).
    pose [B, 3]: 날의 (u, v, yaw). 주면 모래가 날을 통과하지 못한다. rim: 앞 계산에서 벽 위에 얹힌 두께.
    반환 (지형, rim, 밖으로 떨어진 양 mL [B]).
    """
    B, U, V = z.shape
    r = int(round(p.rim / CELL))
    base = np.full((U + 2 * r, V + 2 * r), -np.inf)
    base[:, :r], base[:, -r:] = walls[2], walls[3]
    base[:r], base[-r:] = np.maximum(base[:r], walls[0]), np.maximum(base[-r:], walls[1])
    top = np.isfinite(base)
    g = np.where(top, base, 0.0) + (np.zeros((B, 1, 1)) if rim is None else rim)
    g[:, r:-r, r:-r] = z
    free = None
    if pose is not None:
        u, v = np.meshgrid(*((np.arange(-r, n + r) + 0.5) * CELL for n in (U, V)), indexing="ij")
        yaw = np.radians(pose[:, 2])[:, None, None]
        du, dv = u - pose[:, 0, None, None], v - pose[:, 1, None, None]
        side = du * np.cos(yaw) - dv * np.sin(yaw) > 0
        near = np.abs(du * np.sin(yaw) + dv * np.cos(yaw)) <= p.blade / 2 + 1
        free = [~((side[:, 1:] != side[:, :-1]) & (near[:, 1:] | near[:, :-1])),
                ~((side[..., 1:] != side[..., :-1]) & (near[..., 1:] | near[..., :-1]))]
    steep = np.tan(np.radians(p.repose)) * CELL
    lost = np.zeros(B)
    for _ in range(iters):
        worst = 0.0
        for k, (a, b) in enumerate(((np.s_[:, :-1], np.s_[:, 1:]), (np.s_[..., :-1], np.s_[..., 1:]))):
            d = g[b] - g[a]
            f = np.maximum(np.abs(d) - steep, 0) / 4
            f = np.minimum(f, np.where(d > 0, (g - base)[b], (g - base)[a]) / 4)     # 벽 자체는 무너지지 않는다
            f = np.copysign(f if free is None else f * free[k], d)
            worst = max(worst, float(np.abs(f).max()))
            g[a] += f
            g[b] -= f
        for e in (np.s_[:, 0], np.s_[:, -1], np.s_[..., 0], np.s_[..., -1]):          # 바깥 모서리
            wall = base[e[1:]] if len(e) == 2 and e[0] == slice(None) else base[..., e[-1]]
            q = g[e] - wall
            lost += q.sum(1)
            g[e] -= q
        if worst < 0.01:
            break
    out = np.where(top, g - np.where(top, base, 0.0), 0.0)
    return g[:, r:-r, r:-r].copy(), out, lost * CELL * CELL / 1000


def push(z, acts, walls, p=Params(), seg=6.0):
    """쓸기를 seg mm 씩 나눠 가며 날 앞의 더미를 매번 무너뜨린다. sweep 보다 느리지만 더미가 옆과 벽 위로 흐르는 것을 따라간다.

    반환 (지형 [B, u, v], 벽 위에 남은 양 mL [B], 밖으로 떨어진 양 mL [B]).
    """
    a = limit(acts, z.shape[-2:], p)
    z = np.broadcast_to(z, (len(a), *z.shape[-2:]))
    move = a[:, 2:4] - a[:, :2]
    n = max(1, int(np.ceil(np.linalg.norm(move, axis=1).max() / seg)))
    rim, lost = None, np.zeros(len(a))
    for k in range(n):
        b = a.copy()
        b[:, :2], b[:, 2:4] = a[:, :2] + k / n * move, a[:, :2] + (k + 1) / n * move
        b[:, 5:7] = a[:, 5:6] + np.array([k, k + 1]) / n * (a[:, 6:7] - a[:, 5:6])
        z, rim, out = settle(sweep(z, b, p)[0], walls, b[:, 2:5], rim, p, iters=60)
        lost += out
    z, rim, out = settle(z, walls, None, rim, p)
    return z, rim.sum((1, 2)) * CELL * CELL / 1000, lost + out


def terrain(rng, target=14.0, shape=SHAPE):
    """길이·폭 방향 경사와 굴곡이 섞인 지형. 평균은 target."""
    from scipy.ndimage import gaussian_filter
    n = gaussian_filter(rng.normal(size=shape), rng.uniform(8, 30) / CELL)
    z = n / n.std() * rng.uniform(0.8, 2.0)
    u, v = (np.linspace(-1, 1, k) for k in shape)
    z = relax(z + rng.uniform(-3, 3) * u[:, None] + rng.uniform(-2, 2) * v[None])
    return z - z.mean() + target
