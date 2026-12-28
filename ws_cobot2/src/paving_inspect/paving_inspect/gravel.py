"""07-2 스크래퍼로 자갈을 밀면 바닥이 어떻게 바뀌는지 계산. 로봇·ROS 없음. 길이 mm.

바닥 z[u 칸, v 칸] 은 CELL 간격의 높이 지도이고, 둘레는 벽으로 막혀 있다고 본다. 자갈의 총량은 변하지 않는다.
밀 방법을 고르기 위한 어림 계산이다. 실제 자갈과 비교하지 않았으므로 결과는 반드시 다시 찍어서 확인한다.
"""
import math

import numpy as np

CELL = 2.0
STEP = 2.0                         # 날이 한 번에 나아가는 거리 (날에 수직)
SPILL = 6.0                        # 날 양 끝에서 이만큼 바깥까지 흘러나온 자갈이 쌓인다


def blade_axes(yaw):
    """날 각도(도) → (날을 따라가는 방향, 날의 앞쪽 방향). 0 이면 날이 v 방향이고 앞이 +u, + 면 +v 끝이 +u 쪽으로 나간다."""
    a = np.radians(np.asarray(yaw, float))
    return np.stack([np.sin(a), np.cos(a)], -1), np.stack([np.cos(a), -np.sin(a)], -1)


def sweep(z, strokes, blade, gravel):
    """밀기 여러 개를 각각 따로 적용. z [u, v] 또는 [밀기 수, u, v].
    strokes: (시작 u, 시작 v, 끝 u, 끝 v, 날 각도, 날끝 높이). 반환 (밀고 난 바닥 [밀기 수, u, v], 한 번에 민 최대량 mL)."""
    s = np.atleast_2d(np.asarray(strokes, float))
    B, (R, W) = len(s), z.shape[-2:]
    z = np.broadcast_to(z, (B, R, W)).reshape(B, -1)
    t, n = blade_axes(s[:, 4])
    move = s[:, 2:4] - s[:, :2]
    fwd = (move * n).sum(1)
    n, fwd = n * np.where(fwd < 0, -1, 1)[:, None], np.abs(fwd)
    lean = (move * t).sum(1) / np.maximum(fwd, 1e-6)                  # 앞으로 1 갈 때 날이 옆으로 가는 거리
    pu, pv = (q.ravel() for q in np.meshgrid((np.arange(R) + 0.5) * CELL, (np.arange(W) + 0.5) * CELL, indexing='ij'))
    du, dv = pu[None] - s[:, :1], pv[None] - s[:, 1:2]
    ahead = du * n[:, :1] + dv * n[:, 1:]                             # 출발한 날에서 앞쪽으로 잰 거리
    along = du * t[:, :1] + dv * t[:, 1:] - ahead * lean[:, None]     # 날이 그 칸을 지날 때 날 가운데에서 잰 자리
    half = blade['length_mm'] / 2
    S = int(math.ceil(2 * (half + SPILL) / CELL))
    K = max(1, int(math.ceil(fwd.max() / STEP)))
    k, j = np.floor(ahead / STEP).astype(int), np.floor((along + S * CELL / 2) / CELL).astype(int)
    hit = (ahead >= 0) & (ahead <= fwd[:, None]) & (j >= 0) & (j < S)
    k = np.minimum(k, K - 1)
    on = np.abs((np.arange(S) + 0.5) * CELL - S * CELL / 2) <= half   # 날이 있는 칸. 나머지는 날 끝 바깥
    cut = (s[:, 5] - gravel['dig_mm'])[:, None]
    blade_cell = hit & on[np.clip(j, 0, S - 1)]
    key = (np.arange(B)[:, None] * K + k) * S + j

    def add(mask, value):
        return np.bincount(key[mask], value[mask], B * K * S).reshape(B, K, S)
    over, room = np.maximum(z - cut, 0), np.maximum(cut - z, 0)
    X, P, N = add(blade_cell, over), add(blade_cell, room), add(hit & ~blade_cell, np.ones_like(z))
    fill, spill = np.zeros((B, K, S)), np.zeros((B, K, S))
    carry, peak = np.zeros((B, S)), np.zeros(B)
    shift = np.clip(-gravel['slip'] * lean * STEP / CELL, -1, 1)[:, None]      # 비스듬한 날을 따라 옆으로 흐름
    right, left = np.maximum(shift, 0), np.maximum(-shift, 0)
    for i in range(K):
        carry = carry + X[:, i]
        peak = np.maximum(peak, carry.sum(1))
        use = np.minimum(carry, P[:, i])
        fill[:, i] = np.divide(use, P[:, i], out=np.zeros_like(use), where=P[:, i] > 0)
        carry = carry - use
        drop = np.where(N[:, i] > 0, carry, 0) * ~on                  # 날 끝을 벗어난 자갈은 그 자리에 남는다
        spill[:, i] = np.divide(drop, N[:, i], out=np.zeros_like(drop), where=N[:, i] > 0)
        carry = carry - drop
        r, l = carry * right, carry * left
        r[:, -1] = l[:, 0] = 0
        new = carry - r - l
        new[:, 1:] += r[:, :-1]
        new[:, :-1] += l[:, 1:]
        carry = np.where((i < fwd / STEP)[:, None], new, carry)
    flat = np.where(hit, key, 0)
    out = np.where(blade_cell, np.minimum(z, cut) + fill.reshape(-1)[flat] * room, z + np.where(hit, spill.reshape(-1)[flat], 0))
    # 날 앞에 남은 더미를 내려놓는다. 벽에 막히면 벽 앞 칸에 쌓인다
    tip = s[:, None, 2:4] + ((np.arange(S) + 0.5) * CELL - S * CELL / 2)[None, :, None] * t[:, None]
    for far in (1.0, 3.0, 5.0):
        q = tip + far * n[:, None]
        cell = np.clip((q[..., 0] / CELL).astype(int), 0, R - 1) * W + np.clip((q[..., 1] / CELL).astype(int), 0, W - 1)
        out = out + np.bincount((np.arange(B)[:, None] * R * W + cell).ravel(), (carry / 3).ravel(), B * R * W).reshape(B, -1)
    return out.reshape(B, R, W), peak * CELL * CELL / 1000


def relax(z, repose_deg, iters=30):
    """안식각보다 가파른 곳을 무너뜨린다. z [..., u, v]. 총량은 그대로."""
    z, limit = z.copy(), math.tan(math.radians(repose_deg)) * CELL
    for _ in range(iters):
        worst = 0.0
        for axis in (-2, -1):
            d = np.diff(z, axis=axis)
            q = np.sign(d) * np.maximum(np.abs(d) - limit, 0) / 4
            worst = max(worst, float(np.abs(q).max()))
            pad = [(0, 0)] * z.ndim
            pad[axis] = (1, 1)
            z += np.diff(np.pad(q, pad), axis=axis)
        if worst < 0.02:
            break
    return z
