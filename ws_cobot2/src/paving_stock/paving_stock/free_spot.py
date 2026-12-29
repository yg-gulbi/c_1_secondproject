"""적재대 사진에서 블록을 잠깐 내려놓을 빈 곳을 찾음 (판 위와 그 둘레). ROS 없음. 길이 mm, 자리는 BASE.

12-28 사용자: 꺼낸 블록은 도로보다 판의 빈 곳에. 더미를 늘 같은 곳에 쌓는다는 보장이 없으니 그때그때 사진으로 찾음.
블록 자리가 평평하고, 손가락이 내려갈 틈이 있고, 그리퍼 몸통이 옆 더미에 닿지 않는 자리만 고름. 안 보이는 곳은 비었다고 보지 않음.
"""
import numpy as np

from paving_stock.stock_depth import RACK_BASE_Z, points_in_base

X, Y, R = (120.0, 420.0), (-120.0, 320.0), 2.0      # 높이 지도 범위와 한 칸
CENTER_X = (200.0, 330.0)       # 놓는 자리의 X. 이보다 가까우면 로봇 몸에 가까움
SURFACE = (3.0, 22.0)           # 놓을 바닥의 높이 (사진 값). 판 14~18, 책상 8~10. 보라 버림판 27 은 아님
FLAT, FINGER_UP = 3.5, 6.0      # 블록 자리의 고르기, 손가락 자리에 있어도 되는 높이
DARK = 90                       # LAB L 이 이보다 어두우면 검은 판


# 도로 (두 인도 사이). 판에 자리가 없을 때. 높이는 12-28 실물 사진에서 21~27
ROAD = {"span": ((380.0, 700.0), (-75.0, 105.0)), "center": ((430.0, 650.0), (-20.0, 50.0)), "surface": (16.0, 30.0)}


def height_map(P, valid, span=(X, Y)):
    """2 mm 칸마다 가장 높은 점. 안 보이면 nan."""
    import cv2
    X, Y = span
    n, m = int((X[1] - X[0]) / R), int((Y[1] - Y[0]) / R)
    i, j = np.floor((P[..., 0] - X[0]) / R), np.floor((P[..., 1] - Y[0]) / R)
    ok = valid & (i >= 0) & (i < n) & (j >= 0) & (j < m)
    h = np.full((n, m), -99.0, np.float32)
    np.maximum.at(h, (i[ok].astype(int), j[ok].astype(int)), P[..., 2][ok].astype(np.float32))
    c = cv2.morphologyEx(h, cv2.MORPH_CLOSE, np.ones((3, 3)))      # 점 사이 한 칸 빈 것만 메움
    h = np.where(h < -50, c, h)
    return np.where(h < -50, np.nan, h)


def _share(mask, boxes, deg):
    """칸마다, 그곳을 가운데로 deg 만큼 돌린 창들 안의 mask 비율. boxes: (u0, u1, w0, w1) 들."""
    import cv2
    r = int(np.ceil(max(np.hypot(max(abs(a), abs(b)), max(abs(c), abs(d))) for a, b, c, d in boxes) / R)) + 1
    p, q = np.mgrid[-r:r + 1, -r:r + 1] * R
    t = np.radians(deg)
    u, w = p * np.cos(t) + q * np.sin(t), -p * np.sin(t) + q * np.cos(t)
    k = np.zeros(p.shape, np.float32)
    for a, b, c, d in boxes:
        k[(u >= a) & (u <= b) & (w >= c) & (w <= d)] = 1
    return cv2.filter2D(mask.astype(np.float32), -1, k / k.sum(), borderType=cv2.BORDER_CONSTANT)


def find_free(bgr, depth, K, T, size, stack, open_mm, finger, body=(70.0, 90.0), tall=40.0, margin=4.0,
              span=(X, Y), center=(CENTER_X, None), surface=SURFACE, again=False, keep=()):
    """놓을 자리 하나 {x, y, angle, z (놓을 바닥의 실제 높이 짐작), on_plate} 또는 None.
    size: (손가락이 벌어지는 방향의 직각 u, 벌어지는 방향 w) 크기. angle = u 방향.
    stack: 더미 가운데 (x, y) 와 각도. 가까운 자리, 덜 돌리는 자리를 고름. finger: (반폭, 두께).
    again: 놓은 것을 90도 돌려 한 장씩 다시 집을 것 -> 그때의 손 몸통 자리도 비어 있어야 함. span, center, surface: 찾는 곳 (ROAD 를 풀어 넣으면 도로).
    keep: 비워 둘 네모들 (x, y, 각도, (u0, u1, w0, w1)). 앞서 놓은 블록을 다시 집을 손가락 자리.
    body: 그리퍼 몸통의 반폭 (u, w), tall: 바닥에서 이보다 높은 것은 몸통에 걸림 (repair_lift.yaml place 와 같은 값)."""
    import cv2
    P, valid = points_in_base(depth, K, T), depth > 0
    X, Y = span
    h = height_map(P, valid, span)
    seen, hz = np.isfinite(h), np.nan_to_num(h, nan=0.0)
    gx, gy = np.meshgrid(X[0] + R * (np.arange(h.shape[0]) + 0.5), Y[0] + R * (np.arange(h.shape[1]) + 0.5), indexing="ij")
    (su, sw), (fu, ft) = size, finger
    block = [(-su / 2 - margin, su / 2 + margin, -sw / 2 - margin, sw / 2 + margin)]
    end = open_mm / 2 + ft + margin
    tips = [(-fu - margin, fu + margin, sw / 2, end), (-fu - margin, fu + margin, -end, -sw / 2)]
    if again:
        body = (max(body), max(body))
    hull = [(-body[0], body[0], -body[1], body[1])]
    inside = (gx > center[0][0]) & (gx < center[0][1])
    if center[1]:
        inside &= (gy > center[1][0]) & (gy < center[1][1])
    level = seen & (hz > surface[0]) & (hz < surface[1])
    lane = np.zeros(h.shape, bool)
    for kx, ky, deg, (u0, u1, w0, w1) in keep:
        t = np.radians(deg)
        u, w = (gx - kx) * np.cos(t) + (gy - ky) * np.sin(t), -(gx - kx) * np.sin(t) + (gy - ky) * np.cos(t)
        lane |= (u >= u0) & (u <= u1) & (w >= w0) & (w <= w1)
    best = None
    for turn in range(-90, 90, 10):
        a = stack[2] + turn
        n = np.maximum(_share(level, block, a), 1e-6)
        mean = _share(np.where(level, hz, 0), block, a) / n
        rough = np.sqrt(np.maximum(_share(np.where(level, hz ** 2, 0), block, a) / n - mean ** 2, 0))
        good = (n > 0.97) & (rough < FLAT / 2) & inside & (_share(seen, tips, a) > 0.85)
        if keep:
            good &= _share(lane, block, a) < 1e-4
        if not good.any():
            continue
        for z in np.arange(surface[0] + 1, surface[1], 2.0):              # 바닥 높이별로 물건 자리를 나눔
            g = good & (abs(mean - z) <= 1.0)
            if not g.any():
                continue
            up = seen & (hz > z + FLAT + 1)                              # 블록 자리는 튀는 것 없이
            g &= (_share(up, block, a) < 0.01) & (_share(seen & (hz > z + FINGER_UP), tips, a) < 0.01) & (_share(seen & (hz > z + tall), hull, a) < 1e-4)
            if not g.any():
                continue
            cost = np.where(g, np.hypot(gx - stack[0], gy - stack[1]) + 0.3 * abs(turn), np.inf)
            i = np.unravel_index(int(np.argmin(cost)), cost.shape)
            if best is None or cost[i] < best[0]:
                best = (cost[i], float(gx[i]), float(gy[i]), a % 180.0, float(mean[i]))
    if best is None:
        return None
    _, x, y, a, z = best
    if surface != SURFACE:                                      # 도로도 검은색이라 색으로 판인지 가르지 않음
        return {"x": x, "y": y, "angle": a, "z": z, "on_plate": False}
    L = cv2.cvtColor(bgr, cv2.COLOR_BGR2LAB)[..., 0]
    dark = float(np.median(L[valid & (np.hypot(P[..., 0] - x, P[..., 1] - y) < 20)])) < DARK
    return {"x": x, "y": y, "angle": a, "z": RACK_BASE_Z if dark else z, "on_plate": dark}      # 검은 판은 깊이가 3~6 높게 나와 아는 값을 씀
