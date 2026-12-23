"""인도(벽으로 둘러싸인 자갈 바닥)의 안쪽 경계를 깊이로 찾고 블록 자리를 계산한다 (ROS 의존 없음, mm).

자갈과 노란 벽은 색이 비슷하므로 색 대신 벽이 자갈보다 높은 것을 이용한다.
rough = (x0, x1, y0, y1): 안쪽 경계의 대략 위치. ±SEARCH mm 안에서 실제 경계를 찾는다.
"""
import numpy as np

UPPER = (355.0, 659.0, 115.0, 194.0)    # 위쪽 인도 (1차 실측 벽 354.6 / 659.4 / 193.96, -Y 쪽은 카메라 측정)
SEARCH = 12
BLOCK_L, BLOCK_W, GAP = 75.0, 24.0, 0.7
# 로봇 쪽 벽부터의 순서. V: 세로 1장, HHH: 가로 3장
# 끝줄은 항상 가로 (세로로 끝나면 팔이 다 펴짐)
PATTERNS = {"B": "VVVHHHVVVHHH", "D": "HHHVVVVVVHHH"}


def points_in_base(depth, K, T):
    v, u = np.nonzero(depth > 0)
    z = depth[v, u].astype(float)
    cam = np.stack([(u - K[0, 2]) * z / K[0, 0], (v - K[1, 2]) * z / K[1, 1], z])
    return (T[:3, :3] @ cam).T + T[:3, 3]


def height_map(P, area):
    """1 mm 격자의 평균 높이. [x 번호, y 번호], 빈 칸은 nan."""
    x0, x1, y0, y1 = area
    nx, ny = int(x1 - x0), int(y1 - y0)
    i, j = np.floor(P[:, 0] - x0).astype(int), np.floor(P[:, 1] - y0).astype(int)
    ok = (i >= 0) & (i < nx) & (j >= 0) & (j < ny)
    k = i[ok] * ny + j[ok]
    n = np.bincount(k, minlength=nx * ny)
    s = np.bincount(k, P[ok, 2], minlength=nx * ny)
    return np.where(n > 0, s / np.maximum(n, 1), np.nan).reshape(nx, ny)


def _line(t, e):
    """이상치를 빼며 e = a + b*(t-평균) 를 맞춤. 반환 (가운데 값, 기울기, 남은 흔들림, 사용 비율)."""
    keep = np.ones(len(t), bool)
    for _ in range(5):
        b, a = np.polyfit(t[keep] - t.mean(), e[keep], 1)
        r = e - (a + b * (t - t.mean()))
        s = max(1.5, 2.5 * 1.4826 * np.median(np.abs(r[keep])))
        keep = np.abs(r) < s
    return float(a), float(b), float(r[keep].std()), float(keep.mean())


def find_bed(P, rough=UPPER, min_step=3.0):
    """안쪽 경계 4개. 못 찾으면 ValueError. 경계 값은 각 변의 가운데에서 잰 BASE 좌표."""
    x0, x1, y0, y1 = rough
    m = SEARCH + 6
    H = height_map(P, (x0 - m, x1 + m, y0 - m, y1 + m))
    out = {}
    for name, axis, sign, pos in (("x0", 0, 1, x0), ("x1", 0, -1, x1), ("y0", 1, 1, y0), ("y1", 1, -1, y1)):
        A = H if axis == 0 else H.T                         # A[경계를 가로지르는 방향, 변을 따라가는 방향]
        A = A if sign > 0 else A[::-1]                      # 바깥(벽) -> 안쪽(자갈)
        prof = A[:2 * m]
        n = prof.shape[1]
        t, e, steps = [], [], []
        for c in range(m + 12, n - m - 12, 4):              # 모서리 근처 제외
            p = np.nanmedian(prof[:, c - 4:c + 5], axis=1)
            if np.isnan(p).any():
                continue
            wall, floor = np.median(p[:5]), np.median(p[-6:])
            if name in ("x0", "x1", "y0"):                  # 벽 폭이 좁거나 바깥이 낮은 변: 가장 높은 곳이 벽
                wall = np.sort(p[:m + 4])[-4]
            if wall - floor < min_step:
                continue
            top = int(np.argmax(p[:m + 6] > wall - 1.0))
            below = np.nonzero(p[top:] < (wall + floor) / 2)[0]
            if not len(below) or below[0] == 0:
                continue
            k = top + below[0]
            mid = (wall + floor) / 2
            frac = (p[k - 1] - mid) / max(p[k - 1] - p[k], 1e-6)
            t.append(c)
            e.append(k - 0.5 + frac)
            steps.append(wall - floor)
        total = len(range(m + 12, n - m - 12, 4))
        if len(t) < max(5, 0.5 * total):
            raise ValueError(f"{name} 경계를 못 찾음 ({len(t)}/{total})")
        a, b, s, used = _line(np.array(t, float), np.array(e))
        if used < 0.6 or s > 3.5:
            raise ValueError(f"{name} 경계가 고르지 않음 (사용 {used:.0%}, 흔들림 {s:.1f} mm)")
        out[name] = (pos - m + a) if sign > 0 else (pos + m - a)
        out[name + "_tilt"] = float(np.degrees(np.arctan(b * sign)))
        out[name + "_std"] = s
        out[name + "_step"] = float(np.median(steps))       # 벽 윗면 - 자갈 [mm]
    # 긴 변 두 개의 기울기로 인도가 BASE X 와 틀어진 각도를 구함
    yaw = (out["y0_tilt"], out["y1_tilt"])
    if abs(yaw[0] - yaw[1]) > 1.0:
        raise ValueError(f"위·아래 벽이 나란하지 않음 ({yaw[0]:.1f}°, {yaw[1]:.1f}°)")
    out["yaw"] = sum(yaw) / 2
    return out


def layout(bed, pattern=PATTERNS["B"]):
    """x0(로봇 쪽)·y1(+Y) 벽부터 채운 블록 자리 (인도가 틀어진 각도만큼 함께 돌림). V: 긴 변이 Y, H: 긴 변이 X 로 Y 방향 3장."""
    x, y1, y0 = bed["x0"] + GAP, bed["y1"], bed["y0"]
    out, i = [], 0
    while i < len(pattern):
        if pattern[i] == "V":
            out.append({"x": x + BLOCK_W / 2, "y": (y0 + y1) / 2, "angle": 90.0})
            x, i = x + BLOCK_W + GAP, i + 1
        elif pattern[i:i + 3] == "HHH":
            for k in range(3):
                out.append({"x": x + BLOCK_L / 2, "y": y1 - GAP - BLOCK_W / 2 - k * (BLOCK_W + GAP), "angle": 0.0})
            x, i = x + BLOCK_L + GAP, i + 3
        else:
            raise ValueError("pattern 은 V 와 HHH 의 조합")
    if x - GAP > bed["x1"]:
        raise ValueError(f"X 방향 길이 부족: {x - GAP - bed['x1']:.1f} mm")
    if y1 - 3 * (BLOCK_W + GAP) < y0:
        raise ValueError("Y 방향 폭 부족")
    yaw = bed.get("yaw", 0.0)
    c, s = np.cos(np.radians(yaw)), np.sin(np.radians(yaw))
    cx, cy = (bed["x0"] + bed["x1"]) / 2, (y0 + y1) / 2
    for b in out:
        dx, dy = b["x"] - cx, b["y"] - cy
        b.update(x=cx + c * dx - s * dy, y=cy + s * dx + c * dy, angle=b["angle"] + yaw)
    return out
