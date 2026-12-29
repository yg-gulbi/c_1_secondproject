"""기운 세로 블록의 모양을 높이 지도에서 맞춘다 (12-29 사용자 "솟아 있으면 오히려 뺄 수 있는 것 아니냐"). ROS 없음. 길이 mm.

손가락은 블록의 양 끝 면(인도 폭 방향)을 문다. 블록이 긴 변을 축으로 돌아간 것이면 그 면은 그대로 서 있어 잡을 수 있다.
높이가 폭 방향으로 고르고 단면이 24.5 x 15 네모와 맞을 때만 블록으로 본다. 손이나 다른 물건, 다른 쪽으로 누운 블록은 None.
"""
import math

import numpy as np

MISS, UNEVEN = 1.6, 2.5         # 단면이 네모와 어긋난 정도 (중앙값), 폭 방향으로 높이가 고르지 않은 정도의 한계
LEAN = (8.0, 45.0)              # 이보다 덜 기울면 평평한 블록으로 재고, 더 기울면 놓을 때 눕지 않을 수 있음 (도)

BESIDE = 5.0                    # 블록 양옆(3~9 mm 밖)은 이웃 윗면보다 이만큼 넘게 높으면 안 됨 (더 넓은 물건이 덮은 것)


def section(du, deg, w, t):
    """deg 만큼 기운 네모 단면(폭 w, 두께 t)의 가운데에서 윗면까지의 높이. 네모 밖은 nan. +deg: +u 쪽이 높음."""
    a = math.radians(deg)
    c, s = math.cos(a), math.sin(a)
    p = np.array([[x * c - y * s, x * s + y * c] for x, y in ((-w / 2, -t / 2), (w / 2, -t / 2), (w / 2, t / 2), (-w / 2, t / 2))])
    out = np.full(len(du), -np.inf)
    for (x0, y0), (x1, y1) in zip(p, np.roll(p, -1, 0)):
        lo, hi = min(x0, x1), max(x0, x1)
        if hi - lo > 1e-6:
            m = (du >= lo) & (du <= hi)
            out[m] = np.maximum(out[m], y0 + (y1 - y0) * (du[m] - x0) / (x1 - x0))
    return np.where(np.isfinite(out), out, np.nan)


def bottom(deg, w, t):
    """가운데에서 가장 낮은 모서리까지 (음수)."""
    a = math.radians(abs(deg))
    return -(w / 2 * math.sin(a) + t / 2 * math.cos(a))


def lean(z, u0, w, t):
    """z: 칸 둘레의 1 mm 격자 높이 (줄: u, 칸: 블록 가운데쪽 v). u0: 첫 줄의 u. 반환 {deg, u, mid, low, top, miss} 또는 None.
    u: 블록 가운데, mid: 가운데 높이, low: 가장 낮은 모서리 높이, top: 가운데 위의 윗면 높이."""
    ok = np.isfinite(z).mean(1) > 0.6
    if ok.sum() < 20:
        return None
    line = np.full(len(z), np.nan)
    line[ok] = np.nanmedian(z[ok], 1)
    us, best = u0 + 0.5 + np.arange(len(z)), None
    peak = us[int(np.nanargmax(line))]
    for deg in [s * a for a in np.arange(LEAN[0], LEAN[1] + 0.1, 1.5) for s in (-1, 1)]:
        for u in np.arange(peak - 14, peak + 14.1, 1.0):
            h = section(us - u, deg, w, t)
            m = np.isfinite(h) & np.isfinite(line)
            if m.sum() < 0.85 * np.isfinite(h).sum() or m.sum() < 15:
                continue
            e = line[m] - h[m]
            mid = float(np.median(e))
            miss = float(np.abs(e - mid).mean())
            if best is None or miss < best[0]:
                best = miss, float(deg), float(u), mid
    if best is None or best[0] > MISS:
        return None
    miss, deg, u, mid = best
    h = us[np.isfinite(section(us - u, deg, w, t))]
    for beside in (line[(us > h[-1] + 3) & (us < h[-1] + 9)], line[(us < h[0] - 3) & (us > h[0] - 9)]):
        if np.isfinite(beside).any() and np.nanmedian(beside) > BESIDE:
            return None
    inside = np.abs(us - u) < w / 2 * math.cos(math.radians(deg)) - 2
    if float(np.nanmedian(np.nanpercentile(z[inside & ok], 85, axis=1) - np.nanpercentile(z[inside & ok], 15, axis=1))) > UNEVEN:
        return None
    return {'deg': round(deg, 1), 'u': u, 'mid': mid, 'low': mid + bottom(deg, w, t), 'top': mid + t / 2 / math.cos(math.radians(deg)), 'miss': round(miss, 2)}
