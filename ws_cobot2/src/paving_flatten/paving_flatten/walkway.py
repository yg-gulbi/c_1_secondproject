"""색 영상 한 장에서 벽 블록의 돌기를 찾아 인도의 자리를 정한다 (mm, 도, ROS 의존 없음).

노란 벽은 자갈과 색이 비슷하고, 벽 옆에 자갈이 높으면 깊이로도 벽 끝이 흐려진다. 돌기는 벽에만 있고 간격이 일정하다.
"""
from dataclasses import replace

import cv2
import numpy as np
from scipy.optimize import least_squares

PITCH = 16.0                     # 돌기 간격
WALL = 7.9                       # 돌기 중심에서 벽의 안쪽 면까지
STUD, HOLE = 4.7, 3.2            # 돌기 바깥 반지름, 윗면 구멍의 반지름
TOP = 33.0                       # 돌기 윗면의 높이 (카메라 높이)
PAD, RES = 26, 4                 # 위에서 본 그림에 넣는 인도 둘레 (mm), 1 mm 를 나누는 칸
REACH = 7.0                      # 알고 있는 자리에서 이만큼까지 찾는다. 돌기 간격의 절반(8)을 넘으면 옆 돌기와 헷갈린다
TURN, SCALE = 0.5, 0.003         # 알고 있는 각도 (도)와 크기가 틀릴 만한 정도
FEW, LONG, ROUGH = 7, 64.0, 0.8  # 돌기가 이보다 적거나, 보이는 줄이 이보다 짧거나, 맞춘 뒤에도 이보다 어긋나면 (mm) 쓰지 않는다
CLOSE = 0.4                      # 벽 하나의 돌기가 모자랄 때는 이만큼까지만 어긋나도 된다 (mm)


def matched(want, got, miss):
    """벽마다 보여야 할 돌기 want 와 맞은 돌기 got (-Y, +Y, 로봇, 먼 쪽) 로 이 자리를 믿을 수 있는지. 3개 이상 보여야 할 벽은 60 % 가 맞아야 한다.

    벽 하나만 모자라면, 그 벽도 2개는 맞고 나머지 벽(옆벽과 끝 벽이 하나씩은 있어야 함)이 80 % 넘게 맞고 어긋남이 CLOSE 이하일 때 믿는다.
    2026-12-29 실기에서 +Y 노란 벽이 빛에 번져 4개 중 2개만 맞아 같은 자리의 쓸기가 모두 취소됐다. 저장된 사진 408장으로 확인했다.
    """
    wide = want >= 3
    weak = wide & (got < 0.6 * want)
    rest = wide & ~weak
    return not weak.any() or bool(weak.sum() == 1 and got[weak][0] >= 2 and rest[:2].any() and rest[2:].any()
                                  and (got[rest] >= 0.8 * want[rest]).all() and miss <= CLOSE)


class Few(ValueError):
    """벽 돌기가 모자라 자리를 맞출 수 없다."""


def studs(area):
    """벽 네 개에서 인도에 가장 가까운 돌기 줄. 인도 가운데에서 잰 (u, v)."""
    a, b = np.round((np.array([area.length, area.width]) / 2 + WALL) / PITCH) * PITCH
    u, v = np.arange(-a, a + 1, PITCH), np.arange(-b + PITCH, b, PITCH)
    return np.array([(x, y) for x in u for y in (-b, b)] + [(x, y) for x in (-a, a) for y in v])


def inside(area):
    """안쪽 벽면까지의 거리 (인도 가운데에서 길이 방향, 폭 방향). 도면이 아니라 보이는 돌기로 정한다."""
    return studs(area).max(0) - WALL


def above(image, K, T, area, z, hide=None):
    """높이 z 인 평면을 위에서 본 그림과, 영상 안에 있고 hide (왼쪽, 위, 오른쪽 화소: 쥔 스크래퍼가 가리는 곳. 아래는 끝까지) 밖에 있는 칸."""
    u, v = np.meshgrid(np.arange(-PAD, area.length + PAD, 1 / RES), np.arange(-PAD, area.width + PAD, 1 / RES))
    p = np.column_stack([area.to_base(np.column_stack([u.ravel(), v.ravel()])), np.full(u.size, z)])
    q = (p - T[:3, 3]) @ T[:3, :3] @ K.T
    x, y = ((q[:, i] / q[:, 2]).reshape(u.shape).astype(np.float32) for i in (0, 1))
    h, w = image.shape[:2]
    seen = (x > 3) & (x < w - 4) & (y > 3) & (y < h - 4)
    if hide is not None:
        seen &= ~((x > hide[0]) & (y > hide[1]) & (x < hide[2]))
    return cv2.remap(image, x, y, cv2.INTER_CUBIC), seen


def votes(gray, seen):
    """돌기 둘레의 밝기 변화가 한 점으로 모이는 정도. 돌기 중심에서 가장 크다."""
    g = cv2.GaussianBlur(gray.astype(np.float32), (0, 0), 1.2)
    gx, gy = cv2.Sobel(g, cv2.CV_32F, 1, 0), cv2.Sobel(g, cv2.CV_32F, 0, 1)
    m = np.hypot(gx, gy)
    y, x = np.where(seen & (m > np.percentile(m[seen], 60)))
    m, gx, gy = m[y, x], gx[y, x], gy[y, x]
    w, (rows, cols), out = np.minimum(m, np.percentile(m, 92)), g.shape, 0
    for r in np.add.outer((STUD, HOLE), np.arange(-0.25, 0.26, 0.1)).ravel() * RES:
        for s in (r, -r):
            i, j = np.rint(y + s * gy / m).astype(int), np.rint(x + s * gx / m).astype(int)
            ok = (i >= 0) & (j >= 0) & (i < rows) & (j < cols)
            out = out + np.bincount(i[ok] * cols + j[ok], w[ok], rows * cols)
    return cv2.GaussianBlur(out.reshape(rows, cols).astype(np.float32), (0, 0), 2.0)


def peak(a):
    """가장 큰 칸의 자리를 칸보다 잘게 (행, 열)."""
    i, j = np.unravel_index(a.argmax(), a.shape)
    if not (0 < i < a.shape[0] - 1 and 0 < j < a.shape[1] - 1):
        return None
    fit = lambda p, q, r: (r - p) / (2 * (2 * q - p - r) + 1e-9)
    return i + fit(a[i - 1, j], a[i, j], a[i + 1, j]), j + fit(a[i, j - 1], a[i, j], a[i, j + 1])


def find(image, K, T, area, reach=REACH, top=TOP, hide=None):
    """area 근처에서 인도를 다시 찾는다. 반환 (구역, 기록). 믿을 수 없으면 ValueError. 기록의 walls: 벽마다 보이는 돌기 수 (-Y, +Y, 로봇, 먼 쪽).

    image: 색 영상. T: 카메라 -> BASE. reach: area 가 틀릴 수 있는 거리. 크기는 도면 값을 유지하고 위치와 각도만 바꾼다.
    hide: 쥔 스크래퍼에 가린 곳 (blade.cover). 그 안의 돌기는 보여야 할 돌기로 세지 않는다.
    """
    gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
    grid, half, first = studs(area), np.array([area.length, area.width]) / 2, area
    for reach in (reach, 3.0, 2.0):
        flat, seen = above(gray, K, T, area, top, hide)
        near = np.zeros(seen.shape, np.uint8)                          # 돌기가 있을 수 있는 곳만 본다. 자갈의 잔무늬는 뺀다
        for x, y in np.round((grid + half + PAD) * RES).astype(int).tolist():
            cv2.circle(near, (x, y), int((reach + STUD + 1.5) * RES), 1, -1)
        if (seen & (near > 0)).sum() < 1000:
            raise ValueError("벽이 영상에 보이지 않음")
        score, r, at, ref, view = votes(flat, seen & (near > 0)), int(reach * RES), [], [], []
        for p in grid:
            x, y = np.round((p + half + PAD) * RES).astype(int)
            box = np.s_[max(y - r, 0):y + r + 1, max(x - r, 0):x + r + 1]
            if min(x, y) < r or not seen[box].all() or seen[box].size < (2 * r + 1) ** 2:
                continue
            view.append(p)
            q = peak(score[box])
            if q and score[box].max() > 2 * np.median(score[box]):
                at.append((np.array([x, y]) - r + q[::-1]) / RES - PAD - half)
                ref.append(p)
        if len(at) < FEW:
            raise Few(f"벽 돌기를 {len(at)}개만 찾음 ({FEW}개 필요)")
        at, ref = np.array(at), np.array(ref)

        def miss(q):                                                   # 옮긴 양, 돌아간 각도, 높이를 잘못 잡아 생기는 크기 차이
            c, s = np.cos(np.radians(q[2])), np.sin(np.radians(q[2]))
            return ref * (1 + q[3]) @ [[c, s], [-s, c]] + q[:2] - at
        known = lambda q: ((area.yaw + q[2] - first.yaw) / TURN, q[3] / SCALE)       # 돌기가 몇 개만 보일 때 각도가 크게 틀리지 않게 한다
        q = least_squares(lambda q: np.append(miss(q).ravel() / 0.4, known(q)), np.zeros(4), loss="cauchy").x
        off = np.hypot(*miss(q).T)
        area = replace(area, center=tuple(area.to_base(half + q[:2]).tolist()), yaw=area.yaw + q[2])
    good, (a, b) = off < 1.0, grid.max(0)
    side = lambda s: np.array([(s[:, 1] <= -b).sum(), (s[:, 1] >= b).sum(), *(((np.abs(s[:, 1]) < b) & (s[:, 0] * k > 0)).sum() for k in (-1, 1))])
    want, got = side(np.array(view)), side(ref[good])                  # 벽마다 보여야 할 돌기와 맞은 돌기. 한 칸 옆을 인도로 착각하면 벽 하나가 통째로 빈다
    info = {"studs": int(good.sum()), "seen": len(view), "walls": want.tolist(), "miss": float(np.median(off)), "scale": float(q[3]),
            "moved": float(np.hypot(*np.subtract(area.center, first.center))), "at": at[good].tolist()}
    spread = np.ptp(ref[good], 0) if good.any() else np.zeros(2)
    for bad, why in ((good.sum() < FEW or not matched(want, got, info["miss"]), f"벽마다 보여야 할 돌기 {want.tolist()}개 중 {got.tolist()}개만 맞음"), (info["miss"] > ROUGH, f"맞춘 뒤에도 {info['miss']:.2f} mm 어긋남"),
                     (spread.max() < LONG, f"보이는 돌기 줄이 {spread.max():.0f} mm 로 짧음"), (info["moved"] > 1.5 * REACH, f"알고 있는 자리에서 {info['moved']:.1f} mm 벗어남")):
        if bad:
            raise ValueError(why)
    return area, info
