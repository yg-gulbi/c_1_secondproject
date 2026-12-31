"""쥔 스크래퍼의 날끝을 색 영상에서 찾고, 그대로 내렸을 때 벽과의 간격을 계산한다 (mm, 도, ROS 의존 없음).

날과 벽을 같은 영상에서 재면 카메라가 로봇에 붙은 위치의 오차가 양쪽에 똑같이 들어가 없어진다.
"""
import cv2
import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

from .gripper import BLADE, CAMERA_HIGH
from .walkway import TOP, inside, studs

HALF = 37.5                                                             # 날 폭의 절반 (1차 V5 도면)
EDGE = ((0.0, 0.9), (1.4, 1.6), (7.0, 2.25), (13.0, 3.4))               # 날끝에서 올라간 높이, 두께의 절반. 이 높이까지 폭이 같다


def wedge(deep):
    """날끝에서 deep mm 위까지의 꼭짓점 (날을 따라, 앞뒤, 아래)."""
    h = [z for z, _ in EDGE if z < deep] + [deep]
    return np.array([(x, s * t, -z) for x in (-HALF, HALF) for s in (-1, 1) for z, t in zip(h, np.interp(h, *np.transpose(EDGE)))])


WEDGE = wedge(EDGE[-1][0])
START = (0.0, -2.5, BLADE - CAMERA_HIGH, 0.0, 0.0, 0.0)                 # 공구 좌표의 날끝 가운데와 기울기. 2026-12-24 에 쥔 모양
SHOULDER = (0.15, 0.85)                                                 # 화면에서 날 윗변의 이 구간은 어깨와 손잡이에 가린다
SMOOTH = np.exp(-(np.arange(-8, 9) * 0.25 / 0.7) ** 2 / 2)              # 화면 잡음을 고르게 하는 폭 0.7 화소
SMOOTH /= SMOOTH.sum()
HELD = (8.0, 8.0, 8.0, 20.0, 3.0, 6.0)                                 # START 에서 이보다 벗어나면 (mm, 도) 잘못 찾은 것이다
FEW, ROUGH = 10, 1.0                                                    # 한쪽 끝에서 찾은 점이 이보다 적거나 오차가 이보다 크면 (화소) 쓰지 않는다
SLIPS, SURE, CLEAR = (3.0, -3.0, 6.0, -6.0), 50, 60                      # 날이 손 안에서 앞뒤로 밀렸을 만한 양 (mm), 그 자리에서 믿을 경계점 수, 더 찾지 않아도 될 경계점 수. 12-31 10시 실기 사진 69장에서 맞는 날은 52~66점, 잘못 맞은 것은 40점까지. 못 읽던 26장을 모두 읽었다
TILT = -4.0                                                             # 쥔 날의 x 축 기울기 (도). 재지 않고 이 값으로 둔다. 화면에 거의 드러나지 않아 끝 벽 그늘에서 -29도까지 잘못 나왔고, 다른 곳에서 잰 121번은 -4.3 ± 0.9도였다 (2026-12-28 실기, 사용자 결정)

DARK = 110                                                              # 윤곽 안쪽의 가운데 밝기가 이보다 밝으면 날이 아니다. 실제 날 26~46, 날이 없는 자갈 189 이상


def place(p, points=WEDGE):
    """날의 꼭짓점 (공구 좌표). p: 날끝 가운데 x, y, z 와 x, y, z 축 기울기."""
    return points @ Rotation.from_euler("xyz", p[3:], degrees=True).as_matrix().T + p[:3]


def outline(p, K, handeye):
    """화면에 보일 날의 윤곽 (볼록한 다각형)."""
    q = (place(p) - handeye[:3, 3]) @ handeye[:3, :3] @ K.T
    q = q[:, :2] / q[:, 2:]
    return q[cv2.convexHull(q.astype(np.float32), returnPoints=False)[:, 0]]


def cover(K, handeye):
    """쥔 스크래퍼가 화면에서 가리는 곳 (왼쪽, 위, 오른쪽 화소). 어깨와 손잡이는 날의 윤곽보다 최대 16 화소 위까지 보인다."""
    h = outline(np.array(START), K, handeye)
    return h[:, 0].min() - 12, h[:, 1].min() - 28, h[:, 0].max() + 12


def sides(h):
    """다각형의 변마다 시작점, 끝점, 바깥쪽 방향, 길이."""
    a, b = h, np.roll(h, -1, 0)
    d = b - a
    n = np.linalg.norm(d, axis=1)
    keep = n > 1e-6
    a, b, d, n = a[keep], b[keep], d[keep], n[keep]
    out = np.column_stack([d[:, 1], -d[:, 0]]) / n[:, None]
    return a, b, out * np.sign((((a + b) / 2 - h.mean(0)) * out).sum(1))[:, None], n


def away(points, h):
    """점이 윤곽 밖으로 나간 거리 (화소). 안쪽은 음수."""
    a, _, out, _ = sides(h)
    return ((points[:, None] - a) * out).sum(-1).max(1)


def edges(gray, h, reach):
    """윤곽 근처를 안에서 밖으로 보며 처음 밝아지는 자리를 찾는다. 아래쪽 변과 어깨, 손잡이에 가린 곳은 뺀다."""
    left, wide, found = h[:, 0].min(), np.ptp(h[:, 0]), []
    low = h[:, 1].min() + 0.75 * np.ptp(h[:, 1])                        # 양 끝 아래쪽은 모서리가 둥글다
    s = np.arange(-reach, reach + 0.01, 0.25)
    for a, b, out, n in zip(*sides(h)):
        if n < 2 or out[1] > 0.5:
            continue
        for t in np.arange(1.5, n - 1.5, 2.0):
            q = a + (b - a) * t / n
            if abs(out[0]) < 0.5 and SHOULDER[0] < (q[0] - left) / wide < SHOULDER[1] or q[1] > low:
                continue
            w = (q + s[:, None] * out).astype(np.float32)
            e = np.convolve(np.gradient(cv2.remap(gray, w[:, :1], w[:, 1:], cv2.INTER_LINEAR)[:, 0], 0.25), SMOOTH, "same")
            weak = 2 if abs(out[0]) < 0.5 else 6                        # 날 옆이 어두우면 날 끝이 벽 경계보다 훨씬 흐리다 (2026-12-24 실기)
            top = np.flatnonzero((e[1:-1] >= e[:-2]) & (e[1:-1] > e[2:]) & (e[1:-1] > max(6, e.max() / weak))) + 1
            if len(top):
                i = top[0]                                              # 더 밖에 있는 벽과 자갈의 경계를 고르지 않는다
                fine = (e[i - 1] - e[i + 1]) / (2 * (e[i - 1] - 2 * e[i] + e[i + 1]) - 1e-9)
                found.append(q + (s[i] + fine * 0.25) * out)
    return np.array(found).reshape(-1, 2)


def fit(gray, K, handeye, start):
    """start 에서 시작해 화면의 경계에 도면을 맞춘다. 반환 (p, 경계점, 어긋난 화소)."""
    p, step = np.array(start, float), np.eye(6) * 1e-3
    for reach in (14, 10, 7, 5, 4, 3, 3):
        h = outline(p, K, handeye)
        e = edges(gray, h, reach)
        few = min((e[:, 0] < h[:, 0].mean()).sum(), (e[:, 0] > h[:, 0].mean()).sum())
        if few < FEW:
            raise ValueError(f"날의 한쪽 끝에서 윤곽을 {few}곳만 찾음 ({FEW}곳 필요)")
        miss = lambda q: np.append(away(e, outline(q, K, handeye)) / 0.5, (q[2:] - (START[2], TILT, *START[4:])) / (6, 0.1, 0.1, 3))      # 거리와 기울기는 쥘 수 있는 범위로 묶고 x 축 기울기는 TILT 로 둔다. 손가락이 날 방향으로 눌러 y 축 기울기는 거의 없다
        slope = lambda q: np.stack([(miss(q + d) - miss(q - d)) / 2e-3 for d in step], 1)
        p = least_squares(miss, p, jac=slope, loss="soft_l1", x_scale=[1, 1, 3, 2, 1, 1]).x
    return p, e, np.abs(away(e, outline(p, K, handeye)))


def look(gray, K, handeye, start):
    """start 에서 시작해 찾은 날 (p, 경계점, 어긋난 화소). 믿을 수 없으면 ValueError."""
    p, e, off = fit(gray, K, handeye, start)
    if np.any(np.abs(p - START) >= HELD):
        raise ValueError("쥘 수 있는 자리에서 날을 찾지 못함")
    if np.median(off) > ROUGH:
        raise ValueError(f"날의 윤곽이 도면과 {np.median(off):.2f} 화소 어긋남")
    mask = np.zeros(gray.shape, np.uint8)
    cv2.fillConvexPoly(mask, np.round(outline(p, K, handeye)).astype(np.int32), 1)
    if not mask.any() or np.median(gray[mask > 0]) > DARK:
        raise ValueError("날로 본 자리가 밝음. 스크래퍼를 쥐지 않은 것으로 보임")
    return p, e, off


def find(image, K, handeye):
    """쥔 날끝의 자리 (공구 좌표, handeye 기준). 반환 (p, 기록). 믿을 수 없으면 ValueError.

    쥔 자리에서 뚜렷하게 찾지 못하면 날이 앞뒤로 밀렸을 자리 (SLIPS) 에서도 찾아 윤곽이 가장 많이 맞는 것을 쓴다.
    """
    gray = cv2.GaussianBlur(image.max(2).astype(np.float32), (0, 0), 0.8)     # 흑백으로 바꾸면 파란 벽돌이 날만큼 어두워진다
    got, why = [], None
    for slip in (0.0, *SLIPS):
        try:
            f = look(gray, K, handeye, (START[0], START[1] + slip, START[2], TILT, 0.0, 0.0))
        except ValueError as bad:
            why = why or bad
            continue
        if slip == 0 or len(f[1]) >= SURE and abs(f[0][2] - START[2]) <= 4:                              # 밀린 자리에서는 날의 일부만 맞았거나 높이가 다른 것을 믿지 않는다 (맞는 날은 38.5~40.7 mm, 12-31 08:37 에 32.1 로 잘못 맞음)
            got.append(f)
        if slip == 0 and len(f[1]) >= CLEAR and np.median(f[2]) <= 0.6:
            break
    if not got:
        raise why or ValueError("쥘 수 있는 자리에서 날을 찾지 못함")
    p, e, off = max(got, key=lambda f: len(f[1]) - 10 * np.median(f[2]))
    return p, {"points": len(e), "miss_px": float(np.median(off)), "miss90_px": float(np.percentile(off, 90)), "at": e.tolist()}


def gaps(p, pose, area, deep=EDGE[-1][0]):
    """그대로 deep mm 까지 벽 안으로 내렸을 때 날과 벽의 간격 (로봇 쪽, 먼 쪽, -Y 쪽, +Y 쪽 벽). 음수면 벽에 닿는다. pose: 그리퍼 자세 4x4."""
    uv = area.to_local(place(p, wedge(deep)) @ pose[:3, :3].T + pose[:3, 3])[:, :2] - (area.length / 2, area.width / 2)
    a, b = inside(area)
    return np.array([uv[:, 0].min() + a, a - uv[:, 0].max(), uv[:, 1].min() + b, b - uv[:, 1].max()])


def aim(p, pose, area, uv, yaw):
    """날끝 가운데가 계획한 자리 (u, v) 위에 계획한 각도로 오게 고친 그리퍼 자세 4x4. 높이는 그대로 둔다."""
    along = pose[:2, :3] @ Rotation.from_euler("xyz", p[3:], degrees=True).as_matrix()[:, 0]
    turn = (90 - yaw + area.yaw - np.degrees(np.arctan2(along[1], along[0])) + 90) % 180 - 90       # 날은 앞뒤가 같다
    new = pose.copy()
    new[:3, :3] = Rotation.from_euler("z", turn, degrees=True).as_matrix() @ pose[:3, :3]
    new[:2, 3] = area.to_base(uv) - (new[:3, :3] @ p[:3])[:2]
    return new


def show(image, K, handeye, pose, area, p=None, info=None):
    """찾은 돌기 줄과 안쪽 벽면(보라), 날 윤곽(초록), 경계점(빨강)을 그린 그림. p 가 없으면 벽만 그린다."""
    out, T = image.copy(), pose @ handeye
    a, b = inside(area)
    half = np.array([area.length, area.width]) / 2

    def pixel(uv, z):
        q = (np.append(area.to_base(half + uv), z) - T[:3, 3]) @ T[:3, :3] @ K.T
        return tuple(np.round(q[:2] / q[2] * 16).astype(int).tolist()) if q[2] > 1 else None
    corner = [pixel(c, TOP) for c in ((-a, -b), (a, -b), (a, b), (-a, b))]
    for m, n in zip(corner, corner[1:] + corner[:1]):
        if m and n:
            cv2.line(out, m, n, (255, 0, 255), 1, cv2.LINE_AA, 4)
    for c in studs(area):
        q = pixel(c, TOP)
        if q:
            cv2.circle(out, q, 3 * 16, (255, 0, 255), 1, cv2.LINE_AA, 4)
    if p is None:
        return out
    cv2.polylines(out, [np.round(outline(p, K, handeye) * 16).astype(np.int32)], True, (0, 255, 0), 1, cv2.LINE_AA, 4)
    for q in info["at"]:
        cv2.circle(out, tuple(np.round(np.array(q) * 16).astype(int).tolist()), 16, (0, 0, 255), -1, cv2.LINE_AA, 4)
    return out
