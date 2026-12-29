"""받침에 걸린 스크래퍼의 손잡이 윗면을 찾아 잡을 자세를 계산한다 (mm, 도, ROS 의존 없음).

멀리서는 깊이 영상으로 대략적인 자리만 찾는다. 바로 위에서 다시 찍어 색 영상에서 윗면의 네 변에 도면을 맞추고 자리와 각도를 정한다.
깊이로 잰 각도는 최대 4.7도, 자리는 약 4 mm 틀려 잡는 데 쓰지 않는다.
높이와 기울기는 재지 않고 잘 잡힌 자세 pick 의 값을 쓴다.
"""
import warnings

import cv2
import numpy as np
from scipy import ndimage
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

from .gripper import BLADE, CAMERA_HIGH
from .height_map import posx_to_matrix

FACE = 23.6, 30.0                # 깊이로 검사하는 손잡이 외곽. 공구 x (날을 따라), 공구 y (앞뒤). 1차 V5 도면
COLOR_FACE = 22.9, 29.0          # 색 영상에서 보이는 둥근 모서리 안쪽의 경계. 2026-12-26 근접 촬영 실측 (mm)
TALL = 69.0 - BLADE              # 그리퍼 기준점에서 윗면까지
REACH = 20.0                     # pick 에서 이만큼 옮겨진 것까지 찾는다. 롤러는 약 69 mm 떨어져 있다
BAND = 4.0                       # 윗면 높이가 예상과 이만큼까지 달라도 된다. 실제로 잰 값은 예상보다 1.6 낮은 것부터 0.2 낮은 것까지
LOOSE = 4.5                      # 깊이로 잰 크기와 도면의 차이. 가장자리가 흐려 실제로 3.6 까지 작게 나온다
TURN = 10.0                      # pick 에서 이보다 많이 돌아가 있으면 잡지 않는다 (도)
POINTS = 40                      # 한 변에서 경계를 찾는 점
FEW, ROUGH = 12, 1.0             # 한 변에서 찾은 점이 이보다 적거나 어긋남이 이보다 크면 (화소) 쓰지 않는다
EDGE = 0.03                      # 1 화소에 밝기가 3% 넘게 변해야 경계로 본다. 검은 손잡이와 검은 받침 사이도 이보다 크다
APART = 6.0                      # 깊이와 색으로 찾은 자리는 실제로 약 4 mm 다르다. 이보다 다르면 서로 다른 것을 찾은 것이다
ENOUGH = 0.6                     # 이 비율보다 많은 사진에서 찾아야 한다
SPREAD = 1.0                     # 여러 장에서 구한 자리(mm)와 각도(도)의 차이가 이보다 크면 쓰지 않는다
# 2026-12-26 F7-1 정위치 근접 촬영 10회의 중앙값에서 구한 어긋남 (공구 x, y mm, 도). pick 높이 55.92 mm 기준.
SEEN = -0.303, 0.972, 3.193


def expected(pick):
    """pick 자세로 잡을 때 손잡이 윗면의 가운데 (BASE, 로봇 높이)."""
    return (posx_to_matrix(pick) @ [0, 0, -TALL, 1])[:3]


def height_estimate(tops, pick):
    """정지 촬영 3회의 윗면 높이로 계산한 진단값(mm). 실제 잡기 자세에는 적용하지 않는다."""
    tops = np.asarray(tops, dtype=float)
    if tops.shape != (3,) or not np.isfinite(tops).all() or not np.isfinite(pick).all():
        raise ValueError("유효한 윗면 높이 3개와 기준 자세가 필요함")
    measured = float(np.median(tops))
    reference = float(expected(pick)[2] + CAMERA_HIGH)
    delta = measured - reference
    return {"median_top_mm": measured, "spread_mm": float(np.ptp(tops)), "expected_top_mm": reference,
            "delta_mm": delta, "pick_z_mm": float(pick[2]), "estimated_pick_z_mm": float(pick[2]) + delta}


def cloud(depth, K, T):
    """색 영상에 맞춘 깊이 영상(mm) -> 화소마다 BASE 좌표."""
    v, u = np.indices(depth.shape)
    return np.stack([(u - K[0, 2]) / K[0, 0] * depth, (v - K[1, 2]) / K[1, 1] * depth, depth], -1) @ T[:3, :3].T + T[:3, 3]


def rough(depth, K, T, pick):
    """깊이 영상에서 윗면의 가운데와 높이. pick 둘레, 손잡이 높이, 도면 크기의 순서로 좁힌다. 반환 (x, y, 카메라 높이), 기록."""
    want, base = expected(pick) + [0, 0, CAMERA_HIGH], cloud(depth, K, T)
    near = np.isfinite(depth) & (np.abs(base[..., :2] - want[:2]) < REACH + max(FACE) / 2).all(-1)
    face = near & (np.abs(base[..., 2] - want[2]) < BAND)
    info = {"near": int(near.sum()), "high": int(face.sum())}
    label, n = ndimage.label(face)
    if not n:
        raise ValueError("스크래퍼 자리에 손잡이 높이의 물체가 없음")
    face = label == 1 + np.argmax(ndimage.sum(face, label, range(1, n + 1)))
    p = base[face]
    (x, y), size, _ = cv2.minAreaRect(p[:, :2].astype(np.float32))
    info |= {"face": len(p), "size": sorted(map(float, size)), "top": float(np.median(p[:, 2]))}
    if np.abs(np.subtract(info["size"], FACE)).max() > LOOSE:
        raise ValueError(f"손잡이 높이의 물체 크기 {np.round(info['size'], 1).tolist()} mm 가 도면 {FACE} 과 다름")
    if np.hypot(x - want[0], y - want[1]) > REACH:
        raise ValueError(f"손잡이가 원래 자리에서 {np.hypot(x - want[0], y - want[1]):.0f} mm 옮겨짐 ({REACH:.0f} mm 까지)")
    return np.array([x, y, info["top"]]), info


SIDES = [np.array([(s, -1), (s, 1)]) * COLOR_FACE / 2 for s in (-1, 1)] + \
        [np.array([(-1, s), (1, s)]) * COLOR_FACE / 2 for s in (-1, 1)]


def seen(q, top, points, pick, K, T):
    """윗면이 q (가운데 x, y 와 pick 에서 돌아간 각도)에 있을 때 윗면 위의 점(공구 x, y)이 보이는 화소."""
    R = Rotation.from_euler("z", q[2], degrees=True).as_matrix() @ posx_to_matrix(pick)[:3, :3]
    p = np.column_stack([points @ R[:2, :2].T + q[:2], np.full(len(points), top)])
    p = (p - T[:3, 3]) @ T[:3, :3] @ K.T
    return p[:, :2] / p[:, 2:]


def normal(a, b, middle):
    """화면에서 변 a-b 의 바깥쪽 방향."""
    d = (b - a) / np.linalg.norm(b - a)
    out = np.array([d[1], -d[0]])
    return out * np.sign((a - middle) @ out)


def edges(gray, q, top, pick, K, T, reach):
    """네 변마다 안에서 밖으로 보며 처음 나오는 뚜렷한 경계. 더 밖의 경계는 손잡이 옆면이나 받침이다. 반환 [변 번호, x, y]."""
    found, s = [], np.arange(-reach, reach + 0.01, 0.25)
    middle = seen(q, top, np.zeros((1, 2)), pick, K, T)[0]
    for k, side in enumerate(SIDES):
        a, b = seen(q, top, side, pick, K, T)
        p = a + (b - a) * np.linspace(0.15, 0.85, POINTS)[:, None]          # 모서리는 둥글다
        w = (p[:, None] + s[None, :, None] * normal(a, b, middle)).astype(np.float32)
        e = np.abs(np.gradient(cv2.remap(gray, w[..., 0], w[..., 1], cv2.INTER_LINEAR), 0.25, axis=1))
        e = cv2.blur(e, (1, 7))
        # 선형 보간으로 계단처럼 바뀌는 기울기를 변에 수직인 방향으로 0.5화소만큼 평활화한다.
        e = cv2.GaussianBlur(e, (9, 1), 2.0)
        m = e[:, 1:-1]
        peak = (m >= e[:, :-2]) & (m > e[:, 2:]) & (m > np.maximum(EDGE, 0.4 * e.max(1, keepdims=True)))
        i = np.flatnonzero(peak.any(1))
        j = peak[i].argmax(1) + 1
        # 첫 봉우리와 양옆 세 점을 지나는 포물선의 꼭짓점. mid >= left, mid > right 이므로 분모는 양수다.
        left, mid, right = e[i, j - 1], e[i, j], e[i, j + 1]
        offset = (right - left) / (2 * ((mid - left) + (mid - right)))
        position = w[i, j] + offset[:, None] * (w[i, j + 1] - w[i, j])
        found.append(np.column_stack([np.full(len(i), k), position]))
    return np.concatenate(found)


def on_face(pixels, top, K, T):
    """화소 -> 높이 top 인 평면 위의 BASE x, y."""
    ray = np.column_stack([pixels, np.ones(len(pixels))]) @ np.linalg.inv(K).T @ T[:3, :3].T
    return T[:2, 3] + ray[:, :2] * ((top - T[2, 3]) / ray[:, 2:])


def fit(gray, start, top, pick, K, T):
    """반환 (x, y, 도), 경계점마다 어긋난 화소, 경계점."""
    q, R = np.array(start, float), posx_to_matrix(pick)[:2, :2]
    scale = np.linalg.norm(np.subtract(*seen(q, top, np.array([(0, 0), (0, 1)]), pick, K, T)))      # 1 mm 당 화소
    for reach in (10, 7, 5, 3.5, 2.5, 2.5):
        e = edges(gray, q, top, pick, K, T, reach)
        count = np.bincount(e[:, 0].astype(int), minlength=4)
        if count.min() < FEW:
            raise ValueError(f"손잡이 윗면의 한 변에서 경계를 {count.min()}곳만 찾음 ({FEW}곳 필요)")
        p, side = on_face(e[:, 1:], top, K, T), e[:, 0].astype(int)

        def miss(v):
            s, c = np.sin(np.radians(v[2])), np.cos(np.radians(v[2]))
            r = (p - v[:2]) @ (np.array([[c, -s], [s, c]]) @ R)
            return scale * (r[np.arange(len(r)), side // 2] * (2 * (side % 2) - 1) - np.take(COLOR_FACE, side // 2) / 2)
        q = least_squares(miss, q, loss="soft_l1", f_scale=0.5, x_scale=[1, 1, 2]).x
    return q, np.abs(miss(q)), e


def score(off, count):
    """도면과 어긋난 정도 (화소). 찾지 못한 자리는 3 화소 어긋난 것으로 센다."""
    return (np.minimum(off, 3).sum() + 3 * (POINTS * len(SIDES) - count)) / (POINTS * len(SIDES))


def fine(image, starts, top, pick, K, T):
    """색 영상 한 장에서 윗면의 가운데와 pick 에서 돌아간 각도. starts 마다 맞추고 가장 잘 맞은 것을 쓴다. 반환 (x, y, 도), 기록."""
    gray, best, why = np.log(cv2.GaussianBlur(image.max(2).astype(np.float32), (0, 0), 1.0) + 5), None, ""       # 검은색끼리의 약한 경계도 보이게
    for start in starts:
        try:
            q, off, e = fit(gray, start, top, pick, K, T)
        except ValueError as bad:
            why = why or str(bad)
            continue
        if best is None or score(off, len(e)) < score(best[1], len(best[2])):
            best = q, off, e
    if best is None:
        raise ValueError(why)
    q, off, e = best
    if np.median(off) > ROUGH:
        raise ValueError(f"손잡이 윗면이 도면과 {np.median(off):.2f} 화소 어긋남")
    return q, {"miss_px": float(np.median(off)), "at": e[:, 1:].tolist()}


def to_pose(q, pick, bias=SEEN):
    """찾은 윗면 (x, y, 도) -> 그 스크래퍼를 pick 과 똑같이 잡는 그리퍼 자세 posx."""
    G = posx_to_matrix(pick)
    turn = q[2] - bias[2]
    R = Rotation.from_euler("z", turn, degrees=True).as_matrix() @ G[:3, :3]
    xy = np.asarray(q[:2]) - (R @ [bias[0], bias[1], -TALL])[:2]
    return [*xy.tolist(), float(pick[2]), (pick[3] + turn + 180) % 360 - 180, *map(float, pick[4:])]


def find(images, depths, K, T, pick, bias=SEEN, last=True):
    """잡을 자세 posx 와 기록. 믿을 수 없으면 ValueError. T: 카메라 자세 4x4, depths: 색에 맞춘 깊이 (mm, 0 은 모름).

    last 가 False 면 바로 위로 가는 데 쓸 자리만 깊이로 구한다. 각도는 pick 그대로다.
    """
    d = np.where(np.asarray(depths) > 0, depths, np.nan).astype(float)
    x, y = seen((*expected(pick)[:2], 0), expected(pick)[2] + CAMERA_HIGH, np.zeros((1, 2)), pick, K, T)[0]
    if not (0 <= x < d.shape[2] and 0 <= y < d.shape[1]):
        raise ValueError("스크래퍼 자리가 화면 밖에 있음")
    with warnings.catch_warnings():
        warnings.simplefilter("ignore")                                  # 모든 장에서 모르는 화소
        start, info = rough(np.nanmedian(d, 0), K, T, pick)
    q = np.array([*start[:2], 0.0])
    pose = to_pose(q, pick, (0, 0, 0))
    if last:
        wide = [(start[0] + a, start[1] + b, c) for a in (-4, 0, 4) for b in (-4, 0, 4) for c in (-6, 0, 6)]
        each, why, top = [], "", expected(pick)[2] + CAMERA_HIGH         # 깊이로 잰 높이는 1 mm 넘게 흔들려 자리까지 0.3 mm 틀리게 한다
        for image in images:
            try:
                each.append(fine(image, [each[0][0] + [0, 0, c] for c in (-3, 0, 3)] if each else wide, top, pick, K, T))
            except ValueError as e:
                why = str(e)
        if len(each) < ENOUGH * len(images):
            raise ValueError(f"사진 {len(images)}장 중 {len(each)}장에서만 찾음. {why}")
        q, spread = np.median([e[0] for e in each], 0), np.ptp([e[0] for e in each], 0)
        pose, apart = to_pose(q, pick, bias), np.hypot(*(q[:2] - start[:2]))
        turned = (pose[3] - pick[3] + 180) % 360 - 180
        for bad, text in ((spread.max() > SPREAD, f"사진마다 찾은 자리가 {np.round(spread, 2).tolist()} (mm, mm, 도) 만큼 다름"), (apart > APART, f"색과 깊이로 찾은 자리가 {apart:.1f} mm 다름"),
                          (abs(turned) > TURN, f"손잡이가 {turned:.1f}도 돌아가 있음 ({TURN:.0f}도 까지)")):
            if bad:
                raise ValueError(text)
        middle = each[int(np.argmin([np.abs(e[0] - q).max() for e in each]))][1]
        info |= {"face_high": float(top), "spread": spread.tolist(), "used": len(each), "apart_mm": float(apart), "turned_deg": float(turned)} | middle
    return pose, info | {"face_at": q.tolist(), "moved_mm": np.subtract(pose[:2], pick[:2]).tolist()}


def show(image, K, T, pick, q, top, at=()):
    """찾은 윗면(초록)과 경계점(빨강), 손가락이 닿을 자리(파랑). 어두운 물체가 보이게 밝힌 뒤 둘레만 4배로 키운다."""
    k, size = 4, 110
    c = seen(q, top, np.zeros((1, 2)), pick, K, T)[0].astype(int)
    x, y = np.clip(c - size, 0, np.array(image.shape[1::-1]) - 2 * size)
    out = np.clip((image[y:y + 2 * size, x:x + 2 * size] / 150.0) ** 0.7 * 255, 0, 255).astype(np.uint8)
    out = cv2.resize(out, None, fx=k, fy=k, interpolation=cv2.INTER_CUBIC)
    a, b = np.divide(COLOR_FACE, 2)
    line = lambda p: [np.round((seen(q, top, np.array(p), pick, K, T) - (x, y) + 0.5) * k).astype(np.int32)]
    cv2.polylines(out, line([(-a, -b), (a, -b), (a, b), (-a, b)]), True, (0, 255, 0), 1, cv2.LINE_AA)
    for s in (-1, 1):
        cv2.polylines(out, line([(s * 9.8, -10.1), (s * 15.8, -10.1), (s * 15.8, 10.1), (s * 9.8, 10.1)]), True, (255, 120, 0), 2, cv2.LINE_AA)
    for p in at:
        cv2.circle(out, tuple(np.round((np.array(p) - (x, y) + 0.5) * k).astype(int).tolist()), 2, (0, 0, 255), -1)
    return out
