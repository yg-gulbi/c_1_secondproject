"""시험용 영상: 벽 블록, 돌기, 자갈, 쥔 스크래퍼를 정해진 자리에 그린다. 날과 벽의 실제 간격을 정확히 안다."""
import cv2
import numpy as np
from scipy.spatial.transform import Rotation

from paving_flatten import blade, walkway

K = np.array([[909.516, 0, 654.053], [0, 908.819, 367.821], [0, 0, 1]])             # 손목 카메라의 색 영상
HANDEYE = np.array([[-1, 0, 0, 31.2], [0, -1, 0, 78.5], [0, 0, 1, -206.8], [0, 0, 0, 1.0]])
COLORS = [(20, 170, 225), (150, 80, 10), (60, 110, 10), (30, 30, 170)]               # 노랑, 파랑, 초록, 빨강 (BGR)
R = 4                                                                                # 그리는 그림의 1 mm 당 화소


def project(points, T):
    q = (points - T[:3, 3]) @ T[:3, :3] @ K.T
    return q[:, :2] / q[:, 2:]


def solid(image, points, T, color, fine=8):
    """볼록한 물체 하나. 8배로 그린 뒤 줄여서 경계를 화소보다 정확하게 둔다 (LINE_AA 는 물체를 약 0.8 화소 크게 그린다)."""
    h = cv2.convexHull(project(points, T).astype(np.float32))[:, 0]
    x0, y0 = np.maximum(np.floor(h.min(0)).astype(int) - 2, 0)
    x1, y1 = np.minimum(np.ceil(h.max(0)).astype(int) + 3, (image.shape[1], image.shape[0]))
    if x0 >= x1 or y0 >= y1:
        return
    mask = np.zeros(((y1 - y0) * fine, (x1 - x0) * fine), np.float32)
    cv2.fillConvexPoly(mask, np.round(((h - (x0, y0) + 0.5) * fine - 0.5) * 16).astype(np.int32), 1.0, cv2.LINE_8, 4)
    k = cv2.resize(mask, (x1 - x0, y1 - y0), interpolation=cv2.INTER_AREA)[..., None]
    image[y0:y1, x0:x1] = np.round(image[y0:y1, x0:x1] * (1 - k) + np.array(color) * k)


def draw(area, pose, handeye, tip, high=0.0, seed=0, shade=1.0):
    """area: 실제 인도, pose: 실제 그리퍼 자세 4x4, handeye: 실제 카메라 자리, tip: 실제 날끝 (공구 좌표). high: 로봇 높이로 바꾸려고 뺄 값."""
    rng, T, pad = np.random.default_rng(seed), pose @ handeye, 80
    w, h = int((area.length + 2 * pad) * R), int((area.width + 2 * pad) * R)
    a, b = walkway.inside(area)
    mid = np.array([area.length, area.width]) / 2

    def layer(z, picture, mask=None):
        """높이 z 인 평면에 그린 그림을 카메라에서 본 모양으로 얹는다."""
        corner = np.array([[0, 0], [w, 0], [w, h], [0, h]], np.float32)
        base = np.column_stack([area.to_base(corner / R - pad), np.full(4, z - high)])
        M = cv2.getPerspectiveTransform(corner, project(base, T).astype(np.float32))
        seen = cv2.warpPerspective(picture, M, (1280, 720), flags=cv2.INTER_AREA)
        if mask is None:
            return seen.astype(np.float32)
        k = cv2.warpPerspective(mask.astype(np.float32), M, (1280, 720))[..., None]
        return image * (1 - k) + seen * k

    at = lambda uv: tuple(np.round((np.asarray(uv) + mid + pad) * R).astype(int).tolist())
    gravel = np.full((h, w, 3), (15, 130, 190), np.uint8)
    for x, y, r, c in zip(rng.integers(0, w, 9000), rng.integers(0, h, 9000), rng.uniform(1.5, 3.5, 9000) * R, rng.uniform(.55, 1.25, 9000)):
        cv2.ellipse(gravel, (int(x), int(y)), (int(r), int(r * .7)), float(rng.uniform(0, 180)), 0, 360, np.clip(np.array([20, 165, 225]) * c, 0, 255).tolist(), -1, cv2.LINE_AA)
    cv2.rectangle(gravel, (0, 0), (w, at((0, -b))[1]), (150, 175, 195), -1)           # 벽 바깥: 한쪽은 밝은 책상, 반대쪽은 검은 도로
    cv2.rectangle(gravel, (0, at((0, b))[1]), (w, h), (62, 60, 58), -1)
    image = layer(22.0, gravel)
    brick, wall = np.zeros((h, w, 3), np.uint8), np.ones((h, w), np.uint8)
    n = np.arange(-15, 16)
    for i in n:
        for j in np.arange(-8, 9):
            c = np.array(COLORS[rng.integers(4)]) * rng.uniform(.85, 1.1)
            cv2.rectangle(brick, at((i * 32 - 24.0, j * 16 - 8.0)), at((i * 32 + 7.8, j * 16 + 7.8)), np.clip(c, 0, 255).tolist(), -1)
    cv2.rectangle(wall, at((-a, -b)), at((a, b)), 0, -1)
    thick = np.zeros_like(wall)                                                      # 긴 벽은 돌기 한 줄, 양 끝 벽은 두 줄
    cv2.rectangle(thick, at((-a - 31.8, -b - 15.8)), at((a + 31.8, b + 15.8)), 1, -1)
    wall &= thick
    image = layer(28.6, brick, wall)
    knob, where = brick.copy(), np.zeros((h, w), np.uint8)
    for x in np.arange(-15, 16) * walkway.PITCH:
        for y in np.arange(-8, 9) * walkway.PITCH:
            if (abs(x) > a or abs(y) > b) and abs(x) < a + 31 and abs(y) < b + 15:
                c = np.array(brick[at((x, y))[::-1]], float) if 0 <= at((x, y))[1] < h and 0 <= at((x, y))[0] < w else np.zeros(3)
                spot = tuple(np.round((np.array([x, y]) + mid + pad) * R * 16).astype(int).tolist())
                for picture, r, color in ((where, walkway.STUD, 1), (knob, walkway.STUD, np.clip(c * 1.35 + 12, 0, 255).tolist()), (knob, 3.2, (c * .6).tolist())):
                    cv2.circle(picture, spot, round(r * R * 16), color, -1, cv2.LINE_8, 4)
    image = np.clip(layer(walkway.TOP, knob, where), 0, 255).astype(np.uint8)
    if tip is not None:                                                              # 날, 어깨, 손잡이
        turn, G = Rotation.from_euler("xyz", tip[3:], degrees=True).as_matrix(), pose
        for lo, hi, (x0, y0), (x1, y1), color in ((0, 13, (37.5, .9), (37.5, 3.4), 46), (13, 20, (37.5, 3.4), (29.6, 4.8), 44), (20, 25, (29.6, 4.8), (21.2, 9), 42),
                                                  (25, 31.5, (21.2, 9), (11.1, 14.2), 40), (31.5, 69, (11.8, 15), (11.8, 15), 36)):        # 1차 V5 도면의 단면
            box = blade.WEDGE if lo == 0 else np.array([(sx * x, sy * y, -z) for z, x, y in ((lo, x0, y0), (hi, x1, y1)) for sx in (-1, 1) for sy in (-1, 1)])
            solid(image, (box @ turn.T + tip[:3]) @ G[:3, :3].T + G[:3, 3], T, (color, color, color - 4))
    image = cv2.GaussianBlur(image.astype(np.float32) * shade, (0, 0), 0.9) + rng.normal(0, 2.5, image.shape)
    return np.clip(image, 0, 255).astype(np.uint8)
