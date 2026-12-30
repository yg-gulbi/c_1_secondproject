"""다짐판 틈 재기 시험용 가짜 깊이 영상. 인도·경계석·벽·블록·다짐판·손잡이를 상자로 놓고 카메라 화소마다 광선을 쏴서 깊이를 만든다.
실물 사진이 아니다: 깊이가 번지는 것은 이웃 화소 평균으로만 흉내 낸다. 길이 mm, 좌표는 카메라가 본 BASE.

카메라 자세는 실물 T_gripper2camera (~/c1_logs, 12-30 에 읽은 값) 와 TCP 228 기준, K 는 12-28 실물 기록 (1280 x 720).
깊이는 realsense2_camera 기본값처럼 848 x 480 으로 만든 뒤 컬러 크기(1280 x 720)로 늘린다 (aligned_depth_to_color 흉내).
"""
import math

import numpy as np

from paving_inspect.depth_step import posx_to_matrix

HAND_EYE = np.array([[-0.999, 0.028, -0.017, 31.578], [-0.028, -1.0, 0.003, 78.267], [-0.017, 0.003, 1.0, -206.813], [0, 0, 0, 1.0]])
HAND_EYE[:3, :3] = np.linalg.svd(HAND_EYE[:3, :3])[0] @ np.linalg.svd(HAND_EYE[:3, :3])[2]       # 반올림한 회전을 직교로
K = np.array([[909.5, 0, 640.0], [0, 908.8, 360.0], [0, 0, 1.0]])
SIZE = (720, 1280)
BLOCK_TOP, CURB_TOP, BED_TOP = 29.0, 31.5, 12.0
PLATE = (70.0, 76.0, 8.0)                 # X, Y, 두께
PLATE_BELOW_TCP = 45.5                    # 판 바닥 = TCP Z - 이 값 (repair_tamp.yaml zero: 74.5 - 29)
MIN_Z = 195.0                             # 깊이가 안 나오는 거리 (D435 848x480 약 195. 1280x720 이면 약 280)


def camera(tcp, orient=(0.0, 180.0, 0.0)):
    """TCP 자리 (x, y, z) 에서의 BASE → 카메라 4x4."""
    return posx_to_matrix([*tcp, *orient]) @ HAND_EYE


def sidewalk(y0=115.0, y1=194.0, x0=355.0, x1=659.0, blocks=(), empty=None):
    """상자 목록 (x0, x1, y0, y1, z0, z1). blocks: 블록이 깔린 X 구간들 (그 위는 블록 윗면). empty: 쓰지 않음 (blocks 로 정함)."""
    b = [(200.0, 800.0, 0.0, 300.0, -40.0, 0.0),                       # 도로 바닥
         (x0, x1, y0, y1, 0.0, BED_TOP),                               # 자갈 바닥
         (300.0, 720.0, y1, y1 + 40.0, 0.0, CURB_TOP),                 # 경계석
         (300.0, 720.0, y0 - 40.0, y0, 0.0, CURB_TOP),
         (x0 - 40.0, x0, y0, y1, 0.0, CURB_TOP),                       # 줄 끝 벽
         (x1, x1 + 40.0, y0, y1, 0.0, CURB_TOP)]
    b += [(a, c, y0, y1, 0.0, BLOCK_TOP) for a, c in blocks]
    return b


def plate_boxes(tcp, grip=(0.0, 0.0)):
    """판과 손잡이·그리퍼 (TCP 기준, 자세 [0, 180, 0])."""
    x, y = tcp[0] + grip[0], tcp[1] + grip[1]
    z = tcp[2] - PLATE_BELOW_TCP
    hx, hy = PLATE[0] / 2, PLATE[1] / 2
    return [(x - hx, x + hx, y - hy, y + hy, z, z + PLATE[2]),
            (x - 12.0, x + 12.0, y - 4.0, y + 4.0, z + PLATE[2], tcp[2] + 5.0),        # 손잡이
            (tcp[0] - 15.0, tcp[0] + 15.0, tcp[1] - 30.0, tcp[1] + 30.0, tcp[2] + 5.0, tcp[2] + 80.0)]   # 그리퍼 몸통


DEPTH_SIZE = (480, 848)


def render(T, boxes, smear=True, noise=0.0, seed=0, min_z=MIN_Z):
    """깊이 (mm, 0 = 안 나옴). 컬러 화소 크기."""
    h, w = DEPTH_SIZE
    k = w / SIZE[1]
    v, u = np.mgrid[0:h, 0:w]
    d = np.stack([((u + 0.5) / k - 0.5 - K[0, 2]) / K[0, 0], ((v + 0.5) / k - 0.5 - K[1, 2]) / K[1, 1], np.ones((h, w))], -1).reshape(-1, 3)
    R, o = T[:3, :3], T[:3, 3]
    ray = d @ R.T
    best = np.full(len(ray), np.inf)
    with np.errstate(divide='ignore', invalid='ignore'):
        for x0, x1, y0, y1, z0, z1 in boxes:
            lo, hi = np.array([x0, y0, z0]), np.array([x1, y1, z1])
            t0, t1 = (lo - o) / ray, (hi - o) / ray
            near = np.nanmax(np.minimum(t0, t1), 1)
            far = np.nanmin(np.maximum(t0, t1), 1)
            hit = (far >= near) & (far > 0)
            best = np.where(hit & (near < best), near, best)
    z = best.reshape(h, w)                 # 광선의 카메라 z 성분이 1 이라 t 가 곧 깊이
    z[~np.isfinite(z)] = 0
    if smear:                              # 경계에서 앞뒤 깊이가 섞인 화소 (실물 D435 처럼)
        pad = np.pad(z, 1, mode='edge')
        win = np.stack([pad[a:a + h, b:b + w] for a in range(3) for b in range(3)])
        mix = (win.max(0) - win.min(0)) > 5.0
        z = np.where(mix, win.mean(0), z)
    if noise:
        z = z + np.random.default_rng(seed).normal(0, noise, z.shape)
    z[(z < min_z) | (z > 2000)] = 0
    rows = np.minimum((np.arange(SIZE[0]) * k).astype(int), h - 1)
    cols = np.minimum((np.arange(SIZE[1]) * k).astype(int), w - 1)
    return z[np.ix_(rows, cols)].astype(np.float32)


def shot(tcp, scene, grip=(0.0, 0.0), **kw):
    T = camera(tcp)
    return [render(T, scene + plate_boxes(tcp, grip), **kw)], K, T


def true_gaps(tcp, grip=(0.0, 0.0), y0=115.0, y1=194.0, x_lo=355.0, x_hi=659.0):
    """정답 틈: (+Y 쪽, -Y 쪽, -X 쪽, +X 쪽)."""
    x, y = tcp[0] + grip[0], tcp[1] + grip[1]
    return y1 - (y + PLATE[1] / 2), (y - PLATE[1] / 2) - y0, (x - PLATE[0] / 2) - x_lo, x_hi - (x + PLATE[0] / 2)


def deg(a):
    return math.degrees(a)
