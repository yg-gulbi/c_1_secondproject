"""불량 버리는 판(연보라) 빈 자리 찾기 시험 (12-24 chan). 위에서 똑바로 내려다보는 가짜 카메라."""
import numpy as np

from paving_stock import discard_plate as D

K = (600.0, 600.0, 320.0, 240.0)
W, H = 640, 480
CAM = (225.0, 275.0, 420.0)                  # 카메라 BASE 위치 (판 가운데 위 400 mm)
PURPLE, WOOD, TABLE = (230, 170, 200), (150, 190, 215), (170, 200, 220)       # BGR


def cam_T():
    T = np.eye(4)
    T[:3, :3] = np.diag([1.0, -1.0, -1.0])   # 카메라 z = BASE -Z (아래)
    T[:3, 3] = CAM
    return T


def render(boxes):
    """boxes: [(x0, x1, y0, y1, z, BGR)] 위에서부터 칠함 (높은 것이 가림). 반환 bgr, depth(mm)."""
    v, u = np.mgrid[0:H, 0:W]
    bgr = np.zeros((H, W, 3), np.uint8)
    bgr[:] = TABLE
    depth = np.full((H, W), CAM[2], np.float32)          # 바닥 Z=0
    done = np.zeros((H, W), bool)
    for x0, x1, y0, y1, z, col in sorted(boxes, key=lambda b: -b[4]):
        d = CAM[2] - z
        x = CAM[0] + (u - K[2]) / K[0] * d
        y = CAM[1] - (v - K[3]) / K[1] * d
        hit = ~done & (x >= x0) & (x <= x1) & (y >= y0) & (y <= y1)
        bgr[hit] = col
        depth[hit] = d
        done |= hit
    return bgr, depth


PLATE = (150.0, 300.0, 200.0, 350.0, 20.0, PURPLE)


def test_empty_plate_spot_near_robot_side():
    bgr, depth = render([PLATE])
    s, why = D.find_spot(bgr, depth, K, cam_T())
    assert s, why
    assert abs(s["z"] - 20.0) < 0.5
    half_l, half_w = D.BLOCK_L / 2 + D.MARGIN, D.BLOCK_W / 2 + D.MARGIN
    assert 150 + half_l - 2 <= s["x"] <= 150 + half_l + 3                       # 로봇 쪽(X 작은 쪽) 끝에 붙여
    assert 200 + half_w - 2 <= s["y"] <= 350 - half_w + 2


def test_avoids_discarded_block_and_paper_tent():
    used = (150.0, 240.0, 200.0, 240.0, 35.0, (60, 110, 160))      # 이미 버린 블록 (나무색, 15 mm 위)
    tent = (330.0, 360.0, 260.0, 290.0, 60.0, PURPLE)               # 연보라 종이 텐트 (작음)
    bgr, depth = render([PLATE, used, tent])
    s, why = D.find_spot(bgr, depth, K, cam_T())
    assert s, why
    half_l, half_w = D.BLOCK_L / 2, D.BLOCK_W / 2
    overlap = (abs(s["x"] - 195) < half_l + 45) and (abs(s["y"] - 220) < half_w + 20)
    assert not overlap, s
    assert s["plate"][1] < 310                                       # 텐트를 판으로 안 봄


def test_full_plate_returns_none():
    blocks = [(150.0 + 50 * i, 190.0 + 50 * i, 200.0, 350.0, 35.0, WOOD) for i in range(3)]
    bgr, depth = render([PLATE] + blocks)
    s, why = D.find_spot(bgr, depth, K, cam_T())
    assert s is None and "빈 자리" in why


def test_no_purple():
    bgr, depth = render([])
    s, why = D.find_spot(bgr, depth, K, cam_T())
    assert s is None and "못 찾음" in why
