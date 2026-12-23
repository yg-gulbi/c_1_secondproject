"""합성 영상으로 검출 -> BASE 좌표 변환을 확인한다 (로봇·카메라 불필요)."""
import cv2
import numpy as np
import pytest
from paving_vision.detector import find_blocks
from paving_vision.geometry import locate, merge_frames, posx_to_matrix

K = np.array([[909.5, 0, 654.1], [0, 908.8, 367.8], [0, 0, 1]])
TOP, BOARD = 75.0, 60.0


def camera(tilt=0.0):
    # 카메라가 아래를 보는 자세, 높이 500 mm
    return posx_to_matrix([500, 50, 500, 90, 180 - tilt, 90])


def project(p, T):
    c = T[:3, :3].T @ (np.asarray(p, float) - T[:3, 3])
    return [K[0, 0] * c[0] / c[2] + K[0, 2], K[1, 1] * c[1] / c[2] + K[1, 2]], c[2]


def scene(blocks, T, wood=(170, 175, 180), board=(120, 190, 200)):
    img = np.full((720, 1280, 3), (200, 180, 170), np.uint8)     # 책상
    img[:, 100:1200] = board
    depth = np.full((720, 1280), 440, np.uint16)
    for x, y, ang in blocks:
        r = np.radians(ang)
        a, b = np.array([np.cos(r), np.sin(r)]) * 37.5, np.array([-np.sin(r), np.cos(r)]) * 12
        pts, zs = zip(*[project([x + d[0], y + d[1], TOP], T) for d in (a + b, a - b, -a - b, -a + b)])
        poly = np.round(pts).astype(int)
        cv2.fillConvexPoly(img, poly, wood)
        m = np.zeros(depth.shape, np.uint8)
        cv2.fillConvexPoly(m, poly, 1)
        # 평면 위 각 픽셀의 정확한 깊이
        v, u = np.nonzero(m)
        ray = np.stack([(u - K[0, 2]) / K[0, 0], (v - K[1, 2]) / K[1, 1], np.ones(len(u))])
        depth[v, u] = np.round((TOP - T[2, 3]) / (T[:3, :3] @ ray)[2])
    return img, depth


@pytest.mark.parametrize("tilt", [0, 8])
@pytest.mark.parametrize("block", [(500, 50, 30), (560, 20, 100), (450, 90, 178)])
def test_position_and_angle(block, tilt):
    T = camera(tilt)
    img, depth = scene([block], T)
    dets = find_blocks(img)
    assert len(dets) == 1
    r = locate(dets[0], depth, K, T)
    assert np.hypot(r["x"] - block[0], r["y"] - block[1]) < 1.0
    assert abs(r["top_z"] - TOP) < 1.0
    assert abs((r["angle"] - block[2] + 90) % 180 - 90) < 1.0
    assert abs(r["length"] - 75) < 3 and abs(r["width"] - 24) < 3


def test_red_block_is_defective_and_wood_is_not():
    T = camera()
    assert find_blocks(scene([(500, 50, 0)], T, wood=(60, 40, 180))[0])[0].defective
    assert not find_blocks(scene([(500, 50, 0)], T)[0])[0].defective


def test_bluish_light():
    """실제 촬영본처럼 판의 노란기가 약해도 찾는다 (고정 기준값이면 실패)."""
    T = camera()
    img, _ = scene([(500, 50, 30)], T, wood=(165, 150, 150), board=(150, 160, 160))
    assert len(find_blocks(img)) == 1


def test_no_board_and_no_depth():
    assert find_blocks(np.full((720, 1280, 3), 128, np.uint8)) == []
    T = camera()
    img, depth = scene([(500, 50, 0)], T)
    assert locate(find_blocks(img)[0], depth * 0, K, T) is None


def test_merge_angle_wrap_and_flicker():
    b = dict(x=0.0, y=0.0, top_z=75.0, length=75.0, width=24.0, defective=False)
    frames = [[dict(b, angle=a)] for a in (179.0, 1.0, 0.0, 179.5, 0.5)]
    frames[0].append(dict(b, x=100.0, angle=0.0))        # 한 프레임에만 나온 오검출
    out = merge_frames(frames)
    assert len(out) == 1 and min(out[0]["angle"], 180 - out[0]["angle"]) < 1.0
