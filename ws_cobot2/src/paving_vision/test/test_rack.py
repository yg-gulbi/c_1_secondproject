"""합성 영상으로 적재대 판정을 확인한다 (로봇·카메라 불필요)."""
import cv2
import numpy as np
import pytest
from paving_vision.geometry import posx_to_matrix
from paving_vision.rack import inspect_slot, vote

K = np.array([[909.5, 0, 654.1], [0, 908.8, 367.8], [0, 0, 1]])
BASE, XY = -38.39, (280.0, 100.0)


def look(n, red=0.0, dark=False, off=(0, 0), tilt=0.0, dz=0.0, cam_x=280.0):
    """n 층 쌓인 칸. red: 긴 방향으로 빨간 띠가 차지하는 비율."""
    T = posx_to_matrix([cam_x, 100, 420, 90, 180 - tilt, 90])
    v, u = np.mgrid[0:720, 0:1280]
    ray = np.stack([(u - K[0, 2]) / K[0, 0], (v - K[1, 2]) / K[1, 1], np.ones(u.shape)]).reshape(3, -1)
    d = T[:3, :3] @ ray
    depth = (BASE - T[2, 3]) / d[2]
    a = np.full(depth.shape, 128, np.uint8)
    light = np.full(depth.shape, 38, np.uint8)      # 검은 바닥
    if n:
        t = (BASE + n * 15 + dz - T[2, 3]) / d[2]
        px, py = T[0, 3] + d[0] * t - XY[0] - off[0], T[1, 3] + d[1] * t - XY[1] - off[1]
        top = (abs(px) < 12) & (abs(py) < 37.5)
        depth[top] = t[top]
        light[top] = 38 if dark else 180
        a[top & (abs(py) < 37.5 * red)] = 165
    lab = np.stack([light, a, np.full(depth.shape, 128, np.uint8)], 1).reshape(720, 1280, 3)
    return inspect_slot(lab, np.round(depth).reshape(720, 1280).astype(np.uint16), K, T, XY, BASE)


@pytest.mark.parametrize("tilt", [0, 12])
@pytest.mark.parametrize("n", range(7))
def test_count(n, tilt):
    r = look(n, tilt=tilt)
    assert (r["status"], r["count"]) == ("normal" if n else "empty", n)


def test_defective_even_when_shifted():
    for off in ((0, 0), (4, 4), (-4, -4)):
        assert look(3, red=0.4, off=off)["status"] == "defective"
        assert look(3, off=off)["status"] == "normal"


def test_doubtful_is_never_normal():
    assert look(3, red=0.08)["status"] == "unknown"           # 빨강이 조금
    assert look(3, dz=7)["status"] == "unknown"               # 층 사이 높이
    assert look(3, dark=True)["status"] == "unknown"          # 실물에서 빈 바닥을 3층으로 센 경우
    assert look(3, cam_x=700)["why"] == "화면 밖"


def test_vote():
    n, d = look(3), look(3, red=0.4)
    assert vote([n] * 9 + [d])["status"] == "normal"
    assert vote([n] * 6 + [d] * 4)["status"] == "unknown"
