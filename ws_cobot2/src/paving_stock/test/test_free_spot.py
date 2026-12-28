"""꺼낸 블록을 둘 빈 곳 찾기 (가상 장면)."""
import numpy as np
import pytest

from paving_stock.free_spot import find_free
from test_triple import K, T, scene

FIN = (10.2, 12.5)


def spot(mid, deg=0, layers=10, size=(75.0, 73.5), wall=True, extra=None):
    bgr, d, _ = scene(mid, deg, layers)
    from paving_stock.stock_depth import points_in_base
    P = points_in_base(d, K, T)
    for box in ([(325, 345, -200, 400, 28)] if wall else []) + (extra or []):       # 레고 벽 등
        m = (P[..., 0] > box[0]) & (P[..., 0] < box[1]) & (P[..., 1] > box[2]) & (P[..., 1] < box[3]) & (P[..., 2] < box[4])
        d[m] = T[2, 3] - box[4]
    return find_free(bgr, d, K, T, size, (*mid, deg), 95.0, FIN)


@pytest.mark.parametrize("mid,deg", [((259, 170), 0), ((259, 30), 0), ((255, 175), 25)])
def test_hand_clears_the_tall_stack(mid, deg):
    s = spot(mid, deg)
    assert s is not None and s["on_plate"] and s["z"] == 11.0
    t = np.radians(s["angle"])
    a, b = np.array([np.cos(t), np.sin(t)]), np.array([-np.sin(t), np.cos(t)])
    r = np.radians(deg)
    c, e = np.array([np.cos(r), np.sin(r)]), np.array([-np.sin(r), np.cos(r)])
    for x in np.linspace(-36, 36, 13):
        for y in np.linspace(-35, 35, 13):                                  # 더미의 모든 점이 몸통 밖
            q = np.array(mid) + x * c + y * e - (s["x"], s["y"])
            assert abs(q @ a) > 66 or abs(q @ b) > 86
    assert max(abs(60 * b[0]) + s["x"], s["x"]) < 326                       # 손가락이 레고 벽에 안 닿음


def test_no_room_beside_a_tall_stack_in_the_middle():
    ends = [(100, 420, -200, -25, 28), (100, 420, 222, 400, 28)]            # 판 양 끝 (버림판, 물건). 가상 판은 끝이 없음
    assert spot((259, 90), extra=ends) is None
    assert spot((259, 180), extra=ends) is not None


def test_things_on_the_plate_are_avoided():
    s = spot((259, 180), extra=[(240, 260, 20, 40, 30)])
    assert s is None or not (abs(s["x"] - 250) < 45 and abs(s["y"] - 30) < 45)
