"""불량 판정 모듈 시험 (12-23 chan). 깊이로 블록을 찾고 → 그 윗면에서 RGB 판정. YOLO 는 가중치 없으면 None."""
import numpy as np
import pytest

from paving_stock import defect as D
from paving_stock.stock_depth import measure_rack, posx_to_T


def scene(red_l=None):
    import cv2
    f, h = 640.0, 480.0
    tcp = [229.0, 40.0, h, 0.0, 180.0, 0.0]
    v, u = np.mgrid[0:480, 0:640]

    def on(z, lx, ly):
        s = (h - z) / f
        return (abs((u - 320) * s) < lx) & (abs((v - 240) * s) < ly)
    depth = np.full((480, 640), h - 12.0, np.float32)
    block = on(27.0, 12, 37.5)
    depth[block] = h - 27.0
    lab = np.zeros((480, 640, 3), np.uint8)
    lab[:] = (38, 128, 128)
    lab[block] = (140, 130, 145)
    if red_l is not None:
        lab[on(27.0, 12, 25) & ~on(27.0, 12, 8)] = (red_l, 175, 155)
    bgr = cv2.cvtColor(lab, cv2.COLOR_LAB2BGR)
    K = (f, f, 320.0, 240.0)
    r = measure_rack([depth], None, K, tcp, np.eye(4), slots={4: (229.0, 40.0)})[0][0]   # 개수·위치는 깊이만
    return bgr, r, K, posx_to_T(tcp)


@pytest.mark.parametrize("red_l", [60, 82, 120])
def test_rgb_finds_red_defect(red_l):
    bgr, r, K, T = scene(red_l)
    assert r["ok"] and r["count"] == 1
    out = D.make("rgb").check(bgr, r, K, T)
    assert out["defect"] is True and out["score"] > 0.15


def test_rgb_normal_block():
    bgr, r, K, T = scene(None)
    assert D.make("rgb").check(bgr, r, K, T)["defect"] is False


def test_yolo_without_weights_is_unknown_and_both_falls_back():
    bgr, r, K, T = scene(82)
    y = D.YoloDefect(model="/nonexistent/best.pt")
    assert not y.ready() and y.check(bgr, r, K, T)["defect"] is None
    b = D.BothDefect(model="/nonexistent/best.pt")
    assert b.check(bgr, r, K, T)["defect"] is True          # RGB 가 불량이면 불량


def test_inspector_plugs_into_judge_shape():
    bgr, r, K, T = scene(82)
    inspect = D.make("rgb").inspector(bgr, K, T)
    assert inspect(r) is True and inspect({"slot": 1}) is None


def test_auto_prefers_yolo_and_falls_back_to_rgb():
    bgr, r, K, T = scene(82)
    a = D.make("auto", "/nonexistent/best.pt")
    assert a.check(bgr, r, K, T)["defect"] is True          # YOLO 없음 → RGB
    a.yolo.model = object()
    box = lambda c: [(np.float32([[0, 0], [640, 0], [640, 480], [0, 480]]), c, 0.9)]
    a.yolo._detect = lambda _: box(0)
    assert a.check(bgr, r, K, T)["defect"] is False         # YOLO 가 답하면 그 답
    a.yolo._detect = lambda _: []
    assert a.check(bgr, r, K, T)["defect"] is True          # 검출 없음 → RGB
    a.yolo._detect = lambda _: 1 / 0
    assert a.check(bgr, r, K, T)["defect"] is True          # 추론 오류 → RGB
    assert a.inspector(bgr, K, T)({"slot": 1}) is None
