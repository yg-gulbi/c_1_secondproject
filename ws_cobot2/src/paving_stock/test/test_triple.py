"""적재대 3장 묶음 찾기 (triple.py). 가상 장면: 검은 판 위에 블록을 놓고 카메라에서 본 색과 깊이를 만듦."""
import itertools

import numpy as np
import pytest

from paving_stock import triple as TR

K = (909.5, 908.8, 654.0, 367.8)
T = np.array([[1.0, 0, 0, 290], [0, -1, 0, 100], [0, 0, -1, 460], [0, 0, 0, 1]])


def scene(mid, deg, layers, slots=(0, 1, 2), red=(), noise=0.7, seed=1):
    """블록 묶음 하나. slots: 남아 있는 자리, red: 불량 자리. (색, 깊이, 자리별 가운데)."""
    rng = np.random.default_rng(seed)
    v, u = np.mgrid[0:720, 0:1280].astype(np.float32)
    ray = np.stack([(u - K[2]) / K[0], (v - K[3]) / K[1], np.ones(u.shape)], -1) @ T[:3, :3].T
    z = np.full(u.shape, 11.0)
    img = np.full((*u.shape, 3), 35.0)
    t = np.radians(deg)
    a, b = np.array([np.cos(t), np.sin(t)]), np.array([-np.sin(t), np.cos(t)])
    at = {}
    for k in slots:
        c = np.array(mid) + b * (k - 1) * TR.WID
        at[k] = c
        for h in np.arange(11.0 + 5, 11.0 + 15 * layers + 0.1, 5.0):       # 옆면까지 보이게 5 mm 씩 쌓음
            p = T[:2, 3] + ray[..., :2] * ((h - T[2, 3]) / ray[..., 2])[..., None] - c
            s, w = p @ a, p @ b
            m = (abs(s) < 37.5) & (abs(w) <= 12.25) & (z < h)                  # 더 높은 것이 앞에 있으면 가려짐
            z[m] = h
            top = h > 11 + 15 * layers - 0.5
            img[m] = (150, 175, 190) if top else (90, 110, 125)
            img[m & (abs(w) > 11.9)] = 60                                   # 블록 사이 어두운 줄
            if top and k in red:
                img[m & (abs(s) < 15) & (abs(w) < 11.9)] = (60, 60, 210)
    depth = (z - T[2, 3]) / ray[..., 2] + rng.normal(0, noise, z.shape)
    return np.clip(img + rng.normal(0, 3, img.shape), 0, 255).astype(np.uint8), depth.astype(np.float32), at


def best(*a, **k):
    img, depth, at = scene(*a, **k)
    g = TR.find_groups(img, depth, K, T)
    return g[0], at


def check(g, at, deg):
    assert g["ok"], g["why"]
    assert abs((g["angle"] - deg + 90) % 180 - 90) < 1.6
    assert g["count"] == len(at)
    for c in at.values():
        assert min(np.hypot(b["x"] - c[0], b["y"] - c[1]) for b in g["blocks"]) < 2.5


@pytest.mark.parametrize("mid,deg", [((255, 80), 3), ((270, 150), 20), ((250, 40), -30), ((260, 100), 44), ((265, 120), 90), ((255, 60), 118)])
def test_three_anywhere_any_angle(mid, deg):
    g, at = best(mid, deg, 6)
    check(g, at, deg)
    assert g["layers"] == 6


@pytest.mark.parametrize("layers", [1, 3, 10, 12])
def test_heights(layers):
    g, at = best((260, 90), 5, layers)
    check(g, at, 5)
    assert g["layers"] == layers


@pytest.mark.parametrize("red", [r for n in (1, 2) for r in itertools.combinations(range(3), n)])
def test_red_blocks_do_not_fool_the_angle(red):
    g, at = best((260, 90), 8, 5, red=red)
    check(g, at, 8)


@pytest.mark.parametrize("slots", [(0, 1), (1, 2), (1,)])
def test_two_or_one_left(slots):
    g, at = best((260, 90), 12, 1, slots=slots)
    check(g, at, 12)


def test_gap_in_the_middle_is_not_called_three():
    img, depth, at = scene((260, 90), 5, 1, slots=(0, 2))
    assert sum(g["count"] for g in TR.find_groups(img, depth, K, T) if g["ok"]) == 2


def test_empty_plate():
    img, depth, _ = scene((260, 90), 0, 1, slots=())
    assert not [g for g in TR.find_groups(img, depth, K, T) if g["ok"]]


def stack(tops, deg=2, mid=(262, 85), layers=10):
    """맨 위층에 tops 자리만 있는 더미. (색, 깊이, 남은 자리)."""
    a, b = scene(mid, deg, layers - 1), scene(mid, deg, layers, slots=tops)
    m = b[1] < a[1] - 3
    return np.where(m[..., None], b[0], a[0]), np.where(m, b[1], a[1]).astype(np.float32), b[2]


@pytest.mark.parametrize("tops,deg", [((0,), 2), ((1,), 2), ((2,), 2), ((0, 1), 2), ((1, 2), 2), ((0, 2), 2), ((0, 1, 2), 2), ((1, 2), 60), ((0, 2), 100), ((2,), 150)])
def test_counts_each_line(tops, deg):
    img, depth, at = stack(tops, deg)
    s, = TR.find_stacks(img, depth, K, T)
    assert s["lines"] == [10 if k in tops else 9 for k in range(3)] and s["total"] == 27 + len(tops)
    assert [b["line"] for b in s["blocks"]] == [k + 1 for k in tops]
    for b, c in zip(s["blocks"], at.values()):
        assert np.hypot(b["x"] - c[0], b["y"] - c[1]) < 2.5


def test_line_two_layers_lower():
    a, b = scene((262, 85), 2, 6), scene((262, 85), 2, 8, slots=(0, 1))
    m = b[1] < a[1] - 3
    s, = TR.find_stacks(np.where(m[..., None], b[0], a[0]), np.where(m, b[1], a[1]).astype(np.float32), K, T)
    assert s["lines"] == [8, 8, 6] and s["total"] == 22
