"""결과 그림: 색과 방향이 실제 높이와 맞는지."""
import numpy as np
from test_depth_step import BLOCK, BY_ID, CELLS, FRAME, K, P1, cam, full
from test_depth_step import render as scene_depth

from paving_inspect.depth_step_view import MARGIN, SCALE, render, render_camera


def pixel(img, cid, du=-6.0):
    """칸 가운데에서 살짝 옆 (글자가 없는 곳) 의 색. 오른쪽 +X, 위 +Y."""
    pts = np.array([FRAME.to_base(*c.center_uv) for c in CELLS])
    x0, y1 = pts[:, 0].min() - BLOCK['length'] / 2 - MARGIN, pts[:, 1].max() + BLOCK['width'] / 2 + MARGIN
    x, y = FRAME.to_base(*BY_ID[cid].center_uv)
    return img[int((y1 - y) * SCALE), int((x + du - x0) * SCALE)].astype(int)


def test_high_block_is_red_low_is_blue_and_not_flipped():
    d = [scene_depth(cam(), dz={1: 3.0, 12: -3.0})] * 2
    img = render(d, K, cam(), CELLS, FRAME, BLOCK, full(d, cam()))
    b, g, r = pixel(img, 1)
    assert r > b + 40              # 기준면이 높은 블록 쪽으로 조금 끌려가 색이 옅어진다
    b, g, r = pixel(img, 12)
    assert b > r + 40
    assert pixel(img, 5).min() > 200


def test_draws_even_without_level_or_depth():
    for d in ([scene_depth(cam(), gone=range(1, 13))] * 2, [np.zeros((720, 1280), np.uint16)] * 2):
        assert render(d, K, cam(), CELLS, FRAME, BLOCK, full(d, cam())).ndim == 3


def test_camera_view_marks_cells_where_blocks_are():
    """실시간 화면: 원본 화면 비율, 높은 칸은 붉고 도로면은 파랗다. 기준면을 못 찾아도 그린다."""
    T, d = cam(), scene_depth(cam(), dz={5: 3.0})
    img = render_camera(d, K, T, CELLS, FRAME, BLOCK, full([d], T), 'x', width=d.shape[1])
    assert img.shape == (*d.shape, 3)

    def at(xy, z):
        c = T[:3, :3].T @ (np.array([*xy, z]) - T[:3, 3])
        return img[int(K[1, 1] * c[1] / c[2] + K[1, 2]), int(K[0, 0] * c[0] / c[2] + K[0, 2])].astype(int)
    x, y = FRAME.to_base(*BY_ID[5].center_uv)
    b, g, r = at((x - 30, y + 6), 30)
    assert r > b + 40
    b, g, r = at(FRAME.to_base(210, -39), 13)
    assert b > r + 60
    e = scene_depth(T, gone=range(1, 13))
    assert render_camera(e, K, T, CELLS, FRAME, BLOCK, full([e], T), 'x').ndim == 3


def test_pattern_cells_are_drawn():
    d = [scene_depth(cam(), dz={2: 3.0}, cells=P1)] * 2
    r = full(d, cam(), P1)
    assert render(d, K, cam(), P1, FRAME, BLOCK, r).ndim == 3
    assert render_camera(d[0], K, cam(), P1, FRAME, BLOCK, r, 'x').ndim == 3
