"""F17-1 돌기 없는 벽의 안쪽 면과 날 사이의 간격. 합성 영상만 사용한다."""
from dataclasses import replace

import numpy as np
import pytest

from paving_flatten.site import Area

DRAWN = Area(304.79, 80.21, (508., -119.), 0.)
K = np.array([[900., 0, 640], [0, 900., 360], [0, 0, 1]])
T = np.diag([1., -1., -1., 1.])
T[:3, 3] = [*DRAWN.to_base([55., DRAWN.width / 2]), 288.6]


def photograph(real, *, texture=False, single=False, camera=T):
    """높이 28.6 mm의 안쪽 선. 가까운 끝벽과 양 옆벽만 보인다."""
    cv2 = pytest.importorskip("cv2")
    left, length, width = (0., real.length, real.width) if not single else (-300., 600., 500.)
    uv = [[left, 0], [length, 0], [length, width], [left, width]]
    xyz = np.column_stack([real.to_base(uv), np.full(4, 28.6)])
    q = (xyz - camera[:3, 3]) @ camera[:3, :3] @ K.T
    pixels = q[:, :2] / q[:, 2:]
    mask = np.zeros((720, 1280), np.uint8)
    cv2.fillConvexPoly(mask, np.round(16 * pixels).astype(np.int32), 1, shift=4)
    image = np.full((*mask.shape, 3), (140, 62, 27), np.uint8)
    image[mask > 0] = (22, 141, 190)
    if texture:
        grain = np.random.default_rng(7).integers(0, 40, (120, 214), np.uint8)
        image += (mask * cv2.resize(grain, (1280, 720)))[..., None]
    return cv2.GaussianBlur(image, (0, 0), .9)


@pytest.mark.parametrize("dx,dy,covered", [(1., -1., False), (-1., 1., True)])
def test_f17_1_actual_width_and_three_visible_gaps(dx, dy, covered):
    pytest.importorskip("cv2")
    from paving_flatten import blade, rim

    real = replace(DRAWN, center=tuple(np.add(DRAWN.center, [dx, dy])), yaw=.4, width=DRAWN.width - 1)
    image = photograph(real, texture=covered)
    hide = None
    if covered:
        hide = (730, 430, 930)
        image[430:, 730:930] = 20
    camera = T.copy()
    camera[:3, 3] = [*DRAWN.center, 480.]
    overview = photograph(real, camera=camera)
    ref, _ = rim.heading(overview, K, camera, DRAWN)
    assert abs(ref.yaw - real.yaw) < .1
    found, info = rim.find(image, K, T, ref, hide=hide)
    assert found.yaw == ref.yaw
    assert info["inward_mm"][1] is None and found.inset[1] == rim.LIMIT
    width = found.width - sum(found.inset[2:])
    assert width < DRAWN.width and abs(width - real.width) <= 1.

    # 폭 방향으로 놓인 날의 가운데가 중심선에서 1.4 mm 벗어나 있다.
    c, s = np.cos(np.radians(real.yaw)), np.sin(np.radians(real.yaw))
    pose = np.eye(4)
    pose[:3, :3] = [[-s, c, 0], [c, s, 0], [0, 0, -1]]
    pose[:3, 3] = [*real.to_base([25., real.width / 2 + 1.4]), 82.]
    gaps = blade.gaps(np.array([0., 0., 37.6, 0., 0., 0.]), pose, found)
    # 실제 날의 최대 반두께 3.4 mm와 반폭 37.5 mm에서 직접 구한 간격. 반대편 끝은 화면 밖이다.
    expected = [25. - 3.4, real.width / 2 + 1.4 - 37.5, real.width / 2 - 1.4 - 37.5]
    assert gaps[[0, 2, 3]] == pytest.approx(expected, abs=1.)
    assert gaps[3] < 1.              # 도면 폭만 적용하면 1.2 mm로 잘못 통과하는 자리


def test_f17_1_local_view_cannot_determine_full_direction():
    from paving_flatten import rim

    assert rim.both_visible((720, 1280), K, T, DRAWN, None)
    assert not rim.both_visible((360, 1280), K, T, DRAWN, None)
    # 960 화소로 자르면 양옆은 보이지만 길이 방향의 절반도 관측하지 못한다.
    assert rim.both_visible((720, 960), K, T, DRAWN, None)
    with pytest.raises(ValueError):
        rim.heading(photograph(DRAWN)[:, :960], K, T, DRAWN)


@pytest.mark.parametrize("offset", [-2.2, 2.2])
def test_f19_1_centerline_uses_both_edges(offset):
    from paving_flatten import rim
    real = replace(DRAWN, center=tuple(np.add(DRAWN.center, [0., offset])), yaw=.3, width=DRAWN.width - 1.)
    camera = T.copy()
    camera[:3, 3] = [*DRAWN.center, 480.]
    image = photograph(real, camera=camera)
    old, _ = rim.heading(image, K, camera, DRAWN)
    area, evidence = rim.heading(image, K, camera, DRAWN, centerline=True)
    assert old.center == DRAWN.center
    assert area.center == pytest.approx(real.center, abs=.25)
    assert area.yaw == pytest.approx(real.yaw, abs=.1)
    assert evidence["side_inset_mm"] == pytest.approx(.5, abs=.35)


def test_f17_1_far_end_needs_margin_for_mount_error():
    from paving_flatten import blade, rim

    area = rim.Boundary(DRAWN.length, DRAWN.width, DRAWN.center, 0., (0., 5., 0., 0.), (-130., -130.))
    pose = np.eye(4)
    pose[:3, :3] = [[0, 1, 0], [1, 0, 0], [0, 0, -1]]
    pose[:3, 3] = [*area.to_base([279., area.width / 2 + .5]), 82.]
    tip = np.array([0., 0., 37.6, 0., 0., 0.])
    assert blade.gaps(tip, pose, area).min() > 2.
    assert blade.gaps(tip, pose, area, guard=True).min() < 1.


@pytest.mark.parametrize("kind", ["blank", "single", "hidden", "narrow", "wide"])
def test_f17_1_no_wall_estimate_with_insufficient_evidence(kind):
    pytest.importorskip("cv2")
    from paving_flatten import rim

    error = {"narrow": -6., "wide": 6.}.get(kind, 0.)
    image = photograph(replace(DRAWN, width=DRAWN.width + error), single=kind == "single")
    hide = (0, 0, 1280) if kind == "hidden" else None
    if kind == "blank":
        image.fill(128)
    with pytest.raises(ValueError):
        rim.find(image, K, T, DRAWN, hide=hide)


@pytest.mark.parametrize("seed", [9, 17])
def test_f17_1_noise_is_not_a_boundary(seed):
    pytest.importorskip("cv2")
    from paving_flatten import rim

    image = np.random.default_rng(seed).integers(0, 256, (720, 1280, 3), np.uint8)
    with pytest.raises(ValueError):
        rim.find(image, K, T, DRAWN)
