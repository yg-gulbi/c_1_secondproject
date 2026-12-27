"""F16-3 이동 중 깊이 지도. 로봇이나 ROS에 연결하지 않는다."""
import numpy as np
import pytest

from paving_flatten import height_map as hm, sand_sim as sim
from paving_flatten.moving_map import MovingMap, pose_at
from paving_flatten.site import Area

AREA = Area(304.79, 80.21, (510.3, -114.7), 8.6)
T = hm.posx_to_matrix([500, -130, 410, 9, 180, 0])


def camera(uvh, transform=T):
    uvh = np.asarray(uvh, float)
    base = np.column_stack([AREA.to_base(uvh[:, :2]), uvh[:, 2]])
    return hm.transform(base, np.linalg.inv(transform))


def test_f16_3_pose_at_wrap():
    history = [(1., [0, 0, 20, 179, 180, 0]), (1.08, [4, 2, 20, -179, 180, 0])]
    assert pose_at(history, 1.04) == pytest.approx(hm.posx_to_matrix([2, 1, 20, 180, 180, 0]))
    assert pose_at(history, 1.) == pytest.approx(hm.posx_to_matrix(history[0][1]))
    assert pose_at(history, 1.08) == pytest.approx(hm.posx_to_matrix(history[1][1]))


def test_f16_3_pose_drops_missing_late_or_impossible_samples():
    h = [(1., [0.] * 6), (1.05, [0.] * 6)]
    for bad in ([], h[:1], h[::-1], h + [h[-1]], h + [(1.5, [0.] * 6)], [h[0], (1.2, [0.] * 6)]):
        assert pose_at(bad, 1.03) is None
    for stamp in (0.9, 1.2, np.nan):
        assert pose_at(h, stamp) is None
    for pose in ([1], [np.inf] * 6, [15, 0, 0, 0, 0, 0], [0, 0, 0, 10, 0, 0]):
        assert pose_at([h[0], (1.05, pose)], 1.03) is None


@pytest.mark.parametrize("device", ["cpu", "cuda"])
def test_f16_3_same_as_stationary_in_visible_cells(device):
    torch = pytest.importorskip("torch")
    if device == "cuda" and not torch.cuda.is_available():
        pytest.skip("GPU 없음")
    u, v = np.meshgrid(np.arange(0.25, 305, .5), np.arange(0.25, 80, .5), indexing="ij")
    cloud = np.stack([u, v, 20 + .02 * u + .01 * v], axis=-1).reshape(-1, 3)
    want = hm.plan_grid(hm.build(cloud, AREA.length, AREA.width), sim.SHAPE, sim.CELL)
    z, mask = MovingMap(AREA, 45, device).update(camera(cloud), T, 1.)
    assert z.shape == mask.shape == sim.SHAPE and mask.dtype == bool
    assert mask.sum() == 149 * 37 and not mask[[0, -1]].any() and not mask[:, [0, -1]].any()
    assert z[mask] == pytest.approx(want[mask], abs=.001)
    assert np.isnan(z[~mask]).all()


def test_f16_3_missing_expires_occlusion_clears_and_near_depth_is_excluded():
    pytest.importorskip("torch")
    m = MovingMap(AREA, 45, "cpu")
    points = [[20, 40, h] for h in (8, 19, 21, 34)]
    thin = [[60, 40, 15]] * 2
    z, mask = m.update(camera(points + thin), T, 1.)
    assert mask.sum() == 1 and z[mask].item() == pytest.approx(20)
    assert m.update(camera([[80, 40, 22]] * 3), T, 1.1)[1].sum() == 2
    assert m.update(np.empty((0, 3)), T, 1.35)[1].sum() == 1
    assert not m.update(np.full((5, 3), np.nan), T, 1.5)[1].any()
    assert m.update(camera(points), T, 2.)[1].any()
    assert not m.update(camera(points + [[20, 40, 70]]), T, 2.1)[1].any()
    assert not m.update(camera(points[:2]), T, 2.2)[1].any()
    close = T.copy()
    close[2, 3] = 260
    assert not m.update(camera(points, close), close, 2.3)[1].any()
    assert z[mask].item() == pytest.approx(20)             # 이전에 반환한 지도는 바꾸지 않는다


def test_f16_3_moving_camera_updates_the_same_cell():
    pytest.importorskip("torch")
    history = [(1., [500, -130, 410, 9, 180, 0]), (1.08, [504, -128, 410, 11, 180, 0])]
    m = MovingMap(AREA, 45, "cpu")
    _, before = m.update(camera([[20, 40, 25]] * 3), T, 1.)
    now = hm.posx_to_matrix([502, -129, 410, 10, 180, 0])
    points = camera([[20, 40, 21]] * 3, now)
    z, after = m.update(points, pose_at(history, 1.04), 1.04)
    assert np.array_equal(before, after) and after.sum() == 1
    assert z[after].item() == pytest.approx(21)


def test_f16_3_no_reuse_after_bad_input():
    pytest.importorskip("torch")
    m = MovingMap(AREA, 45, "cpu")
    x = camera([[20, 40, 15]] * 3)
    m.update(x, T, 3.)
    for stamp in (1., 3., np.inf, np.nan):
        with pytest.raises(ValueError):
            m.update(x, T, stamp)
    for transform in (T[:3], T * np.nan, np.diag([1, 1, -1, 1]), np.diag([1, 1, 2, 1])):
        with pytest.raises(ValueError):
            m.update(x, transform, 4.)
    with pytest.raises(ValueError):
        m.update(x[:, :2], T, 4.)
    assert not m.update(np.zeros((3, 3)), T, 4.)[1].any()
