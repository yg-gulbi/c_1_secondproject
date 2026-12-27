"""F16-3, F16-4. 이동 중 부분 지도와 정지 촬영을 분리한다. 카메라와 로봇은 사용하지 않는다."""
import json
from dataclasses import replace
from types import SimpleNamespace

import numpy as np
import pytest

from paving_flatten import lookahead as la, sand_sim as sim
from paving_flatten.site import Area

AREA = Area(304.79, 80.21, (0., 0.), 0.)
INFO = dict(valid=True, plan_ready=True, placed_by="bed", T_color_cloud_from="카메라 공장 보정값",
            cloud_frame="depth", stamp=[101., 101.3], known=1., missing=0., occluded=0., z_max=45.,
            bed_faces=[[.5, .6]] * 3, bed_shift=[1.5, -.1, .2], frames=10)
Z = np.full(sim.SHAPE, 22.)
ACT = np.array([20., 40., 280., 40., 0., 24., 24., 0.])


def test_f16_3_lifted_view_needs_whole_area_outside_blade():
    pytest.importorskip("cv2")
    camera = np.array([[800., 0, 640], [0, 800., 360], [0, 0, 1.]]), (720, 1280)
    he = np.diag([-1., -1., 1., 1.])
    he[:3, 3] = 0, 80, -200
    view = [0, -80, 300, 0, 180, 0]
    assert la.covers(AREA, view, he, camera)
    assert not la.covers(AREA, view, he, None)
    assert not la.covers(AREA, [300, *view[1:]], he, camera)              # 한쪽 벽이 화면 밖
    assert not la.covers(AREA, [0, -80, 90, 0, 180, 0], he, camera)       # 가까운 쪽 깊이 부족
    he[1, 3] = 0
    assert not la.covers(AREA, [0, 0, 300, 0, 180, 0], he, camera)        # 날이 가운데를 가림


def test_f16_3_only_new_full_stationary_measurement_can_skip_view():
    last = dict(INFO, stamp=[99.7, 100.]), 20.
    assert la.full_measurement(INFO, last, 21.)
    for changes in (dict(stamp=[100.99, 101.3]), dict(stamp=[102., 101.]), dict(stamp=[101., np.nan]),
                    dict(placed_by="site"), dict(T_color_cloud_from="TF"), dict(cloud_frame="other"),
                    dict(valid=False), dict(plan_ready=False), dict(known=.99), dict(occluded=.1), dict(missing=.01),
                    dict(bed_faces=[]), dict(bed_faces=[[np.nan, .5]] * 3), dict(bed_shift=[]),
                    dict(bed_shift=[0., 0., -1.51])):
        assert not la.full_measurement(dict(INFO, **changes), last, 21.), changes


def test_f16_4_match_checks_shape_average_block_and_dig():
    assert la.match(Z, Z + 1., 2., 2.5)
    assert not la.match(Z, Z, 2., 2.51)
    assert not la.match(Z, Z + 2., 2., 2.)
    bump = Z.copy()
    bump[10:25, 10:25] += 3.
    assert np.abs(bump - Z).mean() < 1.5 and not la.match(Z, bump, 2., 2.)
    assert not la.match(Z, Z * np.nan, 2., 2.)
    assert not la.match(Z[:1], Z, 2., 2.)
    assert not la.match(Z, Z[:, :1], 2., 2.)


def proposal():
    return dict(order=[2, 0], acts=[(ACT + i).tolist() for i in range(4)], scores=[1., None, .5, None])


def sweep(tmp_path, act=ACT):
    live = la.LiveSweep(None, tmp_path, 2, AREA, INFO, Z, act, sim.Params(), "/test", True)
    live.folder.mkdir()
    return live


def test_f16_4_candidates_are_specific_to_this_step_and_map(tmp_path):
    live = sweep(tmp_path)
    log = []
    assert live.candidates(2, Z, live.p, log.append) == {}
    result = proposal()
    live.proposal = Z, result
    assert live.candidates(3, Z, live.p, log.append) == {}
    assert live.candidates(2, Z + 2., live.p, log.append) == {}
    assert live.candidates(2, Z, replace(live.p, dig=1.), log.append) == {}
    options = live.candidates(2, Z, live.p, log.append)
    assert list(options) == [2, 0] and np.array_equal(options[2], ACT + 2)
    result["order"] = [-1, True, 4]
    assert live.candidates(2, Z, live.p, log.append) == {}
    result["order"] = [1]
    assert live.candidates(2, Z, live.p, log.append) == {}               # 비교하지 않은 방향의 점수는 None
    result["order"] = [2]
    for invalid in ([1.], [np.nan] * 8):
        result["acts"][2] = invalid
        assert live.candidates(2, Z, live.p, log.append) == {}


@pytest.mark.parametrize("reverse, age", [(False, .1), (True, .1), (False, la.TTL + .1), (True, -.1)])
def test_f16_4_rerank_only_recent_observations_behind_blade(tmp_path, monkeypatch, reverse, age):
    live = sweep(tmp_path, ACT[[2, 3, 0, 1, 4, 5, 6, 7]] if reverse else ACT)
    grid = Z + .5
    grid[:, 4] = np.nan
    ranked = []

    def call(op, *args, **kwargs):
        if op == "map":
            assert args[:3] == (2, AREA, INFO["z_max"])
            return grid
        assert op == "preview" and args[1:] == (2, live.p)
        ranked.append(args[0])
        return proposal()

    live.accelerator = SimpleNamespace(call=call)
    tool = np.eye(4)
    points = np.array([[0., 0., 25.], [999., 0., 25.], [0., 0., -1.], [np.nan, 0., 15.]])
    live.update(points, np.eye(4), 98., tool)                           # 중간까지만 쓴 상태
    assert live.partial is None
    u = 65 if reverse else 235
    tool[:2, 3] = AREA.to_base([u, 40])
    live.update(points, np.eye(4), 99., tool)
    assert live.observed.is_set()
    cells = (np.arange(sim.SHAPE[0]) + .5) * sim.CELL
    behind = (cells - u if reverse else u - cells) > live.p.blade / 2
    mask = np.isfinite(grid) & behind[:, None]
    with np.load(live.folder / "cloud_0002.npz") as saved:
        assert np.array_equal(saved["behind"], mask)
        assert np.array_equal(saved["points"], points[:1])

    predicted = Z - .5
    monkeypatch.setattr(la.sim, "Bed", lambda *a: SimpleNamespace(push=lambda act: SimpleNamespace(z=predicted)))
    monkeypatch.setattr(la, "time", SimpleNamespace(time=lambda: 99. + age, monotonic=lambda: 0.))
    # 만료된 관측을 버린 뒤 다음 프레임을 기다리지 않도록 한 번만 반복한다.
    checks = iter([False, True])
    monkeypatch.setattr(live.stop, "is_set", lambda: next(checks))
    live._preview()
    counts = [json.loads(row)["observed"] for row in (live.folder / "candidates.jsonl").read_text().splitlines()]
    assert np.array_equal(ranked[0], predicted)
    if 0 <= age <= la.TTL:
        assert counts == [0, mask.sum()]
        assert np.array_equal(ranked[1], np.where(mask, grid, predicted))
    else:
        assert counts == [0] and len(ranked) == 1


@pytest.mark.parametrize("index,value", [(0, -100.), (3, 90.), (4, 91.), (6, 1e6), (5, -100.), (7, -8.)])
def test_f16_4_outside_action_never_goes_to_the_robot(index, value):
    act = ACT.copy()
    act[index] = value
    with pytest.raises(ValueError):
        la.validated_action(act)
