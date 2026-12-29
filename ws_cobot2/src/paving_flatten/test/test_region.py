"""V2-1 ~ V2-5, V2-14: docs/parts/flatten/design-v2.md

실제 지도로도 확인하려면 CURBS=폴더(map.npz, raw.npz, result.json 이 든 폴더들의 부모)를 준다.
"""
import json
import os
from dataclasses import replace
from pathlib import Path

import numpy as np
import pytest

from paving_flatten import region, sand_sim as sim
from paving_flatten.site import Area

BED = Area(304.79, 80.21, (508.19, -120.36), 0.3)
SHAPE = (152, 40)
U, V = region.grid(SHAPE)


def at(u, v, long, wide, yaw=0.0):
    """인도 좌표의 네모 → BASE 네모."""
    return Area(long, wide, tuple(BED.to_base([u, v])), BED.yaw + yaw)


def corners(a):
    c, s = np.cos(np.radians(a.yaw)), np.sin(np.radians(a.yaw))
    return [(a.center[0] + x * c - y * s, a.center[1] + x * s + y * c) for x, y in ((i * a.length / 2, j * a.width / 2) for i, j in ((-1, -1), (1, -1), (1, 1), (-1, 1)))]


def test_v2_1_region():
    rng = np.random.default_rng(1)
    fine = (np.arange(20) + 0.5) / 20 * sim.CELL - 1                   # 칸 하나를 0.1 mm 간격으로 나눈 점
    for yaw in np.linspace(-90, 90, 10):
        r = Area(rng.uniform(40, 150), rng.uniform(30, 70), (rng.uniform(420, 600), rng.uniform(-150, -90)), yaw)
        u, v, a, b, t = region.local(r, BED)
        c, s = np.cos(np.radians(t)), np.sin(np.radians(t))
        got = [(u + x * a * c - y * b * s, v + x * a * s + y * b * c) for x, y in ((-1, -1), (1, -1), (1, 1), (-1, 1))]
        w = np.radians(BED.yaw)                                        # BASE 모서리를 인도 좌표로 직접 바꾼 값
        want = [((x - BED.center[0]) * np.cos(w) + (y - BED.center[1]) * np.sin(w) + BED.length / 2, -(x - BED.center[0]) * np.sin(w) + (y - BED.center[1]) * np.cos(w) + BED.width / 2) for x, y in corners(r)]
        assert np.abs(np.subtract(got, want)).max() < 0.01

        p = np.stack(np.broadcast_arrays(U[..., None, None] + fine[:, None], V[..., None, None] + fine), -1)
        x, y = (p[..., 0] - u) * c + (p[..., 1] - v) * s, (p[..., 1] - v) * c - (p[..., 0] - u) * s
        out = np.maximum(np.abs(x) - a, np.abs(y) - b)                 # 음수면 네모 안
        hand, got = (out < 0).any((2, 3)), region.covered([(u, v, a, b, t)], SHAPE)
        assert (got | ~hand).all() and (np.abs(out).min((2, 3))[got & ~hand] < 0.15).all()       # 0.1 mm 점으로 놓친 아주 얇은 겹침만 다르다

    m = region.covered([region.local(at(100, 40, 50, 24), BED)], SHAPE)      # u 75~125, v 28~52
    i, j = np.nonzero(m)
    assert (i.min(), i.max(), j.min(), j.max()) == (37, 62, 14, 25) and m.sum() == 26 * 12


def test_v2_1_narrow_gap_joins_region():
    t = region.task(BED, at(150, 45.1, 100, 70.2), target=22.5)        # 아래쪽 연석에서 10 mm 떨어짐
    assert t.region[75, 0] and t.region[75].all() and not t.region[40].any()
    t = region.task(BED, at(150, 60.1, 100, 40.2), target=22.5)        # 40 mm 떨어지면 넣지 않는다
    assert not t.region[75, :19].any() and t.region[75, 20:].all()


def bumpy(rng, top=30.0, stud=1.8):
    """돌기가 있는 가상 연석과 자갈의 점 (인도 좌표). 돌기는 16 mm 마다 지름 9.6 mm."""
    u, v = rng.uniform(-16, BED.length + 16, 400000), rng.uniform(-16, BED.width + 16, 400000)
    wall = (u < 0) | (u > BED.length) | (v < 0) | (v > BED.width)
    on = np.hypot((u + 8) % 16 - 8, (v + 8) % 16 - 8) < 4.8
    return np.column_stack([u, v, np.where(wall, top - stud * ~on, 22.0) + rng.normal(0, 0.5, u.size)])


def test_v2_2_curb_top():
    rng = np.random.default_rng(2)
    low = bumpy(rng, stud=0.0)
    assert region.curb_top(low, BED) == pytest.approx(30.0, abs=0.1)
    p = bumpy(rng)                                                     # 돌기가 있으면 돌기 사이 윗면을 본다 (넓이의 72%)
    lo, hi = np.quantile(p[(p[:, 2] > 26)][:, 2], [0.4, 0.6])
    assert lo - 0.1 < region.curb_top(p, BED) < hi + 0.1
    with pytest.raises(ValueError):
        region.curb_top(low[(low[:, 0] > 20) & (low[:, 0] < 60) & (low[:, 1] > 20) & (low[:, 1] < 60)], BED)


@pytest.mark.skipif("CURBS" not in os.environ, reason="실제 지도 폴더 없음")
@pytest.mark.parametrize("name, want", [("20261224_211407_312691_map_0", 29.77), ("20261224_211407_312691_map_15", 29.74), ("20261224_202451_671638_map_3", 29.82)])
def test_v2_2_real_curb_top(name, want):
    d = Path(os.environ["CURBS"]) / name
    m, T = np.load(d / "map.npz"), np.array(json.loads((d / "result.json").read_text())["T_base_cloud"])
    p = np.load(d / "raw.npz")["points"].astype(float) @ T[:3, :3].T + T[:3, 3]
    area = Area(float(m["size"][0]), float(m["size"][1]), tuple(m["center"].astype(float)), float(m["yaw"]))
    assert region.curb_top(area.to_local(p), area) == pytest.approx(want, abs=0.05)


def test_v2_3_request():
    box = dict(center=[508.0, -120.0], length=150.0, width=80.0, yaw=12.0)
    area, blocks, d = region.request(dict(region=box))
    assert (area.length, area.width, area.center, area.yaw, blocks, d) == (150.0, 80.0, (508.0, -120.0), 12.0, [], None)
    assert region.request(dict(region=box, d=5))[2] == 5.0 and region.request(dict(region=box, d=0))[2] == 0.0
    assert len(region.request(dict(region=box, exclude=[box, box]))[1]) == 2
    for bad in (dict(region=box, d=-1), dict(region=box, d=25), {}, dict(region=dict(box, length=0)), dict(region=dict(box, width=20)), dict(region=dict(length=100, width=50)),
                dict(region=dict(box, center=[1, 2, 3])), dict(region=box, exclude=[dict(center=[0, 0])]), dict(region=dict(box, yaw=float("nan")))):
        with pytest.raises(ValueError) as e:
            region.request(bad)
        assert str(e.value)


def test_v2_4_judge():
    t, flat = region.task(BED, BED, target=22.5), np.full(SHAPE, 22.5)
    assert t.judge(flat)["flat"] and t.judge(flat)["spots"] == []
    q = t.judge(flat + 2)
    assert not q["flat"] and q["worst_mm"] == 2.0 and q["remove_mL"] > 0 and q["fill_mL"] == 0
    for u, v in ((60, 40), (150, 25), (262, 55)):                      # 지름 30 mm, 깊이 3 mm 크레이터
        q = t.judge(flat - 3.0 * (np.hypot(U - u, V - v) < 15))
        x, y = BED.to_base([u, v])
        assert not q["flat"] and len(q["spots"]) == 1 and np.hypot(q["spots"][0]["x"] - x, q["spots"][0]["y"] - y) < 4 and q["spots"][0]["dz"] < -1.5
    for cut in (np.s_[:4], np.s_[-4:], np.s_[:, :4], np.s_[:, -4:]):   # 연석 옆 둔덕. 날이 닿지 않는 첫 칸을 빼고 폭 6 mm
        z = flat.copy()
        z[cut] += 2.0
        assert not t.judge(z)["flat"] and np.abs(t.means(z)[0]).max() < 1.5     # 24 mm 네모로는 보이지 않는다
        assert t.judge(np.where(z > 23, 22.5 + 1.4, z))["flat"]

    b = region.task(BED, at(180, 40.1, 160, 80.2), [at(90, 40.1, 20, 80.2)], target=22.5)
    end = np.flatnonzero(~b.ground.any(1)).max() + 1                   # 블록이 끝난 줄
    z = flat.copy()
    z[end:end + 4] += 2.0
    assert not b.judge(z)["flat"] and region.task(BED, at(180, 40.1, 120, 80.2), target=22.5).judge(z)["flat"]


def test_v2_5_volumes():
    t = region.task(BED, BED, target=22.5)
    full = 304 * 80 / 1000
    for off in (-3.0, -2.0, 2.0, 4.0):                                 # 고르게 더하거나 뺀 지도: 허용 범위 ±1.5 mm 를 벗어난 만큼
        q = t.judge(np.full(SHAPE, 22.5 + off))
        want = (abs(off) - 1.5) * full
        assert q["fill_mL" if off < 0 else "remove_mL"] == pytest.approx(want, rel=0.05) and q["remove_mL" if off < 0 else "fill_mL"] == 0
    rng = np.random.default_rng(5)
    for hole, deep, area in ((np.abs(U - 150) < 60, 5.0, 120 * 80), ((np.abs(U - 150) < 30) & (np.abs(V - 40) < 30), 4.0, 60 * 60), ((np.abs(U - 90) < 20) & (np.abs(V - 40) < 16), -6.0, 40 * 32)):
        for noise in (0.0, 0.3):
            q = t.judge(22.5 - deep * hole + rng.normal(0, noise, SHAPE))
            assert q["fill_mL" if deep > 0 else "remove_mL"] == pytest.approx((abs(deep) - 1.5) * area / 1000, rel=0.05)


def test_v2_14_reach():
    t = region.task(BED, BED, target=22.5)
    assert not t.lost.any() and t.region.all()

    robot = region.Robot(far=500.0)
    t = region.task(BED, BED, target=22.5, robot=robot)
    # 손 계산: 날 가운데가 500 mm 안에서 갈 수 있는 자리마다 날 네모가 덮는 넓이. 0.5 mm 점으로 센다
    half = {region.LENGTH: (robot.thick / 2 + robot.clear, robot.blade / 2 + robot.clear), region.WIDTH: (robot.blade / 2 + robot.clear, robot.thick / 2 + robot.clear)}
    u, v = np.arange(0.25, 304, 0.5), np.arange(0.25, 80, 0.5)
    seen = np.zeros((len(u), len(v)), bool)
    for hu, hv in half.values():
        for y in np.arange(hv, 80.21 - hv + 1e-6, 0.5):
            x = np.arange(hu, 304.79 - hu, 0.5)
            b = BED.to_base(np.column_stack([x, np.full(len(x), y)]))
            ok = x[np.hypot(*b.T) <= 500]
            if len(ok):
                seen |= ((u >= ok.min() - hu) & (u <= ok.max() + hu))[:, None] & (np.abs(v - y) <= hv)
    hand = (~seen).sum() * 0.25
    assert hand > 5000 and t.lost.sum() * 4 == pytest.approx(hand, rel=0.05)

    blocks = [at(60, 40.1, 120, 80.2), at(230, 40.1, 140, 80.2)]       # 블록 사이 40 mm. 폭 방향으로 미는 날(75 mm)은 못 들어가고 길이 방향은 들어간다
    assert region.task(BED, at(140, 40.1, 40, 80.2), blocks, 22.5).lost.sum() == 0
    row = [at(37.5, y, 75, 24) for y in (13.4, 40.1, 66.8)]            # 블록 사이의 2.7 mm 틈은 영역도, 닿지 않는 넓이도 아니다
    t = region.task(BED, at(136, 40.1, 120, 80.2), row, 22.5)
    assert not t.region[:37].any() and not t.lost.any() and t.region[40:97].all()
    blocks += [at(140, 12, 40, 24), at(140, 68, 40, 24)]               # 사방이 막힌 40 x 32 mm
    with pytest.raises(ValueError):
        region.task(BED, at(140, 40.1, 40, 32), blocks, 22.5)
    with pytest.raises(ValueError):
        region.task(BED, Area(50, 50, (508, 150), 0), target=22.5)      # 인도 밖


def test_v2_14_robot_file(tmp_path):
    f = tmp_path / "robot.json"
    f.write_text(json.dumps(dict(near=400, angles=[-90, 90], note="시험")))
    r = region.robot(f)
    assert r == replace(region.Robot(), near=400, angles=(-90, 90)) and r.reaches([500, 0]) and not r.reaches([-500, 0]) and not r.reaches([399, 0])
    f.write_text(json.dumps(dict(nearr=400)))
    with pytest.raises(ValueError):
        region.robot(f)


def test_v2_21_goal_is_the_mean_of_the_region():
    """d 가 없으면 고를 칸만의 평균이다. 블록과 영역 밖은 넣지 않는다."""
    t = region.task(BED, at(150, 40, 100, 80), [at(110, 40, 20, 80)])
    z = np.where(t.region, 21.0 + U / 100, 40.0)
    assert region.goal(t, z, 29.8) == pytest.approx(z[t.region].mean(), abs=1e-9) and region.goal(t, z, 29.8) < 24
    assert region.goal(t, z, 29.8, 7.5) == pytest.approx(22.3) and region.goal(t, z, 29.8, 0.0) == pytest.approx(29.8)
