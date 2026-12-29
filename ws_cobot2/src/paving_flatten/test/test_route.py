"""V2-20, V2-22 지도 한 장으로 고르는 경로 전체: docs/parts/flatten/design-v2.md"""
import numpy as np
import pytest

from paving_flatten import flow, region, repair, route
from test_region import BED, U, V, at

TOP = 29.8
FULL = route.CASES


def scene():
    block = at(37.5, 40.1, 75, 80)
    t = region.task(BED, at(150, 40.1, 130, 80.2), [block])
    z = np.where(t.ground, 22.5 + 2.5 * np.sin(U / 14) + (V - 40) / 20, 37.0)
    t.target = region.goal(t, z, TOP)
    return t, repair.ground(z, t, TOP, t.robot.params())


@pytest.fixture(autouse=True)
def few(monkeypatch):
    """시험 시간을 줄인다. 12조건 평균은 test_v2_22_cost_is_the_mean_of_all_cases 에서 본다."""
    monkeypatch.setattr(route, "CASES", route.CASES[::4])
    monkeypatch.setattr(route, "LOOK", 3)


def pick(t, bed, left=3, seed=0, **how):
    return route.plan(bed, t, flow.plan(bed.z, t), np.random.default_rng(seed), left=left, **dict(dict(seconds=3.0), **how))


@pytest.mark.parametrize("method", ["greedy", "anneal"])
def test_v2_22_route_is_usable_and_better(method):
    """길이·폭으로만 밀고, 남은 횟수와 간격과 미는 양을 지키며, 예상 지형이 처음보다 평평하다."""
    t, bed = scene()
    acts, note, zs = pick(t, bed, method=method)
    a = np.array(acts)
    assert 1 <= len(acts) == len(zs) == len(note["route"]) <= 3 and np.allclose(a, note["route"], atol=0.01)
    assert set(a[:, 4]) <= {region.LENGTH, region.WIDTH} and np.allclose(zs[0], bed.z)
    for s, z in zip(a, zs):
        k = 1 if s[4] == region.LENGTH else 0
        assert s[k] == s[k + 2] and repair.sim.sweep(z, s, bed.p)[1][0] <= t.robot.push + 0.1
    assert repair.allowed(a, t, t.robot.params(clear=2.3)).all()
    assert note["route_worst"] < t.worst(bed.z) and note["score"][1] < note["score"][0] and note["cases"] == len(route.CASES)


def test_v2_22_cost_is_the_mean_of_all_cases(monkeypatch):
    """경로의 점수는 12조건에서 따로 쓴 결과의 평균이다. 조건마다 결과가 다르다."""
    monkeypatch.setattr(route, "CASES", FULL)
    assert len(route.CASES) == 12
    t, bed = scene()
    planner = route.Planner(bed, t, flow.plan(bed.z, t).level, 2)
    first = repair.search(bed, t, flow.plan(bed.z, t), np.random.default_rng(0), planner.score, look=1)[0][1]
    r = planner.extend(planner.empty, [first])
    each = []
    for b in route.cases(bed):
        had, end = sum(b.amount()), b.push(r.done[0])
        each.append(float(planner.rate(end.z)) + repair.SPILL * (sum(end.amount()) - had))
    assert r.cost == pytest.approx(np.mean(each) + route.COST, abs=1e-6) and np.ptp(each) > 0.01


def test_v2_22_anneal_not_worse_than_greedy():
    """담금질은 한 번씩 골라 만든 경로에서 시작하므로 같은 계산에서 그보다 나쁘지 않다."""
    t, bed = scene()
    _, g, _ = pick(t, bed, method="greedy")
    _, a, _ = pick(t, bed, method="anneal")
    assert a["greedy_score"] == g["score"][1] and a["score"][1] <= g["score"][1] + 1e-9 and a["evaluated"] > 0 and a["seconds"] <= 4.0


def test_v2_22_fast_cases_match_each_case():
    """빠른 계산은 조건마다 따로 계산한 것과 같다. 파임을 날 높이로 옮겨 묶어 계산한다."""
    t, bed = scene()
    fast = route.Fast(t, flow.plan(bed.z, t).level, bed.p, bed.z, 3, np.zeros((0, 8)), ())
    a = np.array([[150.0, 30.0, 240.0, 30.0, region.LENGTH, 24.0, 24.5, 0.0], [120.0, 10.0, 120.0, 70.0, region.WIDTH, 23.0, 23.0, 0.5]])
    Z, peak = fast.step(np.repeat(fast.z0, 2, 0), a)
    for k, (d, m, s) in enumerate(route.CASES):
        one, w = repair.sim.sweep(bed.z, a, repair.replace(bed.p, dig=bed.p.dig + d, moving=m, shift=s))
        assert np.allclose(Z[:, k], one, atol=1e-9)
    assert fast.cost(Z, [1, 1]).shape == (2,) and np.all(peak > 0)


def test_v2_22_search_keeps_its_time():
    """담금질은 정한 시간 안에 끝나고, 여러 프로세스로 나눠도 처음 경로보다 나쁘지 않다."""
    t, bed = scene()
    _, g, _ = pick(t, bed, method="greedy")
    acts, a, _ = pick(t, bed, method="anneal", seconds=2.0, workers=2)
    assert a["chains"] == 2 and a["seconds"] <= 3.0 and a["score"][1] <= g["score"][1] + 1e-9 and len(acts) <= 3


def test_v2_20_refused_stroke_and_workers():
    """못 한 쓸기는 다시 첫 쓸기로 내지 않는다. 나눠 계산해도 답이 같다."""
    t, bed = scene()
    acts, note, _ = pick(t, bed, method="greedy")
    same, again, _ = pick(t, bed, method="greedy", workers=2)
    assert np.array_equal(acts[0], same[0]) and note["route"] == again["route"]
    other, _, _ = pick(t, bed, method="greedy", avoid=[acts[0]])
    assert np.abs(other[0] - acts[0])[:5].max() > repair.SAME


def test_v2_20_already_flat_and_no_room():
    t, bed = scene()
    bed.map[bed.inside] = np.where(t.ground, t.target, bed.z)
    assert pick(t, bed)[1]["why"] == "stuck"
    narrow = region.task(BED, at(150, 40.1, 130, 80.2), robot=region.Robot(low=40.0))
    narrow.target = t.target
    assert pick(narrow, bed)[1]["why"] == "no_room"
    with pytest.raises(ValueError):
        pick(t, bed, method="other")


def test_v2_22_job_runs_the_route_without_looking(monkeypatch):
    """경로를 낸 뒤에는 지도를 보지 않고 이어 낸다. 다 쓰면 받은 지도로 다시 고른다. 못 한 쓸기가 있으면 그 자리에서 다시 고른다."""
    t, bed = scene()
    calls = []

    def fake(bed, task, plan, rng, avoid, left, **how):
        calls.append((left, len(avoid), how["method"]))
        a = [np.array([150.0, 40.0, 200.0 + k, 40.0, 0.0, 27.0, 27.0, 0.0]) for k in range(min(3, left))]
        return a, dict(kind="담금질", score=[1.0, 0.5]), [bed.z] * len(a)

    monkeypatch.setattr(route, "plan", fake)
    monkeypatch.setattr(repair, "gentle", lambda z, a, p, bed: a)
    job, p = repair.Job(t, bed.z, TOP, np.random.default_rng(0)), t.robot.params()
    got = [job.next(bed.z, p)[0][2]]
    assert job.waiting
    got += [job.next(np.full_like(bed.z, np.nan), p)[0][2] for _ in range(2)]     # 찍지 않았으므로 지도는 보지 않는다
    assert got == [200.0, 201.0, 202.0] and not job.waiting and calls == [(5, 0, "anneal")]     # 남은 횟수가 많아도 한 경로는 5번까지
    assert job.next(bed.z, p)[0] is not None and job.next(bed.z, p, avoid=[np.zeros(8)])[0] is not None
    assert calls[1:] == [(5, 0, "anneal"), (5, 1, "anneal")] and job.used == 4
    while job.next(bed.z, p)[0] is not None:
        pass
    assert job.used == repair.LAST and job.why == "limit"


def test_v2_23_looks_again_after_five(monkeypatch):
    """한 경로는 5번(EVERY)까지만 계산하고, 다 쓰면 다시 찍은 지도와 그때 믿는 파임으로 새로 고르기를 LAST 번까지 되풀이한다."""
    t, bed = scene()
    calls = []

    def fake(bed, task, plan, rng, avoid, left, **how):
        calls.append((left, round(bed.p.dig, 1)))
        return [np.array([150.0, 40.0, 200.0 + k, 40.0, 0.0, 27.0, 27.0, 0.0]) for k in range(min(12, left))], dict(kind="담금질", score=[1.0, 0.5]), [bed.z] * min(12, left)

    monkeypatch.setattr(route, "plan", fake)
    monkeypatch.setattr(repair, "gentle", lambda z, a, p, bed: a)
    job, p, looked = repair.Job(t, bed.z, TOP, np.random.default_rng(0)), t.robot.params(dig=3.2), []
    while job.next(bed.z, p)[0] is not None:
        if not job.waiting:
            looked.append(job.used)
            p = repair.replace(p, dig=repair.FINE)
    assert looked == [5, 10] and calls == [(5, 3.2), (5, repair.FINE)] and job.why == "limit"


def test_v2_23_refused_stroke_does_not_stretch_the_route(monkeypatch):
    """경로 도중에 못 한 쓸기가 있어 다시 골라도, 찍지 않고 쓰는 것은 모두 5번까지다."""
    t, bed = scene()
    calls = []

    def fake(bed, task, plan, rng, avoid, left, **how):
        calls.append((left, len(avoid)))
        return [np.array([150.0, 40.0, 200.0 + k, 40.0, 0.0, 27.0, 27.0, 0.0]) for k in range(left)], dict(kind="담금질", score=[1.0, 0.5]), [bed.z] * left

    monkeypatch.setattr(route, "plan", fake)
    monkeypatch.setattr(repair, "gentle", lambda z, a, p, bed: a)
    job, p = repair.Job(t, bed.z, TOP, np.random.default_rng(0)), t.robot.params()
    for _ in range(4):
        job.next(bed.z, p)
    job.next(bed.z, p, avoid=[np.zeros(8)])                          # 네 번째 쓸기를 하지 못했다. 세 번 썼으므로 두 번만 더 고른다
    assert calls == [(5, 0), (2, 1)] and job.used == 4 and job.waiting
    job.next(bed.z, p)
    assert job.used == 5 and not job.waiting
    job.next(bed.z, p)
    assert calls[2:] == [(5, 0)]


def test_v2_22_simulation_looks_only_after_a_route():
    """시뮬레이션도 로봇처럼 5번까지 이어 쓰거나 경로를 다 쓴 뒤에만 찍는다."""
    t, bed = scene()
    seen = []
    acts, _, r = repair.run(bed, lambda b: (seen.append(1), b.z)[1], t, TOP, np.random.default_rng(0), method="greedy")
    looked = [s["looked"] for s in r["steps"]]
    assert max(len(q) for q in "".join("x" if k else "." for k in looked).split("x")) < repair.EVERY
    assert acts and looked[-1] and len(seen) == 1 + sum(looked) and len(acts) <= repair.LAST
