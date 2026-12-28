"""GP-1 ~ GP-7 C 와 GPU 로 하는 담금질: docs/parts/flatten/fast-anneal.md"""
import ctypes as ct
import locale

import numpy as np
import pytest

from paving_flatten import cuda, flow, region, repair, route, route_fast as rf, sand_sim as sim
from test_route import scene

STEPS = 12


@pytest.fixture(scope="module")
def world():
    """(영역, 지형, route.Planner, 규칙 후보)"""
    t, bed = scene()
    q = route.Planner(bed, t, flow.plan(bed.z, t).level, 4)
    return t, bed, q, rf.rules(q, bed.z)


def on_edge(a, shift):
    """날 앞면이 칸 가운데에 꼭 맞는 걸음이 있는지. 원본은 이때 1e-16 의 반올림으로 앞뒤를 가르므로 견주지 않는다."""
    i = int(a[4] > 45)
    n, go = max(1, int(np.ceil(abs(a[i + 2] - a[i]) / 6))), a[i + 2] - a[i]
    x = (a[i] + np.arange(1, n + 1) / n * go + np.sign(go) * shift) / sim.CELL - 0.5
    return np.abs(x - np.round(x)).min() < 2e-4


def strokes(q, way, n):
    """이 지형에서 할 수 있고 자갈을 2 mL 넘게 미는 쓸기 n 개."""
    a = repair.candidates(np.random.default_rng(1), way, q.task, q.level + q.p.dig, q.p, 60)
    b = q.fit(q.bed.z, a)
    b = b[q.usable(b, False)]
    b = b[sim.sweep(q.bed.z, b, q.p)[1] > 2]
    return [x for x in b if not on_edge(x, q.p.shift)][:n]


@pytest.mark.parametrize("way", [region.LENGTH, region.WIDTH])
def test_gp_1_push_is_the_same(world, way):
    """정밀 계산이 Bed.push 와 같다."""
    _, bed, q, _ = world
    acts = strokes(q, way, 3)
    assert len(acts) == 3 and rf.works(bed)
    for a in acts:
        want, got = bed.push(a), rf.push(bed, a)
        assert np.abs(got.map - want.map).max() < 1e-9 and np.abs(want.z - bed.z).max() > 0.3
        assert np.allclose(got.amount(), want.amount(), atol=1e-9)
    crooked = np.array([150.0, 30.0, 200.0, 40.0, 20.0, 24.0, 24.0, 0.0])     # 0, 90도가 아니면 원래 계산을 쓴다
    assert np.array_equal(rf.push(bed, crooked).map, bed.push(crooked).map)


@pytest.mark.parametrize("double,near", [(True, 1e-9), (False, 2e-3)])
def test_gp_2_parts_are_the_same(world, double, near):
    """조건별 정밀 계산, 빠른 계산, 점수, 넘친 양, 날 올리기, 제약이 파이썬과 같다."""
    t, bed, q, rule = world
    s = rf.problem(q, rule, double)
    lib, D, first = rf.library(s.sizes, double), s.t["dtype"], s.arrays["first"]
    a = np.concatenate([repair.candidates(np.random.default_rng(2), way, t, q.level + q.p.dig, q.p, 100) for way in (region.LENGTH, region.WIDTH)])
    b = q.fit(bed.z, a)
    for x, y in zip(a, b):
        c = np.array(x, D)
        lib.one_lift(ct.byref(s.set), first.ctypes.data, c.ctypes.data)
        assert np.abs(c - y).max() < 1e-3
    held = [np.array(y, D) for y in b]
    ok = q.usable(b, False)
    assert np.array_equal([bool(lib.one_allowed(ct.byref(s.set), y.ctypes.data, 0)) for y in held], ok) and 10 < ok.sum() < len(ok)
    for way in (region.LENGTH, region.WIDTH):
        y = strokes(q, way, 1)[0]
        c = np.array(y, D)
        m = first.copy()
        peak = lib.one_sweep(ct.byref(s.set), m.ctypes.data, c.ctypes.data)
        new, want = sim.sweep(bed.z, y, bed.p)
        assert np.abs(s.narrow(m)[bed.inside] - new[0]).max() < near and abs(peak - want[0]) < near
        for k, one in list(enumerate(route.cases(bed)))[::5]:
            if on_edge(y, one.p.shift):
                continue
            end, out = one.push(y), np.empty_like(first)
            lib.one_push(ct.byref(s.set), first.ctypes.data, c.ctypes.data, k, out.ctypes.data)
            assert np.abs(s.narrow(out) - end.map).max() < 5 * near
            wide = s.wide(end.map + s.out * s.shift, 0)
            assert abs(lib.one_rate(ct.byref(s.set), wide.ctypes.data) - float(q.rate(end.z))) < near
            assert abs(lib.one_spill(ct.byref(s.set), wide.ctypes.data) - sum(end.amount())) < near


@pytest.fixture(scope="module")
def found(world):
    _, _, q, rule = world
    return rf.search(q, rule, [[]], np.random.default_rng(0), steps=STEPS * 4, workers=2, device="cpu")


def test_gp_3_routes_keep_the_rules(world, found, monkeypatch):
    """담금질이 낸 경로를 파이썬 원본으로 다시 쓰면 점수가 같고, 원본의 제약을 모두 지킨다."""
    t, bed, q, _ = world
    monkeypatch.setattr(route, "_push", lambda job: job[0].push(job[1]))       # C 를 쓰지 않는다
    (cost, acts), stats = found[0][0], found[1]
    r = q.extend(q.empty, acts)
    assert r is not None and 1 <= len(acts) <= q.left and r.cost == pytest.approx(cost, abs=0.02) and r.cost < q.now
    a = np.array(r.done)
    assert set(a[:, 4]) <= {region.LENGTH, region.WIDTH} and all(s[k] == s[k + 2] for s in a for k in [1 if s[4] == region.LENGTH else 0])
    assert repair.allowed(a, t, t.robot.params()).all()
    assert all(sim.sweep(r.z(k), s, bed.p)[1][0] <= t.robot.push for k, s in enumerate(a))
    assert stats["tried"] == 2 * (round(STEPS * 4 * rf.QUICK) + round(STEPS * 4 * (1 - rf.QUICK))) and stats["device"] == "cpu" and stats["chains"] == 2


def test_gp_3_does_not_stop_before_greedy(world, monkeypatch):
    """쓸기 비용 때문에 빈 경로가 이겨도, 아직 불합격이고 나아질 쓸기가 있으면 greedy 의 경로를 낸다."""
    t, bed, *_ = world
    monkeypatch.setattr(route, "CASES", route.CASES[::4])
    monkeypatch.setattr(route, "LOOK", 3)
    monkeypatch.setattr(route, "COST", 100.0)
    acts, note, _ = route.plan(bed, t, flow.plan(bed.z, t), np.random.default_rng(0), left=2, steps=4, device="cpu")
    assert acts and note["score"][1] == note["greedy_score"] and not t.flat(bed.z)


def test_gp_4_repeats_and_keeps_its_time(world, found):
    """같은 난수와 횟수면 답이 같다. 시간으로 끊으면 그 시간에 끝난다."""
    _, _, q, rule = world
    again, _ = rf.search(q, rule, [[]], np.random.default_rng(0), steps=STEPS * 4, workers=2, device="cpu")
    assert [c for c, _ in again] == [c for c, _ in found[0]] and all(np.array_equal(x, y) for (_, x), (_, y) in zip(again, found[0]))
    _, stats = rf.search(q, rule, [[]], np.random.default_rng(0), seconds=2.0, workers=2, device="cpu")
    assert 1.5 < stats["seconds"] < 4.0 and stats["tried"] > 0
    with pytest.raises(ValueError):
        rf.search(q, rule, [[]], np.random.default_rng(0), device="other")


def team(s, starts, seed, steps, order, lanes):
    """GPU 에서 도는 코드를 스레드 lanes 개로 흉내 낸다. 반환 (담금질, 지형들, 멈췄을 뻔했는지)."""
    lib = rf.library(s.sizes, False, lanes)
    ct.c_int.in_dll(lib, "team_order").value = order
    g, maps = rf.chains(s, starts, [seed]), np.zeros(lib.sizes(2), np.float32)
    lib.anneal(ct.byref(s.set), ct.byref(g[0]), maps.ctypes.data, steps, 0.0, None)
    return g[0], maps, ct.c_int.in_dll(lib, "team_bad").value


@pytest.mark.parametrize("lanes", [cuda.LANES, 2 * cuda.LANES])
def test_gp_5_gpu_code_without_a_gpu(world, found, lanes, monkeypatch):
    """GPU 에서 도는 코드가 멈추지 않고, 스레드가 도는 순서를 바꿔도 비트까지 같으며, 점수가 CPU 와 같다."""
    _, bed, q, rule = world
    monkeypatch.setattr(rf, "TRIES", 4)
    monkeypatch.setattr(rf, "LOOKS", 6)
    s = rf.problem(q, rule, pick=rf.FEW, stride=bed.map.shape[1])
    start = [found[0][0][1]]
    runs = [team(s, start, 5, 4, order, lanes) for order in (0, 1, 2)]
    assert not any(bad for *_, bad in runs) and runs[0][0].tried == 4
    assert all(bytes(c) == bytes(runs[0][0]) and np.array_equal(m, runs[0][1]) for c, m, _ in runs[1:])
    c = runs[0][0]
    assert not any(any(row) for r in (c.now, c.best) for row in [*r.raw[r.n:], *r.act[r.n:]])       # 공유 메모리에 남은 값이 답에 섞이지 않는다
    now = [np.array(c.now.raw[i][:], float) for i in range(c.now.n)]
    check = rf.cpu(rf.problem(q, rule, pick=rf.FEW), [now], np.random.default_rng(0), 0.0, 0, 1)[0]
    assert check.now.cost == pytest.approx(c.now.cost, abs=5e-3)


class Fake:
    """드라이버 대신 이 컴퓨터의 메모리와 GPU 코드 흉내로 답하는 cuda.Gpu."""
    name, arch, sms = "시험용", "89", 1

    def __init__(self):
        self.held, self.calls = [], []

    def __enter__(self):
        return self

    def __exit__(self, *_):
        pass

    def free(self):
        return 10 ** 9

    def room(self, size):
        self.held.append((ct.c_char * size)())
        return ct.addressof(self.held[-1])

    def get(self, p, out):
        ct.memmove(ct.addressof(out), p, ct.sizeof(out))

    def call(self, name, p, at, size):
        assert name == "cuMemcpyHtoD_v2"
        ct.memmove(p, at, size)

    def kernel(self, code, name):
        assert name == "anneal"

    def run(self, _, blocks, lanes, s, chains, maps, each, steps, f0, f1, first, whole):
        lib = rf.library(self.sizes, False, lanes)
        assert each.value == lib.sizes(2)
        for b in range(blocks):
            lib.anneal(ct.byref(s), chains.value + b * lib.sizes(1), maps.value + 4 * each.value * b, steps.value, 0.0, None)
        self.calls.append((steps.value, round(f0.value, 6), round(f1.value, 6)))

    put = cuda.Gpu.put


def test_gp_5_python_side_of_the_gpu(world, found, monkeypatch):
    """GPU 에 자리를 잡고, 넘기고, 나눠 부르고, 받아 오는 파이썬 쪽이 맞다."""
    _, _, q, rule = world
    monkeypatch.setattr(rf, "TRIES", 4)
    monkeypatch.setattr(rf, "LOOKS", 6)
    gpu, s = Fake(), rf.problem(q, rule, pick=rf.FEW)
    gpu.sizes = s.sizes
    monkeypatch.setattr(cuda, "Gpu", lambda: gpu)
    monkeypatch.setattr(cuda, "cubin", lambda *_: b"")
    got, name, longest = cuda.anneal(q, rule, [found[0][0][1], []], np.random.default_rng(0), 0.0, steps=5, count=3, pick=rf.FEW)
    assert name == "시험용" and longest > 0 and [c.tried for c in got] == [5] * 3 and sum(n for n, *_ in gpu.calls) == 5
    assert gpu.calls[0][1] == 0 and gpu.calls[-1][2] == 1 and all(a[2] == b[1] for a, b in zip(gpu.calls, gpu.calls[1:]))
    for c in got:
        now = [np.array(c.now.raw[i][:], float) for i in range(c.now.n)]
        assert rf.cpu(s, [now], np.random.default_rng(0), 0.0, 0, 1)[0].now.cost == pytest.approx(c.now.cost, abs=5e-3)
    gpu.calls.clear()
    routes, stats = rf.search(q, rule, [[]], np.random.default_rng(0), seconds=3.0, workers=1, quick=1.0)
    assert stats["device"] == "시험용 + cpu" and stats["tried"] > stats["tried_gpu"] > 0 and stats["chains"] == 1 + cuda.PER_SM and routes and "no_gpu" not in stats
    assert all(0 <= a <= 1 and 0 <= b <= 1 for _, a, b in gpu.calls)


def test_gp_5_gpu_code_compiles(world, tmp_path, monkeypatch):
    """NVRTC 가 있으면 GPU 의 기계어까지 만들어지고, 새로 컴파일한 뒤에도 파일의 글자 인코딩이 그대로다."""
    _, bed, q, rule = world
    try:
        cuda.find()
    except rf.Unusable as e:
        pytest.skip(str(e))
    sizes = rf.problem(q, rule, pick=rf.FEW).sizes
    monkeypatch.setenv("XDG_CACHE_HOME", str(tmp_path))                # 저장해 둔 것을 쓰지 않고 꼭 컴파일한다
    before = locale.getencoding()
    assert cuda.cubin(sizes, cuda.lanes(sizes), "89")[:4] == b"\x7fELF" and locale.getencoding() == before


def test_gp_6_falls_back_and_says_why(world, monkeypatch):
    """GPU 를 쓸 수 없으면 CPU 로, gcc 도 없으면 파이썬으로 넘어가고 까닭을 남긴다. gpu 로 정했으면 넘어가지 않는다."""
    t, bed, q, rule = world

    def none(*_, **__):
        raise rf.Unusable("시험용으로 없앰")
    monkeypatch.setattr(cuda, "Gpu", none)
    _, stats = rf.search(q, rule, [[]], np.random.default_rng(0), steps=4, workers=1)
    assert stats["device"] == "cpu" and stats["no_gpu"] == "시험용으로 없앰" and stats["tried_gpu"] == 0
    with pytest.raises(rf.Unusable):
        rf.search(q, rule, [[]], np.random.default_rng(0), steps=4, workers=1, device="gpu")
    monkeypatch.setattr(rf, "library", none)
    monkeypatch.setattr(route, "CASES", route.CASES[::4])
    monkeypatch.setattr(route, "LOOK", 3)
    acts, note, _ = route.plan(bed, t, flow.plan(bed.z, t), np.random.default_rng(0), left=2, seconds=2.0)
    assert acts and note["device"] == "python" and note["no_c"] == "시험용으로 없앰"


def test_gp_7_real_gpu(world):
    """실제 GPU 의 결과가 CPU 와 같고, 같은 난수면 되풀이해도 같다. GPU 가 없으면 건너뛴다."""
    _, _, q, rule = world
    try:
        cuda.Gpu()
    except rf.Unusable as e:
        pytest.skip(str(e))
    a, b = [cuda.anneal(q, rule, [[]], np.random.default_rng(0), 0.0, steps=STEPS, count=4, pick=rf.FEW)[0] for _ in range(2)]
    assert [bytes(x) for x in a] == [bytes(x) for x in b] and all(c.tried == STEPS for c in a)
    s = rf.problem(q, rule, pick=rf.FEW)
    for c in a:
        now = [np.array(c.now.raw[i][:], float) for i in range(c.now.n)]
        assert rf.cpu(s, [now], np.random.default_rng(0), 0.0, 0, 1)[0].now.cost == pytest.approx(c.now.cost, abs=5e-3)
