"""V2-6 과 repair-1 ~ repair-4 (flatten-repair 에서 옮김): docs/parts/flatten/design-v2.md"""
import numpy as np
import pytest

from paving_flatten import flow, region, repair, sand_sim as sim
from paving_flatten.evaluate import WALLS
from paving_flatten.site import Area
from test_region import BED, SHAPE, U, V, at

TOP = float(WALLS.mean())


def plan(z, *a, **k):
    t = region.task(BED, *a, **k)
    return t, flow.plan(z, t)


def rect(u, v, a, b, yaw=0.0):
    c, s = np.cos(np.radians(yaw)), np.sin(np.radians(yaw))
    return np.array([(u + x * a * c - y * b * s, v + x * a * s + y * b * c) for x, y in ((-1, -1), (1, -1), (1, 1), (-1, 1))])


def gap(p, q):
    """두 볼록 다각형 사이의 거리. 겹치면 음수. 꼭짓점과 변의 거리로 잰다 (region.apart 와 다른 계산)."""
    best = np.inf
    for a, b in ((p, q), (q, p)):
        e = np.roll(b, -1, 0) - b
        w = a[:, None] - b
        side = e[:, 0] * w[..., 1] - e[:, 1] * w[..., 0]
        if (side > 0).all(1).any():
            return -1.0
        k = np.clip((w * e).sum(-1) / (e ** 2).sum(-1), 0, 1)
        best = min(best, np.linalg.norm(w - k[..., None] * e, axis=-1).min())
    for i in range(4):                                                 # 꼭짓점은 밖에 있고 변끼리만 엇갈린 경우
        a, d = p[i], p[(i + 1) % 4] - p[i]
        for j in range(4):
            b, f = q[j], q[(j + 1) % 4] - q[j]
            n = d[0] * f[1] - d[1] * f[0]
            if abs(n) > 1e-9:
                s, t = ((b - a)[0] * f[1] - (b - a)[1] * f[0]) / n, ((b - a)[0] * d[1] - (b - a)[1] * d[0]) / n
                if 0 < s < 1 and 0 < t < 1:
                    return -1.0
    return best


def test_v2_6_every_stroke_keeps_clear():
    rng, done, seen, robot = np.random.default_rng(6), 0, 0, region.Robot(near=400.0, far=640.0, angles=(-19.0, -8.0))
    z = 22.5 + 2 * np.sin(U / 17) * np.cos(V / 13)
    p, base = robot.params(), BED.to_local(np.zeros((1, 3)))[0, :2]
    while done < 1000:
        area = at(rng.uniform(0, 304), rng.uniform(0, 80), rng.uniform(30, 200), rng.uniform(26, 80), rng.uniform(-90, 90))
        blocks = [at(rng.uniform(0, 304), rng.uniform(0, 80), rng.uniform(20, 80), rng.uniform(20, 60), rng.uniform(-90, 90)) for _ in range(rng.integers(0, 4))]
        try:
            t = region.task(BED, area, blocks, 22.5, robot)
        except ValueError:                                             # 쓸 곳이 없는 영역은 거절된다
            continue
        done += 1
        a = np.concatenate([repair.straight(q[q[:, 4] == way], way, SHAPE, p) for way in (region.LENGTH, region.WIDTH)
                            for q in (flow.strokes(flow.plan(z, t), t, p, robot.push), repair.candidates(rng, way, t, 25.4, p, 15))])
        a = a[repair.allowed(a, t, p)]
        seen += len(a)
        half = np.where(a[:, 4:5] == region.LENGTH, [2.5, 37.5], [37.5, 2.5])
        lo, hi = np.minimum(a[:, :2], a[:, 2:4]) - half, np.maximum(a[:, :2], a[:, 2:4]) + half
        assert (lo >= 2.4 - 1e-6).all() and (hi <= np.array(SHAPE) * 2 - 2.4 + 1e-6).all()       # 연석
        blade = np.stack([rect(*c, *h) for c, h in zip((lo + hi) / 2, (hi - lo) / 2)]) if len(a) else ()
        for b in t.blocks:
            q = rect(*b)
            for s in blade:
                assert gap(s, q) >= 2.4 - 1e-6
        d = a[:, 2:4] - a[:, :2]                                       # 로봇에서 가장 가까운 점과 두 끝
        k = np.clip(((base - a[:, :2]) * d).sum(1) / np.maximum((d ** 2).sum(1), 1e-9), 0, 1)
        for f in (0 * k, k, 0 * k + 1):
            x, y = BED.to_base(a[:, :2] + f[:, None] * d).T
            r, w = np.hypot(x, y), np.degrees(np.arctan2(y, x))
            assert (r >= 400 - 0.01).all() and (r <= 640 + 0.01).all() and (w >= -19 - 0.01).all() and (w <= -8 + 0.01).all()
    assert seen > 5000


def test_repair_1_no_diagonal():
    rng, t = np.random.default_rng(0), region.task(BED, at(150, 40.1, 100, 80.2), target=22.0)
    for way, still in ((region.LENGTH, 1), (region.WIDTH, 0)):
        a = repair.candidates(rng, way, t, 22.0, sim.Params(), 500)
        assert (a[:, 4] == way).all() and (a[:, still] == a[:, still + 2]).all()
        assert np.ptp(a[:, 1 - still] - a[:, 3 - still]) > 1


@pytest.mark.parametrize("z", [22 + (V - 40) / 10, 22 + 3 * np.sin(U / 12)])
def test_repair_2_better_of_two_ways(z, monkeypatch):
    t, f = plan(z, at(150, 40.1, 100, 80.2), target=22.0)
    bed, both, mark = repair.ground(z, t, TOP, t.robot.params()), repair.candidates, repair.Score(t, f.level)
    score = lambda act: float(mark(bed.push(act).z))
    act, note = repair.choose(bed, t, f, np.random.default_rng(0), rules=False)
    assert note["kind"] and note["score"][1] < note["score"][0]
    for only in (region.LENGTH, region.WIDTH):                         # 한 방향만 보고 고른 것보다 나쁘지 않다
        monkeypatch.setattr(repair, "candidates", lambda rng, way, *a: both(rng, way, *a) if way == only else both(rng, way, *a)[:0])
        one, _ = repair.choose(bed, t, f, np.random.default_rng(0), rules=False)
        assert one is None or (one[4] == only and score(act) <= score(one) * 1.1)


def test_repair_3_blocks():
    row = [at(37.5, y, 75, 24) for y in (13.4, 40.1, 66.8)]
    t = region.task(BED, at(130, 40.1, 104, 80.2), row, 22.5)
    z = np.where(t.ground & (U > 76), 22.5 + 2 * np.sin(U / 12) + (V - 40) / 15, 37.0)
    world = repair.ground(z, t, TOP, t.robot.params())
    acts, end, r = repair.run(world, lambda b: b.z, t, TOP, np.random.default_rng(0))
    assert acts and r["flat"] and r["strokes"] == len(acts) == len(r["steps"])
    for a in acts:
        half = 2.5 if a[4] == region.LENGTH else 37.5
        assert min(a[0], a[2]) - half >= 75 + 2.4 - 1e-6
    assert (end.z - world.z)[~t.ground].sum() * region.ML <= 0.1


def test_repair_4_refuse():
    for off, why in ((-3.0, "short"), (3.0, "extra")):                 # 다 옮겨도 합격할 수 없으면 쓸지 않고 양을 알린다
        z, t = np.full(SHAPE, 22.5 + off), region.task(BED, BED, target=22.5)
        acts, _, r = repair.run(sim.Bed(z, WALLS), lambda b: b.z, t, TOP, np.random.default_rng(0))
        assert not acts and r["why"] == why and not r["flat"]
        assert r[f"{why}_mL"] == pytest.approx(2.0 * 304 * 80 / 1000, rel=0.01)
    flat = np.full(SHAPE, 22.5)
    acts, _, r = repair.run(sim.Bed(flat, WALLS), lambda b: b.z, region.task(BED, BED, target=22.5), TOP, np.random.default_rng(0))
    assert not acts and r["why"] == "flat" and r["flat"]


def test_pile_stays_below_the_curb(monkeypatch):
    """더미를 연석 윗면 아래에 두라고 하면 (OVER < 0) 날을 올려 넘치는 쓸기를 크게 줄인다. 계산 자체를 보는 시험이다."""
    monkeypatch.setattr(repair, "OVER", -1.0)
    z = sim.relax(24.0 + 9 * np.exp(-((U - 210) / 30) ** 2 - ((V - 70) / 25) ** 2))
    t = region.task(BED, BED, target=float(z.mean()))
    bed, rng = repair.ground(z, t, TOP, t.robot.params()), np.random.default_rng(0)
    a = np.concatenate([repair.candidates(rng, way, t, 27.0, bed.p, 30) for way in (region.LENGTH, region.WIDTH)])
    spill = lambda q: np.array([sum(bed.push(k).amount()) - sum(bed.amount()) for k in repair.lift(bed.z, a, bed.p, t.robot.push, q)])
    old, new = spill(None), spill(repair.walls(bed))
    assert (old > 0.5).sum() >= 10 and (new > 0.5).sum() <= 0.2 * (old > 0.5).sum()


@pytest.mark.parametrize("offset, why", [(1.99, "flat"), (2.01, "limit")])
def test_stroke_limit_per_request(monkeypatch, offset, why):
    """V2-19. 구역을 바꾸거나 거절된 쓸기를 다시 골라도 한도째 쓸기 뒤의 관측에서 끝난다."""
    t = region.task(BED, BED, target=22.5)
    z = 22.5 + 3 * np.sin(U / 12)
    p = t.robot.params()
    monkeypatch.setattr(flow, "zones", lambda *_: [(0, 152), (152, 304)])
    from paving_flatten import route
    monkeypatch.setattr(route, "plan", lambda *_a, **_k: ([np.zeros(8)], dict(kind="시험", score=[0, 0]), [z]))
    monkeypatch.setattr(repair, "gentle", lambda _z, act, *_: act)
    job = repair.Job(t, z, TOP, np.random.default_rng(0))
    for _ in range(2):
        assert job.next(z, p)[0] is not None
    z[U < 152] = 22.5
    for _ in range(repair.LAST - 2):
        assert job.next(z, p)[0] is not None
    assert job.now == (152, 304)
    assert job.next(z, p, avoid=[np.zeros(8)])[0] is not None
    z[:] = 22.5 + offset
    assert job.next(z, p)[0] is None and job.why == why and job.used == repair.LAST == 10


@pytest.mark.parametrize("row,near,far,why", [
    ((80, 116), 0.0, 6.0, "row"), ((80, 116), 4.0, 8.0, "worse"), ((80, 116), 4.0, 4.0, None), (None, 0.0, 8.0, None), ((0, 10), 0.0, 4.0, None)])
def test_refill_ends_early(monkeypatch, row, near, far, why):
    """12-30 jhk 20:31 실제: 놓을 줄은 맞는데 맨 끝에 6.6 mm 쌓여 10번을 다 씀. 줄이 합격이거나 1 mm 넘게 나빠지면 끝낸다. 판정할 수 없게 좁은 줄과 안 준 요청은 전과 같다."""
    from paving_flatten import route
    t = region.task(BED, BED, target=22.5)
    z, p = 22.5 + np.where(U > 250, 4.0, 0.0), t.robot.params()
    monkeypatch.setattr(flow, "zones", lambda *_: [(0, 304)])
    monkeypatch.setattr(route, "plan", lambda *_a, **_k: ([np.zeros(8)], dict(kind="시험", score=[0, 0]), [z]))
    monkeypatch.setattr(repair, "gentle", lambda _z, act, *_: act)
    job = repair.Job(t, z, TOP, np.random.default_rng(0), ok=2.5, row=row, first=t.worst(z) if row else None)
    assert job.next(z, p)[0] is not None
    z = 22.5 + np.where(U > 250, far, np.where((U > 70) & (U < 130), near, 0.0))
    assert (job.next(z, p)[0] is None) == bool(why) and job.why == why


def test_request_ok_limit():
    """요청의 ok 가 합격 기준. 안 주면 PASS 그대로."""
    t = region.task(BED, BED, target=22.5)
    z = np.full(SHAPE, 22.5 + 2.3)
    assert repair.Job(t, z, TOP, np.random.default_rng(0), ok=2.5).why == "flat"
    assert repair.Job(t, z, TOP, np.random.default_rng(0)).why != "flat"


def test_replan_keeps_request_limit():
    """V2-19. 인도 위치를 다시 잡아도 마지막 관측으로 종료하고 부족량은 보존한다."""
    t = region.task(BED, BED, target=22.5)
    z = np.full(SHAPE, 19.5)
    job = repair.Job(t, z, TOP, np.random.default_rng(0), used=repair.LAST)
    assert job.next(z, t.robot.params())[0] is None
    assert job.why == "limit" and job.result(z)["short_mL"] > 0


def test_zones_of_a_moving_robot():
    """옮겨 다니는 로봇: 지금 자리에서 닿는 곳만 쓸고, 끝난 구역 안에서 끝내지 않는다."""
    bed = Area(304.79, 80.21, (508.19, -120.36), 0.0)
    z = 22.5 + 1.8 * np.sin(U / 14) + (152 - U) / 152
    robot = region.Robot(near=0.0, far=float(np.hypot(160.5, 85)), moves=True)
    t = region.task(bed, bed, target=22.5, robot=robot)
    world = repair.ground(z, t, TOP, robot.params())
    acts, end, r = repair.run(world, lambda b: b.z, t, TOP, np.random.default_rng(0), n=80, look=3)
    assert len(r["zones"]) == 2 and r["flat"] and r["fixed"] == 0
    long, first = flow.span(t), r["zones"][0]
    where = [min(range(2), key=lambda k: abs((a[0] + a[2]) / 2 - sum(r["zones"][k]) / 2)) for a in acts]
    assert all(max(a[0], a[2]) - min(a[0], a[2]) <= long for a in acts)
    late = acts[max((i for i, k in enumerate(where) if k == 0), default=-1) + 1:]
    assert not any(first[0] <= a[2] < first[1] for a in late)


@pytest.mark.parametrize("last,want", [(3, 3), (25, 25), (80, 50)])
def test_request_last_limits_strokes(monkeypatch, last, want):
    """12-29 chan: 요청의 last 가 쓸기 한도 (1~MAX_LAST=50). 합격 못 하면 그 횟수에서 limit 로 끝남."""
    t = region.task(BED, BED, target=22.5)
    z = 22.5 + 3 * np.sin(U / 12)
    p = t.robot.params()
    monkeypatch.setattr(flow, "zones", lambda *_: [(0, 304)])
    from paving_flatten import route
    monkeypatch.setattr(route, "plan", lambda *_a, **_k: ([np.zeros(8)], dict(kind="시험", score=[0, 0]), [z]))
    monkeypatch.setattr(repair, "gentle", lambda _z, act, *_: act)
    job = repair.Job(t, z, TOP, np.random.default_rng(0), last=last)
    n = 0
    while job.next(z, p)[0] is not None:
        n += 1
        assert n <= 60
    assert n == want and job.used == want and job.why == "limit"


def test_stroke_above_the_gravel_is_lowered():
    """12-31 실기: 날이 자갈 위를 지나가 헛쓸었다. 닿지 않는 쓸기는 닿을 때까지 내린다."""
    p, z = repair.sim.Params(dig=2.4), np.full(repair.sim.SHAPE, 22.0)
    a = np.array([[100.0, 40, 200, 40, repair.LENGTH, 24, 23, 0], [100.0, 40, 200, 40, repair.LENGTH, 20, 20, 0]])
    assert repair.depth(z, a, p)[0] < 0 < repair.depth(z, a, p)[1]
    b = repair.press(z, a, p)
    assert abs(repair.depth(z, b, p)[0] - repair.TOUCH) < 0.05 and np.allclose(b[1], a[1])
