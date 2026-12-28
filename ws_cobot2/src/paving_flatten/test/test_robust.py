"""F22-1 회귀와 F23-1/2. 명목 초기해와 12개 조건의 동일 경로 평가를 검증한다."""
from dataclasses import replace
from itertools import product

import numpy as np
import pytest

from paving_flatten import robust, sand_sim as sim
from paving_flatten.evaluate import WALLS

P = sim.Params(clear=2.4)
A = np.array([80., 40., 110., 40., 0., 24., 24., 0.])
B = np.array([100., 40., 140., 40., 0., 24., 24., 0.])
CASES = tuple(product((2.6, 2.9, 3.2), (12., 16.), (2., 3.)))


@pytest.fixture(autouse=True)
def greedy_only(monkeypatch):
    monkeypatch.setattr(robust, "ITERS", 0)
    monkeypatch.setattr(robust, "WORKERS", 1)


def hill(delta=3.):
    z = np.full(sim.SHAPE, 20. - delta)
    z[:len(z) // 2] += 2 * delta
    return z


def allow(*_):
    return True


def initial():
    return robust.Path(tuple(sim.Bed(hill(), WALLS, replace(P, dig=d, moving=m, shift=s))
                             for d, m, s in CASES))


def test_f22_1_flat():
    path, _ = robust.plan(hill(0), P, 15, lambda *_: pytest.fail("평지에 쓸기 요청"))
    assert not path.actions and path.cost() == 0


@pytest.mark.parametrize("z,p,n", [
    (hill().T, P, 1), (hill() * np.nan, P, 1), (hill(), replace(P, clear=-1), 1),
    (hill(), replace(P, dig=np.inf), 1), (hill(), P, 0), (hill(), P, 16)])
def test_f22_1_invalid(z, p, n):
    with pytest.raises(ValueError):
        robust.plan(z, p, n, lambda *_: pytest.fail("잘못된 입력으로 쓸기 요청"))


def test_f22_1_repeatable():
    path, stats = robust.plan(hill(), P, 1, allow, seed=7)
    again, _ = robust.plan(hill(), P, 1, allow, seed=7)
    assert isinstance(stats, dict) and len(path.actions) == 1
    assert path.metrics() == again.metrics()
    np.testing.assert_array_equal(path.actions, again.actions)


def test_f23_1_hand_calculation():
    assert len(robust.CASES) == 12 and set(robust.CASES) == set(CASES)
    beds = initial().beds
    for i, bed in enumerate(beds):
        # 내부는 한 줄씩 교대해 24 mm 평균 편차는 0, 칸별 모집단 σ는 1+i/8 mm.
        bed.z[1:-1:2] = 20 + (1 + i / 8)
        bed.z[2:-1:2] = 20 - (1 + i / 8)
        bed.z[0] = 50  # 외곽 칸 제외
        bed.map[1, 1] += 2 * i  # 벽 위 0.008i mL
        bed.map[0, 0] += i      # 외부 0.004i mL
    path = robust.Path(beds, (A, B))
    assert path.travel == pytest.approx(80.)  # 30 쓸기 + 10 이동 + 40 쓸기
    # 비용은 70 mm 쓸기만 반영. 0.012i mL × 1000/80 = 0.15i mm².
    for i, row in enumerate(path.metrics()):
        assert row["sigma_mm"] == pytest.approx(1 + i / 8, abs=1e-9)
        assert row["loss_mm2"] == pytest.approx(.15 * i, abs=1e-9)
        assert row["cost"] == pytest.approx(1 + i / 8 + .02 * .15 * i + .0005 * 47, abs=1e-9)
    assert path.cost() == pytest.approx(1.7275, abs=1e-9)  # i 평균 5.5


def test_f23_1_mean_case(monkeypatch):
    # 명목 조건으로 A를 선택. 12조건 중 하나에서 초기 3 mm보다 나빠져도 평균 J는 개선된다.
    def options(beds, rng):
        assert len(beds) == 1 and beds[0].p == P
        return [A, B]

    def push(bed, act):
        rare = (bed.p.dig, bed.p.moving, bed.p.shift) == CASES[-1]
        err = (4.5 if rare else 0.5) if act[0] == A[0] else 1.
        return sim.Bed(hill(err), WALLS, bed.p)

    monkeypatch.setattr(robust, "_options", options)
    monkeypatch.setattr(sim.Bed, "push", push)
    path, _ = robust.plan(hill(), P, 1, allow)
    np.testing.assert_array_equal(path.actions, [A])
    assert len(path.beds) == 12
    assert {(b.p.dig, b.p.moving, b.p.shift) for b in path.beds} == set(CASES)
    assert all(b.p.repose == 32 for b in path.beds)
    assert path.cost() == pytest.approx((11 * .5 + 4.5) / 12 + .0005 * 23, abs=1e-9)


def test_f23_2_no_improvement(monkeypatch):
    # 명목에서는 좋아져도 12조건에서 지형이 같으면 시간 벌점만 더해진다.
    monkeypatch.setattr(robust, "_options", lambda *_: [A])
    monkeypatch.setattr(sim.Bed, "push", lambda b, a: sim.Bed(hill(1 if b.p == P else 3), WALLS, b.p))
    path, _ = robust.plan(hill(), P, 1, allow)
    assert not path.actions and path.cost() == pytest.approx(3.)


def test_f22_1_reject_one_case(monkeypatch):
    rejected = []

    def check(z, a, p):
        if (p.dig, p.moving, p.shift) == CASES[-1]:
            rejected.append(p)
            return False
        return True

    monkeypatch.setattr(robust, "_options", lambda *_: [A])
    monkeypatch.setattr(sim.Bed, "push", lambda b, a: sim.Bed(hill(1), WALLS, b.p))
    path, _ = robust.plan(hill(), P, 1, check)
    assert rejected and not path.actions


@pytest.mark.parametrize("loss", [.05, .06])
def test_f22_1_accumulated_loss(monkeypatch, loss):
    def push(bed, act):
        new = sim.Bed(20. + (bed.z - 20.) * 0.7, WALLS, bed.p)
        if (bed.p.dig, bed.p.moving, bed.p.shift) == CASES[-1]:
            new.map[0, 0] = bed.map[0, 0] + loss * 1000 / sim.CELL ** 2
        return new

    monkeypatch.setattr(sim.Bed, "push", push)
    first = robust._advance(initial(), A, allow)
    second = robust._advance(first, B, allow)
    assert first.metrics()[-1]["lost_mL"] == pytest.approx(loss)
    if loss == .06:
        assert second is None  # 단 한 조건에서 0.12 mL
    else:
        assert second.metrics()[-1]["lost_mL"] == pytest.approx(.1)
        assert second.metrics()[-1]["loss_mm2"] == pytest.approx(1.25)  # 누적량 중복 합산 금지


def test_f22_1_replay_two_strokes():
    first = robust._advance(initial(), A, allow)
    path = robust._advance(first, B, allow)
    np.testing.assert_array_equal(path.actions, [A, B])
    rows = path.metrics()
    assert len(rows) == len(CASES)
    costs = []
    for (d, m, s), row, saved in zip(CASES, rows, path.beds):
        p = replace(P, dig=d, moving=m, shift=s)
        bed = sim.Bed(hill(), WALLS, p).push(A).push(B)
        np.testing.assert_allclose(saved.map, bed.map, atol=1e-9, rtol=0)
        rim, lost = bed.amount()
        sigma = np.std(bed.z[1:-1, 1:-1])
        loss = (rim + lost) * 1000 / 80
        costs.append(sigma + .02 * loss + .0005 * 47)
        assert row == pytest.approx(dict(dig_mm=d, moving_deg=m, shift_mm=s, repose_deg=32.,
                                         worst_mm=robust.planner.score(bed.z)[1], rim_mL=rim, lost_mL=lost,
                                         sigma_mm=sigma, loss_mm2=loss, cost=costs[-1]), abs=1e-9)
    assert path.cost() == pytest.approx(np.mean(costs), abs=1e-9)
