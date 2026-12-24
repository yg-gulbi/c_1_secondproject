"""설치 시간 미리 계산 시험 (12-24 chan)."""
from paving_task import eta_sim as ES

PLAN = {"area": "upper", "rows": 4, "cols": 3, "pattern": "1", "patterns": {"upper": {"id": "1"}, "lower": {"id": "3"}}}


def test_runs_all_blocks():
    r = ES.simulate(PLAN)
    assert len(r["blocks"]) == 12 and r["total"] > 0
    assert all(b[p] > 0 for b in r["blocks"] for p in ES.PHASES)
    s = r["prep"] + r["finish"] + sum(b[p] for b in r["blocks"] for p in ES.PHASES)
    assert abs(s - r["total"]) < 0.5


def test_slower_speed_takes_longer():
    assert ES.simulate(PLAN, speed_pct=50)["total"] > ES.simulate(PLAN)["total"] * 1.1


def test_both_areas_and_refill():
    r = ES.simulate(dict(PLAN, area="both"), counts=[2, 2, 2, 2])
    assert len(r["blocks"]) == 24 and r["refills"] >= 1
    assert [b["cell"] for b in r["blocks"]][:3] == [2, 1, 0]


def test_trap():
    assert abs(ES.trap(250, 250, 500) - 1.5) < 1e-9          # 1 s 등속 + 0.5 s
    assert abs(ES.trap(10, 250, 500) - 2 * (10 / 500) ** 0.5) < 1e-9
