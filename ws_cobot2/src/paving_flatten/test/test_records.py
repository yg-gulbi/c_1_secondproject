"""F16-2. 실기와 분리해서 기록 전용 프로세스를 확인한다."""
import json
import threading
import time
from dataclasses import replace

import numpy as np

from paving_flatten import records, sand_sim as sim
from paving_flatten.evaluate import WALLS


def sample():
    z = np.full(sim.SHAPE, 22.5)
    p = sim.Params(clear=2.4, dig=2.9)
    act = np.array([72., 40., 84., 40., 0., 23., 23., 0.])
    after = sim.Bed(z, WALLS, replace(p, dig=2.5)).push(act).z
    return z, after, act, p


def test_f16_2_compare_uses_executed_path_and_original_maps(tmp_path):
    before, after, act, p = sample()
    started, release = threading.Event(), threading.Event()

    def fit(z, new, a, params):
        started.set()
        assert release.wait(10)
        assert z[0, 0] == 22.5 and new[0, 0] == 22.5 and a[0] == 72 and params == p
        return 2.5

    worker = records.Records(tmp_path, fit)
    try:
        worker.compare("result_1", before, after, act, None, p)
        assert started.wait(5)
        # 이전 분석을 기다리지 않고 다음 계획을 제출한다. 벽 보정 전의 경로는 다르다.
        planned = act.copy()
        planned[0] += 1
        info = {"act": planned.tolist()}
        worker.plan("plan_2", info, None, planned, before=after, expect=before)
        before.fill(0)
        after.fill(0)
        act.fill(0)
        info["act"].clear()
        assert worker.poll() == []
        release.set()
        messages = worker.close()
    finally:
        release.set()
        worker.close(cancel=True)
    assert any("파고든 깊이 2.5" in m for m in messages)
    before, after, act, p = sample()
    result = json.loads((tmp_path / "result_1.json").read_text())
    assert result["act"] == act.tolist() and result["error_fitted"] == 0
    with np.load(tmp_path / "result_1.npz") as maps:
        np.testing.assert_array_equal(maps["expect"], sim.Bed(before, WALLS, p).push(act).z)
        np.testing.assert_array_equal(maps["fitted"], after)
    assert json.loads((tmp_path / "plan_2.json").read_text())["act"] == planned.tolist()
    with np.load(tmp_path / "plan_2.npz") as maps:
        np.testing.assert_array_equal(maps["before"], after)
    for name in ("result_1", "plan_2"):
        assert (tmp_path / f"{name}.png").stat().st_size > 0


def test_f16_2_recovers_from_broken_plan_and_fit(tmp_path):
    before, after, act, p = sample()

    def failed(*args):
        raise RuntimeError("GPU 시간 초과")

    worker = records.Records(tmp_path, failed)
    worker.plan("bad", {"bad": set()}, None, act, before=before, expect=after)
    worker.compare("result", before, after, act, None, p)
    messages = worker.close()
    assert any("bad" in m and "기록하지 못함" in m for m in messages)
    assert any("GPU 시간 초과" in m and "CPU" in m for m in messages)
    assert np.isclose(json.loads((tmp_path / "result.json").read_text())["dig"], 2.5)
    assert worker.poll() == []


def test_f16_2_cancel_does_not_wait_for_fit(tmp_path):
    started, release = threading.Event(), threading.Event()

    def blocked(*args):
        started.set()
        release.wait(10)
        return 2.5

    worker = records.Records(tmp_path, blocked)
    try:
        before, after, act, p = sample()
        worker.compare("result", before, after, act, None, p)
        assert started.wait(5)
        t = time.monotonic()
        messages = worker.close(cancel=True)
        assert time.monotonic() - t < 1
        assert any("중단" in m for m in messages)
    finally:
        release.set()
        worker.close(cancel=True)


def test_f16_2_dead_writer_reports_error_without_raising(tmp_path):
    worker = records.Records(tmp_path)
    worker.writer.kill()
    worker.writer.join(timeout=3)
    z, after, act, _ = sample()
    worker.plan("lost", {}, None, act, before=z, expect=after)
    assert any("lost 기록하지 못함" in m for m in worker.close())


def test_f16_2_start_failure_only_disables_records(tmp_path, monkeypatch):
    def unavailable(*args):
        raise OSError("통신 불가")

    monkeypatch.setattr(records.multiprocessing, "get_context", unavailable)
    worker = records.Records(tmp_path)
    assert "시작 실패" in worker.poll()[0]
    worker.plan("plan", {}, None, None)
    assert "기록하지 못함" in worker.close()[0]
