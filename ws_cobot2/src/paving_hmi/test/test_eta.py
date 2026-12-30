"""ETA 계산 시험 (12-24 chan). 시뮬 값과 실제가 다를 때 보정되는지, 멈춤·구간이 맞는지."""
import numpy as np

from paving_hmi import eta as E

SIMP = {"집기": 14.0, "내려놓기": 10.0, "누르기": 25.0}


def make_sim(n=12, k=1.0):
    return {"blocks": [{"k": i, "cell": i, "dir": "H", **{p: v * k for p, v in SIMP.items()}} for i in range(n)],
            "prep": 3.0, "finish": 1.5, "total": 0}


def run(e, actual, n=12, pause_at=None, dt=0.5, seed=1):
    """actual(phase, sim) → 실제 초. 상태를 dt 마다 넣고 (시각, 결과, 진짜 남은 시간) 기록."""
    rng = np.random.default_rng(seed)
    segs = [(c, p, actual(p, SIMP[p]) * (1 + rng.normal(0, 0.05))) for c in range(n) for p in E.PHASES]
    total = sum(d for _, _, d in segs) + 1.5
    t, log, cells, start = 0.0, [], [0] * n, 0.0
    for i, (c, p, d) in enumerate(segs):
        cells[c] = 1
        el, hold = 0.0, (20 if pause_at is not None and i == pause_at else 0)
        while el < d:
            paused = hold > 0 and el >= 2
            hold -= paused
            s = {"state": "PAUSED" if paused else "RUNNING", "stage": 2, "alarm": None,
                 "place": {"cells": list(cells), "current": c, "phase": p}}
            r = e.update(s, t)
            if not paused:
                el += dt
            log.append((t, r, total - (sum(x for *_, x in segs[:i]) + min(el, d)) if not paused else None, paused))
            t += dt
        if p == "누르기":
            cells[c] = 2
    r = e.update({"state": "DONE", "stage": -1, "alarm": None, "place": {"cells": cells, "current": -1, "phase": ""}}, t)
    return log, r, total


def test_sim_only_first():
    e = E.Eta()
    e.set_sim(make_sim())
    r = e.update({"state": "READY", "stage": -1, "place": {"cells": [0] * 12, "current": -1, "phase": ""}}, 0.0)
    assert r["mode"] == "sim"
    assert abs(r["remain"] - (12 * 49 + 4.5)) < 1


def test_learns_bias_and_mae_drops():
    e = E.Eta()
    e.set_sim(make_sim())
    log, r, total = run(e, lambda p, x: 1.3 * x + 2)
    assert r["mode"] == "done" and r["learned"] >= 30
    m = e.models["누르기"]
    assert abs(m.predict(25) - (1.3 * 25 + 2)) < 2.5
    early, late = e.errs[:2], e.errs[-4:]
    assert np.mean(late) < 0.5 * np.mean(early)
    # 중간(5번째 칸) 이후 예측은 진짜 남은 시간의 10 % 안
    mid = [(r_["remain"], true) for t, r_, true, p in log if true and r_["learned"] >= 15 and true > 60]
    assert all(abs(a - b) < 0.1 * b + 10 for a, b in mid[::20])


def test_band_covers_truth():
    e = E.Eta()
    e.set_sim(make_sim())
    log, _, _ = run(e, lambda p, x: 0.8 * x)
    pts = [(r["lo"], r["hi"], true) for t, r, true, p in log if true and r["learned"] >= 6 and true > 60][::10]
    inside = np.mean([lo <= tr <= hi for lo, hi, tr in pts])
    assert inside >= 0.8, inside


def test_pause_freezes_and_no_end():
    e = E.Eta()
    e.set_sim(make_sim())
    log, _, _ = run(e, lambda p, x: x, pause_at=5)
    ps = [r for t, r, true, p in log if p]
    assert ps and all(r["mode"] == "paused" and r["end"] is None for r in ps)
    assert max(r["remain"] for r in ps) - min(r["remain"] for r in ps) < 1


def test_overrun_not_zero():
    e = E.Eta()
    e.set_sim(make_sim(n=1))
    s = {"state": "RUNNING", "stage": 2, "alarm": None, "place": {"cells": [1], "current": 0, "phase": "누르기"}}
    e.update(s, 0.0)
    r = e.update(s, 200.0)                  # 예측 25 s 인데 200 s 째
    assert r["remain"] >= 2.5


def test_speed_change_keeps_progress():
    e = E.Eta()
    e.set_sim(make_sim())
    s = {"state": "RUNNING", "stage": 2, "alarm": None, "place": {"cells": [2, 2] + [1] + [0] * 9, "current": 2, "phase": "집기"}}
    e.update(s, 0.0)
    e.set_sim(make_sim(k=2.0))
    assert e.seg is not None and e.seg[4] is False
    r = e.update(s, 1.0)
    assert r["remain"] > 10 * 49 * 1.5


def test_save_load(tmp_path):
    e = E.Eta()
    e.models["집기"].update(14, 20)
    f = tmp_path / "m.json"
    assert e.save(str(f))
    e2 = E.Eta.load(str(f))
    assert abs(e2.models["집기"].predict(14) - e.models["집기"].predict(14)) < 1e-9


def test_text():
    assert "남은 약" in E.text({"mode": "sim", "remain": 600, "lo": 500, "hi": 700, "end": 0, "learned": 0, "mae": None})
    assert "멈춤" in E.text({"mode": "paused", "remain": 600, "lo": 500, "hi": 700, "end": None, "learned": 5, "mae": 3.0})


def test_top_text_start_end_seconds():
    """12-24 chan: 맨 위 줄 = 시작 · 남은 (1초 단위) · 종료 예정. 시작 전·멈춤·끝."""
    import time as _t
    now = _t.mktime((2026, 12, 24, 13, 30, 0, 0, 0, -1))
    r = {"mode": "ok", "remain": 125.4, "start": now - 600, "end": now + 125.4}
    assert E.top_text(r, now) == "시작 13:20 · 남은 시간 2분 05초 · 종료 예정 13:32"
    assert E.fmt(119.6) == "2분 00초" and E.fmt(61) == "1분 01초"
    assert E.top_text(dict(r, start=None, end=None), now).startswith("시작 전 · 예상 시간 2분 05초")
    assert E.top_text(dict(r, mode="paused", end=None), now).endswith("13:32 (멈춤)")
    assert E.top_text({"mode": "done", "took": 900}, now) == "설치 끝 · 걸린 시간 15분 00초"
    assert E.top_text(None, now) == ""


def test_inspect_eta_1228():
    ETA = E
    """12-28: ④ 단차 검사 시간 (InspEta) 과 설치 예측에 더하기."""
    ie = ETA.InspEta()
    assert ie.remain(2) == 2 * ETA.INSP_DEFAULT
    assert ie.learn(40.0) and ie.sec == 40.0 and ie.n == 1           # 첫 값은 그대로
    assert not ie.learn(2.0)                                         # 너무 짧은 (바로 실패) 건 안 배움
    assert ie.remain(1, elapsed=100.0) == 4.0                        # 오래 걸려도 10 % 아래로 안 내려감
    r = {"mode": "ok", "remain": 100.0, "lo": 90.0, "hi": 120.0, "end": 1000.0, "learned": 5}
    a = ETA.with_inspect(r, 40.0)
    assert a["remain"] == 140.0 and a["end"] == 1040.0 and "④" in ETA.text(a)
    d = ETA.with_inspect({"mode": "done", "remain": 0.0, "lo": 0.0, "hi": 0.0, "end": None, "took": 300.0}, 30.0, True)
    assert d["mode"] == "inspect" and "검사 중" in ETA.text(d) and "④" in ETA.top_text(d)
    assert ETA.with_inspect(r, 0.0) is r


def test_hmi_sends_shown_eta_to_web():
    """12-30 사용자 "hmi 에서 시간 발행하고 UI 는 받아서": 화면 글자 그대로 보내고, 같은 값은 1초 안에 다시 안 보냄."""
    import json
    from types import SimpleNamespace
    from paving_hmi import hmi_main as H
    sent = []
    w = SimpleNamespace(node=SimpleNamespace(eta_pub=SimpleNamespace(publish=lambda m: sent.append(json.loads(m.data)))),
                        lbl_eta=SimpleNamespace(text=lambda: "남은 약 20분"), lbl_eta_top=SimpleNamespace(text=lambda: "끝 11:46"),
                        log=lambda *a: None)
    H.MainWindow.eta_send(w, {"mode": "run", "remain": 1200.0, "lo": 900.0, "hi": 1500.0})
    H.MainWindow.eta_send(w, {"mode": "run", "remain": 1200.0, "lo": 900.0, "hi": 1500.0})
    assert sent == [{"text": "남은 약 20분", "top": "끝 11:46", "mode": "run", "remain": 1200.0, "lo": 900.0, "hi": 1500.0}]


def test_inspection_waits_for_the_last_sidewalk():
    """12-30 사용자 "양쪽 할때 한쪽 끝나면 한쪽 팝업 바로 띄우면서 바로 읽더라 다 하고 하게": 앞 인도가 끝난 순간 다음 인도를
    이미 보냈어도 (대기열은 비고 insp_pending 만 남음) 남은 인도로 봄 → 말·완료 팝업은 마지막 인도 뒤에."""
    from types import SimpleNamespace
    from paving_hmi import hmi_main as H
    more = lambda q, p: H.MainWindow.insp_more(SimpleNamespace(insp_queue=q, insp_pending=p))
    assert more([("lower", 12, False, None)], None)          # 앞 인도 끝, 다음 인도 아직 안 보냄
    assert more([], {"area": "lower"})                       # 다음 인도를 보냈고 시작 확인 전
    assert not more([], None)                                # 마지막 인도까지 끝
    import inspect
    src = inspect.getsource(H.MainWindow.update_stages)
    assert src.index("self.insp_more()") < src.index("TTS.stage_done_text(i, s)")


def test_end_of_run_shows_one_popup_with_the_cells_to_redo():
    """12-30 사용자 "왜 팝업 2번 뽑냐 다 하고 한번만": 전체 시공 끝이면 '다시 볼 칸' 창은 따로 안 띄우고 시공 완료 창에 넣음."""
    from types import SimpleNamespace
    from paving_hmi import hmi_main as H
    shown, logs = [], []
    bad = {"불합격": [(14, None)], "측정 실패": [(3, None)]}
    for wait, popups in ((True, {}), (False, {"done": object()})):
        w = SimpleNamespace(tts_all_wait=wait, popups=popups, pending_popups={}, problem_cells=lambda: bad,
                            insp_more=lambda: False, insp_manual=False, node=SimpleNamespace(insp_meas={"seq": 1}),
                            log=lambda *a: logs.append(a), popup=lambda *a: shown.append(a[0]), reinsp_left=lambda no: 3)
        H.MainWindow.offer_reinspect(w)
    assert shown == [] and "14번" in logs[-1][1]
    closed = []
    w = SimpleNamespace(problem_cells=lambda: dict(bad, **{"통과": []}), lbl_problem=1, reinsp_left=lambda no: 3,
                        tabs=SimpleNamespace(setCurrentIndex=lambda i: None), close_popup=closed.append,
                        popup=lambda kind, icon, title, text, btns: shown.append((kind, text, [b[0] for b in btns])))
    s = {"ok": 24, "skip": 0, "fail": 0, "inspect": {"dz": [0.1] * 24, "judge": [H.P.J_PASS] * 24}}
    H.MainWindow.popup_done(w, s)
    kind, text, btns = shown[0]
    assert kind == "done" and closed == ["reinsp"] and "3번" in text and "14번" in text
    assert "불합격·실패 칸 재검사" in btns and "부분 보수 (로봇)" in btns


def test_start_time_shows_during_stock_and_flatten():
    """12-30 사용자 "왜 평탄화 할때 예상 시간 시작 전으로 뜨냐": ②(stage 1) 운전 중에도 '시작 HH:MM'."""
    from paving_hmi import eta as E
    e = E.Eta()
    e.set_sim({"blocks": [{"cell": 0, "dir": 0, **{p: 10.0 for p in E.PHASES}}], "finish": 5.0, "prep": 20.0})
    r = e.update({"state": "RUNNING", "stage": 1, "place": {"cells": [0], "current": -1}}, 0.0)
    assert r["start"] and not E.top_text(r).startswith("시작 전")
