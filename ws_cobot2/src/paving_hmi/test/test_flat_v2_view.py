"""12-29 chan: ② 평탄화 v2 화면 (flat_v2.py) · ② 남은 시간 (eta.FlatEta) · DB flat_runs."""
import json
import os
import sqlite3

import pytest

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
from paving_hmi import eta as ETA  # noqa: E402
from paving_hmi import flat_v2 as F  # noqa: E402

GEOM = {"center": [400.0, -200.0], "length": 300.0, "width": 80.0, "yaw": 0.0}
MAP = {"cell": 8.0, "d": [[(i - 18) * 0.15 if j else None for j in range(10)] for i in range(37)], "geom": GEOM}


def msgs(rid="r1"):
    return [{"req_id": rid, "state": "accepted"},
            {"req_id": rid, "state": "running", "area": "lower", "strokes": 0, "worst_mm": 4.2, "measured": True,
             "phase": "judge", "limit": 4, "target_z": 22.5, "map": MAP},
            {"req_id": rid, "state": "running", "area": "lower", "strokes": 0, "phase": "sweep", "worst_mm": 4.2,
             "next": [300.0, -200.0, 500.0, -200.0], "measured": False},
            {"req_id": rid, "state": "running", "area": "lower", "strokes": 3, "worst_mm": 1.2, "measured": True,
             "phase": "judge", "limit": 4, "map": MAP},
            {"req_id": rid, "state": "running", "area": "upper", "strokes": 0, "worst_mm": 3.0, "measured": True,
             "phase": "judge", "limit": 4}]


def test_state_collects_areas_trend_and_final():
    s = F.V2State()
    for m in msgs():
        assert s.feed(m)
    lo, up = s.areas["lower"], s.areas["upper"]
    assert lo["strokes"] == 3 and lo["trend"] == [(0, 4.2), (3, 1.2)] and lo["first_worst"] == 4.2
    assert lo["next"] is None                 # 판정 단계면 화살표 없음
    assert s.cur == "upper" and s.chip("upper") == 1 and up["state"] == "run"
    assert lo["state"] == "ended" and lo["t1"] and s.chip("lower") == 3 and not s.finished(["lower", "upper"])
    s.feed({"req_id": "r1", "state": "done", "areas": {"lower": {"pass": True, "strokes": 3, "worst_mm": 1.2},
                                                       "upper": {"pass": False, "strokes": 4, "worst_mm": 2.1, "state": "failed"}}})
    assert s.areas["lower"]["state"] == "pass" and s.areas["upper"]["state"] == "fail" and s.finished(["lower", "upper"])
    assert "합격" in s.status_text("lower") and "4 / 최대 4" in s.status_text("upper")
    s.feed({"req_id": "r2", "state": "accepted"})          # 새 요청 = 처음부터
    assert s.areas == {} and s.rid == "r2"


def test_sweep_arrow_and_ar_items():
    s = F.V2State()
    for m in msgs()[:3]:
        s.feed(m)
    assert s.areas["lower"]["next"] == [300.0, -200.0, 500.0, -200.0] and s.chip("lower") == 2
    items = F.ar_items(s, {"upper": dict(GEOM, center=[400.0, 200.0])}, ["lower", "upper"], 4)
    borders = [it for it in items if it[0] == "poly" and it[3] == 4]
    assert [b[5] for b in borders] == [True, False]          # 하는 중인 인도만 깜빡임
    assert borders[0][2] == F.COL["run"] and borders[1][2] == F.COL["wait"]
    assert all(abs(p[2] - 22.5) < 1e-6 for p in borders[0][1])     # 목표 높이에 그림
    assert sum(1 for it in items if it[0] == "poly" and it[3] == 0) == 37 * 9      # 지도 칸 (None 칸 빼고)
    assert [it for it in items if it[0] == "arrow"][0][1][:2] == (300.0, -200.0)


def test_local_base_round_trip():
    g = dict(GEOM, yaw=30.0)
    x, y = F.to_base(g, 50.0, 20.0)
    u, v = F.to_local(g, x, y)
    assert (u, v) == pytest.approx((50.0, 20.0))


def test_colors():
    assert F.diff_color(0.0) == (255, 255, 255)
    assert F.diff_color(-9)[2] > F.diff_color(-9)[0] and F.diff_color(9)[0] > F.diff_color(9)[2]
    assert F.diff_color(None) == (127, 140, 141)


def test_flat_eta_learns_and_adds(tmp_path):
    e = ETA.FlatEta()
    full = e.area(10)
    assert full == pytest.approx(e.BASE + e.STROKE * e.STROKES)
    assert e.area(3) == pytest.approx(e.BASE + e.STROKE * 3)              # 한도가 평균보다 작으면 한도까지
    assert e.area(10, done=4) == pytest.approx(e.STROKE * (e.STROKES - 4))
    assert e.learn(90 + 8 * 30, 8) and e.stroke == 30.0 and e.strokes == 8.0
    assert not e.learn(10, 3) and not e.learn(500, 0)
    p = tmp_path / "f.json"
    assert e.save(str(p)) and ETA.FlatEta.load(str(p)).stroke == 30.0
    r = {"mode": "ok", "remain": 100.0, "lo": 80.0, "hi": 120.0, "end": 1000.0, "learned": 5}
    rf = ETA.with_flat(r, 50.0)
    assert rf["remain"] == 150.0 and rf["end"] == 1050.0 and rf["flat"] == 50.0 and r["remain"] == 100.0
    assert "② " in ETA.text(rf) and "포함" in ETA.text(rf)
    assert ETA.with_flat({"mode": "done"}, 50.0) == {"mode": "done"}
    s = F.V2State()
    for m in msgs():
        s.feed(m)
    e2 = ETA.FlatEta()
    assert s.remain(["lower", "upper"], e2, 4) == pytest.approx(e2.area(4, 0))      # 아래쪽은 끝남


def test_db_flat_v2_and_tamp(tmp_path):
    """DB 기록 노드가 /paving/flat_result·/paving/tamp_status 를 직접 받아 찍기·쓸기·인도 결과·다지기 자리를 남김."""
    pytest.importorskip("rclpy")
    from std_msgs.msg import String
    from paving_hmi import db_logger, db_view
    db = tmp_path / "p.db"
    n = db_logger.DbLogger.__new__(db_logger.DbLogger)
    n.db = sqlite3.connect(str(db), check_same_thread=False, isolation_level=None)
    n.db.executescript(db_logger.SCHEMA)
    ev = []
    n.event = lambda *a: ev.append(a)
    n.run_or_last = lambda: 7
    n.fv2, n.tamp_seen = {"rid": None, "cur": None, "areas": {}, "seen": set()}, set()
    for k, m in enumerate(msgs() + [msgs()[3]]):          # 마지막 = 다시 온 같은 답 (seq 같음) → 한 번만
        n.on_flat_v2(String(data=json.dumps(dict(m, seq=min(k, 3) if k == 5 else k))))
    n.on_flat_v2(String(data=json.dumps({"req_id": "r1", "seq": 99, "state": "done", "pass": False,
                                         "areas": {"lower": {"state": "done", "pass": True, "strokes": 3, "worst_mm": 1.2},
                                                   "upper": {"state": "failed", "pass": False, "strokes": 4, "worst_mm": 2.1,
                                                             "reason": "쓸기 횟수를 다 씀"}}})))
    meas = n.db.execute("SELECT area, strokes, worst_mm, map IS NOT NULL FROM flat_measures ORDER BY id").fetchall()
    assert meas == [("lower", 0, 4.2, 1), ("lower", 3, 1.2, 1), ("upper", 0, 3.0, 0)]
    st = n.db.execute("SELECT area, no, x0, x1, worst_mm FROM flat_strokes").fetchall()
    assert st == [("lower", 1, 300.0, 500.0, 4.2)]
    runs = n.db.execute("SELECT area, passed, strokes, limit_n, first_mm, worst_mm, measures, trend FROM flat_runs ORDER BY id").fetchall()
    assert runs[0][:7] == ("lower", 1, 3, 4, 4.2, 1.2, 2) and json.loads(runs[0][7]) == [[0, 4.2], [3, 1.2]]
    assert runs[1][:3] == ("upper", 0, 4) and len(runs) == 2
    t = {"state": "running", "id": 5, "method": "press", "done": [
        {"area": "upper", "spot": 1, "x": 300.0, "z_before": -1.2, "z_after": -1.6, "settle_mm": 0.4, "push_mm": 2.0, "peak_force_n": 40}]}
    n.on_tamp(String(data=json.dumps(t)))
    n.on_tamp(String(data=json.dumps(t)))                   # 같은 자리 다시 와도 한 줄
    t["done"].append({"area": "upper", "spot": 2, "x": 370.0, "z_before": -1.0, "z_after": None, "reason": "닿지 않음"})
    n.on_tamp(String(data=json.dumps(t)))
    assert n.db.execute("SELECT spot, settle_mm FROM tamp_spots ORDER BY id").fetchall() == [(1, 0.4), (2, None)]
    n.db.close()
    con = sqlite3.connect(str(db))
    assert {"flat_runs", "flat_measures", "flat_strokes", "tamp_spots"} <= {t for t, _ in db_view.TABLES}
    summ, cols, rows = db_view.part_flat(con)
    assert "합격률 50.0%" in summ and "쓸기 1번 · 찍기 3번" in summ
    assert any("쓸기 3/4" in str(r[4]) for r in rows) and any(r[3] == "② 쓸기" for r in rows)
    summ, cols, rows = db_view.part_tamp(con)
    assert "다지기 자리 2곳" in summ and "건너뜀 1" in summ and len([r for r in rows if str(r[3]).startswith("다지기")]) == 2


def test_widgets_paint():
    from PyQt5.QtWidgets import QApplication
    app = QApplication.instance() or QApplication([])
    s = F.V2State()
    for m in msgs()[:3]:
        s.feed(m)
    w = F.Flat2DV2()
    w.resize(900, 520)
    w.set_view(s, ["lower", "upper"], 4, [400.0, -200.0, 30.0], "")
    img = w.grab().toImage()
    assert not img.isNull()
    w2 = F.FlatMapIso()
    w2.resize(600, 300)
    w2.set_view(s, ["lower", "upper"], 4)
    assert not w2.grab().toImage().isNull()
    w3 = F.Flat2DV2()
    w3.resize(600, 400)
    w3.set_view(F.V2State(), [], None)                 # 계획 없음
    assert not w3.grab().toImage().isNull()
    del app
