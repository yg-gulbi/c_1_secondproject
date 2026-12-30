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
    imgs = [it for it in items if it[0] == "mapimg"]                     # 보간한 지도 한 장 (지도가 있는 인도만)
    assert len(imgs) == 1 and len(imgs[0][1]) == 4 and imgs[0][2] is MAP
    img = F.map_image(MAP, ar=True)
    assert img.width() == 37 * F.UP and img.height() == 10 * F.UP
    assert img.pixelColor(18 * F.UP, 5 * F.UP).alpha() < 40               # 목표 근처 = 투명
    a = img.pixelColor(2, 5 * F.UP).alpha()
    assert 60 < a <= F.AR_ALPHA and img.pixelColor(2, 5 * F.UP).blue() > 200    # 낮음 = 하늘색, 반투명
    assert img.pixelColor(2, 2).alpha() < 60                              # 못 찍은 칸 (j = 0) 투명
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
    for k in range(5):                                                   # 날이 움직이면 자취가 쌓임
        w2.set_view(s, ["lower", "upper"], 4, [300.0 + 20 * k, -200.0, 25.0])
    assert len(w2.trail) == 5 and not w2.grab().toImage().isNull()
    w3 = F.Flat2DV2()
    w3.resize(600, 400)
    w3.set_view(F.V2State(), [], None)                 # 계획 없음
    assert not w3.grab().toImage().isNull()
    del app


def test_live_sand_turns_into_the_expected_map_under_the_blade():
    """12-29 사용자 "쓸 때 실시간으로 평평해지는 것": 날이 닿아 지나간 칸만 예상 높이로, 다음 사진이 오면 측정값으로."""
    geo = {"center": [400.0, 0.0], "length": 160.0, "width": 80.0, "yaw": 0.0}
    mp = lambda v: {"cell": 8, "d": [[v] * 10 for _ in range(20)], "geom": geo}
    s, live, x0 = F.V2State(), F.LiveSand(), 320.0
    msg = lambda n, **k: s.feed({"req_id": "r", "state": "running", "area": "lower", "strokes": n, **k}, "lower")
    msg(0, phase="judge", target_z=20.0, map=mp(2.0))
    msg(0, phase="sweep", expect=mp(0.5))
    d = lambda: live.out["lower"]["d"]
    live.update(s, [x0, 0.0, 40.0, 0.0, 1.0])                  # 날이 떠 있으면 그대로
    live.update(s, [x0 + 80, 0.0, 40.0, 0.0, 1.0])
    assert d()[2][5] == 2.0 and not live.out["lower"]["touched"]
    for k in range(0, 21):                                     # 목표 + 3 mm 로 u 0 → 80
        live.update(s, [x0 + 4.0 * k, 0.0, 23.0, 0.0, 1.0])
    assert d()[2] == [0.5] * 10 and d()[15] == [2.0] * 10 and live.out["lower"]["guess"]
    msg(0, phase="sweep", expect=mp(1.0))                      # 같은 번호 = 앞 쓸기는 하지 않음 → 쓸기 전으로
    live.update(s, None)
    assert d()[2][5] == 2.0
    msg(1, phase="sweep", expect=mp(0.2))                      # 다음 번호 = 앞 쓸기가 끝남 → 그 예상 전체로
    live.update(s, None)
    assert d()[2][5] == 1.0 and d()[19][5] == 1.0
    msg(5, phase="judge", target_z=20.0, map=mp(0.7))
    live.update(s, [x0, 0.0, 23.0, 0.0, 1.0])
    assert d()[0][0] == 0.7 and not live.out["lower"]["touched"]


def test_tamp_track_from_action_text():
    """12-29 jhk b80128a: 작업 노드가 직접 다짐 → "다짐판 집기"·"다지기 i/n"·"다짐판 돌려놓기" 글자와 관절값 TCP 로 상태·자국."""
    t = F.TampTrack()
    assert t.update("평탄화: 쓸기", None) == {}
    assert t.update("다짐판 집기", [500.0, -200.0, 80.0])["phase"] == "pick"
    for z in (60.0, 31.0, 45.0):                                # 같은 자리 중 가장 낮은 곳 = 자국
        st = t.update("다지기 1/3", [300.0, -230.0 + z / 100, z])
    assert st["done"] == 0 and st["spots"] == 3 and st["holding"]
    t.update("다지기 2/3", [360.0, -230.0, 30.0])
    assert [round(y, 2) for _, y in t.marks()] == [-229.69, -230.0] and len(t.marks()) == 2
    assert t.update("다짐판 돌려놓기", None)["done"] == 3
    st = t.update("블록 인도로 이동", None)
    assert st["state"] == "done" and not t.on and len(t.marks()) == 2          # 끝나도 자국은 남음
    t.update("다짐판 집기", None)
    assert t.marks() == []                                                   # 새 다지기 → 지움


def test_tamp_marks_paint():
    from PyQt5.QtWidgets import QApplication
    app = QApplication.instance() or QApplication([])       # noqa: F841
    s = F.V2State()
    s.feed({"req_id": "r", "state": "running", "area": "lower", "phase": "judge", "target_z": 22.5, "map": MAP}, "lower")
    snap = {"state": s, "areas": ["lower"], "limit": 10, "blade": [330.0, -232.0, 30.0], "live": {},
            "tamp_marks": [(300.0, -232.0), (360.0, -232.0)], "tamp_on": True}
    p2 = F.FlatV2Panel2D()                                   # 3D 패널은 OpenGL 이라 화면 없는 시험에서 못 만듦 → 높이 지도만
    p2.set_tamp({"state": "running", "msg": "다지기 2/6", "done": 1, "spots": 6})
    p2.resize(900, 600)
    p2.set_data(snap)
    iso = F.FlatMapIso()
    iso.resize(900, 380)
    iso.tmarks, iso.tcur = snap["tamp_marks"], True
    iso.set_view(s, ["lower"], 10, snap["blade"])
    for w in (p2, iso):
        assert not w.grab().toImage().isNull()
    assert p2.view.tmarks == snap["tamp_marks"] and p2.view.tcur and "다지기 2/6" in p2.tamp


def test_sweep_is_not_judged_before_tamping():
    """12-29 사용자: 쓸기만 끝났을 때 '불합격'이 뜨지 않고, 다진 뒤 잰 면으로 정함."""
    from paving_hmi.flat_v2 import V2State
    end = {"req_id": "a", "state": "failed", "pass": False, "strokes": 10, "worst_mm": 2.5, "judged_mm2": 9000, "reason": "쓸기 횟수를 다 씀"}
    s = V2State()
    s.feed(end, "lower")
    assert s.areas["lower"]["state"] == "swept" and s.finished(["lower"]) and "불합격" not in s.status_text("lower")
    ok = {"lower": {"lo": -0.6, "hi": 0.8, "bad": []}}
    assert s.set_tamped(ok) == ["lower"] and s.set_tamped(ok) == []
    assert s.areas["lower"]["state"] == "pass" and "-0.6 ~ +0.8" in s.status_text("lower")
    s.set_tamped({"lower": {"lo": -3.0, "hi": 0.8, "bad": [3]}})
    assert s.areas["lower"]["state"] == "fail" and "3번" in s.status_text("lower")
    for m in ({"holding": True}, {"judged_mm2": None}):          # 쥔 채 멈춤, 못 잼: 전처럼 불합격
        t, bad = V2State(), {**end, **m}
        if m.get("judged_mm2", 1) is None:
            del bad["judged_mm2"]
        t.feed(bad, "lower")
        assert t.areas["lower"]["state"] == "fail"


def test_thinking_only_while_planning():
    """12-29 사용자: 쓸 자리를 계산하는 동안만 Thinking... 이 뜸."""
    from paving_hmi.flat_v2 import V2State, thinking
    s = V2State()
    assert thinking(s) is None
    s.feed({"req_id": "a", "state": "accepted"}, "lower")
    assert thinking(s) is None
    judge = {"req_id": "a", "state": "running", "phase": "judge", "strokes": 2, "limit": 10, "measured": True, "worst_mm": 3.1}
    s.feed(judge, "lower")
    t0 = s.areas["lower"]["think"]
    assert thinking(s, t0)[0] == "Thinking." and "3번째 쓸기" in thinking(s, t0)[2] and "어느 방향" in thinking(s, t0 + 5)[1]
    s.feed({"req_id": "a", "state": "running", "phase": "sweep", "strokes": 2, "next": [1, 2, 3, 4]}, "lower")
    assert thinking(s) is None
    s.feed(dict(judge, strokes=10), "lower")
    assert "마지막 결과" in thinking(s)[2]
    s.feed({"req_id": "a", "state": "done", "pass": True, "strokes": 10}, "lower")
    assert thinking(s) is None


def test_thinking_card_while_filling():
    """12-29: ③ 놓다가 메꾸는 자리를 계산하는 동안에도 카드가 뜨고, 끝나면 사라짐."""
    from PyQt5.QtWidgets import QApplication, QWidget
    from paving_hmi.flat_v2 import ThinkingCard, thinking
    app = QApplication.instance() or QApplication([])
    w = QWidget()
    w.resize(600, 400)
    c = ThinkingCard(w)
    c.set_think({"cells": "12·11번 칸", "n": 2, "max": 3})
    t0 = c.state.areas[c.state.cur]["think"]
    assert not c.isHidden() and "12·11번 칸 메꾸기 · 2번째 쓸기 계획 (최대 3번)" in thinking(c.state)[2]
    c.set_think({"cells": "12·11번 칸", "n": 2, "max": 3})
    assert c.state.areas[c.state.cur]["think"] == t0             # 상태가 올 때마다 0초로 돌아가지 않음
    c.grab()
    c.set_think(None)
    assert c.isHidden() and app


def test_live_sand_plate_press_and_draw():
    """12-29 사용자 "다짐판 움직이고 모래 눌리는 것도": 판 밑면이 땅에 닿으면 판 아래 칸만 판 높이로 눌림, 2D 단면에 판."""
    from PyQt5.QtWidgets import QApplication
    app = QApplication.instance() or QApplication([])       # noqa: F841
    s = F.V2State()
    geo = {"center": [400.0, 0.0], "length": 160.0, "width": 80.0, "yaw": 0.0}
    s.feed({"req_id": "r", "state": "running", "area": "lower", "phase": "judge", "target_z": 20.0,
            "map": {"cell": 8, "d": [[1.5] * 10 for _ in range(20)], "geom": geo}}, "lower")
    live = F.LiveSand()
    live.update(s, None, [400.0, 0.0, 40.0])                # 공중 → 안 눌림
    assert not live.out["lower"]["touched"]
    live.update(s, None, [400.0, 0.0, 20.5])                # 판 밑면 = 목표 + 0.5 mm → 판 아래만 0.5 로
    d = live.out["lower"]["d"]
    assert live.out["lower"]["touched"] and d[10][5] == 0.5 and d[0][5] == 1.5
    w = F.FlatV2Panel2D()
    w.resize(900, 600)
    w.set_data({"state": s, "areas": ["lower"], "limit": 10, "blade": None, "live": live.out,
                "tamp_marks": [(400.0, 0.0)], "tamp_on": True, "plate": [400.0, 0.0, 20.5]})
    assert w.view.plate and not w.grab().toImage().isNull()


def test_plate_press_snaps_to_ends_and_banner():
    """12-29 사용자 "탬핑 양끝 남는다, 근처 눌리면 눌리게" / "AR·3D 에도 쓸기 횟수"."""
    s = F.V2State()
    geo = {"center": [400.0, 0.0], "length": 160.0, "width": 80.0, "yaw": 0.0}
    s.feed({"req_id": "r", "state": "running", "area": "lower", "phase": "judge", "target_z": 20.0, "strokes": 3, "limit": 10,
            "map": {"cell": 8, "d": [[1.5] * 10 for _ in range(20)], "geom": geo}}, "lower")
    live = F.LiveSand()
    live.update(s, None, [320.0 + 45.0, 0.0, 20.0])          # 판 가장자리 u = 10 mm (끝에서 20 mm 안) → u = 0 까지
    d = live.out["lower"]["d"]
    assert d[0][0] == 0.0 and d[0][9] == 0.0 and d[19][5] == 1.5      # 끝·양옆까지 눌림, 먼 쪽은 그대로
    ban = F.stroke_banner(s, ["lower", "upper"], 10)
    assert ban[0][0] == "아래쪽 인도 쓸기 3 / 최대 10회" and ban[1][0].startswith("위쪽 인도 쓸기 0")
    items = F.ar_items(s, {}, ["lower"], 10)
    assert items[-1][0] == "banner"


def test_tamp_count_done_does_not_break_sand_view():
    """12-29 (jhk 0149b46): TampTrack 의 done 은 숫자 → 3D 모래 그림이 TypeError 로 멈춰 알람·팝업까지 막던 것."""
    from paving_hmi import sand_view as SV
    t = F.TampTrack()
    t.update("다짐판 집기", None)
    st = t.update("다지기 3/10", (400.0, 0.0, 30.0))
    assert st["done"] == 2
    SV.tamp_heights(st)


def test_alarm_shown_even_if_flat_view_breaks(monkeypatch):
    """12-29: 그림(update_flat) 이 예외를 내도 로봇 상태·알람은 갱신 (refresh 가 부분마다 따로 잡음)."""
    import inspect
    from paving_hmi import hmi_main as H
    src = inspect.getsource(H.MainWindow.refresh)
    assert src.index('"알람"') < src.index('"② 평탄화"') and 'self.safe("로봇 상태"' in src


def test_thinking_card_on_the_3d_map():
    """12-29 사용자 "3d thinking 왜 안 뜨지": 찍은 지도로 계산하는 동안 3D 높이 지도에도 뜨고, 쓸기 시작하면 사라짐."""
    from PyQt5.QtWidgets import QApplication
    app = QApplication.instance() or QApplication([])          # noqa: F841
    if F.FlatMapGL is None:
        pytest.skip("OpenGL 3D 없음")
    v, s = F.FlatMapGL(), F.V2State()
    v.resize(600, 300)
    for m, on in zip(msgs()[:3], (False, True, False)):
        s.feed(m)
        v.think.follow(s)
        assert v.think.isVisibleTo(v) is on, m
    assert v.think.parent() is v and v.rect().contains(v.think.geometry())


def test_2d_shows_both_sidewalks():
    """12-30 사용자 "양쪽이고 왜 한쪽만 하는지 양쪽 다 보여줘야지": 양쪽 인도면 2D A 지도를 둘 다 그림 (지금 쓰는 쪽은 테두리)."""
    from PyQt5.QtWidgets import QApplication
    app = QApplication.instance() or QApplication([])       # noqa: F841
    s = F.V2State()
    s.feed({"req_id": "r", "state": "running", "area": "lower", "phase": "sweep", "map": MAP, "strokes": 2})
    s.feed({"req_id": "r", "state": "running", "area": "upper", "phase": "measure", "strokes": 0})
    v = F.Flat2DV2()
    v.resize(900, 600)
    drawn = []
    v.draw_map = lambda p, rc, m, nxt=None, big=False: big and drawn.append((rc.top(), m is MAP))   # 오른쪽 작은 찍기 전·지금은 뺌
    v.set_view(s, ["upper", "lower"], 10)
    v.grab()
    assert len(drawn) == 2 and drawn[0][0] < drawn[1][0]          # 위쪽 인도 위, 아래쪽 인도 아래
    assert drawn == sorted(drawn) and [m for _, m in drawn] == [False, True]   # 아래쪽 인도 지도는 끝난 뒤에도 남음
    drawn.clear()
    v.set_view(s, ["lower"], 10)
    v.grab()
    assert len(drawn) == 1
