"""DB 열람 파트별 지표 시험 (12-24 chan). db_logger 와 같은 표에 가짜 기록을 넣고 불량률·성공률·합격률 확인."""
import ast
import json
import os
import sqlite3

from paving_hmi import db_view as V


def schema():
    src = open(os.path.join(os.path.dirname(V.__file__), "db_logger.py"), encoding="utf-8").read()
    for node in ast.parse(src).body:
        if isinstance(node, ast.Assign) and getattr(node.targets[0], "id", "") == "SCHEMA":
            return node.value.value
    raise AssertionError("SCHEMA 없음")


def make_db(path):
    con = sqlite3.connect(path)
    con.executescript(schema())
    plan = {"patterns": {"upper": {"id": "2"}}}
    con.execute("INSERT INTO runs (id, started_at, result, plan, ok, fail, skip, duration_s) VALUES (1, '2026-12-24T10:00', '완료', ?, 10, 1, 1, 600)",
                (json.dumps(plan),))
    con.execute("INSERT INTO runs (id, started_at, result, plan, ok, fail, skip, duration_s) VALUES (2, '2026-12-24T11:00', '완료', ?, 12, 0, 0, 540)",
                (json.dumps(plan),))
    for i, (j, act) in enumerate([("불량", "버림"), ("정상", "사용"), ("정상", "사용"), ("정상", "사용"), ("재확인", "")]):
        con.execute("INSERT INTO block_defects (ts, run_id, slot, layer, judge, method, score, action) VALUES (?,1,?,?,?,?,?,?)",
                    ("t", i % 2 + 1, 5, j, "yolo", 0.5, act))
    for k, (st, judge, dz) in enumerate([("완료", "합격", 0.3), ("완료", "불합격", 2.1), ("완료", "통과(작업자)", 1.8),
                                         ("실패", "미설치", None)]):
        con.execute("INSERT INTO block_results VALUES (1, ?, ?, ?, ?, ?, 't')", (k, k + 1, st, dz, judge))
        con.execute("INSERT INTO cycle_times (run_id, kind, name, duration_s) VALUES (1, 'cell', ?, ?)", (f"{k + 1}번 칸", 40.0 + k))
    con.execute("INSERT INTO alarms (run_id, raised_at, code, message, action) VALUES (1, 't2', 'GRIP_FAIL', '집기 실패', '재시도')")
    con.execute("INSERT INTO events (ts, run_id, level, kind, message) VALUES ('t3', 1, 'INFO', 'command', '[작업자] start')")
    con.execute("INSERT INTO events (ts, run_id, level, kind, message) VALUES ('t4', 1, 'WARN', 'node', '[paving_flat] 쓸기 경고')")
    con.execute("INSERT INTO events (ts, run_id, level, kind, message) VALUES ('t5', 1, 'INFO', 'node', '[x] 다짐 3번 지점')")
    con.commit()
    return con


def test_rates(tmp_path):
    con = make_db(str(tmp_path / "p.db"))
    s, cols, rows = V.part_defects(con)
    assert "불량률 25.0%" in s and "재확인 1" in s and "버림 1" in s and len(rows) == 5
    s, _, rows = V.part_install(con, 1)
    assert "설치 성공률 75.0%" in s and rows[0][3] in (40.0, 41.0, 42.0, 43.0)
    s, _, _ = V.part_inspect(con, 1)
    assert "합격률 66.7%" in s and "불합격률 33.3%" in s
    s, _, rows = V.part_runs(con)
    assert len(rows) == 2 and rows[-1][9] == "25.0%" and "위 2" in rows[-1][4]
    s, _, rows = V.part_alarms(con)
    assert "GRIP_FAIL 1" in s and len(rows) == 2
    assert len(V.part_flat(con)[2]) == 1 and len(V.part_tamp(con)[2]) == 1
    assert V.raw_table(con, "events", 1)[2]


def test_export_all(tmp_path):
    make_db(str(tmp_path / "p.db")).close()
    out = tmp_path / "csv"
    out.mkdir()
    n = V.export_all(str(tmp_path / "p.db"), str(out), 1)
    assert n == len(V.PARTS) + 1 and len(list(out.iterdir())) == n


def test_old_db_without_defect_table(tmp_path):
    con = sqlite3.connect(str(tmp_path / "old.db"))
    con.executescript(schema().replace("CREATE TABLE IF NOT EXISTS block_defects", "CREATE TABLE IF NOT EXISTS _x"))
    assert "아직 없음" in V.part_defects(con)[0]
    assert V.part_runs(con)[2] == []


def test_new_tables_1228(tmp_path):
    """12-28 chan: 재고 측정·평탄화 지도·검사 회차·음성 안내·남은 시간·중단 지점 탭."""
    con = make_db(str(tmp_path / "p.db"))
    t = "2026-12-28T10:00:00.000"
    con.executemany("INSERT INTO stock_counts (ts, run_id, meas, slot, count, height_mm, measured, failed) "
                    "VALUES (?,?,?,?,?,?,?,?)", [(t, 1, 1, 1, 3, 60.0, 1, 0), (t, 1, 1, 2, None, None, 1, 1)])
    con.execute("INSERT INTO flat_maps (ts, run_id, tag, state, n_pts, n_ok, z_sd, pts) VALUES (?,?,?,?,?,?,?,?)",
                (t, 1, "after", "ok", 10, 9, 0.4, "[]"))
    con.executemany("INSERT INTO inspect_rounds (ts, run_id, seq, round, cell, install_no, dz_mm, judge) "
                    "VALUES (?,?,?,?,?,?,?,?)", [(t, 1, 1, 1, 0, 1, 2.1, "불합격"), (t, 1, 2, 2, 0, 1, 0.4, "합격")])
    con.executemany("INSERT INTO announcements (ts, run_id, text, played, why) VALUES (?,?,?,?,?)",
                    [(t, 1, "블록 설치를 시작합니다.", 1, ""), (t, 1, "작업을 정지했습니다.", 0, "밀림")])
    con.execute("INSERT INTO eta_results (ts, run_id, first_s, took_s, mae_s, learned, saved, msg) VALUES (?,?,?,?,?,?,?,?)",
                (t, 1, 300.0, 330.0, 2.5, 12, 1, "설치 끝"))
    con.execute("INSERT INTO resume_points (ts, run_id, state, stage, cell) VALUES (?,?,?,?,?)", (t, 1, "STOPPED", "블록 설치", 4))
    s, _, rows = V.part_stock(con, 1)
    assert "칸 측정 성공률 50.0%" in s and "블록 3장" in s and len(rows) == 2
    s, _, rows = V.part_flatmap(con)
    assert "90.0%" in s and "후 표준편차 0.40" in s and rows[0][2] == "후"
    s, _, rows = V.part_rounds(con)
    assert "재검사한 칸 1" in s and len(rows) == 2
    s, _, rows = V.part_tts(con)
    assert "재생률 50.0%" in s and "밀림 1" in s
    s, _, rows = V.part_eta(con, 1)
    assert "처음 예측 오차 평균 30초" in s and "중단 지점 1건" in s and len(rows) == 2
    assert any("4번 칸부터" in r[3] for r in rows)


def test_old_db_without_1228_tables(tmp_path):
    con = sqlite3.connect(str(tmp_path / "old.db"))
    sch = schema()
    for t in ("stock_counts", "flat_maps", "inspect_rounds", "announcements", "eta_results", "resume_points", "cctv_events"):
        sch = sch.replace(f"CREATE TABLE IF NOT EXISTS {t} ", f"CREATE TABLE IF NOT EXISTS _old_{t} ")
    con.executescript(sch)
    for fn in (V.part_stock, V.part_flatmap, V.part_rounds, V.part_tts, V.part_eta, V.part_cctv):
        assert "아직 없음" in fn(con)[0]


def test_cctv_tab_1228(tmp_path):
    con = make_db(str(tmp_path / "p.db"))
    con.executemany("INSERT INTO cctv_events (ts, run_id, event, n, state) VALUES (?,?,?,?,?)",
                    [("2026-12-28T10:00:00", 1, "in", 1, "RUNNING"), ("2026-12-28T10:00:05", 1, "out", 0, "PAUSED"),
                     ("2026-12-28T10:01:00", None, "in", 2, "IDLE")])
    s, _, rows = V.part_cctv(con)
    assert "접근 2번" in s and "일시정지 1번" in s and len(rows) == 3
