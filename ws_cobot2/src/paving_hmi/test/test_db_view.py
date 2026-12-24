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
