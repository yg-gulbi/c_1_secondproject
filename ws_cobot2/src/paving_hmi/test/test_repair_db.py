"""부분 보수 DB 기록 (db_logger.on_repair → repairs, db_view.part_repairs). 12-28 chan. ROS 없이 메시지만."""
import json
import sqlite3
import types

import pytest

pytest.importorskip("rclpy")
from paving_hmi import db_logger as L  # noqa: E402
from paving_hmi import db_view as DV  # noqa: E402


def fake_logger():
    db = sqlite3.connect(":memory:")
    db.executescript(L.SCHEMA)
    db.execute("INSERT INTO runs (started_at) VALUES ('2026-12-28 10:00:00')")
    ev = []
    o = types.SimpleNamespace(db=db, run_id=None, last_run=None, rep=None, event=lambda lv, k, m: ev.append((lv, k, m)))
    o.repair_end = types.MethodType(L.DbLogger.repair_end, o)
    o.on_repair = types.MethodType(L.DbLogger.on_repair, o)
    return o, ev


def send(o, **d):
    o.on_repair(types.SimpleNamespace(data=json.dumps(d, ensure_ascii=False)))


def test_one_repair_row():
    o, ev = fake_logger()
    send(o, state="idle", gone=[])
    send(o, state="starting", seq=1, area="upper", cell=4, gone=[], msg="보수 노드 시작")
    send(o, state="running", seq=1, area="upper", cell=4, gone=[4, 5, 6], stage="lift", pushes=0)
    for n in (1, 2):
        send(o, state="running", seq=1, gone=[4, 5, 6], stage="push", pushes=n, judge="스크래퍼로 밀기 - x")
    send(o, state="running", seq=1, gone=[4, 5, 6], stage="tamp", pushes=2, judge="다짐판 차례 - 기준에 듦")
    send(o, state="done", seq=1, ok=True, msg="보수 끝: 다시 깐 칸 합격")
    send(o, state="exited", seq=1, rc=0)                      # 끝난 뒤의 종료 소식은 무시
    rows = o.db.execute("SELECT run_id, area, cell, gone, pushes, judge, result, ok, stages FROM repairs").fetchall()
    assert len(rows) == 1
    run_id, area, cell, gone, pushes, judge, result, ok, stages = rows[0]
    assert (run_id, area, cell, json.loads(gone), pushes, result, ok) == (1, "upper", 4, [4, 5, 6], 2, "끝", 1)
    assert judge.startswith("다짐판") and [s[1] for s in json.loads(stages)] == ["lift", "push", "push", "tamp"]
    summ, cols, out = DV.part_repairs(o.db)
    assert "부분 보수 1번" in summ and out[0][5] == "빼기 → 밀기 → 다지기" and out[0][9] == "합격"


def test_exit_without_end_is_fail():
    o, _ = fake_logger()
    send(o, state="starting", seq=3, area="lower", cell=2, gone=[])
    send(o, state="exited", seq=3, rc=1, msg="보수 노드 끝 (종료 코드 1)")
    assert o.db.execute("SELECT result, msg FROM repairs").fetchone() == ("실패", "보수 노드 끝 (종료 코드 1)")
