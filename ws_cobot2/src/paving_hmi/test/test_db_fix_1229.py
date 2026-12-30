"""12-29 chan 버그 23·24·25·27: 시공 기록 닫는 순서, 검사 회차 칸 번호, 완료 뒤 결과의 시공 번호. ROS 없이."""
import sqlite3
import types

import pytest

pytest.importorskip("rclpy")
from paving_hmi import db_logger as L  # noqa: E402

P = L.P
PLAN = {"area": "both", "rows": 2, "cols": 2, "pattern": "grid"}


def fake():
    db = sqlite3.connect(":memory:")
    db.executescript(L.SCHEMA)
    o = types.SimpleNamespace(db=db, run_id=None, last_run=None, last_end=0.0, blocks={}, insp_round=0, status=None,
                              event=lambda *a: None, cycle=lambda *a: None, LATE_S=120.0)
    for f in ("start_run", "end_run", "update_blocks", "run_for_result", "inspect_rounds", "insp_rid"):
        setattr(o, f, types.MethodType(getattr(L.DbLogger, f), o))
    return o


def st(state, cells, judge=None):
    n = len(cells)
    return {"state": state, "plan": PLAN, "ok": cells.count(P.CELL_DONE), "fail": 0, "skip": 0,
            "place": {"cells": cells}, "inspect": {"dz": [None] * n, "judge": judge or [0] * n}}


def test_last_cell_written_before_run_closes():
    o = fake()
    o.start_run(st(P.RUNNING, [P.CELL_WAIT] * 8))
    s = st(P.DONE, [P.CELL_DONE] * 8)
    o.update_blocks(s)                       # on_status 가 DONE 에서 닫기 전에 부름
    o.end_run("완료", s)
    assert o.db.execute("SELECT COUNT(*) FROM block_results WHERE run_id=1").fetchone()[0] == 8


def test_after_done_results_go_to_that_run_and_lower_area_offset():
    o = fake()
    o.start_run(st(P.RUNNING, [P.CELL_WAIT] * 8))
    o.end_run("완료", st(P.DONE, [P.CELL_DONE] * 8))
    o.status = {"plan": PLAN}
    o.inspect_rounds({"area": "lower", "seq": 3, "dz": [0.1, 2.0, None, None], "judge": [P.J_PASS, P.J_FAIL, 0, 0]})
    rows = o.db.execute("SELECT run_id, cell FROM inspect_rounds ORDER BY cell").fetchall()
    assert rows == [(1, 4), (1, 5)]          # 아래쪽 인도 0·1번 → 전체 4·5번
    o.update_blocks(st(P.DONE, [P.CELL_DONE] * 8, judge=[P.J_PASS] * 8))
    assert o.db.execute("SELECT COUNT(*) FROM block_results WHERE run_id=1 AND judge!=''").fetchone()[0] == 8
