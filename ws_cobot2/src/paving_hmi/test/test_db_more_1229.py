"""12-29 chan: DB 보강 - ④ 줄눈(inspect_joints) · 작업 동작·재시도(task_actions) · 로그인 세션(user_sessions)."""
import json
import sqlite3

import pytest

pytest.importorskip("rclpy")
from std_msgs.msg import String  # noqa: E402

from paving_hmi import db_logger, db_view  # noqa: E402


def logger(tmp_path):
    n = db_logger.DbLogger.__new__(db_logger.DbLogger)
    n.db = sqlite3.connect(str(tmp_path / "p.db"), check_same_thread=False, isolation_level=None)
    n.db.executescript(db_logger.SCHEMA)
    n.ev = []
    n.event = lambda *a: n.ev.append(a)
    n.run_or_last = lambda: 3
    n.insp_round, n.act_row, n.sess = 2, None, None
    return n


def test_inspect_joints_from_depth_file(tmp_path):
    n = logger(tmp_path)
    f = tmp_path / "depth_1.json"
    f.write_text(json.dumps({"joints": [
        {"cell_a": 1, "cell_b": 2, "status": "OK", "step_mm": 0.3, "worst_mm": 0.4, "height_mm": 0.2, "err_mm": 0.3, "cause": None},
        {"cell_a": 2, "cell_b": 3, "status": "OVER", "step_mm": 1.6, "worst_mm": 1.9, "height_mm": 1.5, "err_mm": 0.3, "cause": "height"},
        {"cell_a": 3, "cell_b": 4, "status": "OVER", "step_mm": 0.6, "worst_mm": -1.4, "height_mm": 0.5, "err_mm": 0.3, "cause": "tilt"}]}))
    n.inspect_joints({"seq": 9, "area": "upper", "csv": str(f)})
    assert n.db.execute("SELECT round, area, cell_a, cell_b, status, cause FROM inspect_joints ORDER BY id").fetchall() == [
        (2, "upper", 1, 2, "OK", None), (2, "upper", 2, 3, "OVER", "height"), (2, "upper", 3, 4, "OVER", "tilt")]
    n.inspect_joints({"seq": 10, "area": "upper", "csv": str(tmp_path / "없음.json")})     # 파일 없음 → 경고만
    assert n.ev and n.ev[-1][0] == "WARN"
    n.inspect_joints({"seq": 11, "csv": "/x/result.csv"})                                  # 깊이 검사 아님 → 안 남김
    summ, cols, rows = db_view.part_joints(sqlite3.connect(str(tmp_path / "p.db")))
    assert "넘음 2" in summ and "높은 블록 1, 기울어짐 1" in summ and len(rows) == 3


@pytest.mark.parametrize("text,kind,retry,cells", [
    ("10, 11, 12번 칸: 적재대에서 집기", "pick", 0, [10, 11, 12]),
    ("4번 칸 (A): 적재대에서 집기", "pick", 0, [4]),
    ("4·5·6번 칸 (가로 3장 한 번에): 적재대에서 집기", "pick", 0, [4, 5, 6]),
    ("4·5·6번 칸 (가로 3장 한 번에): 내려놓기", "place", 0, [4, 5, 6]),
    ("7번 칸: 설치 위치로 이동", "move", 0, [7]),
    ("적재대 2번 칸: 걸림 -> 5 mm 옮겨서 다시 (1/2)", "pick", 1, [2]),
    ("적재대 2번 칸: 걸림 -> 사진을 다시 찍음", "pick", 1, [2]),
    ("놓기: 경계석에 걸침 의심 (+1.2 mm) -> 옮겨서 다시 내림 (1/2)", "place", 1, []),
    ("A3: 덜 들어간 블록 다시 집기", "place", 1, []),
    ("5번 칸 (A): 누르기 (다시)", "place", 0, [5]),
    ("스크래퍼 집기", "tool", 0, []),
    ("다지기 2/5", "tamp", 0, []),
])
def test_action_kinds(tmp_path, text, kind, retry, cells):
    n = logger(tmp_path)
    n.log_action({"action": text, "stage": 2})
    n.log_action({"action": "", "stage": 2})          # 다음(빈) 동작 → 앞 줄 닫힘
    row = n.db.execute("SELECT kind, retry, cells, n_cells, duration_s IS NOT NULL FROM task_actions").fetchone()
    assert row == (kind, retry, ",".join(map(str, cells)), len(cells), 1)


def test_actions_summary(tmp_path):
    n = logger(tmp_path)
    for t in ("10, 11, 12번 칸: 적재대에서 집기", "적재대 1번 칸: 걸림 -> 5 mm 옮겨서 다시 (1/2)", "10, 11, 12번 칸: 누르기",
              "4번 칸 (A): 적재대에서 집기", "4번 칸 (A): 누르기"):
        n.log_action({"action": t, "stage": 2})
    summ, cols, rows = db_view.part_actions(sqlite3.connect(str(tmp_path / "p.db")))
    assert "집기 2번 (3장 묶음 1번" in summ and "집기 재시도 1" in summ and "놓기 2번" in summ and len(rows) == 5


def test_sessions(tmp_path):
    n = logger(tmp_path)
    cmd = lambda **c: n.on_cmd(String(data=json.dumps(c)))           # noqa: E731
    cmd(cmd="login", user="kim", role="operator")
    cmd(cmd="logout", user="kim", why="auto")
    cmd(cmd="login", user="lee", role="admin")
    cmd(cmd="login", user="park", role="operator")                    # 다른 사람이 바로 로그인
    cmd(cmd="hmi_exit", user="park")
    cmd(cmd="heartbeat")
    rows = n.db.execute("SELECT user, role, ended_by, logout_at IS NOT NULL FROM user_sessions ORDER BY id").fetchall()
    assert rows == [("kim", "operator", "auto", 1), ("lee", "admin", "relogin", 1), ("park", "operator", "hmi_exit", 1)]
    summ, cols, r = db_view.part_sessions(sqlite3.connect(str(tmp_path / "p.db")))
    assert "세션 3번" in summ and "자동 로그아웃 1번" in summ and r[0][5] == "HMI 종료"
