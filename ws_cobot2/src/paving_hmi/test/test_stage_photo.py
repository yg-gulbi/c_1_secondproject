"""공정별 사진 (db_logger.log_stage_photos → stage_photos, db_view.part_stage_photos). 12-30 chan. ROS 없이."""
import sqlite3
import time
import types

import pytest

pytest.importorskip("rclpy")
from paving_hmi import db_logger as L  # noqa: E402
from paving_hmi import db_view as DV  # noqa: E402
from paving_hmi import protocol as P  # noqa: E402

W, G, D, A = P.S_WAIT, P.S_DOING, P.S_DONE, P.S_ALARM


def fake(tmp_path, jpeg=b"\xff\xd8jpeg", age=0.5):
    db = sqlite3.connect(":memory:")
    db.executescript(L.SCHEMA)
    o = types.SimpleNamespace(db=db, run_id=7, stage_photo_dir=str(tmp_path / "st"), stage_shot={},
                              cam_jpeg=jpeg, cam_t=time.time() - age)
    for f in ("write_photo", "shoot", "save_stage_photo", "log_stage_photos"):
        setattr(o, f, types.MethodType(getattr(L.DbLogger, f), o))
    return o


def step(o, prev, cur, **kw):
    mk = lambda st: dict({"stage_st": list(st), "state": P.RUNNING, "stage": -1, "action": "동작"}, **kw)   # noqa: E731
    o.log_stage_photos(mk(cur), mk(prev))


def shots(o):
    return o.db.execute("SELECT stage, moment, path IS NOT NULL FROM stage_photos ORDER BY id").fetchall()


def test_start_mid_done_for_each_stage(tmp_path, monkeypatch):
    o = fake(tmp_path)
    pct = {"v": [0, 0, 0, 0]}
    monkeypatch.setattr(P, "stage_progress", lambda s, m: pct["v"])
    step(o, (W, W, W, W), (G, W, W, W))                      # ① 시작
    step(o, (G, W, W, W), (G, W, W, W))                      # 아직 하는 중 사진 안 찍음 (0 %)
    pct["v"] = [60, 0, 0, 0]
    step(o, (G, W, W, W), (G, W, W, W))                      # 50 % 넘음 → 하는 중
    step(o, (G, W, W, W), (G, W, W, W))                      # 한 번만
    step(o, (G, W, W, W), (D, G, W, W))                      # ① 완료, ② 시작
    assert shots(o) == [(1, "start", 1), (1, "mid", 1), (1, "done", 1), (2, "start", 1)]
    summ, cols, rows = DV.part_stage_photos(o.db)
    assert "공정 사진 4장" in summ and rows[0][2].startswith("②") and rows[0][3] == "시작"


def test_mid_by_time_alarm_resume_and_skipped_stage(tmp_path, monkeypatch):
    o = fake(tmp_path)
    monkeypatch.setattr(P, "stage_progress", lambda s, m: [0, 0, 0, 0])
    step(o, (D, D, W, W), (D, D, G, W))                      # ③ 시작
    o.stage_shot[2]["t0"] -= L.STAGE_MID_S + 1               # 60 초 지남 → 진행도가 안 올라도 하는 중
    step(o, (D, D, G, W), (D, D, G, W))
    step(o, (D, D, G, W), (D, D, A, W))                      # 알람
    step(o, (D, D, A, W), (D, D, G, W))                      # 알람 뒤 다시: 새 시작 아님
    step(o, (D, D, G, W), (D, D, D, D))                      # ③ 완료, ④ 는 건너뜀 (대기 → 완료): 안 찍음
    assert shots(o) == [(3, "start", 1), (3, "mid", 1), (3, "done", 1)]


def test_no_camera_keeps_the_reason(tmp_path, monkeypatch):
    o = fake(tmp_path, jpeg=None)
    monkeypatch.setattr(P, "stage_progress", lambda s, m: [0, 0, 0, 0])
    step(o, (W, W, W, W), (G, W, W, W))
    (path, msg), = o.db.execute("SELECT path, msg FROM stage_photos").fetchall()
    assert path is None and msg == "카메라 영상 없음"
