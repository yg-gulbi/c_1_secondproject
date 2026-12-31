"""재고 측정 사진 (db_logger.save_stock_photo → stock_photos, db_view.part_photos). 12-29 chan. ROS 없이."""
import sqlite3
import time
import types

import pytest

pytest.importorskip("rclpy")
from paving_hmi import db_logger as L  # noqa: E402
from paving_hmi import db_view as DV  # noqa: E402


def fake(tmp_path, jpeg, age):
    db = sqlite3.connect(":memory:")
    db.executescript(L.SCHEMA)
    o = types.SimpleNamespace(db=db, run_id=1, stock_meas=0, photo_dir=str(tmp_path / "ph"),
                              cam_jpeg=jpeg, cam_t=time.time() - age, event=lambda *a: None)
    o.write_photo = types.MethodType(L.DbLogger.write_photo, o)          # 12-30: 공정 사진과 같이 쓰는 저장 함수
    o.shoot = types.MethodType(L.DbLogger.shoot, o)                      # 12-31: 카메라를 그때만 켜는 저장
    o.save_stock_photo = types.MethodType(L.DbLogger.save_stock_photo, o)
    o.log_stock = types.MethodType(L.DbLogger.log_stock, o)
    return o


def measure(o):
    o.log_stock({"stock": {"measuring": False, "counts": [3, 4], "heights": [45, 60]}}, {"stock": {"measuring": True}})


def test_photo_saved_when_measure_ends(tmp_path):
    o = fake(tmp_path, b"\xff\xd8jpeg", 0.5)
    measure(o)
    (path, msg), = o.db.execute("SELECT path, msg FROM stock_photos").fetchall()
    assert path and open(path, "rb").read() == b"\xff\xd8jpeg" and msg == ""
    summ, cols, rows = DV.part_photos(o.db)
    assert "재고 사진 1장" in summ and rows[0][3] == path


def test_no_photo_when_image_old_or_missing(tmp_path):
    o = fake(tmp_path, b"x", 10.0)
    measure(o)
    o.cam_jpeg = None
    measure(o)
    rows = o.db.execute("SELECT path, msg FROM stock_photos ORDER BY id").fetchall()
    assert rows[0][0] is None and "10초 전" in rows[0][1]
    assert rows[1] == (None, "카메라 영상 없음")
    assert o.db.execute("SELECT COUNT(*) FROM stock_counts").fetchone()[0] == 4     # 개수는 그대로 남음


def test_aborted_measure_not_saved(tmp_path):
    """12-29 (버그 26): 측정 중 정지·비상정지면 개수·사진을 남기지 않음. 정지 상태에서 시작한 측정은 그대로 남김."""
    o = fake(tmp_path, b"\xff\xd8jpeg", 0.5)
    o.log_stock({"state": L.P.READY, "stock": {"measuring": True}}, {"state": L.P.READY, "stock": {}})
    o.log_stock({"state": L.P.ESTOP, "stock": {"measuring": False, "counts": [1]}},
                {"state": L.P.READY, "stock": {"measuring": True}})
    o.log_stock({"state": L.P.STOPPED, "stock": {"measuring": True}}, {"state": L.P.STOPPED, "stock": {}})
    o.log_stock({"state": L.P.STOPPED, "stock": {"measuring": False, "counts": [3]}},
                {"state": L.P.STOPPED, "stock": {"measuring": True}})
    assert o.db.execute("SELECT COUNT(*) FROM stock_photos").fetchone()[0] == 1
    assert o.db.execute("SELECT meas FROM stock_counts").fetchall() == [(1,)]
