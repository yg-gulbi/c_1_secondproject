"""12-31 chan (CPU): DB 기록 노드는 카메라를 사진 찍을 때만, 관절은 HMI robot_monitor 10 Hz 를 씀 (끊기면 joint_states 직접)."""
import json
import os
import sqlite3
import time
import types

import pytest

rclpy = pytest.importorskip("rclpy")
from std_msgs.msg import String  # noqa: E402
from paving_hmi import db_logger as L  # noqa: E402
from paving_hmi import protocol as P  # noqa: E402


def test_joint_source_rule():
    assert L.joint_source(0.5, True) == "drop"
    assert L.joint_source(0.5, False) is None
    assert L.joint_source(P.MONITOR_TAKEOVER + 0.1, False) == "take"
    assert L.joint_source(P.MONITOR_TAKEOVER + 0.1, True) is None
    assert L.joint_source(1e9, False) == "take"          # 처음 (HMI 값 한 번도 없음)


@pytest.fixture
def node(tmp_path, monkeypatch):
    monkeypatch.setenv("ROS_LOCALHOST_ONLY", "1")
    monkeypatch.setenv("ROS_DOMAIN_ID", "86")
    rclpy.init(args=["--ros-args", "-p", f"db_path:={tmp_path / 't.db'}", "-p", f"photo_dir:={tmp_path / 'ph'}",
                     "-p", f"stage_photo_dir:={tmp_path / 'st'}"])
    n = L.DbLogger()
    yield n
    n.destroy_node()
    rclpy.shutdown()


def test_joints_from_monitor_turn_off_joint_states(node):
    assert node.joint_sub is not None                      # HMI 값이 없으면 직접 구독
    node.on_monitor(String(data=json.dumps({"joints": [1, 2, 3, 4, 5, 6], "jvel": [0.5] * 6})))
    assert node.joints == [1, 2, 3, 4, 5, 6] and node.jvel == [0.5] * 6
    node.watch_joints()
    assert node.joint_sub is None                          # 끔
    node.mon_joint_t -= P.MONITOR_TAKEOVER + 1             # HMI 가 끊김
    node.watch_joints()
    assert node.joint_sub is not None                      # 다시 켬


def test_camera_only_when_photo_needed(node, tmp_path):
    assert node.cam_subs == []                              # 처음엔 카메라 안 받음
    got = []
    node.shoot(str(tmp_path / "ph"), "a", lambda *r: got.append(r))
    assert len(node.cam_subs) == len(L.CAM_TOPICS) and got == []      # 켜고 첫 영상 기다림
    node.on_cam(types.SimpleNamespace(data=b"\xff\xd8x"))
    assert len(got) == 1 and got[0][0] and open(got[0][0], "rb").read() == b"\xff\xd8x"
    node.shoot(str(tmp_path / "ph"), "b", lambda *r: got.append(r))  # 영상이 새것이면 바로
    assert len(got) == 2 and got[1][0]
    node.cam_req_t -= L.CAM_HOLD + 1
    node.cam_tick()
    assert node.cam_subs == []                              # 다 찍고 CAM_HOLD 뒤 끔


def test_no_frame_records_reason(node, tmp_path):
    got = []
    node.shoot(str(tmp_path / "ph"), "c", lambda *r: got.append(r))
    node.cam_wait[0] = (time.time() - L.PHOTO_WAIT - 0.1,) + node.cam_wait[0][1:]
    node.cam_tick()
    assert got == [(None, None, "카메라 영상 없음")]


def test_stage_photo_row_after_frame(node, monkeypatch):
    monkeypatch.setattr(P, "stage_progress", lambda s, m: [0, 0, 0, 0])
    node.run_id = 3
    node.save_stage_photo(0, "start", {"action": "적재대"})
    assert node.db.execute("SELECT COUNT(*) FROM stage_photos").fetchone()[0] == 0   # 영상 오기 전
    node.on_cam(types.SimpleNamespace(data=b"\xff\xd8y"))
    (stage, moment, path, act), = node.db.execute("SELECT stage, moment, path, action FROM stage_photos").fetchall()
    assert (stage, moment, act) == (1, "start", "적재대") and os.path.isfile(path)
