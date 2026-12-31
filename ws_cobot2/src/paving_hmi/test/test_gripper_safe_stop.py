"""12-31 사용자 "두산 안전정지 걸릴 때 그리퍼 열기 닫기 버튼만 살려줘": 안전 정지 중 gripper 만 통과, 나머지 잠금은 그대로."""
import os
import time
from unittest.mock import MagicMock

import pytest

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
M = pytest.importorskip("paving_hmi.hmi_main")
P = M.P


def win(state=P.STOPPED, fault=True, tripped=False, cctv=False):
    w = MagicMock(closing=False, cctv_on=cctv, plan_wait=None)
    g = w.node.guard
    g.available, g.enabled, g.tripped = True, True, tripped
    g.is_fault.return_value, g.connected.return_value = fault, True
    w.node.status, w.node.status_time = {"state": state}, time.time()
    for f in ("robot_moving", "manual_busy", "repair_running", "insp_busy", "stock_busy"):
        getattr(w, f).return_value = False
    return w


def lock(w, kind):
    return M.MainWindow.interlock(w, kind)


def test_only_gripper_passes_doosan_safe_stop():
    w = win()
    assert lock(w, "gripper") == (True, "")
    for kind in ("task", "manual", "inspect", "stock"):
        ok, why = lock(w, kind)
        assert not ok and "안전 정지" in why


def test_other_locks_still_block_gripper():
    assert not lock(win(tripped=True), "gripper")[0]          # 사전 정지
    assert not lock(win(cctv=True), "gripper")[0]             # CCTV 사람
    assert not lock(win(state=P.RUNNING), "gripper")[0]       # 자동 운전 중
    w = win()
    w.node.status_time = 0.0                                  # 작업 노드 연결 없음
    assert not lock(w, "gripper")[0]


def test_no_fault_gripper_same_as_manual():
    w = win(fault=False)
    assert lock(w, "gripper") == lock(w, "manual") == (True, "")
