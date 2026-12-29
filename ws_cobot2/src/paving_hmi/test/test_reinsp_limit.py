"""P-2 재검사 횟수 한도 (12-29 chan). 같은 칸은 REINSP_MAX 번까지, 부분 보수 끝나면 처음부터."""
import types

import pytest

pytest.importorskip("rclpy")
pytest.importorskip("PyQt5")
from paving_hmi import hmi_main as H  # noqa: E402
from paving_hmi import protocol as P  # noqa: E402


def fake():
    logs, sent = [], []
    o = types.SimpleNamespace(
        REINSP_MAX=H.MainWindow.REINSP_MAX, logs=logs, sent=sent, insp_queue=[],
        node=types.SimpleNamespace(status={"state": P.DONE}, insp_meas={}),
        require=lambda *a, **k: True, inspect_alive=lambda: True,
        plan_geom=lambda: (2, 6, ["upper"], 12), log=lambda lv, t: logs.append(t),
        insp_pending=None, cctv_on=False, check_lock=lambda *a: True,
        send_next_inspect=lambda tol: (sent.append(list(o.insp_queue)),          # 검사가 바로 시작·끝난 셈
                                       [o.reinsp_started([c + q[1] for c in q[3] or []]) for q in o.insp_queue],
                                       o.insp_queue.clear()),
        tabs=types.SimpleNamespace(setCurrentIndex=lambda i: None))
    o.reinsp_started = types.MethodType(H.MainWindow.reinsp_started, o)
    o.reinsp_left = types.MethodType(H.MainWindow.reinsp_left, o)
    o.request_reinspect = types.MethodType(H.MainWindow.request_reinspect, o)
    return o


def test_limit_then_blocked():
    o = fake()
    for _ in range(3):
        o.request_reinspect("5, 7")
    assert o.reinsp_count == {5: 3, 7: 3} and len(o.sent) == 3
    o.request_reinspect("5, 7, 8")                      # 5·7 은 빠지고 8 만
    assert o.sent[-1][0][3] == [8]
    assert any("3번을 넘어 뺌: 5번, 7번" in t for t in o.logs)
    o.request_reinspect("5")
    assert len(o.sent) == 4 and o.logs[-1] == "재검사할 칸이 없음"


def test_repair_resets():
    o = fake()
    for _ in range(3):
        o.request_reinspect("5")
    assert o.reinsp_left(5) == 0
    o.reinsp_count.pop(5)                                # repair_done 이 하는 것
    assert o.reinsp_left(5) == 3


def test_not_counted_until_started():
    """12-29 (버그 16): 보냈어도 검사 시작을 못 보면 횟수를 안 셈."""
    o = fake()
    o.send_next_inspect = lambda tol: (o.sent.append(list(o.insp_queue)), o.insp_queue.clear())
    o.request_reinspect("5")
    assert len(o.sent) == 1 and o.reinsp_left(5) == 3


def test_blocked_by_lock_or_cctv():
    """12-29 (버그 04): 재검사도 ④ 버튼과 같은 잠금·CCTV."""
    o = fake()
    o.check_lock = lambda *a: False
    o.request_reinspect("5")
    o.check_lock, o.cctv_on = (lambda *a: True), True
    o.request_reinspect("5")
    assert o.sent == []
