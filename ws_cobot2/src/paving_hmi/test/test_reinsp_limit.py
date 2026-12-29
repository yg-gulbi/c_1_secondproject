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
        send_next_inspect=lambda tol: (sent.append(list(o.insp_queue)), o.insp_queue.clear()),   # 검사가 바로 끝난 셈
        tabs=types.SimpleNamespace(setCurrentIndex=lambda i: None))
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
