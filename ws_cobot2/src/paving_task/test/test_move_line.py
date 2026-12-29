"""수동 직교 이동 (12-29 chan, H-11): HMI control move_line → hmi_link 큐 → block_place_stock 이 범위 안으로 잘라 movel."""
import json
import threading
import types

import pytest

pytest.importorskip("rclpy")
from paving_task import block_place_stock as B  # noqa: E402
from paving_task import hmi_link as HL  # noqa: E402
from paving_hmi import protocol as P  # noqa: E402


def link(state=HL.READY):
    o = types.SimpleNamespace(lock=threading.Lock(), st={"state": state, "action": ""}, controls=[], hb=0.0,
                              log=types.SimpleNamespace(info=print, warn=print, warning=print, error=print))
    o._handle = types.MethodType(HL.HmiLink._handle, o)
    return o


def test_queue_move_line():
    o = link()
    o._handle({"cmd": "control", "command": "move_line", "delta": [0, 0, -10]})
    assert o.controls == [("move_line", [0.0, 0.0, -10.0])]
    o._handle({"cmd": "control", "command": "move_line", "delta": [1, 2]})
    assert len(o.controls) == 1 and "3개" in o.st["action"]


def test_refused_while_running():
    o = link(HL.RUNNING)
    o._handle({"cmd": "control", "command": "move_line", "delta": [10, 0, 0]})
    assert o.controls == [] and "대기·정지·완료" in o.st["action"]


@pytest.mark.parametrize("cur, d, want, cut", [
    ((400, 0, 275), (10, 0, 0), (410, 0, 275), False),
    ((400, 0, 275), (0, 0, -300), (400, 0, 225), True),        # 한 번에 50 mm 까지
    ((400, 0, 70), (0, 0, -50), (400, 0, 60), True),           # Z 60 아래로 안 감
    ((630, 0, 275), (50, 0, 0), (640, 0, 275), True),
])
def test_clip_same_in_hmi_and_task(cur, d, want, cut):
    for f in (P.clip_line_target, B.clip_line_target):
        x, y, z, c = f(cur, d)
        assert (x, y, z) == pytest.approx(want) and c is cut
    assert B.JOG_LINE_BOX == P.JOG_LINE_BOX and B.JOG_LINE_STEP_MAX == P.JOG_LINE_STEP_MAX
