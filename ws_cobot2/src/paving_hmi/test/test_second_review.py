"""12-30 chan: HMI 2차 점검 (33~40·16·26) 고친 것."""
import time
import types
from unittest.mock import MagicMock

from paving_hmi import stt as STT
from paving_hmi import hmi_main as M
from paving_hmi import protocol as P


def test_stt_negation_takes_the_last_command():         # 34
    assert STT.parse("재개하지 말고 정지")[0] == "stop"
    assert STT.parse("패턴 2 말고 비상정지")[0] == "estop"
    assert STT.parse("정지")[0] == "stop"


def test_refused_reinspect_is_not_counted():            # 16
    w = MagicMock()
    w.inspect_alive.return_value = True
    w.insp_pending = {"area": "upper", "seq0": 5, "t": time.time(), "count": [3]}
    w.node.insp_meas = {"seq": 6, "state": "done", "area": "upper", "refused": True, "error": True, "msg": "거절"}
    M.MainWindow.inspect_queue_tick(w)
    w.insp_fail.assert_called_once()
    w.reinsp_started.assert_not_called()


def test_single_stage_buttons_off_when_done():          # 40
    src = open(M.__file__, encoding="utf-8").read()
    assert "state != P.DONE and not s.get(\"manual\")" in src


def test_manual_busy_right_after_send():                # 07
    w = types.SimpleNamespace(manual_sent_t=time.time())
    assert M.MainWindow.manual_busy(w, {})
    w.manual_sent_t = 0.0
    assert M.MainWindow.manual_busy(w, {"action": "수동: 홈 이동"})
    assert not M.MainWindow.manual_busy(w, {"action": "수동: 홈 이동 완료"})
    assert not M.MainWindow.manual_busy(w, {"action": "대기"})


def test_auto_inspect_dropped_when_not_done():          # 33
    w = MagicMock(run_full=True, auto_insp_sent=False)
    w.auto_insp_try = {"t0": time.time(), "t": 0.0, "plan": None}
    w.node.status = {"state": P.READY}
    M.MainWindow.auto_inspect_retry(w)
    assert w.auto_insp_try is None
    w.request_inspect.assert_not_called()
