"""12-30 사용자 "수동일때는 제외했지", "전부 막아 자동때처럼": 수동 동작 중 CCTV 침입 → 멈춤 요청·창·안내, 사람이 있는 동안 수동 동작 막힘."""
import os
import time
from unittest.mock import MagicMock

import pytest

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
M = pytest.importorskip("paving_hmi.hmi_main")
P = M.P


def win(job):
    w = MagicMock()
    w.cctv_on, w.cctv_link, w.cctv_said, w.cctv_pause_t = False, None, 0.0, 0.0
    w.CCTV_ACTIVE, w.CCTV_REPEAT_S = M.MainWindow.CCTV_ACTIVE, M.MainWindow.CCTV_REPEAT_S
    w.node.cctv, w.node.cctv_time = {"ok": True, "intrude": True, "n_zone": 1}, time.time()
    w.node.status, w.node.status_time = {"state": P.READY}, time.time()
    w.cctv_manual_job = lambda s, st: job
    M.MainWindow.cctv_tick(w)
    return w


@pytest.mark.parametrize("job", ["④ 단차 검사", "① 재고 측정", "부분 보수", "수동 이동"])
def test_manual_job_is_stopped_with_popup_and_voice(job):
    w = win(job)
    if job == "수동 이동":                                     # 12-30 "일시정지지?": 작업 노드가 move_pause, [재개] 로 이어 감
        w.cctv_pause.assert_called_once()
        w.stop_all.assert_not_called()
        assert "[재개]" in w.popup.call_args[0][3]
    else:
        w.stop_all.assert_called_once()
        w.cctv_pause.assert_not_called()
    assert w.popup.call_args[0][0] == "cctv" and job in w.popup.call_args[0][3]
    w.tts.say.assert_called_once_with(P.CCTV_TTS, urgent=True)


def test_idle_only_logs_and_everything_is_blocked():
    w = win(None)
    w.stop_all.assert_not_called() and w.popup.assert_not_called()
    w2 = MagicMock(closing=False, cctv_on=True)
    for kind in ("task", "manual", "inspect", "stock", "repair"):
        ok, why = M.MainWindow.interlock(w2, kind)
        assert not ok and "CCTV" in why


def test_manual_job_names():
    w = MagicMock()
    w.insp_busy.return_value, w.stock_busy.return_value, w.repair_running.return_value, w.robot_moving.return_value = False, False, False, False
    w.manual_busy.return_value = False
    assert M.MainWindow.cctv_manual_job(w, {"manual": None}, P.READY) is None
    w.manual_busy.return_value = True                  # 12-30 (2차 점검 07): 보낸 직후·'수동: …' 동작 글자도 수동 이동
    assert M.MainWindow.cctv_manual_job(w, {"manual": None}, P.READY) == "수동 이동"
    w.manual_busy.return_value = False
    assert M.MainWindow.cctv_manual_job(w, {"manual": "관절 이동"}, P.READY) == "수동 이동"
    w.robot_moving.return_value = True
    assert M.MainWindow.cctv_manual_job(w, {}, P.DONE) == "수동 이동"
    assert M.MainWindow.cctv_manual_job(w, {}, P.RUNNING) is None     # 자동 운전은 일시정지 쪽
    w.stock_busy.return_value = True
    assert M.MainWindow.cctv_manual_job(w, {}, P.READY) == "① 재고 측정"
