"""12-31: 부분 보수가 멈춤·실패로 끝나면 결과 창에 [다시 보수] (같은 칸). 쥔 채 멈췄거나 끝났으면 없음."""
from unittest.mock import MagicMock

from paving_hmi import hmi_main as M


def _win():
    w = MagicMock()
    w.plan_geom.return_value = (3, 4, ["upper", "lower"], 12)
    return w


def _buttons(w):
    return dict(w.popup.call_args[0][4])


def test_retry_button_on_fail_and_stop():
    for st in ("fail", "stopped"):
        w = _win()
        M.MainWindow.repair_done(w, {"state": st, "area": "lower", "cell": 5, "gone": [5], "msg": "x"})
        b = _buttons(w)
        assert "다시 보수" in b
        b["다시 보수"]()
        w.ask_repair.assert_called_once_with(17)          # 아래쪽 5번 = 화면 12 + 5


def test_no_retry_when_done_or_holding():
    w = _win()
    M.MainWindow.repair_done(w, {"state": "done", "ok": True, "area": "upper", "cell": 2, "gone": [2], "msg": ""})
    assert "다시 보수" not in _buttons(w)
    w = _win()
    M.MainWindow.repair_done(w, {"state": "fail", "holding": True, "area": "upper", "cell": 2, "gone": [2], "msg": ""})
    assert "다시 보수" not in _buttons(w)


def test_open_gripper_overrides_false_holding():
    """bugs_1230 4번: 노드가 '쥔 채'라고 해도 그리퍼가 활짝 열려 있으면 빈 손 → [다시 보수] 보임."""
    w = _win()
    w.node.hand_empty.return_value = True
    w.node.hand_w = 98.0
    r = {"state": "fail", "holding": True, "area": "upper", "cell": 2, "gone": [2], "msg": ""}
    M.MainWindow.repair_done(w, r)
    assert r["holding"] is False and "다시 보수" in _buttons(w)
    w = _win()
    w.node.hand_empty.return_value = None                  # 폭을 모름 → 노드 말대로
    M.MainWindow.repair_done(w, {"state": "fail", "holding": True, "area": "upper", "cell": 2, "gone": [2], "msg": ""})
    assert "다시 보수" not in _buttons(w)
