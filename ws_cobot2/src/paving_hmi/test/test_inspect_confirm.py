"""12-29: 단차 검사 뒤 [확인] 을 기다리는 동안에도 AR 에 결과가 보이고, 가운데 창이 AR 을 가리지 않음."""
import json
import types
from collections import deque

from paving_hmi import hmi_main as M
from paving_hmi import protocol as P

ASK = {"id": 3, "cell": None, "code": "INSPECT_CHECK", "msg": "검사 끝", "actions": ["home"]}


def test_result_file_is_read_while_waiting():
    cls = next(c for c in vars(M).values() if isinstance(c, type) and "on_inspect" in vars(c))
    n = types.SimpleNamespace(insp_files=deque(maxlen=20), _parse=lambda m, c, _: None if c(json.loads(m.data)) else json.loads(m.data))
    send = lambda **d: cls.on_inspect(n, types.SimpleNamespace(data=json.dumps(d)))
    send(state="measuring", seq=5, area="lower", csv="/x/a.json", ask=None)
    assert not n.insp_files
    send(state="deciding", seq=5, area="lower", csv="/x/a.json", ask=ASK)
    send(state="done", seq=5, area="lower", csv="/x/a.json", ask=None)
    assert list(n.insp_files) == [(5, "lower", "/x/a.json")]


def test_no_window_over_the_ar():
    cls = next(c for c in vars(M).values() if isinstance(c, type) and "popup_alarm" in vars(c))
    shown = []
    w = types.SimpleNamespace(popup=lambda *a, **k: shown.append(a), popups={}, pending_popups={},
                              node=types.SimpleNamespace(guard=types.SimpleNamespace(is_fault=lambda: False)), answer=None, cmd=None)
    cls.popup_alarm(w, dict(ASK, source="inspect"))
    assert not shown and "확인" in P.ACTIONS["home"]
    cls.popup_alarm(w, dict(ASK, code="STEP_FAIL", source="inspect"))
    assert len(shown) == 1
