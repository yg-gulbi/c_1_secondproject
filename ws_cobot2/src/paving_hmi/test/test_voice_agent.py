"""12-28 chan: 음성 명령 이해·질문 고르기 (voice_agent). OpenAI 는 부르지 않음 (가짜 client)."""
from types import SimpleNamespace

from paving_hmi import voice_agent as VA


class FakeClient:
    """chat.completions.create 가 정해 둔 글자를 돌려줌. 받은 프롬프트를 남김."""

    def __init__(self, reply=None, error=None):
        self.reply, self.error, self.seen = reply, error, []
        self.chat = SimpleNamespace(completions=SimpleNamespace(create=self.create))

    def create(self, **kw):
        self.seen.append(kw)
        if self.error:
            raise self.error
        return SimpleNamespace(choices=[SimpleNamespace(message=SimpleNamespace(content=self.reply))])


def test_llm_command_with_area():
    c = FakeClient('{"kind": "command", "key": "inspect", "area": "upper", "pct": null}')
    it, how = VA.Agent(client=c).interpret("위쪽 인도만 단차 다시 봐줘", "상태 대기")
    assert how == "llm" and it == {"kind": "command", "key": "inspect", "area": "upper", "pct": None}
    assert "위쪽 인도만 단차" in c.seen[0]["messages"][0]["content"]
    assert c.seen[0]["response_format"] == {"type": "json_object"}


def test_llm_question_and_why():
    it, _ = VA.Agent(client=FakeClient('{"kind": "ask", "topic": "why", "key": "start"}')).interpret("왜 시작이 안 돼")
    assert it == {"kind": "ask", "topic": "why", "key": "start"}


def test_out_of_list_falls_back_to_rule():
    it, how = VA.Agent(client=FakeClient('{"kind": "command", "key": "self_destruct"}')).interpret("시작")
    assert how.startswith("rule") and it["key"] == "start"
    it, how = VA.Agent(client=FakeClient('{"kind": "command", "key": "speed", "pct": 500}')).interpret("속도 최대")
    assert how.startswith("rule") and it == {"kind": "command", "key": "speed", "area": None, "pct": 100}


def test_error_is_masked_and_falls_back():
    err = RuntimeError("Error code: 401 Incorrect API key provided: sk-proj-abcDEF123 for proj_XYZ789")
    it, how = VA.Agent(client=FakeClient(error=err)).interpret("몇 개 남았어?")
    assert it == {"kind": "ask", "topic": "progress", "key": None}
    assert "abcDEF123" not in how and "XYZ789" not in how and "***" in how


def test_rule_intents():
    assert VA.rule_intent("언제 끝나?")["topic"] == "eta"
    assert VA.rule_intent("재고 몇 장이야?")["topic"] == "stock"
    assert VA.rule_intent("불량 난 칸 있어?")["topic"] == "problems"
    assert VA.rule_intent("왜 단차 검사가 안 돼?") == {"kind": "ask", "topic": "why", "key": "inspect"}
    assert VA.rule_intent("아래쪽 단차 검사") == {"kind": "command", "key": "inspect", "area": "lower", "pct": None}
    assert VA.rule_intent("속도 50으로")["pct"] == 50
    assert VA.rule_intent("속도 반으로")["pct"] == 50
    assert VA.rule_intent("시작")["key"] == "start"
    assert VA.rule_intent("오늘 날씨")["kind"] == "none"


def test_no_key_uses_rule():
    it, how = VA.Agent().interpret("일시정지")
    assert how == "rule" and it["key"] == "pause"


def test_report_command():          # 12-28 chan
    assert VA.rule_intent("오늘 작업 보고서 써줘")["key"] == "report"
    assert VA.rule_intent("시공일지 만들어")["key"] == "report"
    assert VA.parse_intent('{"kind":"command","key":"report"}')["key"] == "report"
    assert "report" in VA.prompt("보고서")
