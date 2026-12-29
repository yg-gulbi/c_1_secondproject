"""대화창 흐름 (dialog.py, 12-28 chan). 가짜 Gemini, API 호출 없음."""
import json

import pytest

from paving_hmi import dialog as DL


class FakeG:
    def __init__(self, answers):
        self.answers, self.calls = list(answers), []

    def ready(self):
        return True

    def ask(self, text, system=None, json_out=False, **_):
        self.calls.append((text, system, json_out))
        a = self.answers.pop(0)
        if isinstance(a, Exception):
            raise a
        return a if isinstance(a, str) else json.dumps(a, ensure_ascii=False)


def vals(**kw):
    v = dict(area="upper", patterns={"upper": {"id": "1"}}, pattern="1", flat_mode="precise", passes=2, tol=1.0,
             steps=[True] * 4)
    v.update(kw)
    return v


def test_plan_slots_follow_order_and_skip_answered():
    t = DL.PlanTalk()
    v = vals(area="both", patterns={"upper": {"id": "2"}, "lower": {"id": "3"}})
    assert t.slot(v) == "area"
    t.mark({"area": "both", "upper": "2"}, False, "area")       # 한 번에 두 개 → 위쪽 패턴은 안 물음
    assert t.slot(v) == "pat_lower"
    t.mark({}, True, "pat_lower")                                # "그대로"
    assert t.slot(v) == "flat"
    t.mark({"flat": "fast", "passes": 3}, False, "flat")
    t.mark({"tol": 1.5}, False, "tol")
    t.mark({"steps": [False, True, True, True]}, False, "steps")
    assert t.slot(v) == "confirm"
    q = t.question("confirm", v)
    assert "양쪽" in q and "위쪽 2번 가로" in q and "아래쪽 3번 D형" in q and q.endswith("적용할까요?")


def test_question_shows_current_value():
    t = DL.PlanTalk()
    assert "지금은 최대 4번" in t.question("flat", vals(flat_mode="fast", passes=4))      # 12-29: 모드 없음, 횟수 한도만
    assert "지금은 1번 B형" in t.question("pat_upper", vals())


def test_parse_gemini_drops_out_of_list_values():
    g = FakeG([{"keywords": "area=both upper=9 lower=3 tol=1.5 speed=5", "keep": False, "yes": False}])
    r, how = DL.PlanTalk(g).parse("양쪽, 아래는 3번, 허용 1.5", "area", vals())
    assert how == "gemini" and r["kw"] == {"area": "both", "lower": "3", "tol": 1.5}
    text, system, json_out = g.calls[0]
    assert json_out and "<지금 질문>" in text and "area=upper" in text and "keywords" in system


def test_parse_falls_back_to_words():
    r, how = DL.PlanTalk(FakeG([RuntimeError("503")])).parse("응 적용해", "confirm", vals())
    assert how == "rule" and r["yes"] and not r["kw"].get("do")
    r, _ = DL.PlanTalk(None).parse("아니 잠깐", "confirm", vals())
    assert r["no"] and not r["yes"]
    r, _ = DL.PlanTalk(None).parse("그대로 해", "tol", vals())
    assert r["keep"]


def test_main_talk_gemini_and_fallback():
    g = FakeG([{"intent": {"kind": "ask", "topic": "progress", "key": None}, "say": "", "end": False},
               {"intent": {"kind": "command", "key": "fly"}, "say": "날게요", "end": False},
               "not json"])
    t = DL.MainTalk(g)
    r, how = t.turn("몇 장 남았어?")
    assert how == "gemini" and r["intent"] == {"kind": "ask", "topic": "progress", "key": None}
    r, _ = t.turn("날아")
    assert r["intent"] == {"kind": "none"}                      # 목록 밖 명령은 버림
    r, how = t.turn("고마워 됐어")                               # JSON 아님 → 낱말
    assert how == "rule" and r["end"]


@pytest.mark.parametrize("text,yes", [("네", True), ("응 적용해", True), ("좋아요.", True), ("예상 시간은?", False),
                                      ("안 되겠네", False), ("적용 안 해", False), ("네 근데 속도는 몇이야", False)])
def test_rule_yes_needs_whole_answer(text, yes):
    """12-29 (버그 08): 낱말 방식은 말 전체가 대답일 때만 동의."""
    r, how = DL.PlanTalk(None).parse(text, "confirm", vals())
    assert how == "rule" and r["yes"] is yes
