"""12-23 chan: 패턴 1·3 자리 계산, 계획 검사, 음성 명령 해석 (ROS·마이크 없이)."""
from paving_hmi import pattern as PT
from paving_hmi import protocol as P
from paving_hmi import stt


def test_patterns_fit_12():
    for pid, (_, code, _) in PT.PATTERNS.items():
        for area in ("upper", "lower"):
            left, why = PT.check(code, area)
            assert why is None and left > 0, (pid, area, why)
            bs = PT.layout(code, area)
            assert len(bs) == 12 and [b["order"] for b in bs] == list(range(1, 13))
            x0, x1, y0, y1 = PT.BEDS[area]
            for b in bs:                          # 블록 꼭짓점이 인도 안
                for x, y, _ in PT.corners(b):
                    assert x0 - 1e-6 <= x <= x1 + 1e-6 and y0 - 1e-6 <= y <= y1 + 1e-6


def test_counts():
    assert PT.count(PT.PATTERNS["1"][1]) == (12, 6, 6)
    assert set(PT.PATTERNS) == {"1", "2", "3"} and all(v[1].endswith("HHH") for v in PT.PATTERNS.values())
    assert PT.count(PT.PATTERNS["2"][1]) == (12, 12, 0)     # 12-24: 1차 방식 가로 12
    assert PT.count(PT.PATTERNS["3"][1]) == (12, 6, 6)


def test_custom_rules():
    assert PT.check("VVV")[1]                     # 12장 아님
    assert PT.check("VVHVVVVVVVVV")[1]            # H 는 3장 묶음만
    assert "가로 3장" in PT.check("V" * 12)[1]    # 끝줄은 가로
    assert PT.check("HHH" * 4)[1] is None         # 4 묶음 = 12장, 길이는 빠듯 (1.2 mm)


def test_check_plan():
    base = dict(area="both", rows=4, cols=3, pattern="1", passes=4, flat_force=20.0, tol=1.0, flat_mode="precise",
                steps=[True] * 4,
                patterns={"upper": {"id": "1", "code": ""}, "lower": {"id": "custom", "code": "V" * 9 + "HHH"}})
    assert P.check_plan(base) is None
    assert P.check_plan({**base, "steps": [False] * 4})
    assert P.check_plan({**base, "patterns": {"upper": {"id": "1"}, "lower": {"id": "custom", "code": "VVV"}}})
    assert P.check_plan({**base, "pattern": "grid"})


def test_voice_parse():
    assert stt.parse("일시 정지")[0] == "pause"
    assert stt.parse("비상 정지 해제")[0] == "reset"
    assert stt.parse("비상정지!")[0] == "estop"
    assert stt.parse("정지")[0] == "stop"
    assert stt.parse("시작해 줘")[0] == "start"
    assert stt.parse("재고 측정")[0] == "stock"
    assert stt.parse("위쪽 패턴 3") == ("pattern", {"id": "3", "area": "upper"})
    assert stt.parse("위쪽 패턴 2") == ("pattern", {"id": "2", "area": "upper"})
    assert stt.parse("아래쪽 패턴 삼") == ("pattern", {"id": "3", "area": "lower"})
    assert stt.parse("패턴 하나") == ("pattern", {"id": "1", "area": None})
    assert stt.parse("평탄화만 해")[0] == "run_flat"
    assert stt.parse("블록 설치")[0] == "run_place"
    assert stt.parse("안녕하세요")[0] is None


def test_plan_voice_keywords():
    """12-23 chan: 시공 계획 음성 키워드 (LLM 출력 검사 + 낱말 방식). 네트워크 안 씀."""
    from paving_hmi import plan_voice as V
    kw = V.parse_keywords("area=both upper=1 lower=3 passes=4 tol=1.5 steps=0011 do=apply upper=7 bad=1 steps=0000")
    assert kw == {"area": "both", "upper": "1", "lower": "3", "passes": 4, "tol": 1.5,
                  "steps": [False, False, True, True], "do": "apply"}
    assert V.rule_keywords("양쪽 다 하고 위쪽은 패턴 1 아래쪽은 패턴 3") == {"area": "both", "upper": "1", "lower": "3"}
    assert V.rule_keywords("고속으로 네 번") == {"flat": "fast", "passes": 4}
    assert V.rule_keywords("이대로 취소") == {"do": "cancel"}


def test_block_defect_message():
    """12-24 chan: 블록 불량 기록 메시지 모양과 로그 문구."""
    ok = {"slot": 3, "layer": 5, "judge": "defect", "method": "yolo", "score": 0.91, "action": "discard"}
    assert P.check_defect(ok) is None
    assert "적재대 3번 칸" in P.defect_text(ok) and "버림" in P.defect_text(ok) and "불량" in P.defect_text(ok)
    assert P.check_defect({"judge": "ok"}) is None
    assert P.check_defect({"judge": "bad"})
    assert P.check_defect({"judge": "ok", "slot": 5})
    assert P.check_defect({"judge": "ok", "score": float("nan")})
    assert P.check_defect({"judge": "ok", "action": "throw"})
    assert P.check_defect([1])
