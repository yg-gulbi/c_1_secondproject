"""시공 계획 음성 → 키워드 (12-23 chan). 수업 예시 VoiceProcessing/keyword_extraction.py 방식.

말(STT 글자) → LLM 이 정해진 키워드만 '키=값' 공백 구분으로 뽑음 → parse_keywords 가 목록 밖 값은 버림 → PlanEditor.voice_plan.
키 없음·네트워크 실패면 rule_keywords (낱말 맞추기) 로 대신 (토큰 0).

키워드 (이것만 허용)
  area=both|upper|lower          설치 구역
  upper=1|2|3  lower=1|2|3       인도별 패턴 (1=B, 2=1차 가로 12, 3=D). pattern=1|2|3 은 켜진 인도 모두
  passes=1~50  평탄화 최대 횟수 (12-29 모드 없앰, flat 은 받아도 무시)
  tol=0.2~5.0                    단차 허용 (mm)
  steps=4자리 0/1                 ①재고 ②평탄화 ③설치 ④검사 켜기·끄기 (예: 0011 = 설치·검사만)
  do=apply|cancel                창 버튼
"""
import re

MODEL = "gpt-4o-mini"           # 토큰 아끼려고 작은 모델

PROMPT = """
당신은 도로 블록 포설 로봇의 '시공 계획' 음성 명령에서 키워드만 뽑습니다.

<키워드 목록> (이 밖의 키·값은 절대 쓰지 마세요)
- area=both|upper|lower        (양쪽/위쪽만/아래쪽만 인도)
- upper=1|2|3, lower=1|2|3     (위쪽·아래쪽 인도 패턴 번호, 12-24 chan: 병합 때 빠진 2 다시)
- pattern=1|2|3                (인도를 말하지 않고 패턴만 말한 경우)
- flat=precise|fast            (정밀/고속 평탄화)
- passes=1~50                  (평탄화 최대 횟수, 인도마다)
- tol=0.2~5.0                  (단차 허용 mm)
- steps=네 자리 0/1             (재고, 평탄화, 설치, 검사 순서로 켜기1/끄기0)
- do=apply|cancel              (계획 적용/취소)

<출력 형식>
- 키=값 을 공백으로 구분해 한 줄. 해당 없으면 빈 줄.
- 말에 나온 것만. 추측해서 다른 값을 채우지 마세요.

<예시>
- 입력: "양쪽 다 하고 위쪽은 패턴 1 아래쪽은 패턴 3"  출력: area=both upper=1 lower=3
- 입력: "아래쪽만 패턴 3으로"  출력: area=lower lower=3
- 입력: "고속으로 네 번 밀어"  출력: flat=fast passes=4
- 입력: "단차는 1.5까지 봐줘"  출력: tol=1.5
- 입력: "평탄화는 빼고 설치랑 검사만"  출력: steps=0011
- 입력: "재고 확인은 빼"  출력: steps=0111
- 입력: "이대로 적용해"  출력: do=apply

<사용자 입력>
"{user_input}"
"""

_ALLOWED = {
    "area": {"both", "upper", "lower"}, "upper": {"1", "2", "3"}, "lower": {"1", "2", "3"},     # 12-24: 패턴 2 = 1차 방식
    "pattern": {"1", "2", "3"}, "flat": {"precise", "fast"}, "do": {"apply", "cancel"},
}


def parse_keywords(line):
    """'area=both upper=1 tol=1.5' → {'area': 'both', 'upper': '1', 'tol': 1.5}. 목록 밖·범위 밖은 버림."""
    out = {}
    for tok in (line or "").replace(",", " ").split():
        k, _, v = tok.partition("=")
        k, v = k.strip().lower(), v.strip().lower()
        if k in _ALLOWED and v in _ALLOWED[k]:
            out[k] = v
        elif k == "passes" and v.isdigit() and 1 <= int(v) <= 50:
            out[k] = int(v)
        elif k == "tol":
            try:
                f = float(v)
            except ValueError:
                continue
            if 0.2 <= f <= 5.0:
                out[k] = round(f, 1)
        elif k == "steps" and re.fullmatch(r"[01]{4}", v) and "1" in v:
            out[k] = [c == "1" for c in v]
    return out


_NUM = {"일": 1, "하나": 1, "한": 1, "이": 2, "둘": 2, "두": 2, "삼": 3, "셋": 3, "세": 3,
        "사": 4, "넷": 4, "네": 4, "오": 5, "다섯": 5, "육": 6, "여섯": 6}


def _num_after(t, word):
    m = re.search(word + r"\s*(\d+(?:\.\d+)?|" + "|".join(_NUM) + ")", t)
    if not m:
        return None
    s = m.group(1)
    return float(s) if s[0].isdigit() else _NUM[s]


def rule_keywords(text):
    """LLM 없이 낱말로. 자주 쓰는 말만 (구역·인도별 패턴·정밀/고속·횟수·단차·적용/취소)."""
    t = (text or "").replace(" ", "")
    kw = {}
    if "양쪽" in t:
        kw["area"] = "both"
    elif "위쪽만" in t:
        kw["area"] = "upper"
    elif "아래쪽만" in t:
        kw["area"] = "lower"
    for side, key in (("위쪽", "upper"), ("아래쪽", "lower")):
        n = _num_after(t, side + r"(?:인도)?(?:은|는)?패턴")
        if n in (1, 2, 3):               # 12-24: 패턴 2 = 1차 방식
            kw[key] = str(int(n))
    if "upper" not in kw and "lower" not in kw:
        n = _num_after(t, "패턴")
        if n in (1, 2, 3):               # 12-24: 패턴 2 = 1차 방식
            kw["pattern"] = str(int(n))
    if "정밀" in t:
        kw["flat"] = "precise"
    elif "고속" in t:
        kw["flat"] = "fast"
    m = re.search(r"(\d+|" + "|".join(_NUM) + r")(?:번|회)", t)
    if m:
        n = int(m.group(1)) if m.group(1).isdigit() else _NUM[m.group(1)]
        if 1 <= n <= 50:
            kw["passes"] = n
    n = _num_after(t, "단차(?:는|허용)?")
    if n is not None and 0.2 <= n <= 5.0:
        kw["tol"] = round(float(n), 1)
    if "취소" in t:
        kw["do"] = "cancel"
    elif "적용" in t:
        kw["do"] = "apply"
    return kw


class PlanKeyword:
    """extract(text) → (키워드 dict, 쓴 방법 'llm'|'rule'). LLM 호출은 느리므로 HMI 는 뒤 스레드에서 부름."""

    def __init__(self, api_key=None, gemini=None):
        self.key = api_key
        self._client = None
        self.gemini = gemini            # 12-28 chan: gemini.Gemini — 있으면 먼저 (실패하면 OpenAI → 낱말)

    def extract(self, text):
        if self.gemini is not None and self.gemini.ready():
            try:
                out = self.gemini.ask(PROMPT.replace("{user_input}", text))
                kw = parse_keywords(out.splitlines()[0] if out else "")
                if kw:
                    return kw, "gemini"
            except Exception:           # noqa: BLE001  → OpenAI·낱말
                pass
        if self.key:
            try:
                if self._client is None:
                    from openai import OpenAI
                    self._client = OpenAI(api_key=self.key, timeout=15)
                r = self._client.chat.completions.create(
                    model=MODEL, temperature=0, max_tokens=60,
                    messages=[{"role": "user", "content": PROMPT.replace("{user_input}", text)}])
                kw = parse_keywords(r.choices[0].message.content.strip().splitlines()[0] if r.choices[0].message.content else "")
                if kw:
                    return kw, "llm"
            except Exception:           # noqa: BLE001  네트워크·키 오류 → 낱말 방식
                pass
        return rule_keywords(text), "rule"
