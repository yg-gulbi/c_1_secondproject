"""음성 명령 이해 + 상태 질문 대답 (12-28 chan, 사용자 "stt 를 지능화", "명령 이해랑 상태 질문 대답 만들어").

흐름 (HMI 마이크, 시공 계획 창이 없을 때):
  말(STT 글자) → 정지·일시정지·비상정지 낱말이면 LLM 없이 바로 (stt.parse, 늦으면 안 됨)
             → 아니면 LLM 이 '정해진 목록 안에서' 하나만 고름:
                 명령  {"kind": "command", "key": 명령, "area": upper|lower|both|null, "pct": 10~100|null}
                 질문  {"kind": "ask", "topic": 주제, "key": 명령|null}
                 없음  {"kind": "none"}
             → 목록 밖 값은 버림 (parse_intent). 키 없음·네트워크·권한 오류면 낱말 방식 (rule_intent).
  대답 문장의 숫자는 LLM 이 만들지 않음: HMI 가 지금 상태에서 직접 만듦 (hmi_main.voice_answer). LLM 은 무엇을 물었는지만.
  로봇을 움직이는 명령은 예전처럼 확인 창 + 버튼이 켜져 있을 때만 (hmi_main.handle_voice).
모델: PAVING_LLM_MODEL (기본 gpt-4o-mini). 키는 tts.api_key 와 같은 .env (OPENAI_API_KEY).
"""
import json
import os
import re

from paving_hmi import stt as STT

MODEL = os.environ.get("PAVING_LLM_MODEL", "gpt-4o-mini")

# 명령 (stt.COMMANDS 와 같은 키) + 말로만 하는 것
COMMANDS = [k for k, _ in STT.COMMANDS] + ["speed", "report"]
LABEL = dict(STT.LABEL, speed="속도 바꾸기", report="시공 보고서 쓰기")   # 12-28 chan: report = DB 기록으로 AI 보고서 (최근 작업)
REPORT_WORDS = ("보고서", "리포트", "레포트", "시공일지", "작업일지")
TOPICS = {
    "progress": "진행 상황 (몇 개 놓았고 몇 개 남았는지, 지금 공정)",
    "eta": "남은 시간·끝나는 시각",
    "stock": "적재대 재고 (칸별 블록 수)",
    "problems": "문제 칸 (단차 불합격·측정 실패·설치 실패)",
    "state": "지금 상태와 하는 일",
    "why": "어떤 버튼·명령이 왜 안 되는지 (key 에 그 명령)",
}
AREAS = ("upper", "lower", "both")

PROMPT = """당신은 도로 블록 포설 로봇 HMI 의 음성 비서입니다. 작업자의 말을 아래 목록 중 하나로만 바꿉니다.

<명령 key> (로봇·화면 버튼)
{commands}
- inspect 는 area 를 붙일 수 있음: upper(위쪽 인도) / lower(아래쪽 인도) / both. 말하지 않았으면 null
- speed 는 pct(10~100, 속도 %) 필수. "반으로" = 50, "최대" = 100

<질문 topic>
{topics}

<출력> JSON 한 개만:
- 명령: {{"kind": "command", "key": "...", "area": null, "pct": null}}
- 질문: {{"kind": "ask", "topic": "...", "key": null}}   (why 면 key 에 그 명령)
- 모르겠음·관계없는 말: {{"kind": "none"}}
목록 밖의 key·topic 은 쓰지 마세요. 숫자나 상태를 지어내지 마세요 (대답은 HMI 가 만듭니다).

<예시>
"위쪽 인도만 단차 다시 봐줘" → {{"kind": "command", "key": "inspect", "area": "upper", "pct": null}}
"속도 반으로 줄여" → {{"kind": "command", "key": "speed", "area": null, "pct": 50}}
"오늘 작업 보고서 써줘" → {{"kind": "command", "key": "report", "area": null, "pct": null}}
"이제 시작하자" → {{"kind": "command", "key": "start", "area": null, "pct": null}}
"몇 개 남았어?" → {{"kind": "ask", "topic": "progress", "key": null}}
"언제 끝나?" → {{"kind": "ask", "topic": "eta", "key": null}}
"왜 시작이 안 돼?" → {{"kind": "ask", "topic": "why", "key": "start"}}
"불량 난 칸 있어?" → {{"kind": "ask", "topic": "problems", "key": null}}

<지금 화면> {hint}
<작업자의 말> {text}"""


def prompt(text, hint=""):
    return PROMPT.format(commands="\n".join(f"- {k}: {LABEL[k]}" for k in COMMANDS),
                         topics="\n".join(f"- {k}: {v}" for k, v in TOPICS.items()),
                         hint=hint or "-", text=text)


def parse_intent(raw):
    """LLM 답 → 검사한 의도 dict 또는 None (목록 밖·형식 오류)."""
    try:
        m = re.search(r"\{.*\}", raw or "", re.S)
        d = json.loads(m.group(0)) if m else None
    except (ValueError, AttributeError):
        return None
    if not isinstance(d, dict):
        return None
    kind = d.get("kind")
    if kind == "none":
        return {"kind": "none"}
    if kind == "command" and d.get("key") in COMMANDS:
        out = {"kind": "command", "key": d["key"], "area": None, "pct": None}
        if d["key"] == "inspect" and d.get("area") in AREAS:
            out["area"] = d["area"]
        if d["key"] == "speed":
            try:
                pct = int(round(float(d.get("pct"))))
            except (TypeError, ValueError):
                return None
            if not 10 <= pct <= 100:
                return None
            out["pct"] = pct
        return out
    if kind == "ask" and d.get("topic") in TOPICS:
        key = d.get("key") if d.get("key") in COMMANDS else None
        if d["topic"] == "why" and key is None:
            return None
        return {"kind": "ask", "topic": d["topic"], "key": key}
    return None


_Q = ("?", "몇", "언제", "얼마", "왜", "어때", "알려", "있어", "됐어", "뭐해", "뭐 해", "어디")
_NUM = {"반": 50, "절반": 50, "최대": 100, "최고": 100}


def rule_intent(text):
    """LLM 없이 낱말로 (키 없음·실패). 질문 낱말이 있으면 질문, 아니면 stt.parse 명령."""
    t = STT.norm(text)
    if not t:
        return {"kind": "none"}
    if any(w in t for w in REPORT_WORDS):      # 12-28 chan: "보고서 써줘·만들어줘"
        return {"kind": "command", "key": "report", "area": None, "pct": None}
    if "속도" in t:
        m = re.search(r"(\d{2,3})", t)
        pct = int(m.group(1)) if m else next((v for k, v in _NUM.items() if k in t), None)
        if pct is not None and 10 <= pct <= 100:
            return {"kind": "command", "key": "speed", "area": None, "pct": pct}
    if any(q in (text or "") for q in _Q):
        if "왜" in t or "안돼" in t or "안되" in t:
            key, _ = STT.parse(t.replace("왜", ""))
            if key in COMMANDS:
                return {"kind": "ask", "topic": "why", "key": key}
            return {"kind": "ask", "topic": "state", "key": None}
        for topic, words in (("eta", ("언제", "남은시간", "얼마나걸", "끝나")),
                             ("stock", ("재고", "적재대", "블록몇", "몇장")),
                             ("problems", ("불량", "불합격", "문제", "실패")),
                             ("progress", ("남았", "몇개", "진행", "놓았", "깔았")),
                             ("state", ("뭐해", "상태", "지금"))):
            if any(w in t for w in words):
                return {"kind": "ask", "topic": topic, "key": None}
    key, args = STT.parse(text)
    if key == "inspect":
        area = "lower" if ("아래" in t or "아랫" in t) else "upper" if ("위쪽" in t or "윗" in t) else None
        return {"kind": "command", "key": "inspect", "area": area, "pct": None}
    if key in COMMANDS:
        return {"kind": "command", "key": key, "area": None, "pct": None}
    if key == "pattern":
        return {"kind": "pattern", **args}
    return {"kind": "none"}


def mask(text):
    """오류 글자에 섞인 키·프로젝트 ID 를 가림 (로그에 남기지 않게)."""
    return re.sub(r"(sk-|proj_)[A-Za-z0-9_\-*]+", r"\1***", text or "")


class Agent:
    """interpret(text, hint) → (의도, 쓴 방법 'llm' | 'rule' | 'rule (이유)'). LLM 은 느려서 HMI 는 뒤 스레드에서 부름."""

    def __init__(self, api_key=None, client=None, gemini=None):
        self.key = api_key
        self._client = client          # 시험: 가짜 client (API 안 부름)
        self.gemini = gemini           # 12-28 chan: gemini.Gemini — 있으면 먼저 (실패하면 OpenAI → 낱말)

    def ready(self):
        return bool(self.key or self._client is not None or (self.gemini and self.gemini.ready()))

    def interpret(self, text, hint=""):
        gwhy = ""
        if self.gemini is not None and self.gemini.ready():
            from paving_hmi import gemini as G
            try:
                it = parse_intent(self.gemini.ask(prompt(text, hint), json_out=True))
                if it is not None:
                    return it, "gemini"
                gwhy = "Gemini 답이 목록 밖"
            except Exception as e:      # noqa: BLE001
                gwhy = f"Gemini 실패: {G.mask(str(e).splitlines()[0] if str(e) else e)[:80]}"
            if not (self.key or self._client is not None):
                return rule_intent(text), f"rule ({gwhy})"
        if self.key or self._client is not None:
            try:
                if self._client is None:
                    from openai import OpenAI
                    self._client = OpenAI(api_key=self.key, timeout=15)
                r = self._client.chat.completions.create(
                    model=MODEL, temperature=0, max_tokens=80, response_format={"type": "json_object"},
                    messages=[{"role": "user", "content": prompt(text, hint)}])
                it = parse_intent(r.choices[0].message.content or "")
                if it is not None:
                    return it, "llm"
                why = "LLM 답이 목록 밖"
            except Exception as e:      # noqa: BLE001  네트워크·키·모델 권한(403) → 낱말 방식
                why = f"LLM 실패: {mask(str(e).splitlines()[0])[:80]}"
            return rule_intent(text), f"rule ({why})"
        return rule_intent(text), "rule"
