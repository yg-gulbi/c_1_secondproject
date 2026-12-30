"""대화 버튼 → 대화창 (12-28 chan). 화면 없는 부분 (Qt 없음, 테스트 쉬움).

사용자 (12-28): "대화하는 형식으로 시공계획 짜게", "대화상자 누르면 네 말씀하세요 라던가 뭐 해달라고 요청부터 하게",
  "아예 LLM처럼 대화하면서 채우게", 질문 뒤 듣기는 "b로 해" (작업자가 말풍선을 눌러 답함), "누르면 팝업으로 대화창 띄워".
합의한 설계:
  - 질문 순서와 빈칸 판단은 코드 (PlanTalk.slot): 인도 → 켜진 인도마다 패턴 → 평탄화 → 단차 허용 → 공정 → 요약·적용 확인.
    이미 말한 것은 다시 안 묻고, 한 번에 여러 개를 말해도 됨. 계획 창 값을 손으로 고쳐도 그 값을 이어받음 (질문에 '지금은 ~').
  - 답 알아듣기는 Gemini (PlanTalk.parse): 지금 질문과 지금 값을 같이 보내 "아래만 1번으로" 같은 말도. 키워드는
    plan_voice.parse_keywords 로 목록 밖 값을 버림. Gemini 가 안 되면 plan_voice.rule_keywords + 예/아니오 낱말.
  - 계획 창이 아닐 때 (MainTalk): Gemini 가 의도(voice_agent 목록)와 할 말을 고름. 질문의 대답 숫자는 HMI 가 지금 값으로
    만듦 (voice_answer). 로봇을 움직이는 명령은 예전처럼 확인 창. 애매하면 되묻고, 인사·잡담도 짧게 받음.
"""
import json
import re

from paving_hmi import plan_voice as PV
from paving_hmi import voice_agent as VA

PATTERN_NAME = {"1": "1번 B형", "2": "2번 가로", "3": "3번 D형"}
AREA_NAME = {"both": "양쪽", "upper": "위쪽만", "lower": "아래쪽만"}
SIDE = {"upper": "위쪽", "lower": "아래쪽"}
STEP_NAME = ("재고 확인", "평탄화", "블록 설치", "단차 검사")
MAX_HIST = 12

YES = ("응", "네", "예", "좋아", "적용", "그래", "맞아", "오케이", "ok")
# 12-29 chan (버그 08): 대답 낱말은 말 전체가 그 낱말(+ 끝맺음)일 때만 동의. "예상", "안 되겠네" 같은 말 안의 글자로는 동의 안 함
YES_FULL = ("응", "어", "네", "네네", "넹", "예", "넵", "좋아", "좋아요", "좋습니다", "적용", "적용해", "적용해줘", "적용해 줘", "적용해주세요",
            "적용해 주세요", "그래", "그래요", "맞아", "맞아요", "맞습니다", "오케이", "ok", "okay", "확인", "진행", "진행해")
YES_TAIL = "요.!~ "
NEG = ("안", "않", "말고", "못", "싫")
KEEP = ("그대로", "기본", "알아서", "패스", "넘어가", "상관없", "아무거나")
CANCEL = ("취소", "그만", "닫아", "안 할래", "안할래")
NO = ("아니", "잠깐", "아냐")


def _json(raw):
    m = re.search(r"\{.*\}", raw or "", re.S)
    try:
        d = json.loads(m.group(0)) if m else None
    except ValueError:
        return None
    return d if isinstance(d, dict) else None


def _has(text, words):
    t = (text or "").replace(" ", "").lower()
    return any(w.replace(" ", "") in t for w in words)


def _yes(text):
    """12-29 chan (버그 08): 낱말 방식 동의 = 말 전체가 대답 낱말 하나 (앞뒤 쉼표·마침표·요 정도만 허용), 부정어가 없을 때."""
    t = re.sub(r"[\s,.!?~]+", " ", (text or "").lower()).strip()
    if not t or any(n in t for n in NEG):
        return False
    parts = [p.strip(YES_TAIL) for p in re.split(r"[ ,]", t) if p.strip(YES_TAIL)]
    full = {w.replace(" ", "") for w in YES_FULL}
    return bool(parts) and all(p.replace(" ", "") in full for p in parts) or t.replace(" ", "") in full


def _areas(area):
    return ["upper", "lower"] if area == "both" else [area] if area in SIDE else []


# ------------------------------------------------------------------ 시공 계획 대화
class PlanTalk:
    OPEN = "시공 계획을 같이 짜 볼게요."

    def __init__(self, gemini=None):
        self.g = gemini
        self.done = set()          # 이번 대화에서 정해진 칸
        self.hist = []

    # ---- 칸·질문 (코드가 정함) ----
    def slot(self, v):
        """다음에 물을 칸. v = PlanEditor.values()."""
        order = ["area"] + [f"pat_{a}" for a in _areas(v.get("area"))] + ["flat", "tol", "steps"]
        return next((s for s in order if s not in self.done), "confirm")

    @staticmethod
    def _pid(v, a):
        return str(((v.get("patterns") or {}).get(a) or {}).get("id") or v.get("pattern") or "")

    def question(self, s, v):
        if s == "area":
            return f"어느 인도에 깔까요? 양쪽, 위쪽, 아래쪽 중에 말씀해 주세요. 지금은 {AREA_NAME.get(v.get('area'), '-')}입니다."
        if s.startswith("pat_"):
            a = s[4:]
            now = PATTERN_NAME.get(self._pid(v, a), "직접 만든 패턴")
            return f"{SIDE[a]} 인도 패턴은 몇 번으로 할까요? 1번 B형, 2번 가로, 3번 D형이 있습니다. 지금은 {now}입니다."
        if s == "flat":
            now = f"최대 {v.get('passes')}번"
            return f"평탄화는 정밀로 할까요, 고속으로 할까요? 고속이면 몇 번 밀지도 말씀해 주세요. 지금은 {now}입니다."
        if s == "tol":
            return f"단차는 몇 밀리까지 허용할까요? 지금은 {v.get('tol', 1.0):.1f} 밀리입니다."
        if s == "steps":
            return f"공정은 {self.steps_text(v)}입니다. 빼거나 넣을 공정이 있으면 말씀해 주세요. 없으면 그대로라고 해 주세요."
        return self.summary(v) + " 이대로 적용할까요?"

    @staticmethod
    def steps_text(v):
        on = [n for n, b in zip(STEP_NAME, v.get("steps") or [True] * 4) if b]
        return "전체 공정" if len(on) == 4 else ", ".join(on) or "없음"

    def summary(self, v):
        parts = [AREA_NAME.get(v.get("area"), "-")]
        parts += [f"{SIDE[a]} {PATTERN_NAME.get(self._pid(v, a), '직접 만든 패턴')}" for a in _areas(v.get("area"))]
        parts.append(f"평탄화 최대 {v.get('passes')}번")
        parts.append(f"단차 허용 {v.get('tol', 1.0):.1f} 밀리")
        parts.append(self.steps_text(v))
        return ", ".join(parts) + "입니다."

    def mark(self, kw, keep, s):
        """말한 키워드에 맞는 칸을 '정해짐'으로. keep 이면 지금 묻던 칸."""
        if keep and s != "confirm":
            self.done.add(s)
        for k in kw:
            if k == "area":
                self.done.add("area")
            elif k in ("upper", "lower"):
                self.done.add(f"pat_{k}")
            elif k == "pattern":
                self.done.update(("pat_upper", "pat_lower"))
            elif k in ("flat", "passes"):
                self.done.add("flat")
            elif k in ("tol", "steps"):
                self.done.add(k)

    # ---- 답 알아듣기 (Gemini, 안 되면 낱말) ----
    SYSTEM = """너는 도로 블록 포설 로봇 HMI 의 시공 계획 대화에서 작업자의 답을 키워드로 바꾼다.
<키워드> (이 밖은 절대 쓰지 마라)
- area=both|upper|lower (양쪽/위쪽만/아래쪽만 인도)
- upper=1|2|3, lower=1|2|3 (위쪽·아래쪽 인도 패턴 번호), pattern=1|2|3 (인도를 말하지 않고 패턴만)
- passes=1~50 (평탄화 최대 횟수, 인도마다. 고속·정밀 모드는 없음)
- tol=0.2~5.0 (단차 허용 mm)
- steps=네 자리 0/1 (재고, 평탄화, 설치, 검사 순서 켜기1/끄기0. 지금 값에서 말한 것만 바꾼 결과)
<출력> JSON 하나: {"keywords": "키=값 공백 구분, 없으면 빈 글자", "keep": 지금 값 그대로·기본·알아서 면 true,
 "yes": 확인 질문에 예·응·적용 이면 true, "no": 아니·잠깐 이면 true, "cancel": 계획 짜기를 그만두면 true}
작업자가 말한 것만. 숫자를 지어내지 마라. 지금 질문과 관계없는 칸을 말해도 키워드로 넣어라."""

    def _ctx(self, s, v):
        steps = "".join("1" if b else "0" for b in (v.get("steps") or [True] * 4))
        pats = " ".join(f"{a}={self._pid(v, a)}" for a in _areas(v.get("area")))
        return (f"<지금 값> area={v.get('area')} {pats} flat={v.get('flat_mode')} passes={v.get('passes')} "
                f"tol={v.get('tol')} steps={steps}\n<지금 질문> {self.question(s, v)}")

    def parse(self, text, s, v):
        """→ ({kw, keep, yes, no, cancel}, 'gemini'|'rule'). 뒤 스레드에서."""
        if self.g is not None and self.g.ready():
            try:
                h = "\n".join(f"{w}: {t}" for w, t in self.hist[-MAX_HIST:])
                raw = self.g.ask(f"{self._ctx(s, v)}\n<지금까지 대화>\n{h}\n<작업자 답> {text}",
                                 system=self.SYSTEM, json_out=True)
                d = _json(raw)
                if d is not None:
                    # 12-30 chan (2차 점검 35): {"yes":"false","no":true} 에서 bool("false") 가 참이라 동의·거절이 둘 다 참이었음
                    #   → 진짜 true 만 참. 거절·취소가 같이 있으면 동의가 아님
                    t = {k: d.get(k) is True for k in ("keep", "yes", "no", "cancel")}
                    t["yes"] = t["yes"] and not (t["no"] or t["cancel"])
                    return ({"kw": PV.parse_keywords(str(d.get("keywords") or "")), **t}, "gemini")
            except Exception:          # noqa: BLE001  → 낱말
                pass
        kw = PV.rule_keywords(text)
        kw.pop("do", None)
        return ({"kw": kw, "keep": _has(text, KEEP), "cancel": _has(text, CANCEL),
                 "no": _has(text, NO), "yes": not _has(text, NO) and _yes(text)}, "rule")

    def heard(self, who, text):
        self.hist.append((who, text))


# ------------------------------------------------------------------ 일반 대화 (계획 창 밖)
class MainTalk:
    OPEN = "네, 말씀하세요."
    SYSTEM = """너는 도로 블록 포설 로봇 HMI 의 음성 비서다. 작업자와 한국어로 짧게 대화한다.
작업자의 마지막 말을 아래 의도 중 하나로 고르고 할 말을 붙인다.
<명령 key>
{commands}
- inspect 는 area(upper|lower|both|null), speed 는 pct(10~100) 필요
<질문 topic>
{topics}
<출력> JSON 하나: {{"intent": 의도, "say": "1~2문장", "end": false}}
- 의도: {{"kind":"command","key":..,"area":null,"pct":null}} / {{"kind":"ask","topic":..,"key":null}} / {{"kind":"none"}}
- 질문(ask)이면 say 는 빈 글자: 대답 숫자는 HMI 가 지금 값으로 만든다. 상태·숫자를 지어내지 마라.
- 뜻이 애매하면 kind none 으로 하고 say 로 되물어라. 인사·잡담이면 kind none 으로 짧게 받아 주고 무엇을 도울지 묻는다.
- 작업자가 됐어/고마워/끝/그만 이면 kind none, end=true, say 는 짧은 인사."""

    def __init__(self, gemini=None, agent=None):
        self.g, self.agent = gemini, agent
        self.hist = []

    def system(self):
        return self.SYSTEM.format(commands="\n".join(f"- {k}: {VA.LABEL[k]}" for k in VA.COMMANDS),
                                  topics="\n".join(f"- {k}: {v}" for k, v in VA.TOPICS.items()))

    def turn(self, text, hint=""):
        """→ ({intent, say, end}, how). 뒤 스레드에서. Gemini 가 안 되면 Agent (OpenAI·낱말)."""
        if self.g is not None and self.g.ready():
            try:
                h = "\n".join(f"{w}: {t}" for w, t in self.hist[-MAX_HIST:])
                raw = self.g.ask(f"<지금 화면> {hint or '-'}\n<지금까지 대화>\n{h}\n<작업자> {text}",
                                 system=self.system(), json_out=True)
                d = _json(raw)
                if d is not None:
                    it = VA.parse_intent(json.dumps(d.get("intent"))) if isinstance(d.get("intent"), dict) else None
                    return ({"intent": it or {"kind": "none"}, "say": str(d.get("say") or "").strip()[:200],
                             "end": bool(d.get("end"))}, "gemini")
            except Exception:          # noqa: BLE001
                pass
        if self.agent is not None:
            it, how = self.agent.interpret(text, hint)
        else:
            it, how = VA.rule_intent(text), "rule"
        bye = _has(text, ("됐어", "고마워", "끝", "그만"))
        return {"intent": it, "say": "", "end": bye and it.get("kind") == "none"}, how

    def heard(self, who, text):
        self.hist.append((who, text))
