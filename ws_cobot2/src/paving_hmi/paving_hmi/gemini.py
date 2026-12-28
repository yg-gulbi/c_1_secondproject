"""Gemini 공용 호출 (12-28 chan, 사용자 "stt모델도 제미나이 무료 api로", "STT 부터 반영하자").

쓰는 곳: stt.py (소리 → 글자), voice_agent.py (명령·질문 판단), plan_voice.py (시공 계획 키워드), report_ai.py (보고서).
키: GEMINI_API_KEY (환경 변수 또는 tts 와 같은 .env). 없으면 각 기능이 예전 방식(OpenAI → 낱말)으로.
모델: FAST = PAVING_GEMINI_FAST (기본 gemini-3.5-flash-lite, 12-28 실측 1.15 s),
      REPORT = PAVING_GEMINI_MODEL (기본 gemini-3.8-flash, 같은 날 504 시간 초과 → 실패하면 FAST 로 다시).
SDK: google-genai 3.12 — genai.Client(api_key=, http_options=HttpOptions(timeout=ms)),
     client.models.generate_content(model, contents, config=GenerateContentConfig(system_instruction, response_mime_type)),
     소리는 types.Part.from_bytes(data=, mime_type="audio/wav"), 답은 .text (설치한 SDK 로 확인).
3.5 이후 모델은 temperature 를 무시하므로 넣지 않음. 무료 티어 데이터는 구글 개선에 쓰일 수 있음 (팀 동의 필요).
"""
import io
import os
import re
import wave

from paving_hmi import tts as TTS

FAST = os.environ.get("PAVING_GEMINI_FAST", "gemini-3.5-flash-lite")
REPORT = os.environ.get("PAVING_GEMINI_MODEL", "gemini-3.8-flash")
TIMEOUT_S = 15


def api_key():
    if os.environ.get("GEMINI_API_KEY"):
        return os.environ["GEMINI_API_KEY"]
    for p in TTS._env_files():
        try:
            for line in p.read_text().splitlines():
                k, _, v = line.partition("=")
                if k.strip() == "GEMINI_API_KEY" and v.strip():
                    return v.strip().strip('"').strip("'")
        except OSError:
            continue
    return None


def mask(text, key=None):
    """오류 글에 키가 섞여 나오지 않게 (받은 키 값 그대로 + AIza… 형식)."""
    s = str(text)
    key = key or api_key()
    if key:
        s = s.replace(key, "<키>")
    return re.sub(r"AIza[0-9A-Za-z_\-]{10,}", "AIza…", s)


def wav_bytes(audio, rate=16000):
    """int16 numpy 배열 → WAV 바이트."""
    buf = io.BytesIO()
    with wave.open(buf, "wb") as w:
        w.setnchannels(1); w.setsampwidth(2); w.setframerate(rate); w.writeframes(audio.tobytes())
    return buf.getvalue()


class Gemini:
    """ask(...) → 답 글자. 실패하면 예외 (부르는 쪽이 다음 방식으로). client 를 넘기면 그걸 씀 (시험용 가짜)."""

    def __init__(self, key=None, client=None, timeout_s=TIMEOUT_S):
        self.key = key
        self.client = client
        self.timeout_s = timeout_s

    def ready(self):
        return bool(self.client or self.key)

    def _client(self):
        if self.client is None:
            from google import genai
            from google.genai import types
            self.client = genai.Client(api_key=self.key, http_options=types.HttpOptions(timeout=int(self.timeout_s * 1000)))
        return self.client

    def ask(self, text, system=None, model=FAST, json_out=False, audio_wav=None):
        from google.genai import types
        contents = [text]
        if audio_wav is not None:
            contents = [types.Part.from_bytes(data=audio_wav, mime_type="audio/wav"), text]
        cfg = types.GenerateContentConfig(system_instruction=system,
                                          response_mime_type="application/json" if json_out else None)
        r = self._client().models.generate_content(model=model, contents=contents, config=cfg)
        return (getattr(r, "text", None) or "").strip()


HEAR = ("이 녹음은 도로 블록 포설 로봇 작업자의 짧은 한국어 음성 명령·질문·대답이다 (시공 계획, 인도, 패턴, 평탄화, 단차, 검사 같은 말이 나옴). "
        "들린 말만 그대로 한국어로 받아써라. 고쳐 쓰거나 덧붙이지 말고, 이 안내문의 낱말을 쓰지 마라. "
        "말소리가 없거나 알아들을 수 없으면 아무것도 출력하지 마라. 받아쓴 글만 출력.")
# 12-28 chan: 예전 HEAR 의 '자주 나오는 낱말' 목록을 말이 없을 때 그대로 내놓음 ('인도 평탄화 정밀 고속 단차 검사', 실사용 로그)
#   → 목록을 빼고, 받아쓴 글이 낱말만 늘어놓은 것이면 빈 글로 봄 (echo_of_hint)
_HINT_WORDS = {"시작", "정지", "일시정지", "재개", "비상정지", "해제", "시공", "계획", "패턴", "위쪽", "아래쪽", "양쪽", "인도",
               "평탄화", "정밀", "고속", "단차", "검사", "재고", "측정", "적재대", "홈", "그리퍼", "속도", "보고서", "적용", "취소"}


def echo_of_hint(text):
    """낱말 목록을 그대로 늘어놓은 글 (조사·어미 없이 목록 낱말만 4개 이상)."""
    w = (text or "").replace(",", " ").split()
    return len(w) >= 4 and all(x in _HINT_WORDS for x in w)


def transcribe(g, audio, rate=16000):
    """소리(int16) → 글자. 실패하면 예외."""
    t = g.ask(HEAR, audio_wav=wav_bytes(audio, rate)).strip().strip('"').strip()
    return "" if echo_of_hint(t) else t
