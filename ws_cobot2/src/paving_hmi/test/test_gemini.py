"""gemini.py · stt · voice_agent · plan_voice 의 Gemini 길 시험 (12-28 chan). 가짜 클라이언트만 — API 호출 없음."""
import numpy as np

from paving_hmi import gemini as G
from paving_hmi import plan_voice as PV
from paving_hmi import voice_agent as VA


class FakeModels:
    def __init__(self, text="", err=None):
        self.text, self.err, self.calls = text, err, []

    def generate_content(self, model, contents, config=None):
        self.calls.append({"model": model, "contents": contents, "config": config})
        if self.err:
            raise self.err
        return type("R", (), {"text": self.text})()


def fake(text="", err=None):
    c = type("C", (), {})()
    c.models = FakeModels(text, err)
    return G.Gemini(client=c), c.models


def test_transcribe_sends_wav_and_fast_model():
    g, m = fake(" 위쪽 인도만 단차 검사 ")
    audio = (np.sin(np.arange(16000) / 5) * 3000).astype(np.int16)
    assert G.transcribe(g, audio) == "위쪽 인도만 단차 검사"
    c = m.calls[0]
    assert c["model"] == G.FAST and c["contents"][0].inline_data.mime_type == "audio/wav"
    assert c["contents"][0].inline_data.data[:4] == b"RIFF" and c["contents"][1] == G.HEAR


def test_agent_uses_gemini_json():
    g, m = fake('{"kind": "command", "key": "inspect", "area": "lower", "pct": null}')
    it, how = VA.Agent(gemini=g).interpret("아래쪽 단차 봐줘", "상태 대기")
    assert how == "gemini" and it["area"] == "lower"
    assert m.calls[0]["config"].response_mime_type == "application/json"


def test_agent_gemini_fail_goes_rule_without_openai():
    g, _ = fake(err=RuntimeError("429 RESOURCE_EXHAUSTED key=SECRETKEY"))
    it, how = VA.Agent(gemini=g).interpret("몇 개 남았어?")
    assert it == {"kind": "ask", "topic": "progress", "key": None} and how.startswith("rule (Gemini 실패")


def test_agent_gemini_out_of_list_rule():
    g, _ = fake('{"kind": "command", "key": "self_destruct"}')
    it, how = VA.Agent(gemini=g).interpret("시작")
    assert it["key"] == "start" and "목록 밖" in how


def test_plan_keywords_gemini():
    g, _ = fake("area=upper upper=2 tol=1.0")
    kw, how = PV.PlanKeyword(gemini=g).extract("위쪽만 2번 패턴, 허용 1밀리")
    assert how == "gemini" and kw.get("area") == "upper"


def test_mask_real_key():
    assert "SECRETKEY" not in G.mask("x SECRETKEY y", "SECRETKEY")


def test_stt_engine_prefers_gemini(monkeypatch):
    from paving_hmi import stt as STT
    monkeypatch.setattr(G, "api_key", lambda: "k")
    import builtins
    real = builtins.__import__

    def no_local(name, *a, **k):
        if name in ("faster_whisper", "vosk"):
            raise ImportError
        return real(name, *a, **k)
    monkeypatch.setattr(builtins, "__import__", no_local)
    assert STT.engine_name() == "gemini"
