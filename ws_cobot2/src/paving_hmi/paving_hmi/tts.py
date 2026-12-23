"""H-5 공정별 완료 작업과 결과 음성 안내 (TTS). 12-23 chan

OpenAI TTS (gpt-4o-mini-tts) 로 문장을 wav 로 받아 aplay 로 재생. 같은 문장은 ~/c1_logs/tts/cache 에 두고 다시 씀 (토큰 아낌).
키: 환경변수 OPENAI_API_KEY → 없으면 .env 파일 (PAVING_TTS_ENV, ws_cobot2/.env). 키 파일은 .gitignore (절대 커밋 금지).
안내 기록: ~/c1_logs/tts/announce.jsonl {"t", "text", "played", "why"}  (노션 H-5 전달 결과: 문장, 재생 여부, 시각)
"""
import hashlib
import json
import os
import queue
import subprocess
import threading
import time
from pathlib import Path

LOG_DIR = Path.home() / "c1_logs" / "tts"
MODEL = os.environ.get("PAVING_TTS_MODEL", "gpt-4o-mini-tts")
VOICE = os.environ.get("PAVING_TTS_VOICE", "alloy")


def _env_files():
    if os.environ.get("PAVING_TTS_ENV"):
        yield Path(os.environ["PAVING_TTS_ENV"])
    yield Path.cwd() / ".env"
    yield Path.home() / "ws_cobot_pjt" / "c_1_secondproject" / "ws_cobot2" / ".env"


def api_key():
    if os.environ.get("OPENAI_API_KEY"):
        return os.environ["OPENAI_API_KEY"]
    for p in _env_files():
        try:
            for line in p.read_text().splitlines():
                k, _, v = line.partition("=")
                if k.strip() == "OPENAI_API_KEY" and v.strip():
                    return v.strip().strip('"').strip("'")
        except OSError:
            continue
    return None


class Speaker:
    """say(text) 는 바로 돌아옴. 뒤 스레드가 하나씩 만들고 재생. 실패해도 HMI 는 멈추지 않음 (on_error 로 알림)."""

    def __init__(self, on_error=None):
        self.key = api_key()
        self.enabled = self.key is not None
        self.on_error = on_error or (lambda m: None)
        self.q = queue.Queue(maxsize=8)
        (LOG_DIR / "cache").mkdir(parents=True, exist_ok=True)
        threading.Thread(target=self._run, daemon=True).start()

    def say(self, text):
        if not text:
            return
        try:
            self.q.put_nowait(text)
        except queue.Full:                       # 밀리면 버림 (안내가 공정을 막으면 안 됨)
            self._record(text, False, "밀림")

    def _record(self, text, played, why=""):
        with open(LOG_DIR / "announce.jsonl", "a") as f:
            f.write(json.dumps({"t": time.strftime("%Y-%m-%d %H:%M:%S"), "text": text,
                                "played": played, "why": why}, ensure_ascii=False) + "\n")

    def _wav(self, text):
        p = LOG_DIR / "cache" / (hashlib.sha1(f"{MODEL}|{VOICE}|{text}".encode()).hexdigest()[:16] + ".wav")
        if not p.exists():
            from openai import OpenAI
            r = OpenAI(api_key=self.key, timeout=20).audio.speech.create(
                model=MODEL, voice=VOICE, input=text, response_format="wav",
                instructions="한국어로 또박또박, 현장 안내 방송처럼 차분하게.")
            p.write_bytes(r.content)
        return p

    def _run(self):
        while True:
            text = self.q.get()
            if not self.enabled:
                self._record(text, False, "꺼짐" if self.key else "키 없음")
                continue
            try:
                subprocess.run(["aplay", "-q", str(self._wav(text))], timeout=60, check=True)
                self._record(text, True)
            except Exception as e:               # noqa: BLE001  네트워크·키·스피커 무엇이든 안내만 실패
                self._record(text, False, f"{type(e).__name__}: {e}"[:200])
                self.on_error(f"음성 안내 실패: {type(e).__name__}")


def stage_done_text(i, s):
    """공정 i 가 끝났을 때 실제 결과로 만든 안내 문장."""
    if i == 0:
        st = s.get("stock") or {}
        n = st.get("total") if isinstance(st, dict) else None
        return f"재고 측정이 끝났습니다. 블록 {n}장 확인." if n is not None else "재고 측정이 끝났습니다."
    if i == 1:
        f = s.get("flat") or {}
        sd = f.get("after_sd")
        mode = "정밀" if f.get("mode") == "precise" else "고속"
        return f"{mode} 평탄화와 다지기가 끝났습니다." + (f" 평탄도 {sd:.1f} 밀리미터." if isinstance(sd, (int, float)) else "")
    if i == 2:
        return f"블록 설치가 끝났습니다. {s.get('ok', 0)}장 설치, {s.get('skip', 0)}장 건너뜀."
    if i == 3:
        return "단차 검사가 끝났습니다. 결과를 화면에서 확인해 주세요."
    return None
