"""음성 명령 (STT) — HMI 오른쪽 아래 마이크 버튼 (12-23 chan, 사용자 "우하단에 마이크 버튼 만들어서 stt가능하게").

흐름: 버튼 누름 → 녹음 (다시 누르거나 MAX_SEC 지나면 끝) → 이 PC 안에서 글자로 바꿈 → parse() 로 명령 찾기
      → HMI 가 그 명령의 버튼을 대신 누름 (버튼이 꺼져 있으면 안 함, 권한·상태 조건은 버튼과 같음).
글자 바꾸기는 인터넷으로 보내지 않는 엔진만 쓴다 (있는 것부터):
  1) faster-whisper  pip install --user faster-whisper   (모델은 처음 한 번 내려받음, STT_MODEL 기본 small)
  2) vosk            pip install --user vosk  + 한국어 모델 압축 해제 → ~/c1_logs/stt/vosk-ko
둘 다 없으면 버튼을 눌렀을 때 설치 안내만 띄운다. parse() 는 엔진과 상관없이 시험 가능.
"""
import os
import re
import threading
from pathlib import Path

RATE = 16000
MAX_SEC = 6.0
AUTO_MAX_SEC = 12.0    # 12-28 chan 대화 버튼: 저절로 듣기 (말이 끝나고 END_QUIET_S 조용하면 멈춤)
SPEECH_PEAK = 1500     #   0.1초 조각 최대 크기가 이보다 크면 말소리로 봄
END_QUIET_S = 1.2
NO_SPEECH_S = 6.0      #   이만큼 말이 없으면 멈춤 (빈 글 → 대화 끝)
SILENT_PEAK = 300      # 12-24 chan: 녹음 최대 크기(int16)가 이보다 작으면 무음으로 봄 (말소리는 보통 수천)
STT_MODEL = os.environ.get("PAVING_STT_MODEL", "small")
VOSK_DIR = Path.home() / "c1_logs" / "stt" / "vosk-ko"

# (키, 낱말들). 위에서부터 먼저 맞는 것. "비상정지 해제"·"일시정지" 가 "정지" 보다 먼저 와야 함
COMMANDS = [
    ("reset", ("비상정지해제", "비상해제")),
    ("estop", ("비상정지", "비상")),
    ("pause", ("일시정지", "잠깐", "잠시멈춰", "일시중지")),
    ("resume", ("재개", "계속", "다시진행", "이어서")),
    ("stop", ("정지", "멈춰", "스톱", "그만", "중지")),
    ("start", ("시작", "스타트", "시공시작")),
    ("plan", ("시공계획", "계획")),
    ("stock", ("재고측정", "재고", "적재대", "수량")),
    ("run_flat", ("평탄화만", "평탄화")),
    ("run_place", ("블록설치", "설치만", "설치")),
    ("inspect", ("단차검사", "단차", "검사")),
    ("home", ("홈", "원점", "처음자세")),
    ("gripper_open", ("그리퍼열", "집게열", "열어")),
    ("gripper_close", ("그리퍼닫", "집게닫", "닫아")),
]
LABEL = {"reset": "비상정지 해제", "estop": "비상정지", "pause": "일시정지", "resume": "재개", "stop": "정지",
         "start": "시작", "plan": "시공 계획 열기", "stock": "재고 측정", "inspect": "단차 검사", "home": "홈",
         "gripper_open": "그리퍼 열기", "gripper_close": "그리퍼 닫기", "pattern": "패턴 바꾸기",
         "run_flat": "평탄화만 실행", "run_place": "블록 설치만 실행"}
NEGATE = ("하지말고", "말고", "대신에", "대신", "아니고", "아니라")
IMMEDIATE = {"estop", "stop", "pause"}          # 멈추는 쪽은 묻지 않고 바로. 나머지는 확인 창
NUM = {"1": "1", "일": "1", "하나": "1", "한": "1", "2": "2", "이": "2", "둘": "2", "두": "2",
       "3": "3", "삼": "3", "셋": "3", "세": "3"}


def norm(text):
    return re.sub(r"[\s.,!?~·]", "", text or "")


def parse(text):
    """말 → (키, 인자 dict) 또는 (None, {}). 패턴: "위쪽 패턴 3" → ("pattern", {"area": "upper", "id": "3"}). 12-24: 패턴 2 = 1차 방식."""
    t = norm(text)
    if not t:
        return None, {}
    # 12-30 chan (2차 점검 34): "재개하지 말고 정지" → 재개, "패턴 2 말고 비상정지" → 패턴 으로 읽었음.
    #   부정한 앞부분("…말고", "…대신", "…아니고")은 버리고 뒤의 진짜 요구만 읽음
    for mark in NEGATE:
        if mark in t and t.split(mark)[-1]:
            t = t.split(mark)[-1]
    m = re.search(r"패턴(1|2|3|일|이|삼|하나|둘|셋)", t)  # 12-24: 패턴 2 (1차 방식) 다시
    if m:
        area = "lower" if ("아래" in t or "아랫" in t) else ("upper" if ("위쪽" in t or "윗" in t) else None)
        return "pattern", {"id": NUM[m.group(1)], "area": area}
    for key, words in COMMANDS:
        if any(w in t for w in words):
            return key, {}
    return None, {}


def engine_name():
    try:
        import faster_whisper  # noqa: F401
        return "faster-whisper"
    except ImportError:
        pass
    try:
        import vosk  # noqa: F401
        if VOSK_DIR.exists():
            return "vosk"
    except ImportError:
        pass
    # 12-28 chan (사용자 "stt모델도 제미나이 무료 api로", "STT 부터 반영하자"): 이 PC 엔진이 없으면 Gemini 먼저 (소리가 외부로 나감)
    from paving_hmi import gemini as G
    if G.api_key():
        return "gemini"
    # 12-23 chan: 이 PC 엔진이 없으면 수업 예시처럼 OpenAI whisper-1 (키는 tts.api_key 와 같은 .env). 소리가 외부로 나감
    from paving_hmi.tts import api_key
    if api_key():
        return "openai"
    return None


INSTALL_HINT = ("음성 인식 엔진 없음 → 이 PC에서 한 번만: pip install --user faster-whisper\n"
                "(처음 쓸 때 모델을 내려받습니다. 인터넷 없이 쓰려면 vosk 한국어 모델을 ~/c1_logs/stt/vosk-ko 에)")


class Listener:
    """녹음 + 글자 바꾸기. 결과는 콜백 (다른 스레드에서 불림 → HMI 는 타이머로 꺼내 씀)."""

    def __init__(self, on_text, on_error):
        self.on_text, self.on_error = on_text, on_error
        self.rec = False
        self.busy = False
        self._model = None
        self._stop = threading.Event()
        self._gem = None
        self.last_engine = ""          # 12-28 chan: 이번에 글자로 바꾼 엔진 (화면·로그 표시)

    def toggle(self, auto=False):
        """auto (12-28 chan): 다시 누르지 않아도 말이 끝나면 멈춤. 말이 없으면 on_text('')."""
        if self.rec:
            self._stop.set()
            return False
        if self.busy:
            return False
        eng = engine_name()
        if eng is None:
            self.on_error(INSTALL_HINT)
            return False
        self._stop.clear()
        self.rec = self.busy = True
        threading.Thread(target=self._run, args=(eng, auto), daemon=True).start()
        return True

    def _run(self, eng, auto=False):
        try:
            import numpy as np
            import sounddevice as sd
            chunks = []
            with sd.InputStream(samplerate=RATE, channels=1, dtype="int16") as st:
                n, spoke, quiet = 0, False, 0.0
                while not self._stop.is_set() and n < (AUTO_MAX_SEC if auto else MAX_SEC) * RATE:
                    buf, _ = st.read(RATE // 10)
                    chunks.append(buf.copy())
                    n += len(buf)
                    if auto:
                        loud = int(np.abs(buf.astype(np.int32)).max()) >= SPEECH_PEAK
                        spoke = spoke or loud
                        quiet = 0.0 if loud else quiet + 0.1
                        if (spoke and quiet >= END_QUIET_S) or (not spoke and n >= NO_SPEECH_S * RATE):
                            break
            self.rec = False
            audio = np.concatenate(chunks)[:, 0] if chunks else np.zeros(0, np.int16)
            if len(audio) < RATE * 0.3:
                self.on_error("너무 짧습니다. 버튼을 누르고 말한 뒤 다시 누르세요")
                return
            # 12-24 chan: 무음이면 인식에 안 보냄. whisper 가 무음에 힌트 문장("양쪽 ... 적용 취소")을 지어내
            #   시공 계획 창이 바뀌고 닫혔음 (모의 HMI 17:55, 마이크 입력 0)
            peak = int(np.abs(audio.astype(np.int32)).max()) if len(audio) else 0
            if auto and SILENT_PEAK <= peak < SPEECH_PEAK:   # 마이크는 되는데 말이 없었음
                self.on_text("")
                return
            if peak < SILENT_PEAK:
                self.on_error(f"마이크 소리가 안 들어옵니다 (최대 {peak}). 마이크 연결·음소거를 확인하세요")
                return
            self.on_text(self._transcribe(eng, audio))
        except Exception as e:          # 마이크 없음·엔진 오류 → 화면에 알림
            self.on_error(f"음성 인식 실패: {e}")
        finally:
            self.rec = self.busy = False

    def _transcribe(self, eng, audio):
        if eng == "gemini":                  # 12-28 chan: 실패하면 OpenAI 키가 있을 때 whisper-1 로
            from paving_hmi import gemini as G
            try:
                if self._gem is None:
                    self._gem = G.Gemini(G.api_key())
                self.last_engine = f"gemini ({G.FAST})"
                return G.transcribe(self._gem, audio, RATE)
            except Exception as e:       # noqa: BLE001
                from paving_hmi.tts import api_key
                if not api_key():
                    raise RuntimeError(f"Gemini 실패: {G.mask(e)[:120]}") from None
                eng = "openai"
        self.last_engine = eng
        if eng == "openai":
            import io
            import wave
            from openai import OpenAI
            from paving_hmi.tts import api_key
            buf = io.BytesIO()
            with wave.open(buf, "wb") as w:
                w.setnchannels(1); w.setsampwidth(2); w.setframerate(RATE); w.writeframes(audio.tobytes())
            buf.name = "voice.wav"
            buf.seek(0)
            return OpenAI(api_key=api_key(), timeout=20).audio.transcriptions.create(
                model="whisper-1", file=buf, language="ko",
                prompt="시공 계획 양쪽 위쪽 아래쪽 패턴 정밀 고속 평탄화 단차 적용 취소").text.strip()
        if eng == "faster-whisper":
            from faster_whisper import WhisperModel
            if self._model is None:
                self._model = WhisperModel(STT_MODEL, device="cpu", compute_type="int8")
            segs, _ = self._model.transcribe(audio.astype("float32") / 32768.0, language="ko", beam_size=1,
                                             vad_filter=True,
                                             initial_prompt="시작 정지 일시정지 재개 비상정지 시공 계획 패턴 재고 측정 단차 검사 홈")
            return "".join(s.text for s in segs).strip()
        import json
        import vosk
        if self._model is None:
            self._model = vosk.Model(str(VOSK_DIR))
        r = vosk.KaldiRecognizer(self._model, RATE)
        r.AcceptWaveform(audio.tobytes())
        return json.loads(r.FinalResult()).get("text", "")
