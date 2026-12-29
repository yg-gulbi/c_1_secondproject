"""H-5 공정별 완료 작업과 결과 음성 안내 (TTS). 12-23 chan

12-24 chan: 엔진을 edge-tts 로 바꿈 (사용자 "다른 방식 쓰자"). OpenAI TTS 는 이 키의 프로젝트에 모델 권한이 없어 403.
  edge  (기본) 마이크로소프트 Edge 음성, 키 없음. 문장을 인터넷으로 보냄. 한국어 목소리 ko-KR-SunHiNeural
        설치: python3 -m venv ~/.venvs/edge-tts && ~/.venvs/edge-tts/bin/pip install edge-tts  (시스템 파이썬은 안 건드림)
        mp3 를 받아 ffmpeg 로 wav 로 바꿔 캐시에 둠
  openai  예전 방식 (PAVING_TTS_ENGINE=openai, 모델 권한이 열리면). 키: OPENAI_API_KEY → .env
같은 문장은 ~/c1_logs/tts/cache 에 두고 다시 씀 (인터넷이 끊겨도 들어본 문장은 나옴). 재생은 aplay.
안내 기록: ~/c1_logs/tts/announce.jsonl {"t", "text", "played", "why"}  (노션 H-5 전달 결과: 문장, 재생 여부, 시각)
"""
import hashlib
import json
import os
import queue
import re
import subprocess
import threading
import time
from pathlib import Path

LOG_DIR = Path.home() / "c1_logs" / "tts"
ENGINE = os.environ.get("PAVING_TTS_ENGINE", "edge")         # 12-24 chan: edge | openai
MODEL = os.environ.get("PAVING_TTS_MODEL", "gpt-4o-mini-tts")  # openai 일 때만
VOICE = os.environ.get("PAVING_TTS_VOICE", "ko-KR-SunHiNeural" if ENGINE == "edge" else "alloy")
EDGE_BIN = os.environ.get("PAVING_EDGE_TTS", str(Path.home() / ".venvs" / "edge-tts" / "bin" / "edge-tts"))


def edge_bin():
    """edge-tts 실행 파일 (venv → PATH). 없으면 None."""
    import shutil
    if os.path.exists(EDGE_BIN):
        return EDGE_BIN
    return shutil.which("edge-tts")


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

    def __init__(self, on_error=None, on_record=None):
        self.key = api_key()
        self.edge = edge_bin()
        # 12-24 chan: 쓸 수 있는지 (edge: 실행 파일, openai: 키). hmi_main 체크박스가 이걸 봄
        self.ready = (self.edge is not None) if ENGINE == "edge" else (self.key is not None)
        self.why_off = "" if self.ready else ("edge-tts 없음 (~/.venvs/edge-tts)" if ENGINE == "edge" else "OPENAI_API_KEY 없음")
        self.enabled = self.ready
        self.on_error = on_error or (lambda m: None)
        self.on_record = on_record or (lambda text, played, why: None)   # 12-28 chan: DB 기록 (HMI 가 토픽으로 보냄)
        self.q = queue.Queue(maxsize=8)
        self.proc, self.lock = None, threading.Lock()     # 12-28 chan: 지금 재생 중인 aplay (급한 안내가 끊음)
        self.cut = False
        self.urgent_n = 0                                  # 12-29 chan (버그 29): 급한 안내가 온 횟수 (소리 파일 만드는 중인 문장도 버림)
        (LOG_DIR / "cache").mkdir(parents=True, exist_ok=True)
        threading.Thread(target=self._run, daemon=True).start()

    def say(self, text, urgent=False, then=None):
        """then (12-28 chan, 대화 버튼): 다 말한 뒤 (못 말했어도) 뒤 스레드에서 부름 → HMI 가 듣기 시작.
        urgent (12-28 chan, CCTV 접근 안내): 쌓인 안내를 버리고 말하던 것도 끊고 바로. 예전엔 앞 안내가 다 끝난 뒤라 10초 늦었음."""
        if not text:
            if then:
                then()
            return
        if urgent:
            while True:
                try:
                    t, cb = self.q.get_nowait()
                    self._record(t, False, "급한 안내로 건너뜀")
                    if cb:
                        cb()
                except queue.Empty:
                    break
            with self.lock:
                self.urgent_n += 1
                if self.proc is not None and self.proc.poll() is None:
                    self.cut = True
                    self.proc.terminate()
        try:
            self.q.put_nowait((text, then))
        except queue.Full:                       # 밀리면 버림 (안내가 공정을 막으면 안 됨)
            self._record(text, False, "밀림")
            if then:
                then()

    def warm(self, text):
        """12-28 chan: 급한 문장의 소리 파일을 미리 만들어 둠 (처음 말할 때 인터넷 지연 없게). 실패해도 그냥 넘어감."""
        if self.ready:
            threading.Thread(target=lambda: self._try_wav(text), daemon=True).start()

    def _try_wav(self, text):
        try:
            self._wav(text)
        except Exception:                        # noqa: BLE001
            pass

    def _record(self, text, played, why=""):
        with open(LOG_DIR / "announce.jsonl", "a") as f:
            f.write(json.dumps({"t": time.strftime("%Y-%m-%d %H:%M:%S"), "text": text,
                                "played": played, "why": why}, ensure_ascii=False) + "\n")
        try:
            self.on_record(text, played, why)
        except Exception:                        # noqa: BLE001  기록 실패가 안내를 막으면 안 됨
            pass

    def _wav(self, text):
        p = LOG_DIR / "cache" / (hashlib.sha1(f"{ENGINE}|{MODEL if ENGINE == 'openai' else ''}|{VOICE}|{text}".encode()).hexdigest()[:16] + ".wav")
        if p.exists():
            return p
        if ENGINE == "edge":                     # 12-24 chan: edge-tts → mp3 → ffmpeg → wav
            mp3 = p.with_suffix(".mp3")
            subprocess.run([self.edge, "--voice", VOICE, "--text", text, "--write-media", str(mp3)],
                           timeout=30, check=True, capture_output=True)
            subprocess.run(["ffmpeg", "-loglevel", "error", "-y", "-i", str(mp3), "-ar", "24000", "-ac", "1", str(p)],
                           timeout=30, check=True, capture_output=True)
            mp3.unlink(missing_ok=True)
            return p
        from openai import OpenAI
        kw = dict(model=MODEL, voice=VOICE, input=text, response_format="wav")
        if MODEL.startswith("gpt-4o"):           # 12-24 chan: instructions 는 gpt-4o 계열만 받음 (tts-1·tts-1-hd 는 넣으면 실패)
            kw["instructions"] = "한국어로 또박또박, 현장 안내 방송처럼 차분하게."
        r = OpenAI(api_key=self.key, timeout=20).audio.speech.create(**kw)
        p.write_bytes(r.content)
        return p

    def _run(self):
        while True:
            text, then = self.q.get()
            try:
                self._play(text)
            finally:
                if then:
                    try:
                        then()
                    except Exception:            # noqa: BLE001
                        pass

    def _play(self, text):
        if not self.enabled:
            self._record(text, False, "꺼짐" if self.ready else self.why_off)
            return
        try:
            n0 = self.urgent_n
            wav = str(self._wav(text))
            with self.lock:
                if self.urgent_n != n0:          # 12-29 chan (버그 29): 만드는 사이 급한 안내가 옴 → 이 문장은 버리고 급한 것 먼저
                    self.proc = None
                    self._record(text, False, "급한 안내가 끊음")
                    return
                self.cut = False
                self.proc = subprocess.Popen(["aplay", "-q", wav], stderr=subprocess.PIPE)
            _, err = self.proc.communicate(timeout=60)
            rc = self.proc.returncode
            if self.cut:                     # 급한 안내가 끊음 (aplay 는 이때 1 또는 -15 로 끝남)
                self._record(text, False, "급한 안내가 끊음")
                return
            if rc != 0:
                raise subprocess.CalledProcessError(rc, "aplay", stderr=err)
            self._record(text, True)
        except Exception as e:               # noqa: BLE001  네트워크·키·스피커 무엇이든 안내만 실패
            why = re.sub(r"proj_[A-Za-z0-9]+", "proj_***", f"{type(e).__name__}: {e}")   # 12-24 chan: 프로젝트 ID 가림
            self._record(text, False, why[:200])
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


STAGE_OBJ = ["적재대 확인을", "바닥 평탄화를", "블록 설치를", "단차 검사를"]   # 12-28 chan: 조사 붙인 공정 이름


def stage_start_text(i, again=False):
    """12-28 chan (사용자 "시작 정지도 넣어"): 공정 i 가 시작될 때. 알람 뒤 다시 시작이면 again."""
    return f"{STAGE_OBJ[i]} {'다시 ' if again else ''}시작합니다."


def state_text(state, prev):
    """12-28 chan: 작업 상태가 바뀔 때 (정지·일시정지·재개·비상정지). 말할 것 없으면 None."""
    if state == "PAUSED":
        return "일시정지했습니다."
    if state == "RUNNING" and prev == "PAUSED":
        return "작업을 다시 진행합니다."
    if state == "STOPPED":
        return "작업을 정지했습니다."
    if state == "ESTOP":
        return "비상정지되었습니다. 주변을 확인해 주세요."
    return None
