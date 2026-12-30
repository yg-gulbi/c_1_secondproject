"""블록 설치 남은 시간 (ETA) 계산 (12-24 chan, ~/Desktop/ETA_DISCUSSION.md 결론 — Claude·Codex 합의안).

구조: 단계 분해(집기 → 내려놓기 → 누르기) + 단계별 2계수 RLS + 몬테카를로 예측 구간.
  초기 예측: paving_task.eta_sim 이 실제 설치 순서 코드를 시간만 세며 돌린 값 (sim, 칸·단계별 초).
  보정: 단계마다 실제 = θ0 + θ1 × sim 을 RLS(망각 λ=0.98)로 갱신. 처음엔 θ=(0, 1) → 시뮬 값 그대로.
       sim 에 이동 거리·속도%가 이미 들어 있으므로 속도를 바꿔도 같은 식 그대로 (Codex 의 Δq 대신).
  학습 제외: 일시정지·알람·정지·속도 변경이 낀 단계, 실행이 끊긴 단계.
  현재 단계: 남은 = max(예측 − 경과, 예측의 10 %, 1 s) → 예상보다 오래 걸려도 0 에 멈추지 않음.
  예측 구간: 몬테카를로 1000회 — 계수 불확실성(실행 전체에 공통, 칸끼리 상관) + 단계별 잔차 + 재시도(확률·지연)
           → P5~P95. 학습 단계 < 3 이면 '보정 전'.
  정지·알람 중: 남은 작업 시간은 그대로, 끝 시각은 None(미정).
ROS·Qt 없이 순수 계산 (시험: test/test_eta.py). 시각은 호출하는 쪽이 넘김 (time.monotonic()).
"""
import json
import os
import time

import numpy as np

PHASES = ("집기", "내려놓기", "누르기")
LAMBDA = 0.98
MIN_LEARN = 3                   # 이만큼 배운 단계가 있어야 '보정됨'
P_RETRY0, RETRY_DELAY = 0.05, 20.0      # 칸당 재시도 사전 확률, 재시도 한 번 평균 로봇 시간 [s]
MODEL_PATH = os.path.expanduser("~/c1_logs/eta/model.json")
CELL_DONE = 2


class RLS2:
    """y = θ0 + θ1·x, 망각 계수 λ. 잔차 분산도 같이 (상대 잔차의 지수 평균)."""
    # P 는 (계수 공분산 / 잔차 분산). 잔차 분산 = rel_var·xbar². 처음: θ0 ±2 s, θ1 ±0.3 (시뮬이 30 % 틀릴 수 있음)
    def __init__(self, theta=(0.0, 1.0), P=(0.3, 0.006), rel_var=0.25 ** 2, n=0, xbar=15.0):
        self.th = np.array(theta, float)
        self.P = np.diag(P).astype(float) if np.ndim(P) == 1 else np.array(P, float)
        self.rel_var, self.n, self.xbar = rel_var, n, xbar

    def cov(self):
        return self.P * self.rel_var * self.xbar ** 2

    def predict(self, x):
        return float(self.th[0] + self.th[1] * x)

    def update(self, x, y, lam=LAMBDA):
        if x <= 0:
            return
        r = (y - self.predict(x)) / max(x, 1.0)
        a = 0.3 if self.n < 5 else 0.1
        self.xbar = (1 - a) * self.xbar + a * x
        self.rel_var = (1 - a) * self.rel_var + a * r * r
        phi = np.array([1.0, x])
        k = self.P @ phi / (lam + phi @ self.P @ phi)
        self.th = self.th + k * (y - self.th @ phi)
        self.P = (self.P - np.outer(k, phi @ self.P)) / lam
        self.n += 1

    def to_dict(self):
        return {"theta": self.th.tolist(), "P": self.P.tolist(), "rel_var": self.rel_var, "n": self.n, "xbar": self.xbar}


class Eta:
    def __init__(self, models=None, seed=0):
        self.models = models or {p: RLS2() for p in PHASES}
        self.sim, self.seed = None, seed
        self.reset_run()

    # ---- 저장 (실기 실행만 — 모의 값으로 다음 실기 초기값을 망치지 않게)
    @classmethod
    def load(cls, path=MODEL_PATH):
        try:
            with open(path) as f:
                d = json.load(f)
            return cls({p: RLS2(d[p]["theta"], d[p]["P"], d[p]["rel_var"], min(d[p]["n"], 10), d[p].get("xbar", 15.0)) for p in PHASES})
        except (OSError, ValueError, KeyError, TypeError):
            return cls()

    def save(self, path=MODEL_PATH):
        try:
            os.makedirs(os.path.dirname(path), exist_ok=True)
            with open(path, "w") as f:
                json.dump({p: m.to_dict() for p, m in self.models.items()}, f, ensure_ascii=False, indent=1)
            return True
        except OSError:
            return False

    # ---- 실행
    def reset_run(self):
        self.seg = None                 # [칸, 단계, 시작 시각, 멈춘 시간, 깨끗한지]
        self.learned, self.errs = 0, []
        self.cell_pred = {}             # 칸 → 그 칸 집기 시작 때 예측한 칸 전체 시간
        self.cell_t0 = {}
        self.done_cells = set()
        self.last_t, self.paused_since = None, None
        self.retries, self.cells_seen = 0, 0
        self.shown = None
        self.first_total, self.t_start, self.run_paused, self._dt = None, None, 0.0, 0.0
        self.start_wall = None          # 12-24 chan: 설치 시작 벽시계 시각 (HMI 맨 위 "시작 HH:MM")
        self._band_t, self._band, self._band_mean = None, (0.0, 0.0), 0.0

    def set_sim(self, sim):
        """eta_sim.simulate 결과. 같은 계획에서 속도만 바뀌면 진행 상태는 유지."""
        new_plan = self.sim is None or [b["cell"] for b in self.sim["blocks"]] != [b["cell"] for b in sim["blocks"]] \
            or [b["dir"] for b in self.sim["blocks"]] != [b["dir"] for b in sim["blocks"]]
        self.sim = sim
        self.by_cell = {b["cell"]: b for b in sim["blocks"]}
        if new_plan:
            self.reset_run()
        elif self.seg:
            self.seg[4] = False         # 속도가 바뀐 단계는 학습에서 뺌

    def pred(self, cell, phase):
        b = self.by_cell.get(cell)
        return max(0.0, self.models[phase].predict(b[phase])) if b else 0.0

    def _close(self, t, learn=True):
        if not self.seg:
            return
        cell, phase, t0, paused, clean = self.seg
        actual = t - t0 - paused
        b = self.by_cell.get(cell)
        if learn and clean and b and actual > 0.2 and b[phase] > 0:
            self.models[phase].update(b[phase], actual)
            self.learned += 1
        self.seg = None

    def update(self, s, t=None):
        """작업 노드 상태 s (dict) → 표시용 dict. s 가 None 이면 연결 없음."""
        t = time.monotonic() if t is None else t
        if not self.sim or not s:
            return None
        state, pl = s.get("state"), s.get("place") or {}
        cells = pl.get("cells") or []
        cur, phase = pl.get("current", -1), pl.get("phase") or ""
        running = state == "RUNNING" and not s.get("alarm") and s.get("stage") == 2
        if state == "RUNNING" and self.start_wall is None:
            # 12-30 사용자 "왜 평탄화 할때 예상 시간 시작 전으로 뜨냐": 시작 시각을 ③ 설치 첫 단계에서야 잡아 ①·② 동안 "시작 전" 이었음
            #   → [시작] 뒤 운전 중이 처음 보일 때 (어느 공정이든). 설치 시간 재기(t_start)는 그대로 ③ 부터
            self.start_wall = time.time()
        dt = 0.0 if self.last_t is None else max(0.0, t - self.last_t)
        self.last_t, self._dt = t, dt
        if not running and self.t_start is not None:
            self.run_paused += dt
            if self.seg:
                self.seg[3] += dt
                self.seg[4] = False     # 멈춤·알람이 낀 단계는 학습 안 함
        if s.get("alarm") and (s["alarm"].get("code") in ("GRIP_FAIL", "INSERT_FAIL")):
            key = s["alarm"].get("id")
            if key != getattr(self, "_last_alarm", None):
                self._last_alarm, self.retries = key, self.retries + 1
        # 끝난 칸: 칸 전체 예측 오차 (MAE)
        for i, c in enumerate(cells):
            if c == CELL_DONE and i not in self.done_cells:
                self.done_cells.add(i)
                if i in self.cell_pred and i in self.cell_t0:
                    self.errs.append(abs((t - self.cell_t0[i][0] - (self.run_paused - self.cell_t0[i][1])) - self.cell_pred[i]))
        # 단계 바뀜
        if running and phase in PHASES and cur in self.by_cell:
            if self.t_start is None:
                self.t_start = t
                self.start_wall = self.start_wall or time.time()
            if not self.seg or self.seg[0] != cur or self.seg[1] != phase:
                self._close(t)
                self.seg = [cur, phase, t, 0.0, True]
                if phase == "집기" and cur not in self.cell_pred:
                    self.cells_seen += 1
                    self.cell_pred[cur] = sum(self.pred(cur, p) for p in PHASES)
                    self.cell_t0[cur] = (t, self.run_paused)
        elif state in ("DONE", "STOPPED", "IDLE", "READY") and self.seg:
            self._close(t, learn=state == "DONE")
        return self._estimate(s, cells, t, running)

    def remaining_parts(self, cells, t):
        """남은 단계 목록 [(단계, 시뮬 초, 지금 단계면 경과 초)]."""
        parts = []
        cur = self.seg[0] if self.seg else None
        for b in self.sim["blocks"]:
            c = b["cell"]
            if c < len(cells) and cells[c] == CELL_DONE:
                continue
            if c == cur:
                i = PHASES.index(self.seg[1])
                el = t - self.seg[2] - self.seg[3]
                parts.append((self.seg[1], b[self.seg[1]], el))
                parts += [(p, b[p], 0.0) for p in PHASES[i + 1:]]
            else:
                parts += [(p, b[p], 0.0) for p in PHASES]
        return parts

    def _estimate(self, s, cells, t, running):
        state = s.get("state")
        if state == "DONE" or (cells and all(c == CELL_DONE for c in cells)):
            took = None if self.t_start is None else t - self.t_start - self.run_paused
            return {"mode": "done", "remain": 0.0, "lo": 0.0, "hi": 0.0, "end": None, "took": took,
                    "first": self.first_total, "mae": self.mae(), "learned": self.learned, "start": self.start_wall}
        parts = self.remaining_parts(cells, t)
        base = self.sim["finish"] + (self.sim["prep"] if self.t_start is None else 0.0)
        mean = base
        for ph, x, el in parts:
            p = max(0.0, self.models[ph].predict(x))
            mean += max(p - el, 0.1 * p, 1.0) if el else p
        # 구간은 1초에 한 번만 다시 계산 (몬테카를로가 가장 무거움). 사이에는 줄어든 만큼만 옮김
        if self._band_t is None or t - self._band_t >= 1.0 or not running:
            self._band, self._band_mean, self._band_t = self.band(parts, base), mean, t
        lo, hi = (v + mean - self._band_mean for v in self._band)
        if self.first_total is None and running:
            self.first_total = mean
        # 표시 값: 1초에 실제 시간만큼 줄고, 새 예측과 차이가 크면 20 %씩 따라감 (숫자 튐 방지)
        nxt = None if self.shown is None else self.shown - self._dt
        if nxt is None or not running or self._dt > 2 or abs(mean - nxt) > max(30.0, 0.3 * mean):
            self.shown = mean                   # 처음·멈춤·상태가 오래 안 옴·차이가 너무 큼 → 바로 맞춤
        else:
            self.shown = nxt if abs(mean - nxt) < 5 else nxt + 0.2 * (mean - nxt)
        self.shown = max(self.shown, 0.0)
        mode = "paused" if (self.t_start is not None and not running) else \
            "sim" if self.learned == 0 else "learning" if self.learned < MIN_LEARN else "ok"
        return {"mode": mode, "remain": self.shown, "lo": lo, "hi": hi,
                "end": None if mode == "paused" else time.time() + self.shown,
                "mae": self.mae(), "learned": self.learned, "first": self.first_total, "start": self.start_wall}

    def band(self, parts, base, n=1000):
        """몬테카를로 P5, P95."""
        if not parts:
            return base, base
        rng = np.random.default_rng(self.seed)
        tot = np.full(n, base)
        for ph in PHASES:
            sel = [(x, el) for p, x, el in parts if p == ph]
            if not sel:
                continue
            m = self.models[ph]
            x = np.array([a for a, _ in sel])
            el = np.array([e for _, e in sel])
            try:
                th = rng.multivariate_normal(m.th, m.cov(), n, check_valid="ignore")
            except np.linalg.LinAlgError:
                th = np.tile(m.th, (n, 1))
            pred = np.maximum(th[:, :1] + th[:, 1:] * x[None, :], 0.0)                 # 계수: 실행 전체 공통
            pred *= np.maximum(1 + rng.normal(0, np.sqrt(m.rel_var), pred.shape), 0.2)  # 단계마다 잔차
            pred = np.where(el[None, :] > 0, np.maximum(pred - el[None, :], 0.1 * pred), pred)
            tot += pred.sum(1)
        cells_left = sum(1 for p, _, _ in parts if p == "누르기")
        p_retry = (self.retries + P_RETRY0 * 20) / (self.cells_seen + 20)
        k = rng.binomial(cells_left, p_retry, n)
        tot += np.where(k > 0, rng.gamma(np.maximum(k, 1), RETRY_DELAY), 0.0)     # 지수 k개 합 = 감마
        return float(np.percentile(tot, 5)), float(np.percentile(tot, 95))

    def mae(self):
        return float(np.mean(self.errs)) if self.errs else None


# ---- ④ 단차 검사 시간 (12-28 chan, 사용자 "eta 도 포함해라": ④ 가 작업 노드에 붙어 [시작] 뒤 HMI 가 이어서 요청)
INSP_PATH = os.path.expanduser("~/c1_logs/eta/inspect.json")
INSP_DEFAULT = 60.0             # 인도 하나 검사 [s] 처음 값: 위로 → 홈 → 인도 위 → 깊이 촬영·판정 → 홈 (실기 재면 바뀜)


class InspEta:
    """인도 하나 검사 시간. 실제 걸린 시간의 지수 평균 (처음 3번은 0.5, 그 뒤 0.3). 멈춤·알람이 낀 검사는 안 배움."""
    def __init__(self, sec=INSP_DEFAULT, n=0):
        self.sec, self.n = float(sec), int(n)

    @classmethod
    def load(cls, path=INSP_PATH):
        try:
            with open(path) as f:
                d = json.load(f)
            return cls(float(d["sec"]), min(int(d["n"]), 10))
        except (OSError, ValueError, KeyError, TypeError):
            return cls()

    def save(self, path=INSP_PATH):
        try:
            os.makedirs(os.path.dirname(path), exist_ok=True)
            with open(path, "w") as f:
                json.dump({"sec": self.sec, "n": self.n}, f)
            return True
        except OSError:
            return False

    def learn(self, sec):
        if not 5.0 < sec < 1800.0:          # 너무 짧음(바로 실패)·너무 김(작업자 대기) 은 빼고
            return False
        a = 0.5 if self.n < 3 else 0.3
        self.sec = (1 - a) * self.sec + a * sec if self.n else sec
        self.n += 1
        return True

    def remain(self, areas, elapsed=0.0):
        """남은 인도 수 areas (지금 하는 것 포함), 지금 것 경과 elapsed → 남은 초. 오래 걸려도 0 에 멈추지 않음."""
        if areas <= 0:
            return 0.0
        return max(self.sec - elapsed, 0.1 * self.sec, 1.0) + self.sec * (areas - 1)


FLAT_PATH = os.path.expanduser("~/c1_logs/eta/flatten.json")


class FlatEta:
    """12-29 chan (H-7, 사용자 "평탄화 통합"): ② 평탄화(v2) 인도 하나 시간 = 준비(집기·찍기·반납) + 쓸기 한 번 시간 × 쓸 횟수.
    쓸 횟수 = min(계획 한도, 지금까지 평균 쓴 횟수). 쓸기 한 번 시간·평균 횟수는 실기에서 지수 평균으로 배움 (멈춤·알람 낀 것 빼고)."""
    BASE = 90.0                         # [s] 인도 하나의 준비 (스크래퍼 집기·처음 찍기·반납), 고정
    STROKE = 45.0                       # [s] 쓸기 한 번 + 다시 찍기 처음 값
    STROKES = 6.0                       # 합격까지 평균 쓸 횟수 처음 값

    def __init__(self, stroke=STROKE, strokes=STROKES, n=0):
        self.stroke, self.strokes, self.n = float(stroke), float(strokes), int(n)

    @classmethod
    def load(cls, path=FLAT_PATH):
        try:
            with open(path) as f:
                d = json.load(f)
            return cls(float(d["stroke"]), float(d["strokes"]), min(int(d["n"]), 10))
        except (OSError, ValueError, KeyError, TypeError):
            return cls()

    def save(self, path=FLAT_PATH):
        try:
            os.makedirs(os.path.dirname(path), exist_ok=True)
            with open(path, "w") as f:
                json.dump({"stroke": self.stroke, "strokes": self.strokes, "n": self.n}, f)
            return True
        except OSError:
            return False

    def learn(self, sec, strokes):
        """인도 하나에 실제 걸린 sec, 쓴 횟수 strokes."""
        if strokes <= 0 or not 30.0 < sec < 7200.0:
            return False
        a = 0.5 if self.n < 3 else 0.3
        one = max(5.0, (sec - self.BASE) / strokes)
        self.stroke = (1 - a) * self.stroke + a * one if self.n else one
        self.strokes = (1 - a) * self.strokes + a * strokes if self.n else float(strokes)
        self.n += 1
        return True

    def area(self, limit, done=0):
        """인도 하나에서 앞으로 걸릴 초 (이미 쓴 done 번 빼고)."""
        want = min(float(limit or 10), max(self.strokes, done + 1.0))
        return (self.BASE if done == 0 else 0.0) + self.stroke * max(want - done, 0.5)


def with_flat(r, sec):
    """설치 예측 r 에 ② 남은 시간을 더함 (설치가 끝났으면 그대로). 표시용 새 dict."""
    if not r or sec <= 0 or r["mode"] in ("done", "inspect"):
        return r
    r = dict(r)
    r.update(remain=r["remain"] + sec, lo=r["lo"] + 0.7 * sec, hi=r["hi"] + 1.8 * sec,
             end=None if r.get("end") is None else r["end"] + sec)
    r["flat"] = sec
    return r


def with_inspect(r, sec, now_measuring=False):
    """설치 예측 r 에 ④ 시간을 더함 (설치가 끝나 있으면 ④ 만). 표시용 새 dict."""
    if not r or sec <= 0:
        return r
    r = dict(r)
    if r["mode"] == "done":
        r.update(mode="inspect", remain=sec, lo=0.7 * sec, hi=1.5 * sec, end=time.time() + sec,
                 place_took=r.get("took"), measuring=now_measuring)
    else:
        r.update(remain=r["remain"] + sec, lo=r["lo"] + 0.7 * sec, hi=r["hi"] + 1.5 * sec,
                 end=None if r.get("end") is None else r["end"] + sec)
    r["insp"] = sec
    return r


def fmt(sec):
    # 12-24 chan (사용자 "남은 2분 00초 이런 것도 실시간으로"): 1분 넘으면 10초 단위로 반올림하던 것을 1초 단위로
    if sec is None:
        return "-"
    sec = int(round(sec))
    return f"{sec // 60}분 {sec % 60:02d}초" if sec >= 60 else f"{sec}초"


def text(r):
    """HMI 한 줄."""
    if not r:
        return "남은 시간: -"
    if r["mode"] == "inspect":                  # 12-28 chan: 설치 끝, ④ 남음
        took = f"설치 실제 {fmt(r['place_took'])} · " if r.get("place_took") else ""
        what = "④ 단차 검사 중" if r.get("measuring") else "④ 단차 검사 대기"
        return f"{took}{what} · 남은 약 {fmt(r['remain'])} · 끝 {time.strftime('%H:%M', time.localtime(r['end']))}"
    if r["mode"] == "done":
        took = f"실제 {fmt(r['took'])}" if r.get("took") else "끝"
        first = f" · 처음 예측 {fmt(r['first'])}" if r.get("first") else ""
        mae = f" · 칸 오차 MAE {r['mae']:.1f}초" if r.get("mae") is not None else ""
        return f"설치 끝 · {took}{first}{mae}"
    end = time.strftime("%H:%M", time.localtime(r["end"])) if r.get("end") else "미정"
    tag = {"sim": "시뮬 기준 · 보정 전", "learning": f"보정 중 {r['learned']}/{MIN_LEARN}",
           "ok": "실측 보정", "paused": "멈춤"}[r["mode"]]
    mae = f" · MAE {r['mae']:.1f}초" if r.get("mae") is not None else ""
    insp = f" · ④ {fmt(r['insp'])} 포함" if r.get("insp") else ""      # 12-28 chan
    insp = (f" · ② {fmt(r['flat'])}" + ("" if r.get("insp") else " 포함") if r.get("flat") else "") + insp   # 12-29 chan
    return f"남은 약 {fmt(r['remain'])}{insp} · 끝 {end} · 90% {fmt(r['lo'])}~{fmt(r['hi'])} ({tag}{mae})"


def top_text(r, now=None):
    """12-24 chan (사용자 "시작 시간 띄우고 예상 종료 시간 같이, 남은 시간은 실시간"): HMI 맨 위 한 줄.
    시작 전: 예상 소요 + 지금 시작하면 끝나는 시각. 멈춤: 남은 시간은 그대로, 끝 시각은 지금 + 남은 시간 (밀려남)."""
    if not r:
        return ""
    now = time.time() if now is None else now
    hm = lambda x: time.strftime("%H:%M", time.localtime(x))      # noqa: E731
    if r["mode"] == "inspect":                  # 12-28 chan: 설치 끝, ④ 남음
        return f"설치 끝 · ④ 단차 검사 남은 {fmt(r['remain'])} · 종료 예정 {hm(r['end'])}"
    if r["mode"] == "done":
        took = f" · 걸린 시간 {fmt(r['took'])}" if r.get("took") else ""
        return f"설치 끝{took}"
    end = r.get("end") or now + r["remain"]
    if not r.get("start"):
        return f"시작 전 · 예상 시간 {fmt(r['remain'])} · 지금 시작하면 {hm(end)} 종료"
    tail = " (멈춤)" if r["mode"] == "paused" else ""
    return f"시작 {hm(r['start'])} · 남은 시간 {fmt(r['remain'])} · 종료 예정 {hm(end)}{tail}"
