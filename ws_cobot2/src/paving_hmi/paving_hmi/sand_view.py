"""② 평탄화 자갈 단면 애니메이션 (2026-12-14, 사용자: "단면도를 보여주고 거기에 모래를 실제로 그린 다음
로직에 따라서 나누고 움직이게").

인도를 옆에서 자른 단면: 가로 = 로봇 X (왼쪽 로봇 쪽 벽 354.6 · 오른쪽 먼 쪽 벽 659.4), 세로 = z mm (과장).
  - 바닥(레고 스터드 윗면 floor_z)·양 끝 벽, 그 위 자갈을 1 mm 칸 높이(sweep_model.grid)로 채워 그림.
  - 계획이 오면 기준 높이 T 로 나눔: T 보다 높은 곳 = 남는 곳(주황), T 보다 낮은 곳 = 모자란 곳(파랑 빗금, 채울 자리).
  - 쓰는 중: 평탄화 v2 와 같은 모델(flat_model.sweep_model.simulate, upto=(k, x))로 k 번째 쓸기를 날 x 까지 적용
    → 날 앞에 실린 더미, 깎인 곳, 메워진 곳이 실제 계획 로직대로 움직임.
  - 날 위치: 가상(task_sim) = flat_plan 의 sweep_k·sweep_x / 실기 = 로봇 TCP(FLAT PLATE) x·z 를 따라감.
  - 다시 잰 값(after)이 오면 초록 점으로 겹쳐 그림 (모델 예상과 비교).
데이터: /paving/flat_surface (점마다), /paving/flat_plan (계획·상태). 모양은 protocol.py 주석.
모델은 실측 검증 전 (원본 주석 E17·E19·E20) → 화면 제목에 "모델 예상"으로 표시.
"""

import re
import math

import numpy as np

from PyQt5.QtCore import QPointF, QRectF, Qt, QTimer
from PyQt5.QtGui import QBrush, QColor, QFont, QFontMetrics, QPainter, QPainterPath, QPen, QPolygonF, QVector3D
from PyQt5.QtWidgets import QWidget

from paving_hmi import protocol as P
from paving_hmi import flat_model as FM
from paving_hmi.flat_model import PARAMS
from paving_hmi.flat_model.sweep_model import WALL_X, grid, load_cap, simulate

FONT = "NanumSquare"
C_SAND, C_SAND_D = QColor("#d9c49a"), QColor("#b89f6e")
C_SUR = QColor(230, 126, 34, 150)        # 남는 곳
C_DEF = QColor(41, 128, 185, 110)        # 모자란 곳
C_PILE = QColor("#c8a45c")
STATE = {"planned": "계획 완료", "rejected": "계획 거부 → 쓸지 않고 반납", "sweeping": "쓰는 중",
         "swept": "쓸기 끝 → 다시 재는 중", "sweep_failed": "쓸기 실패", "done": "평탄화 끝"}


def _full(sw):
    """인도 거의 전체를 지나는 쓸기 = 마무리(전체) 쓸기."""
    return str(sw.get("label", "")).startswith("finish") or abs(sw["x1"] - sw["x0"]) > 0.7 * (WALL_X[1] - WALL_X[0])


Z_EX = 2.0     # 12-16 사용자: 평탄화 높이 과장. 2D 자갈 단면·3D 높이 지도 모두 이 값으로 고정. 2 → 1 (12-16 "1배로 줄여달라고 하네"), 1 → 2 (12-29 "2배 주고", 웹 단면도 2배, flat_v2 도 이 값)


class ProbeRecorder:
    """평탄화 노드가 잰 점을 토픽으로 안 보낼 때(지금 chan 의 scraper_node) HMI 가 관절값으로 잰 점을 만든다 (12-15).

    사용자 12-15 "단면도에 점이 안 나온다", "3D 등고선도 안 된다": scraper_node 정밀 모드는 상태(phase·step·steps)만 보내고
    잰 높이(/paving/flat_surface)·계획(/paving/flat_plan)은 안 보냄. 평탄화 노드 코드는 안 바꾸기로 해서(사용자),
    재는 단계(phase measure / remeasure) 동안 점(step)마다 관절값 날 끝이 가장 낮게 내려간 곳 = 그 점의 높이로 본다.
    근사값 (날 끝 = 플랜지 + P.FLAT_TCP_MM). 쓸기 계획은 없어서 화살표·모델 쓸기는 안 그려짐.
    update(f, blade) → runs 목록 (자갈 단면·높이 지도의 /paving/flat_surface 와 같은 모양) 또는 [] ."""

    SWEEP_RE = re.compile(r"쓸기 (\d+)/(\d+) \(x (\d+) → (\d+), 날 z ([-\d.]+)\)")
    # 12-15 사용자 "HMI 에 밀리는 게 실질적으로 안 보임": 관절값 근사 점이 노드가 잰 값보다 약 1 mm 낮아(가장 낮게 내려간 곳 −0.35,
    #   URDF 순기구학 −0.6) 쓸기 날 z(노드 좌표)보다 모래가 전부 아래 → 모델이 하나도 안 깎음. 노드 로그(/rosout)의
    #   "재기 x 480: 닿은 z 13.47" 을 받으면 그 점은 노드 값 그대로 씀 (on_log). 평탄화 노드 코드는 안 바꿈
    LOG_RE = re.compile(r"재기 x (\d+(?:\.\d+)?): 닿은 z ([-\d.]+|없음)")
    # 12-16 사용자 "바닥 찍으면 계측 표시를 안 하던데": 모래에 안 닿고 하한까지 내려간 점(멈춘 이유 floor)은 노드 로그에 "닿은 z 없음"으로
    #   나오지만, 노드 계획(flat_plan.point_z)은 버리지 않고 빈 곳 = 바닥 + 1 mm 로 씀. 그런데 HMI 는 "없음"을 측정 실패로 보고 지웠음 →
    #   멈춘 이유를 같이 읽어서 floor 면 노드와 같은 바닥 + 1 mm 로 그림. 그 밖(timeout 등)만 지금처럼 뺌
    WHY_RE = re.compile(r"멈춘 이유 (\w+)")
    FLOOR_DZ = 1.0        # flat_plan.point_z 의 floor_z + 1.0 과 같게

    def __init__(self):
        self.runs, self.run, self.k, self.best, self.n = [], None, None, None, 0
        self.sweeps, self.plan = {}, None      # 12-15 실측: 쓸기 계획도 안 옴 → 상태 글에서 만든 쓸기 (k → x0·x1·z)
        self.n_total = 0                       # 12-16: 상태 글 "쓸기 k/n" 의 n (전체 쓸기 수)

    def _make_plan(self, state):
        """노드 상태 글 "쓸기 k/n (x a → b, 날 z c)" 로 모은 쓸기 → /paving/flat_plan 모양 (12-15 실측 "평탄화하면서 실시간 반영 없음").
        T(기준 높이)는 안 옴 → 날 z 평균 − 1 mm 로 봄 (계획기는 날 z ≈ T + 1, 원인 규명 12-15). 그림용 근사."""
        if not self.sweeps:
            self.plan = None
            return
        sw = [self.sweeps[k] for k in sorted(self.sweeps)]
        self.plan = {"state": state, "T": round(sum(q["z"] for q in sw) / len(sw) - 1.0, 2), "sweeps": sw,
                     "src": "hmi_status", "n": self.n_total}    # 12-16 n: 노드가 알려 준 전체 쓸기 수 (분모)

    def on_log(self, text):
        """평탄화 노드 로그 한 줄. 잰 점이면 지금 측정의 그 x 를 노드 값으로 (True)."""
        m = self.LOG_RE.search(text or "")
        if not m or self.run is None:
            return False
        x = float(m.group(1))
        z = None if m.group(2) == "없음" else float(m.group(2))
        if z is None:
            w = self.WHY_RE.search(text)
            if w and w.group(1) == "floor":
                z = PARAMS["floor_z"] + self.FLOOR_DZ      # 빈 곳 (12-16, 노드 계획과 같은 값)
        ex = self.run.setdefault("exact", {})
        ex[x] = z
        self.run["pts"] = [q for q in self.run["pts"] if q["x"] != x] + ([{"x": x, "z": z}] if z is not None else [])
        return True

    def _close_point(self):
        if self.run is not None and self.best is not None:
            x, z = self.best
            xs = self.run["xs"]
            if xs:                                        # 계획 x 중 가장 가까운 것으로 (노드도 그 x 에서 잼)
                x = min(xs, key=lambda v: abs(v - x))
            if x in self.run.get("exact", {}):            # 노드 로그 값이 이미 있음 (12-15)
                self.best = None
                return
            self.run["pts"] = [q for q in self.run["pts"] if q["x"] != x] + [{"x": round(x, 1), "z": round(z, 2)}]
        self.best = None

    def update(self, f, blade, action=""):
        ph = f.get("phase")
        m = self.SWEEP_RE.search(action or "") if ph == "sweep" else None
        if m:
            k = int(m.group(1))
            # 12-16 사용자 "점찍고 난 뒤 쓸기 1/1 2/2 3/3 버그": 분모를 모은 쓸기 수로 써서 k/k 가 됐음.
            #   사용자 "숫자 보내잖아 로봇상태로" → 노드 상태의 passes(이번 인도 계획 쓸기 수)를 씀. 없으면 상태 글 "쓸기 k/n" 의 n
            n = int(f.get("passes") or 0) or int(m.group(2))
            if n != self.n_total:
                self.n_total = n
                if self.plan:
                    self.plan["n"] = self.n_total
            if k not in self.sweeps:
                self.sweeps[k] = {"x0": float(m.group(3)), "x1": float(m.group(4)), "z": float(m.group(5)),
                                  "cut": float(m.group(5)), "label": f"쓸기 {k}"}
                self._make_plan("sweeping")
        elif ph in ("remeasure", None) and self.plan and self.plan["state"] == "sweeping":
            self._make_plan("done")
        if ph in ("measure", "remeasure"):
            tag = "before" if ph == "measure" else "after"
            if self.run is None or self.run["tag"] != tag or self.run["state"] != "measuring":
                self._close_point()
                if tag == "before":
                    self.runs = []                         # 새 평탄화
                    self.sweeps, self.plan = {}, None
                    self.n_total = 0
                self.n += 1
                steps = f.get("steps") or 0
                xs = [float(v) for v in FM.probe_xs(PARAMS)] if steps == len(FM.probe_xs(PARAMS)) else []
                self.run = {"run": f"hmi_probe_{self.n:03d}", "tag": tag, "xs": xs, "pts": [], "state": "measuring"}
                self.runs = [r for r in self.runs if r["tag"] != tag] + [self.run]
                self.k = None
            k = f.get("step")
            self.run["done"] = k or 0                      # 노드가 잰 점 수 (HMI 를 재는 도중에 켜면 기록한 점보다 많음)
            if k != self.k:
                self._close_point()
                self.k = k
            if blade is not None and WALL_X[0] - 5 <= blade[0] <= WALL_X[1] + 5:
                if self.best is None or blade[2] < self.best[1]:
                    self.best = (blade[0], blade[2])
        elif self.run is not None and self.run["state"] == "measuring":
            self._close_point()
            self.run["state"] = "ok"
        return self.runs


def blade_from_joints(q_deg):
    """관절 [deg] x6 → 스크래퍼 날 끝 위치 [x, y, z] mm (로봇 베이스 기준). 못 구하면 None. (12-15)
    컨트롤러에 TCP 를 따로 묻지 않는다 (실기 -6 문제 때 뺀 요청을 다시 더하지 않음). HMI 가 이미 받는 관절값으로
    두산 URDF 순기구학 → 플랜지 → 툴 z 방향 P.FLAT_TCP_MM = 날 끝. 가상 로봇·실기 모두 같은 계산."""
    if not q_deg or len(q_deg) < 6:
        return None
    from paving_hmi import robot_model
    m = robot_model.load()
    if m is None:
        return None
    F = m.fk(q_deg[:6])[m.flange]
    p = F @ np.array([0.0, 0.0, P.FLAT_TCP_MM / 1000.0, 1.0])
    return [float(v) * 1000.0 for v in p[:3]]


class SandLogic:
    """단면 계산 (2D·3D 공용): 받은 측정·계획 → 지금 모래 칸 높이·날 위치. 그림은 하위 클래스."""

    def _init_logic(self):
        self.runs, self.plan, self.tcp = [], None, None
        self.key = None
        self.g0 = None             # 쓸기 전 1 mm 칸 높이
        self.sweeps = []           # 모델용 쓸기 (cut·cap 포함)
        self.k, self.x = -1, None  # 지금 쓸기 번호·날 x (화면, 부드럽게 따라감)
        self.tk, self.tx = -1, None
        self.done_k = -1           # 실기 TCP 추적: 끝난 쓸기
        self.start_k = -1          # 실기 TCP 추적: 시작 x 에서 내려간 것을 본 쓸기

    # ------------------------------------------------------------------ 입력
    def set_data(self, runs, plan, tcp=None):
        self.runs, self.plan, self.tcp = runs or [], plan, tcp
        before = next((r for r in self.runs if r.get("tag") != "after"), None)
        key = (before and before.get("run"), json_key(plan))
        if key != self.key:                       # 새 측정·새 계획 → 모델 다시
            self.key = key
            self.g0 = None
            pts = [(q["x"], q["z"]) for q in (before or {}).get("pts", []) if q.get("z") is not None]
            if len(pts) >= 2 and before.get("state") != "measuring":
                self.g0 = grid([p[0] for p in pts], [p[1] for p in pts])
            self.sweeps = []
            for s in (plan or {}).get("sweeps") or []:
                cut = s.get("cut", s.get("z", 0.0) - PARAMS["flat_drag_mm"])
                self.sweeps.append(dict(x0=float(s["x0"]), x1=float(s["x1"]), cut=cut,
                                        z=float(s.get("z", cut + PARAMS["flat_drag_mm"])),     # 날 높이 (실기 추적용, 12-15)
                                        cap=s.get("cap") or load_cap(cut, PARAMS), label=s.get("label", "")))
            if (plan or {}).get("state") != "sweeping":
                self.done_k = self.start_k = -1
        self._target()
        self._push_update()
        self.changed = True

    def _push_update(self):
        """고속 모드(쓸기 계획 없음) 슥삭 표현 (12-15 사용자 "슥삭할 때 모래 움직이는 것"): 관절값 날이 모래 높이 근처로 내려와
        인도 위를 움직이면 움직인 거리만큼 날 앞에 모래 더미를 그림 (들면 사라짐). 측정값이 아니라 그림 효과."""
        b = self.tcp if not self.sweeps else None
        on = b is not None and self.free_blade() is not None and b[2] < self.NOMINAL_Z + 4.0
        if not on:
            self._px, self._ptr, self.push = None, 0.0, None
            return
        x = b[0]
        if getattr(self, "_px", None) is not None and abs(x - self._px) > 0.3:
            self._pdir = 1 if x > self._px else -1
            self._ptr = getattr(self, "_ptr", 0.0) + abs(x - self._px)
        self._px = x
        self.push = (min(max(x, WALL_X[0]), WALL_X[1]), getattr(self, "_pdir", -1), getattr(self, "_ptr", 0.0))

    def n_sweeps(self):
        """제목에 쓰는 전체 쓸기 수. 계획이 상태 글에서 온 것(hmi_status)이면 아직 안 지난 쓸기는 모르므로
        노드가 알려 준 n 을 씀 (12-16 "쓸기 1/1 2/2 3/3" 고침). 없으면 받은 쓸기 수."""
        return max(len(self.sweeps), int((self.plan or {}).get("n") or 0))

    def _target(self):
        """지금 보여 줄 쓸기 번호 tk 와 날 x tx."""
        pl = self.plan or {}
        st = pl.get("state")
        n = len(self.sweeps)
        if st in ("swept", "done"):
            self.tk, self.tx = n, None
        elif st == "sweeping" and n:
            if pl.get("sweep_k") is not None:                       # 가상: 작업 노드가 알려 줌
                self.tk, self.tx = int(pl["sweep_k"]), float(pl.get("sweep_x", self.sweeps[0]["x0"]))
            elif self.tcp:                                          # 실기: TCP 를 따라감
                k = min(self.done_k + 1, n - 1)
                s = self.sweeps[k]
                x, z = self.tcp[0], self.tcp[2]
                # 12-15 가상 로봇 시험: 예전 조건(날 높이 + 6)은 쓸기 사이 시작 높이(21.2)에서 떠 있을 때도 "내려감" 이고,
                # 앞 쓸기 끝 x 가 다음 쓸기 끝보다 멀면 바로 끝으로 쳐서 번호가 하나 앞섰음 →
                #   내려감 = 날 높이 + 2.5 mm 아래, 끝 = 그 쓸기 시작 x 근처에서 내려간 것을 본 뒤에만
                down = z < s["z"] + 2.5
                d = 1 if s["x1"] > s["x0"] else -1
                if down and abs(x - s["x0"]) < 8.0:
                    self.start_k = k
                if down and getattr(self, "start_k", -1) == k and (x - s["x1"]) * d >= -2.0:   # 드는 x 에 닿음 → 이 쓸기 끝
                    self.done_k = k
                lo, hi = min(s["x0"], s["x1"]), max(s["x0"], s["x1"])
                self.tk = k if down else self.done_k + 1
                self.tx = min(max(x, lo), hi) if down else None
            else:
                self.tk, self.tx = 0, None
        else:
            self.tk, self.tx = -1, None

    def _step(self):
        """날 x 를 목표로 부드럽게. 바뀌었으면 True."""
        ch, self.changed = getattr(self, "changed", True), False
        if (self.tk, self.tx) == (self.k, self.x):
            return ch
        if self.tk != self.k or self.x is None or self.tx is None:
            self.k, self.x = self.tk, self.tx
        else:                                                    # 같은 쓸기 안에서는 부드럽게
            dx = self.tx - self.x
            self.x = self.tx if abs(dx) < 0.5 else self.x + dx * 0.35
        return True

    NOMINAL_Z = PARAMS["floor_z"] + 8.0      # 높이 측정이 없을 때 그리는 평평한 모래 윗면 (스터드 + 8 mm, 12-15)

    def view_g(self):
        """그릴 높이: 모델(_now) → 없으면 지금까지 잰 점을 이은 것 → 없으면 평평 (12-15 실측 "2D 모래 단면이 안 뜸": 재는 동안 안 그렸음)."""
        g, bx, cur = self._now()
        if g is None:
            last = next((r for r in self.runs if r.get("tag") != "after"), None)
            pts = sorted((q["x"], q["z"]) for q in (last or {}).get("pts", []) if q.get("z") is not None)
            g = grid([a for a, _ in pts], [b for _, b in pts]) if len(pts) >= 2 else self.flat_g()
        if getattr(self, "push", None):                   # 고속 슥삭: 날 앞 더미 (높이 ≤ 5 mm, 폭 30 mm)
            x, d, tr = self.push
            h = min(0.02 * tr, 5.0)
            g = list(g)
            for k in range(31):
                i = int(round(x + d * k)) - WALL_X[0]
                if 0 <= i < len(g):
                    g[i] += h * (1.0 - k / 30.0) ** 0.7
        if getattr(self, "tamp", None):
            g = self._tamp_g(g)
        return g, bx, cur

    def set_tamp(self, st, tcp):
        """12-16 chan: 다짐판 노드 상태와 TCP (관절값 순기구학). 다지기를 한 번도 안 했으면 None."""
        on = bool(st) and (st.get("state") != "idle" or bool(st.get("done")))
        self.tamp = (st, tcp) if on else None

    def _tamp_g(self, g):
        """12-16 사용자 "눌렀으면 모래도 같이 평평해져야 하는 거 아냐? 2D 든 3D 든": 다짐판 자리 아래 모래를 모델에 반영.
        - 잰 자리: 판 폭(70 mm) 아래를 누른 뒤 다시 잰 높이로 평평하게 (없으면 누르기 전 잰 높이 = 판이 닿은 자갈 면).
          높이는 tamp_heights 처럼 판 바닥 + 31.2 = TCP 기준. 겹치는 곳은 뒤 자리 값
        - 누르는 중(phase press, 쥠): 판 밑면(TCP z) 아래로 모래가 같이 눌림 (실물에서 판이 더 내려가면 그만큼)
        잰 값만 쓰고 추정은 안 함. 판 밖 모래는 그대로."""
        st, tcp = self.tamp
        hw = P.TAMP_PLATE[0] / 2
        g = list(g)
        n = len(g)

        def flat(x, z, only_down=False):
            for i in range(max(0, int(math.ceil(x - hw)) - WALL_X[0]), min(n, int(math.floor(x + hw)) - WALL_X[0] + 1)):
                g[i] = min(g[i], z) if only_down else z
        n_sp, mid = int(st.get("spots") or 0), (WALL_X[0] + WALL_X[1]) / 2
        for sp, x, zb, za, _ in tamp_heights(st):
            z = za if za is not None else zb
            flat(x, z)
            # 12-17 사용자 "하드웨어적으로 로봇 쪽 끝 부분을 안 두드리거든, 높이 표시할 때 같이 눌리게" (실물: 먼 쪽은 눌리는데 로봇 쪽은 안 눌림):
            #   첫·끝 자리(1, spots)를 누르면 그 판 끝에서 가까운 벽까지 남은 모래도 같은 높이로 눌린 것으로 그림 (양쪽 끝 모두).
            #   그림만 바꾸고 다지기 노드·잰 값은 그대로
            if n_sp and sp in (1, n_sp):
                lo, hi = (WALL_X[0], x) if x < mid else (x, WALL_X[1])
                for i in range(max(0, int(math.floor(lo)) - WALL_X[0]), min(n, int(math.ceil(hi)) - WALL_X[0] + 1)):
                    g[i] = z
        if st.get("phase") == "press" and st.get("holding") and tcp is not None \
                and WALL_X[0] - hw <= tcp[0] <= WALL_X[1] + hw:
            flat(tcp[0], tcp[2], only_down=True)
        return g

    tamp = None

    def flat_g(self):
        """측정이 없을 때(고속 모드, 정밀 재기 전) 벽~벽 평평한 모래 (12-15 사용자 "평탄화 v2 연결 전 없애")."""
        return [self.NOMINAL_Z] * (WALL_X[1] - WALL_X[0] + 1)

    AIR_Z = PARAMS["floor_z"] + 60.0      # 이 높이 아래면 공중 날도 그림 (12-15)

    def free_blade(self):
        """쓸기 추적(bx)이 없을 때 그릴 날 (x, z) = 관절값 날 끝. 인도 x 범위 안이고 바닥 위 60 mm 아래면. 아니면 None.
        12-15 사용자 "스크래퍼가 등각도에서 텔레포트함": 예전엔 모래 근처(쓸기: 날 높이 + 2.5 아래, 그 밖: 바닥 + 25 아래)로
        내려왔을 때만 그려서, 들고(31.2) 옮기는 동안은 안 보이다가 다음 자리에 갑자기 나타났음 → 들고 옮기는 동안도 공중 날로 그림."""
        if self.tcp is None:
            return None
        x, z = self.tcp[0], self.tcp[2]
        # 12-15 사용자 "스크래퍼 집고 있는데 높이 지도에 왜 스크래퍼가 뜸": 받침(x 509.96, y −227)도 인도 x 범위 안이라 그려졌음
        #   → 로봇 y 가 인도(위쪽 113.8~194.0 · 아래쪽 −159.0~−78.8, 맵 값) 안 ± 15 mm 일 때만
        y = self.tcp[1]
        from paving_hmi.real3d import LOWER_IN as _L, UPPER_IN as _U      # 12-15: 실측 인도 y
        if not (_U[2] - 15 <= y <= _U[3] + 15 or _L[2] - 15 <= y <= _L[3] + 15):
            return None
        if WALL_X[0] - 20 <= x <= WALL_X[1] + 20 and z < self.AIR_Z:
            return min(max(x, WALL_X[0]), WALL_X[1]), z
        return None

    def headline(self):
        """제목 줄 (2D·3D 공용)."""
        last = self.runs[-1] if self.runs else None
        if last is None:
            return "자갈 단면 — 높이 측정 없음 (평평하게 표시)"
        pl = self.plan or {}
        n_all = len(last.get("xs", [])) or len(last.get("pts", []))
        if last.get("state") == "measuring":
            head = f"자갈 단면 — {'쓸기 전' if last.get('tag') != 'after' else '다시'} 재는 중 {last.get('done', len(last.get('pts', [])))}/{n_all}점"
        else:
            head = "자갈 단면"
        # 12-15 사용자 "점 찍는 중인데 왜 평탄화 끝?": 새 쓸기 전 재기 중이면 앞 회의 계획 상태는 안 붙임
        if pl.get("state") and not (last.get("state") == "measuring" and last.get("tag") != "after"):
            head += f" · {STATE.get(pl['state'], pl['state'])}"
        if self.sweeps and 0 <= self.k < len(self.sweeps) and pl.get("state") == "sweeping":
            head += f" · 쓸기 {self.k + 1}/{self.n_sweeps()} ({'전체' if _full(self.sweeps[self.k]) else '부분'})"
        return head

    # ------------------------------------------------------------------ 모델
    def _now(self):
        """지금 모습: (칸 높이, 날 x, 지금 쓸기). 쓸기 전이면 g0 그대로."""
        if self.g0 is None:
            return None, None, None
        g = list(self.g0)
        T = (self.plan or {}).get("T")
        if not self.sweeps or T is None or self.k < 0:
            return g, None, None
        sw = [dict(s) for s in self.sweeps]
        if self.k >= len(sw):
            simulate(g, sw, T)
            return g, None, None
        if self.x is None:                                       # 쓸기 사이 (날 들고 이동): 끝난 것까지만
            simulate(g, sw[:self.k], T)
            return g, None, self.sweeps[self.k]
        simulate(g, sw, T, upto=(self.k, self.x))
        return g, self.x, self.sweeps[self.k]

class SandSection(QWidget, SandLogic):
    """2D 단면 (OpenGL 이 없을 때 대신 씀)."""

    def __init__(self):
        super().__init__()
        self.setMinimumHeight(260)
        self._init_logic()
        self.timer = QTimer(self)
        self.timer.timeout.connect(self._tick)
        self.timer.start(33)

    def set_data(self, runs, plan, tcp=None):
        SandLogic.set_data(self, runs, plan, tcp)
        self.update()

    def set_tamp(self, st, tcp):
        SandLogic.set_tamp(self, st, tcp)
        self.update()

    def _tick(self):
        if self.isVisible() and self._step():
            self.update()

    # ------------------------------------------------------------------ 그림
    def _paint_tamp(self, p, sx, sz, Tp, tz):
        """12-16 chan (사용자 "탬핑하면서 높이 재잖아, HMI 에 띄울 수 있나", "자갈 단면이랑 합쳐서"):
        다짐판 자리(판 70 mm 폭)마다 누르기 전 높이(보라)·누른 뒤(초록) 가로선 + 내려앉은 mm, 지금 자리 파란 띠, 손의 다짐판."""
        st, tcp = self.tamp
        hw = P.TAMP_PLATE[0] / 2
        xs = st.get("xs") or []
        cur = st.get("spot") if st.get("state") == "running" else None
        if cur and 1 <= cur <= len(xs):
            x = xs[cur - 1]
            p.setPen(Qt.NoPen)
            p.setBrush(QColor(46, 134, 193, 28))
            p.drawRect(QRectF(sx(x - hw), Tp, sx(x + hw) - sx(x - hw), self.height() - 40.0 - Tp))
        p.setFont(QFont(FONT, 8, QFont.Bold))
        for spot, x, zb, za, settle in tz:
            x0, x1 = sx(x - hw) + 2, sx(x + hw) - 2
            p.setPen(QPen(QColor("#8e44ad"), 2))
            p.drawLine(QPointF(x0, sz(zb)), QPointF(x1, sz(zb)))
            if za is not None:
                p.setPen(QPen(QColor("#1e8449"), 2.5))
                p.drawLine(QPointF(x0, sz(za)), QPointF(x1, sz(za)))
            if settle is not None:
                p.setPen(QColor("#1e8449"))
                p.drawText(QRectF(x0, sz(za if za is not None else zb) + 2, x1 - x0, 13), Qt.AlignCenter, f"↓{settle:.2f}")
        # 손의 다짐판 (판 밑면 = TCP, 3D 와 같은 약속)
        if st.get("holding") and tcp is not None and P.FLAT_X_NEAR - 60 < tcp[0] < P.FLAT_X_FAR + 60:
            x0, x1 = sx(tcp[0] - hw), sx(tcp[0] + hw)
            yb = sz(tcp[2])
            air = yb < Tp + 8
            col = QColor(125, 102, 8, 110 if air else 235)
            yb = max(yb, Tp + 8)
            p.setPen(Qt.NoPen)
            p.setBrush(col)
            p.drawRect(QRectF(x0, yb - 5, x1 - x0, 5))
            p.drawRect(QRectF((x0 + x1) / 2 - 3, Tp - 4, 6, max(yb - 5 - Tp + 4, 0)))
            if st.get("phase") == "press":
                p.setPen(QColor("#a04000"))
                p.setFont(QFont(FONT, 12, QFont.Bold))
                k, n = st.get("press_k") or 0, st.get("press_n") or 0
                p.drawText(QRectF(x1 + 2, yb - 22, 70, 20), Qt.AlignLeft | Qt.AlignVCenter, f"↓ {k}/{n}" if n else "↓")
        # 제목 오른쪽: 다지기 진행·높이 차
        t = "다지기 "
        if st.get("state") == "running":
            t += f"{st.get('spot') or '-'}/{st.get('spots') or len(xs)} 자리"
        else:
            t += {"done": "끝", "stopped": "정지", "failed": "실패"}.get(st.get("state"), "")
        if tz:
            b = [v[2] for v in tz]
            a = [v[3] for v in tz if v[3] is not None]
            t += f" · 높이 차 {max(b) - min(b):.2f}" + (f"→{max(a) - min(a):.2f}" if a else "") + " mm"
        p.setPen(QColor("#7d6608"))
        p.setFont(QFont(FONT, 9, QFont.Bold))
        p.drawText(QRectF(10, 4, self.width() - 20, 22), Qt.AlignRight | Qt.AlignVCenter, t)

    def paintEvent(self, _):
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)
        p.fillRect(self.rect(), QColor("#ffffff"))
        r = QRectF(0, 0, self.width(), self.height())
        last = self.runs[-1] if self.runs else None
        if last is None:          # 측정 없음 (고속 모드 등): 빈 칸 대신 평평한 모래 + 관절값 날 (12-15)
            last = {"tag": "before", "pts": [], "xs": [], "state": "ok"}
        pl = self.plan or {}
        T = pl.get("T")
        g, bx, cur = self.view_g()
        before = next((d for d in self.runs if d.get("tag") != "after"), last)
        after = next((d for d in self.runs if d.get("tag") == "after"), None)
        meas = [(q["x"], q["z"]) for d in self.runs for q in d.get("pts", []) if q.get("z") is not None]
        floor = PARAMS["floor_z"]
        tz = tamp_heights(self.tamp[0]) if self.tamp else []     # 12-16: 다짐판으로 잰 높이 (TCP 기준으로 바꾼 값)
        allz = [z for _, z in meas] + (g or []) + ([T] if T is not None else []) + [z for _, _, z0, z1, _ in tz for z in (z0, z1) if z is not None]
        zlo = min(min(allz) - 4.0, floor + 2.0) if allz else floor
        zhi = (max(allz) + 5.0) if allz else floor + 15
        n_sw = len(self.sweeps)
        band = 6.0 * n_sw + 8 if n_sw else 0                    # 위쪽 띠: 쓸기 화살표 (쓸기마다 한 줄)
        L, R, Tp, B = 58.0, self.width() - 14.0, 30.0 + band, self.height() - 40.0
        sx = lambda x: L + (x - P.FLAT_X_NEAR) / (P.FLAT_X_FAR - P.FLAT_X_NEAR) * (R - L)     # noqa: E731
        # 12-16 사용자 "둘다 2배로 고정": 세로 = 가로 mm 당 픽셀 × Z_EX 로 고정 (그 전엔 잰 값이 칸에 꽉 차게 자동).
        #   보이는 높이 범위는 칸 크기로 정해짐. 칸이 낮으면 잰 값 가운데를 칸 가운데에
        kz = (R - L) / (P.FLAT_X_FAR - P.FLAT_X_NEAR) * Z_EX
        half = max(B - Tp, 1.0) / max(kz, 1e-6) / 2
        mid = (min(allz) + max(allz)) / 2 if allz else (zlo + zhi) / 2
        zlo = max(mid - half, min([floor] + allz) - 3.0)        # 칸이 남으면 바닥을 아래에 붙임 (회색 바닥이 넓게 안 보이게)
        zhi = zlo + 2 * half
        sz = lambda z: B - (z - zlo) * kz                                                      # noqa: E731

        # 제목
        n_all = len(last.get("xs", [])) or len(last.get("pts", []))
        if last.get("state") == "measuring":
            head = f"자갈 단면 — {'쓸기 전' if last.get('tag') != 'after' else '다시'} 재는 중 {last.get('done', len(last.get('pts', [])))}/{n_all}점"
        else:
            head = "자갈 단면"
        # 12-15 사용자 "점 찍는 중인데 왜 평탄화 끝?": 새 쓸기 전 재기 중이면 앞 회의 계획 상태는 안 붙임
        if pl.get("state") and not (last.get("state") == "measuring" and last.get("tag") != "after"):
            head += f" · {STATE.get(pl['state'], pl['state'])}"
        if cur is not None and self.k < len(self.sweeps):
            head += f" · 쓸기 {self.k + 1}/{self.n_sweeps()} ({'전체' if _full(cur) else '부분'})"
        p.setPen(QColor("#17202a"))
        p.setFont(QFont(FONT, 11, QFont.Bold))
        p.drawText(QRectF(10, 4, self.width() - 20, 22), Qt.AlignLeft | Qt.AlignVCenter, head)
        head_w = QFontMetrics(p.font()).horizontalAdvance(head)
        p.setFont(QFont(FONT, 8))
        p.setPen(QColor("#909497"))
        hint = f"세로 {Z_EX:g}배 과장" if Z_EX != 1 else "세로 실제 비율"     # 12-15 사용자 "자갈 단면에 평탄화 v2 예상 빼라"
        if not self.tamp and head_w + QFontMetrics(p.font()).horizontalAdvance(hint) + 40 < self.width():    # 12-15: 좁으면 제목과 겹쳐서 안 씀 (12-16: 다지기 글 자리)
            p.drawText(QRectF(10, 4, self.width() - 20, 22), Qt.AlignRight | Qt.AlignVCenter, hint)

        # 눈금
        step = next((s for s in (1, 2, 5, 10, 20, 50, 100) if (zhi - zlo) / s <= 7), 1000)   # 없으면 1000 (StopIteration 으로 2D 가 안 그려지지 않게)
        z = math.ceil(zlo / step) * step
        while z <= zhi:
            p.setPen(QPen(QColor("#f2f3f4"), 1))
            p.drawLine(QPointF(L, sz(z)), QPointF(R, sz(z)))
            p.setPen(QColor("#909497"))
            p.drawText(QRectF(2, sz(z) - 8, L - 16, 16), Qt.AlignRight | Qt.AlignVCenter, f"{z:g}")   # 벽(L-10) 왼쪽
            z += step
        p.drawText(QRectF(2, B + 2, L - 16, 14), Qt.AlignRight, "z mm")

        # 바닥·벽 (그림 칸 밖은 자름: 바닥이 아래로 벗어나면 모래는 칸 아래 끝까지만)
        p.setClipRect(QRectF(L - 10, Tp - 6, R - L + 20, B - Tp + 6))
        p.setPen(Qt.NoPen)
        p.setBrush(QColor("#aeb6bf"))
        p.drawRect(QRectF(L - 10, sz(floor), R - L + 20, B + 14 - sz(floor)))
        p.setBrush(QColor("#7f8c8d"))
        p.drawRect(QRectF(L - 10, Tp, 10, sz(floor) - Tp))
        p.drawRect(QRectF(R, Tp, 10, sz(floor) - Tp))

        # 자갈
        xs_g = list(range(WALL_X[0], WALL_X[1] + 1))
        if g is None:                       # 아직 다 안 잼: 잰 점만 이어서
            pts = sorted((q["x"], q["z"]) for q in before.get("pts", []) if q.get("z") is not None)
            if len(pts) >= 2:
                g_show = grid([a for a, _ in pts], [b for _, b in pts])
                lo_x, hi_x = WALL_X    # 12-15 사용자 "왼쪽 빈 부분 없애": 재는 중에도 벽~벽. 안 잰 곳은 가장 가까운 잰 값 (grid 가 끝 값으로 늘림)
            else:
                g_show, lo_x, hi_x = None, None, None
        else:
            g_show, lo_x, hi_x = g, WALL_X[0], WALL_X[1]
        if g_show:
            path = QPainterPath(QPointF(sx(lo_x), sz(floor)))
            for x, zz in zip(xs_g, g_show):
                if lo_x <= x <= hi_x:
                    path.lineTo(sx(x), sz(zz))
            path.lineTo(sx(hi_x), sz(floor))
            path.closeSubpath()
            p.setPen(QPen(C_SAND_D, 1.5))
            p.setBrush(QBrush(C_SAND))
            p.drawPath(path)
            p.setPen(Qt.NoPen)                     # 알갱이 느낌 (고정 무늬)
            p.setBrush(C_SAND_D)
            for i in range(0, len(xs_g), 7):
                x = xs_g[i]
                if lo_x <= x <= hi_x:
                    top = g_show[i]
                    for j in range(1, 4):
                        zz = floor + (top - floor) * ((i * 37 + j * 53) % 97) / 97.0
                        p.drawEllipse(QPointF(sx(x) + (j - 2) * 3, sz(zz)), 1.3, 1.3)
        # 남는 곳 / 모자란 곳 (T 기준)
        if g is not None and T is not None:
            tol = 0.5
            for sign, col in ((+1, C_SUR), (-1, C_DEF)):
                i = 0
                while i < len(g):
                    if (g[i] - T) * sign > tol:
                        j = i
                        while j < len(g) and (g[j] - T) * sign > tol:
                            j += 1
                        poly = QPolygonF([QPointF(sx(xs_g[k]), sz(g[k])) for k in range(i, j)]
                                         + [QPointF(sx(xs_g[k]), sz(T)) for k in range(j - 1, i - 1, -1)])
                        p.setPen(Qt.NoPen)
                        p.setBrush(QBrush(col, Qt.SolidPattern if sign > 0 else Qt.BDiagPattern))
                        p.drawPolygon(poly)
                        if j - i > 12:
                            p.setPen(QColor("#a04000" if sign > 0 else "#1b4f72"))
                            p.setFont(QFont(FONT, 8, QFont.Bold))
                            mid = (i + j) // 2
                            yy = sz(g[mid]) - 14 if sign > 0 else sz(T) - 14
                            p.drawText(QRectF(sx(xs_g[mid]) - 30, yy, 60, 12), Qt.AlignCenter,
                                       "남는 곳" if sign > 0 else "모자란 곳")
                        i = j
                    else:
                        i += 1
            p.setPen(QPen(QColor("#e67e22"), 1.5, Qt.DashLine))
            p.drawLine(QPointF(L, sz(T)), QPointF(R, sz(T)))
            p.setPen(QColor("#ca6f1e"))
            p.setFont(QFont(FONT, 8, QFont.Bold))
            p.drawText(QRectF(R - 92, sz(T) - 15, 90, 13), Qt.AlignRight, f"기준 T {T:.1f}")

        # 잰 점 (쓸기 전 = 진한 갈색 점, 다시 잰 값 = 초록 점과 선)
        p.setPen(Qt.NoPen)
        for d, col in ((before, QColor("#6e2c00")), (after, QColor("#1e8449"))):
            if not d:
                continue
            for q in d.get("pts", []):
                if q.get("z") is None:
                    p.setPen(QPen(QColor("#c0392b"), 2))
                    cx, cy = sx(q["x"]), sz(floor) - 6
                    p.drawLine(QPointF(cx - 4, cy - 4), QPointF(cx + 4, cy + 4))
                    p.drawLine(QPointF(cx - 4, cy + 4), QPointF(cx + 4, cy - 4))
                    p.setPen(Qt.NoPen)
                else:
                    p.setBrush(col)
                    p.drawEllipse(QPointF(sx(q["x"]), sz(q["z"])), 2.6, 2.6)
        if after:
            pts = sorted((q["x"], q["z"]) for q in after.get("pts", []) if q.get("z") is not None)
            p.setPen(QPen(QColor("#1e8449"), 2))
            for (a, za), (b2, zb) in zip(pts, pts[1:]):
                p.drawLine(QPointF(sx(a), sz(za)), QPointF(sx(b2), sz(zb)))
        if last.get("state") == "measuring" and last.get("pts"):           # 재는 날 (점 위 막대)
            q = last["pts"][-1]
            p.setPen(QPen(QColor("#2c3e50"), 3))
            zq = q["z"] if q.get("z") is not None else floor + 2
            p.drawLine(QPointF(sx(q["x"]), sz(zq) - 2), QPointF(sx(q["x"]), Tp))

        p.setClipping(False)                                   # 화살표 띠는 그림 칸 위
        # 쓸기 계획 화살표 (위쪽 띠): 끝난 것 흐리게, 지금 것 굵게
        if self.sweeps:
            for k, s in enumerate(self.sweeps):
                y = 32 + 6 * k
                full = _full(s)
                c = QColor("#85929e" if full else "#e67e22")
                if 0 <= self.k and k < self.k:
                    c.setAlpha(70)
                w = 3 if k == self.k else 1.4
                a, b2 = sx(s["x0"]), sx(s["x1"])
                p.setPen(QPen(c, w))
                p.drawLine(QPointF(a, y), QPointF(b2, y))
                dd = 1 if b2 > a else -1
                p.drawLine(QPointF(b2, y), QPointF(b2 - 5 * dd, y - 2.5))
                p.drawLine(QPointF(b2, y), QPointF(b2 - 5 * dd, y + 2.5))
                p.setBrush(c)
                p.drawEllipse(QPointF(a, y), 2.5, 2.5)

        fb = self.free_blade() if bx is None else None          # 쓸기 추적 밖(고속·재기·들고 이동): 관절값 날 (12-15)
        if fb:
            yb = sz(fb[1])
            air = yb < Tp + 8                                       # 그림 위로 벗어남 = 들고 있음: 위쪽에 연하게
            p.setPen(Qt.NoPen)
            p.setBrush(QColor("#2c3e50") if not air else QColor(44, 62, 80, 110))
            p.drawRect(QRectF(sx(fb[0]) - 3, Tp - 4, 6, max(yb, Tp + 8) - Tp + 4))
        # 스크래퍼 날 (지금 쓸기)
        if bx is not None and cur is not None:
            d = 1 if cur["x1"] > cur["x0"] else -1
            zb = cur["cut"] + PARAMS["flat_drag_mm"]             # 날 끝 높이 (끌려 나오는 깊이만큼 위)
            p.setPen(Qt.NoPen)
            p.setBrush(QColor("#2c3e50"))
            p.drawRect(QRectF(sx(bx) - 3, Tp - 4, 6, sz(zb) - Tp + 4))
            p.setPen(QColor("#2c3e50"))
            p.setFont(QFont(FONT, 13, QFont.Bold))
            p.drawText(QRectF(sx(bx) + (8 if d > 0 else -34), sz(zb) - 40, 26, 22), Qt.AlignCenter,
                       "▶" if d > 0 else "◀")
            p.setPen(QPen(QColor("#a04000"), 1, Qt.DashLine))        # 깎는 높이
            p.drawLine(QPointF(sx(cur["x0"]), sz(cur["cut"])), QPointF(sx(bx), sz(cur["cut"])))

        if self.tamp:
            self._paint_tamp(p, sx, sz, Tp, tz)

        # 아래 글
        p.setClipping(False)
        p.setFont(QFont(FONT, 8))
        p.setPen(QColor("#626567"))
        # 12-15 사용자 "HMI 문제 찾아": 좁은 화면에서 양 끝 글과 범례가 겹쳐 글자가 뭉개졌음 → 양 끝 글 폭을 재고 가운데는 남는 폭으로 줄임
        fm = QFontMetrics(p.font())
        lt, rt = f"◀ 로봇 쪽 벽 x {P.FLAT_X_NEAR:.0f}", f"먼 쪽 벽 x {P.FLAT_X_FAR:.0f} ▶"
        p.drawText(QRectF(L, B + 16, R - L, 14), Qt.AlignLeft, lt)
        p.drawText(QRectF(L, B + 16, R - L, 14), Qt.AlignRight, rt)
        side = max(fm.horizontalAdvance(lt), fm.horizontalAdvance(rt)) + 12
        room = int(R - L - 2 * side)
        leg = "● 쓸기 전 · ● 다시 잰 값 · 주황 = 남는 곳/부분 쓸기 · 파랑 빗금 = 모자란 곳 · 회색 = 전체 쓸기"
        if self.tamp:      # 12-16
            leg = "다짐판: 보라 = 누르기 전 · 초록 = 누른 뒤 (↓ 내려앉은 mm) · " + leg
        if room > 60:
            p.drawText(QRectF(L + side, B + 16, room, 14), Qt.AlignHCenter, fm.elidedText(leg, Qt.ElideRight, room))


def tamp_heights(st):
    """12-16 chan: 다짐판 상태의 자리별 잰 높이 → [(자리, x, 누르기 전 z, 누른 뒤 z, 내려앉음 mm)].
    다짐판 노드 z 는 판 바닥(= TCP − plate_offset 31.2). 자갈 단면은 TCP(스크래퍼 날끝) 기준이라 + 31.2 해서 같은 기준으로
    (판이 닿을 때 TCP ≈ bed_z −25.5 + 31.2 = 5.7 ≈ 바닥 5.79). 지금 인도 것만."""
    off = float(st.get("plate_offset_mm") or P.TAMP_PLATE_OFFSET)
    out = []
    done = st.get("done")                      # 12-29 (jhk 0149b46): 작업 노드가 직접 다질 때 TampTrack 은 개수(숫자)를 넣음
    for d in done if isinstance(done, list) else []:
        if d.get("area") != st.get("area") or d.get("z_before") is None:
            continue
        za = d.get("z_after")
        out.append((d["spot"], d["x"], d["z_before"] + off, None if za is None else za + off, d.get("settle_mm")))
    return out


def json_key(plan):
    if not plan:
        return None
    return repr([(s.get("x0"), s.get("x1"), s.get("cut"), s.get("z")) for s in plan.get("sweeps") or []] + [plan.get("T")])


# ============================================================================ ② 평탄화 탭: 2D / 3D (2026-12-15)
# 12-15 사용자: "자갈 단면은 2D 에 띄우고 3D 로는 등고선 그려서 3D 맵으로, 등각보기".
#   2D = FlatPanel2D: 평탄화 v2 측정이 있으면 자갈 단면(SandSection), 없으면 예전 회차 그림(FlatView, 지금 chan 의 scraper_node).
#   3D = SandMap3D: 같은 모래 높이(1 mm 칸, 모델로 쓸기 반영)를 인도 폭 방향으로 펼친 높이 지도 + 0.5 mm 등고선, 등각 시점.
#   측정이 인도 가운데 한 줄(x 27점)이라 폭 방향(y)으로는 높이가 같다 → 등고선은 폭을 가로지르는 선으로 나옴.
#   둘 다 set_data(runs, plan, tcp, legacy) 를 받음. legacy = (passes, pass_done, progress, tool, ratio) 예전 FlatView 값.

from PyQt5.QtWidgets import QLabel, QStackedWidget, QVBoxLayout   # noqa: E402

from paving_hmi import view3d as V3   # noqa: E402


class FlatPanel2D(QWidget):
    """12-15 사용자: "반절만 보여줘야지 기존 것도 보여주고" → 위 절반 = 예전 회차 그림(FlatView), 아래 절반 = 자갈 단면.
    12-16: 다지기(다짐판)는 자갈 단면에 겹쳐 그림 (SandSection.set_tamp)."""

    def __init__(self, legacy_view):
        super().__init__()
        self.legacy, self.section = legacy_view, SandSection()
        self.legacy.setMinimumHeight(150)
        self.section.setMinimumHeight(150)
        v = QVBoxLayout(self)
        v.setContentsMargins(0, 0, 0, 0)
        v.setSpacing(4)
        v.addWidget(self.legacy, 1)
        v.addWidget(self.section, 1)

    def set_tamp(self, st, tcp):
        """12-16: 다짐판 노드 상태 → 자갈 단면에 겹쳐 그림 (사용자 "2D 에 자갈 단면이랑 합쳐서")."""
        self.section.set_tamp(st, tcp)

    def set_data(self, runs, plan, tcp=None, legacy=None):
        if legacy:
            self.legacy.set_data(*legacy)
        self.section.set_data(runs, plan, tcp)


class FlatPanel3D(QWidget):
    """3D: 위 절반 = 예전 평탄화 3D(거리·로봇·판, view3d.Flat3D), 아래 절반 = 높이 지도(SandMap3D, 등각). 12-15."""

    def __init__(self):
        super().__init__()
        self.top, self.map = RealFlat3D(), SandMap3D()     # 12-15: 위 = 실제 좌표 작업장 (예전 Flat3D 대신)
        self.top.setMinimumSize(300, 150)
        self.map.setMinimumSize(300, 150)
        v = QVBoxLayout(self)
        v.setContentsMargins(0, 0, 0, 0)
        v.setSpacing(4)
        v.addWidget(self.top, 1)
        v.addWidget(self.map, 1)

    def set_extra(self, **kw):
        pass                          # 실제 좌표 작업장은 시공 계획과 무관하게 같은 자리

    def set_data(self, runs, plan, tcp=None, legacy=None):
        self.top.set_data(runs, plan, tcp, legacy)
        self.map.set_data(runs, plan, tcp, legacy)

    def set_tamp(self, st, tcp):
        """12-16 chan (사용자 "3D 높이 지도에는 탬핑하는 게 안 뜸"): 높이 지도에 다짐판·잰 높이.
        위 칸(실제 좌표 작업장) 모래도 같은 모델로 눌림 (SandLogic._tamp_g)."""
        self.map.set_tamp(st, tcp)
        self.top.set_tamp(st, tcp)

    def intro(self, from_top=True):
        self.top.intro(from_top)
        self.map.intro()

    def animate(self, dt):
        self.top.animate(dt)
        self.map.animate(dt)


if V3.HAVE_3D:
    np, gl = V3.np, V3.gl

    def _ramp(e):
        """T 와의 차이 e [mm] → 색 (낮음 파랑 · T 근처 모래색 · 높음 주황→빨강). e 는 배열."""
        stops = np.array([-3.0, -1.5, 0.0, 1.5, 3.0])
        cols = np.array([[0.16, 0.42, 0.72], [0.45, 0.70, 0.88], [0.90, 0.84, 0.70],
                         [0.93, 0.60, 0.27], [0.75, 0.25, 0.15]])
        e = np.clip(e, stops[0], stops[-1])
        return np.stack([np.interp(e, stops, cols[:, i]) for i in range(3)], axis=-1)

    class SandMap3D(gl.GLViewWidget, SandLogic):
        """인도 자갈 높이 지도 (등각 시점). 단위: 1 = 10 mm. x = 로봇 X(가운데 507 mm 기준), y = 인도 폭 0~8, z = 높이 × EX."""

        EX = Z_EX                    # 12-16 사용자 "둘다 2배로 고정" (그 전 3배). 12-15 사용자: 모래 평균 = 연석 높이 절반, 연석 위로 안 넘음 (그 전 실제 비율·바닥부터)
        CX = (P.FLAT_X_NEAR + P.FLAT_X_FAR) / 2
        WY = 8.0                     # 인도 안쪽 폭 80 mm
        NY = 9
        ELEV, AZIM = 35.26, -55.0    # 등각 (35.26° 내려다봄), 로봇 쪽 벽이 왼쪽 앞
        STEP = 2                     # 2 mm 마다 한 점 (153 x 9)
        HW = 2.5                     # 양 끝 벽 높이 (그림) = 레고 벽 25 mm (flatten.yaml wall_height) × 과장 1

        def __init__(self):
            super().__init__()
            self._init_logic()
            self.setMinimumSize(420, 300)
            self.setBackgroundColor(V3.BG)
            self.opts["fov"] = 8                     # 좁은 화각 = 거의 평행 투영 (등각처럼)
            self.setToolTip("왼쪽 끌기: 돌리기 · 휠: 확대·축소 · 가운데 끌기: 옮기기 · 더블클릭: 등각 시점")
            self.legacy = None
            self._dyn, self.sig = [], None   # 매번 다시 그리는 것 (items 는 GLViewWidget 이 쓰는 이름이라 피함)
            self.hud = QLabel(self)
            self.hud.setStyleSheet("color: #17202a; background: transparent;")
            self.hud.setFont(QFont(FONT, 11, QFont.Bold))
            self.hud.move(12, 8)
            self.leg = QLabel(self)
            self.leg.setStyleSheet("color: #424949; background: rgba(255,255,255,170); padding: 3px;")
            self.leg.setFont(QFont(FONT, 9))
            self.leg.setText("색 = 기준 T 와 차이: <span style='color:#2a6bb8'>■ 낮음(모자람)</span> "
                             "<span style='color:#b8a06e'>■ T 근처</span> <span style='color:#e67e22'>■ 높음(남음)</span>"
                             " · 선 = 0.5 mm 등고선 · 높이 " + (f"차이 {self.EX:g}배 과장" if self.EX != 1 else "실제 비율") + "(연석 2배 높이까지) · 휠 = 확대·축소")
            self.msg = QLabel(self)
            self.msg.setStyleSheet("color: #7f8c8d; background: transparent;")
            self.msg.setFont(QFont(FONT, 13))
            self.msg.setAlignment(Qt.AlignCenter)
            self._static()
            self.intro()
            self.timer = QTimer(self)
            self.timer.timeout.connect(self._tick)
            self.timer.start(33)

        # ---- DualView 가 부르는 것
        def set_extra(self, **kw):
            pass

        def intro(self, from_top=False):
            self.setCameraPosition(pos=QVector3D(0, self.WY / 2, 1.5), distance=self._dist(),
                                   elevation=self.ELEV, azimuth=self.AZIM)

        def _dist(self):
            span = (P.FLAT_X_FAR - P.FLAT_X_NEAR) / 10 + 4
            return span / (2 * math.tan(math.radians(self.opts["fov"] / 2))) * 1.45   # 절반 높이 칸에서도 양 끝 벽까지 보이게

        def mouseDoubleClickEvent(self, ev):
            self.intro()

        def resizeEvent(self, ev):
            super().resizeEvent(ev)
            self.msg.setGeometry(0, 0, self.width(), self.height())
            self.leg.adjustSize()
            self.leg.move(10, self.height() - self.leg.height() - 8)

        def set_data(self, runs, plan, tcp=None, legacy=None):
            self.legacy = legacy
            SandLogic.set_data(self, runs, plan, tcp)

        def _tick(self):
            if self.isVisible() and self._step():
                self._draw()

        def animate(self, dt):          # DualView.set_data 가 부름: 받은 값을 바로 반영
            self._step()
            self._draw()

        # ---- 좌표
        def sx(self, x):
            return (x - self.CX) / 10.0

        def sz(self, z):
            # 12-15 사용자 "연석 위를 넘지 못하게 축소하고 거기서 높이 3배": 모래 평균(ref) = 연석(벽 HW) 높이의 절반,
            #   높이 차이 × EX (12-16 부터 2배, 1 mm → 0.2). 모래 면은 _draw 에서 0 ~ 연석 높이 2배로 자름 (점·날은 같은 식, 안 자름)
            return self.HW * 0.5 + (z - getattr(self, "ref", PARAMS["floor_z"] + 8.0)) / 10.0 * self.EX

        # ---- 바뀌지 않는 것: 바닥판, 양 끝 벽, 뒤쪽 벽
        def _static(self):
            def box(c, x0, x1, y0, y1, z0, z1, opts="opaque"):
                it = V3.FaceMesh(c, opts)
                self.addItem(it)
                V3.put(it, (x0 + x1) / 2, (y0 + y1) / 2, z0, x1 - x0, y1 - y0, z1 - z0)
                return it
            a, b = self.sx(P.FLAT_X_NEAR), self.sx(P.FLAT_X_FAR)
            hw = self.HW                                               # 벽 높이 (그림, 과장된 모래보다 위)
            # 12-15 사용자 "뒤에 공간 있는 것도 제외": 뒤쪽 벽과 바닥판 앞뒤 여백을 없앰 → 모래 덩어리만 (양 끝 벽은 위치 표시로 남김)
            box(V3.rgba("#aeb6bf"), a - 0.8, b + 0.8, 0.0, self.WY, -0.4, 0.0)              # 레고 바닥판
            box(V3.rgba("#7f8c8d"), a - 0.8, a, 0.0, self.WY, 0.0, hw)                       # 로봇 쪽 벽
            box(V3.rgba("#7f8c8d"), b, b + 0.8, 0.0, self.WY, 0.0, hw)                       # 먼 쪽 벽
            for txt, x in (("◀ 로봇 쪽", a - 1.0), ("먼 쪽 ▶", b - 1.0)):
                t = gl.GLTextItem(pos=(x, -3.0, 0.0), text=txt, color=V3.T_DIM, font=QFont(FONT, 10, QFont.Bold))
                self.addItem(t)

        # ---- 다짐판 (12-16 chan)
        def _tamp_sig(self):
            if not self.tamp:
                return None
            st, tcp = self.tamp
            return (st.get("state"), st.get("spot"), st.get("phase"), st.get("press_k"), bool(st.get("holding")),
                    str(st.get("done")), tcp and (round(tcp[0]), round(tcp[2])))

        def _draw_tamp(self):
            """사용자 "3D 높이 지도에는 탬핑하는 게 안 뜸": 자리마다 누르기 전 높이(보라 테)·누른 뒤(초록 판) + ↓mm, 손의 다짐판.
            높이는 자갈 단면과 같이 판 바닥 + 31.2 = TCP 기준 (sand_view.tamp_heights)."""
            st, tcp = self.tamp
            hw = P.TAMP_PLATE[0] / 2
            y0, y1 = self.WY * 0.05, self.WY * 0.95
            cur = st.get("spot") if st.get("state") == "running" else None
            xs = st.get("xs") or []
            if cur and 1 <= cur <= len(xs):                     # 지금 자리: 파란 테 (연석 높이)
                a, b, z = self.sx(xs[cur - 1] - hw), self.sx(xs[cur - 1] + hw), self.HW + 0.05
                self._add(gl.GLLinePlotItem(pos=np.array([(a, y0, z), (b, y0, z), (b, y1, z), (a, y1, z), (a, y0, z)]),
                                            color=(0.18, 0.53, 0.76, 1.0), width=2))
            for spot, x, zb, za, settle in tamp_heights(st):
                a, b = self.sx(x - hw), self.sx(x + hw)
                z = self.sz(zb) + 0.06
                self._add(gl.GLLinePlotItem(pos=np.array([(a, y0, z), (b, y0, z), (b, y1, z), (a, y1, z), (a, y0, z)]),
                                            color=(0.56, 0.27, 0.68, 1.0), width=2))
                if za is not None:
                    pl = V3.FaceMesh(V3.rgba("#1e8449", 0.55), "translucent")
                    self._add(pl)
                    V3.put(pl, (a + b) / 2, self.WY / 2, self.sz(za), b - a, y1 - y0, 0.08)
                if settle is not None:
                    self._add(gl.GLTextItem(pos=((a + b) / 2 - 1.2, -1.2, self.sz(za if za is not None else zb)),
                                            text=f"↓{settle:.2f}", color=(30, 132, 73, 255), font=QFont(FONT, 9, QFont.Bold)))
            if st.get("holding") and tcp is not None and P.FLAT_X_NEAR - 60 < tcp[0] < P.FLAT_X_FAR + 60:
                zp = min(self.sz(tcp[2]), self.HW * 3.0)         # 판 밑면 = TCP (높이 들면 연석 3배에서 자름)
                a, b = self.sx(tcp[0] - hw), self.sx(tcp[0] + hw)
                pl = V3.FaceMesh(V3.rgba("#7d6608"))
                self._add(pl)
                V3.put(pl, (a + b) / 2, self.WY / 2, zp, b - a, self.WY * 0.95, 0.5)
                hd = V3.FaceMesh(V3.rgba("#9a7d0a"))
                self._add(hd)
                V3.put(hd, (a + b) / 2, self.WY / 2, zp + 0.5, 0.8, 0.8, 3.0)

        # ---- 매 변화
        def _clear(self):
            for it in self._dyn:
                self.removeItem(it)
            self._dyn = []

        def _add(self, it):
            if isinstance(it, (gl.GLLinePlotItem, gl.GLScatterPlotItem)):
                it.setGLOptions("translucent")         # 기본(additive)은 흰 배경에서 하얗게 날아감
            self.addItem(it)
            self._dyn.append(it)
            return it

        def _draw(self):
            # 12-15 사용자 "높이 측정 없음 왜 깜빡이냐": 예전엔 여기서 "" 로 지우고, 그림이 바뀔 때만 아래에서 "측정 없음" 을 다시 써서
            # 그림이 그대로인 틱(대부분)마다 지워졌다 써졌다 했음 → 한 곳에서 한 번에 정함
            self.hud.setText(self.headline().replace("자갈 단면", "높이 지도", 1) if self.runs   # 12-15: 3D 제목은 "높이 지도"
                             else "높이 지도 — 높이 측정 없음 (평평하게 표시)")
            self.hud.adjustSize()
            g, bx, cur = self.view_g()                        # 12-15: 잰 점까지 이은 것·평평 포함 (SandLogic.view_g)
            lo, hi = WALL_X
            meas = [q["z"] for r in self.runs for q in r.get("pts", []) if q.get("z") is not None]
            self.ref = float(np.mean(g))                      # 12-15: 모래 평균 = 연석 높이 절반 (sz)
            fb = self.free_blade() if bx is None else None
            sig = (tuple(round(v, 2) for v in g[::self.STEP]), bx and round(bx, 1), fb and (round(fb[0]), round(fb[1])),
                   json_key(self.plan), len(self.runs) and repr([len(r.get("pts", [])) for r in self.runs]),
                   self._tamp_sig())
            if sig == self.sig:
                return
            self.sig = sig
            self._clear()
            self.msg.setText("")
            xs_mm = np.arange(WALL_X[0], WALL_X[1] + 1)
            idx = np.where((xs_mm >= lo) & (xs_mm <= hi))[0][::self.STEP]
            xs_mm = xs_mm[idx]
            zg = np.array(g)[idx]
            T = (self.plan or {}).get("T")
            ref = T if T is not None else float(np.mean(zg))
            X = self.sx(xs_mm)
            Y = np.linspace(0, self.WY, self.NY)
            Zs = np.clip(self.sz(zg), 0.05, self.HW * 2.0)           # 12-15 사용자: 연석 위로 올라가도 되지만 연석 높이 2배까지만
            Z = np.repeat(Zs[:, None], self.NY, axis=1)
            # 색: T 와 차이 + 기울기 음영
            col = _ramp(zg - ref)
            dz = np.gradient(Zs, X)
            shade = np.clip(1.0 - 0.35 * dz, 0.7, 1.15)
            c = np.empty(Z.shape + (4,))
            c[..., :3] = np.clip(col[:, None, :] * shade[:, None, None], 0, 1)
            c[..., 3] = 1.0
            self._add(gl.GLSurfacePlotItem(x=X, y=Y, z=Z, colors=c, shader=None, smooth=True, computeNormals=False))
            # 앞 단면 (y = 0): 모래 속 단면
            n = len(X)
            v = np.zeros((2 * n, 3))
            v[0::2] = np.c_[X, np.zeros(n), np.zeros(n)]
            v[1::2] = np.c_[X, np.zeros(n), Zs]
            f = np.array([[2 * i, 2 * i + 2, 2 * i + 1] for i in range(n - 1)] +
                         [[2 * i + 1, 2 * i + 2, 2 * i + 3] for i in range(n - 1)])
            vc = np.zeros((2 * n, 4))
            vc[0::2] = (0.55, 0.45, 0.30, 1)
            vc[1::2, :3] = col * 0.85
            vc[1::2, 3] = 1
            self._add(gl.GLMeshItem(meshdata=gl.MeshData(vertexes=v, faces=f, vertexColors=vc),
                                    smooth=True, shader=None, glOptions="opaque"))
            # 등고선 0.5 mm: 높이가 x 로만 바뀌므로 각 높이를 지나는 x 에서 폭을 가로지르는 선 + 앞 단면 위 짧은 눈금
            segs, major = [], []
            for lv in np.arange(math.floor(zg.min() * 2) / 2, zg.max() + 1e-6, 0.5):
                for i in range(n - 1):
                    a, b = zg[i], zg[i + 1]
                    if (a - lv) * (b - lv) < 0:
                        t = (lv - a) / (b - a)
                        x = X[i] + (X[i + 1] - X[i]) * t
                        z = self.sz(lv) + 0.03
                        (major if abs(lv - round(lv)) < 1e-6 else segs).extend([(x, 0, z), (x, self.WY, z)])
            if segs:
                self._add(gl.GLLinePlotItem(pos=np.array(segs), color=(0.35, 0.25, 0.12, 0.45), width=1, mode="lines"))
            if major:
                self._add(gl.GLLinePlotItem(pos=np.array(major), color=(0.25, 0.15, 0.05, 0.9), width=2, mode="lines"))
            # 기준 높이 T: 반투명 판의 테두리
            if T is not None:
                a, b, zt = self.sx(WALL_X[0]), self.sx(WALL_X[1]), self.sz(T)
                self._add(gl.GLLinePlotItem(pos=np.array([(a, 0, zt), (b, 0, zt), (b, self.WY, zt), (a, self.WY, zt), (a, 0, zt)]),
                                            color=(0.9, 0.49, 0.13, 1.0), width=2))
                self._add(gl.GLTextItem(pos=(b + 0.9, 0, zt), text=f"T {T:.1f}", color=(202, 111, 30, 255),
                                        font=QFont(FONT, 9, QFont.Bold)))
            # 잰 점 (가운데 줄): 쓸기 전 갈색, 다시 잰 값 초록
            for d in self.runs:
                p_ = np.array([(self.sx(q["x"]), self.WY / 2, self.sz(q["z"]) + 0.05)
                               for q in d.get("pts", []) if q.get("z") is not None])
                if len(p_):
                    c_ = (0.12, 0.52, 0.29, 1) if d.get("tag") == "after" else (0.43, 0.17, 0.0, 1)
                    self._add(gl.GLScatterPlotItem(pos=p_, color=c_, size=6, pxMode=True))
            # 쓸기 계획: 인도 위 화살표 (끝난 것 흐리게, 지금 것 굵게)
            for k, s in enumerate(self.sweeps):
                zz = self.HW + 0.6 + 0.35 * k
                full = _full(s)
                cc = (0.52, 0.57, 0.62, 1) if full else (0.9, 0.49, 0.13, 1)
                if 0 <= self.k and k < self.k:
                    cc = cc[:3] + (0.25,)
                a, b = self.sx(s["x0"]), self.sx(s["x1"])
                dd = 0.5 if b > a else -0.5
                y = self.WY / 2
                self._add(gl.GLLinePlotItem(pos=np.array([(a, y, zz), (b, y, zz), (b, y, zz), (b - dd, y + 0.3, zz),
                                                          (b, y, zz), (b - dd, y - 0.3, zz)]),
                                            color=cc, width=3 if k == self.k else 1.5, mode="lines"))
            if fb:                                            # 쓸기 추적 밖(고속·재기·들고 이동): 관절값 날, 공중이면 떠 있게 (12-15)
                zb = self.sz(fb[1])
                blade = V3.FaceMesh(V3.rgba("#34495e"))
                self._add(blade)
                V3.put(blade, self.sx(fb[0]), self.WY / 2, zb, 0.25, self.WY + 0.4, max(self.HW + 0.4 - zb, 2.0))
                arm = V3.FaceMesh(V3.rgba("#5d6d7e"))
                self._add(arm)
                V3.put(arm, self.sx(fb[0]), self.WY / 2, zb + max(self.HW + 0.4 - zb, 2.0), 0.5, 0.5, 2.0)
            if self.tamp:
                self._draw_tamp()
            # 스크래퍼 날
            if bx is not None and cur is not None:
                zb = self.sz(cur["cut"] + PARAMS["flat_drag_mm"])
                blade = V3.FaceMesh(V3.rgba("#34495e"))
                self._add(blade)
                V3.put(blade, self.sx(bx), self.WY / 2, zb, 0.25, self.WY + 0.4, self.HW + 0.4 - zb)
                arm = V3.FaceMesh(V3.rgba("#5d6d7e"))
                self._add(arm)
                V3.put(arm, self.sx(bx), self.WY / 2, self.HW + 0.4, 0.5, 0.5, 2.0)

    # ======================================================================== 실제 좌표 작업장 (12-15)
    # 사용자 12-15 "위치에 맞게 놔줘, 코드에 파라미터 값 다 있잖아, 거기에 맞춰서 환경 재구성".
    # 로봇 베이스 기준 mm 그대로 놓는다. 값 출처:
    #   레고판·도로·벽 W01~W10·적재대 = docs/parts/system/작업맵/AI_절대좌표.json (physical_base_alignment_verified false)
    #   인도 양 끝 벽 x = 평탄화 실측 354.6 · 659.4 (paving_flatten params: 맵보다 −7.5) → 판 전체를 x −7.5 옮겨 그림
    #   바닥 z = PARAMS["floor_z"] (12-15: GripperDA_v1 기준 11.79, 평탄화 노드 값), 벽 높이 25 (flatten.yaml), 스크래퍼 받침 (504.96, −226.99) (params pick_x/y)
    #   z 기준: M0609 메시 밑면이 base_link −45 mm → 로봇이 놓인 탁자 = z −45. 판(받침 포함)은 −45 ~ 6.2 로 그림 (실물 z 미측정)
    #   로봇은 view3d.RobotArm (관절값 → 두산 URDF) 그대로, 손에 스크래퍼. 모래는 높이 지도와 같은 모델·관절값 날 위치.
    # 12-15: 작업맵·적재대·받침 값은 real3d.py 로 옮김 (①③④ 3D 와 공용)
    Z_TABLE, Z_STUD, WALL_H = -45.0, PARAMS["floor_z"], 25.0

    from paving_hmi.real3d import LOWER_IN, MAP_X_SHIFT, UPPER_IN, RealCell3D

    class RealFlat3D(RealCell3D, SandLogic):
        """② 평탄화 3D 위 칸: 실제 좌표 작업장(real3d.RealCell3D, ①③④ 와 같음) + M0609(관절값) + 스크래퍼 + 아래쪽 인도 모래(모델).
        12-15: 작업장 그리기를 real3d 로 옮김 (모든 3D 탭 공용). 적재대 판도 맵 x 보정(−7.48)을 같이 받음 (전엔 안 받았음)."""

        SAND_SIDES = ()                         # 12-15 실측 "위쪽 하는데 왜 아래쪽에 맵": 양쪽 다 _draw 가 그림 (self.side = 지금 인도에 모델)
        side = "upper"

        def __init__(self):
            RealCell3D.__init__(self, "")
            self._init_logic()
            self.legacy, self.sig, self._dyn = None, None, []

        def sand_top(self, side):
            return Z_STUD + 8                   # 위쪽 인도: 측정 없음 → 평평 (예전과 같음)

        def boxr(self, color, x0, x1, y0, y1, z0, z1, keep=True):
            it = RealCell3D.boxr(self, color, x0, x1, y0, y1, z0, z1)
            if not keep:
                self._dyn.append(it)
            return it

        # ---- DualView·FlatPanel3D 가 부르는 것
        def set_data(self, runs, plan, tcp=None, legacy=None):
            self.legacy = legacy
            SandLogic.set_data(self, runs, plan, tcp)
            if self.arm and not V3.SCRAPER_SOURCE:      # (12-15: hmi_main 의 SCRAPER_SOURCE 가 있으면 그것이 정함) 평탄화 판(스크래퍼)을 쥐고 있을 때만 손에 그림 (작업 노드의 tool 상태)
                self.arm.scraper = bool(legacy) and str(legacy[3]) in ("집음", "사용 중")

        def animate(self, dt):
            self._step()
            self._draw()

        def busy(self):
            return True       # 저절로 공전하지 않음 (Scene3D 는 6 s 손 안 대면 돎. 12-15 실제 좌표 작업장은 고정 시점)

        def _draw(self):
            g, bx, cur = self.view_g()                     # 12-15: 2D·높이 지도와 같은 높이 (슥삭 더미 포함)
            sig = (self.side, None if g is None else tuple(round(v, 2) for v in g[::3]))
            if sig == self.sig and self._dyn:
                return
            self.sig = sig
            for it in self._dyn:
                self.removeItem(it)
            self._dyn = []
            other = UPPER_IN if self.side == "lower" else LOWER_IN                                     # 다른 인도 = 평평
            self._dyn.append(self.boxr(V3.C_SAND, other[0] + MAP_X_SHIFT, other[1] + MAP_X_SHIFT, other[2], other[3],
                                       Z_STUD, Z_STUD + 8, keep=True))
            u = UPPER_IN if self.side == "upper" else LOWER_IN
            y0, y1 = u[2], u[3]
            fy = y0 if self.side == "upper" else y1      # 앞면(단면) = 도로 쪽 (위쪽 인도는 y 작은 쪽, 아래쪽은 큰 쪽)
            if g is None:                      # 측정 전: 평평한 모래
                self._dyn.append(self.boxr(V3.C_SAND, P.FLAT_X_NEAR, P.FLAT_X_FAR, y0, y1, Z_STUD, Z_STUD + 8, keep=True))
                return
            xs_mm = np.arange(WALL_X[0], WALL_X[1] + 1)[::3]
            zg = np.array(g)[::3]
            T = (self.plan or {}).get("T")
            ref = T if T is not None else float(np.mean(zg))
            sxs = np.array([-y1, -y0]) / self.U                         # 장면 x (로봇 −Y) 오름차순
            sys_ = xs_mm / self.U
            Z = np.repeat(((zg - Z_TABLE) / self.U)[None, :], 2, axis=0)
            col = np.empty(Z.shape + (4,))
            col[..., :3] = _ramp(np.repeat((zg - ref)[None, :], 2, axis=0)) * 0.35 + np.array(V3.C_SAND[:3]) * 0.65
            col[..., 3] = 1.0
            top = gl.GLSurfacePlotItem(x=sxs, y=sys_, z=Z, colors=col, shader=None, smooth=True, computeNormals=False)
            self.addItem(top)
            self._dyn.append(top)
            # 앞면 (도로 쪽, 로봇 y = y1): 단면이 보이게
            v = []
            for x, z in zip(sys_, Z[0]):
                v += [(-fy / self.U, x, (Z_STUD - Z_TABLE) / self.U), (-fy / self.U, x, z)]
            v = np.array(v)
            f = []
            for i in range(len(sys_) - 1):
                a = 2 * i
                f += [(a, a + 1, a + 3), (a, a + 3, a + 2)]
            side = gl.GLMeshItem(meshdata=gl.MeshData(vertexes=v, faces=np.array(f)), color=V3.rgba("#c8b07e"),
                                 smooth=False, shader=None, glOptions="opaque")
            self.addItem(side)
            self._dyn.append(side)


    def robot_model_ok():
        from paving_hmi import robot_model
        return robot_model.load() is not None
