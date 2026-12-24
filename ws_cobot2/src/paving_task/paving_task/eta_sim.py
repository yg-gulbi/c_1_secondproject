"""블록 설치 시간 미리 계산 (12-24 chan, ETA 초기값. ~/Desktop/ETA_DISCUSSION.md 결론).

실제 설치 순서 코드(sequence.install)를 그대로 돌리되, 로봇 대신 시간만 더하는 TimingBot 을 씀 → 1초 안에 끝남.
  이동: 직선 거리와 회전 각을 사다리꼴 속도(속도 v·속도%, 가속 2v — RealRobot.go 와 같은 값)로 나눈 시간 + 명령 지연
  힘 재며 내려가기(lower): 시작 전 힘 재기 0.3 s + 느린 속도 이동 + 닿은 뒤 멈춰 재기
  그리퍼·카메라: 고정 시간 (실기에서 재서 고칠 값 → T 아래)
결과는 칸별 단계(집기·내려놓기·누르기) 시간. HMI(eta.py)가 이것을 초기 예측으로 쓰고 실측으로 보정(RLS)함.
기존 순서·로봇 코드는 안 고침 (읽기만).
"""
import math

import numpy as np

from paving_task import plan as PL
from paving_task import sequence as SQ

PHASES = ("집기", "내려놓기", "누르기")
RACK_CAPTURE = (320.0, 15.0, 275.0)     # paving_stock.stock_depth.RACK_CAPTURE 의 XYZ (카메라 없이 쓰려고 복사)
T = {"cmd": 0.12,       # 이동 명령 한 번의 통신·도착 확인 지연
     "path": 0.2,       # 경로 확인 (RealRobot.check_line)
     "grip": 1.0,       # 그리퍼 열기·닫기 한 번 (RG2, 멈출 때까지 기다림)
     "grab": 1.0,       # 깊이 8장 + 컬러 받기 (0.5 s 대기 포함)
     "measure": 0.4,    # 적재대·인도 계산
     "force0": 0.4,     # lower 시작 전 힘 4번 읽기 + 0.3 s
     "contact": 0.35}   # 닿은 뒤 멈춰서 힘 다시 재기 (still)
ROT_V, ROT_A = 90.0, 180.0              # 회전 속도 [deg/s], 가속 (RealRobot.go 의 90, 2x90)


def trap(d, v, a):
    """거리 d 를 최고 속도 v, 가속 a 로 갈 때 시간 (사다리꼴/삼각형)."""
    if d <= 0:
        return 0.0
    if d < v * v / a:
        return 2 * math.sqrt(d / a)
    return d / v + v / a


class TimingBot:
    def __init__(self, counts=None, speed=1.0, refill=6):
        self.counts = list(counts) if counts else [6, 6, 6, 6]
        self.counts = [6 if c is None else int(c) for c in self.counts]
        self.k, self.refill = max(0.01, speed), refill
        self.t, self.pos, self.rot = 0.0, np.array(RACK_CAPTURE), 0.0
        self.w, self.hold, self.best, self.at = 95.0, False, None, (0.0, 0.0)
        self.marks, self.refills = [], 0           # (시각, 순서 번호 또는 None, 단계)
        self.cur, self.d = None, "V"

    # ---- 시간
    def _move(self, p, v, acc, w, path=True):
        p = np.asarray(p[:3], float)
        d = float(np.linalg.norm(p - self.pos))
        vv = max(3.0, v * self.k)
        t = trap(d, vv, acc)
        if path and d > 1 and not (np.abs(p[:2] - self.pos[:2]).max() < 1 and abs(p[2] - self.pos[2]) < 40):
            t += T["path"]
        self.pos = p
        self.t += t + T["cmd"]

    def _turn(self, rot, w=ROT_V):
        if rot is None:
            return 0.0
        d = abs((rot - self.rot + 180) % 360 - 180)
        self.rot = rot
        return trap(d, max(3.0, w * self.k), 2 * w)

    def go(self, p, v):
        t0 = self.t
        tr = self._turn(p[3] if len(p) == 4 else None)
        self._move(p, v, 2 * v, ROT_V)
        self.t = max(self.t, t0 + tr + T["cmd"])

    def lower(self, p, limit, v):
        self.t += T["force0"]
        self._move(p, v, 60.0, 20.0, path=False)
        self.t += T["contact"]
        return False                        # 시간 계산에서는 항상 정상 (닿아서 실패하는 경우는 재시도 확률로 따로)

    # ---- 그리퍼
    def grip_start(self, w):
        pass

    def grip(self, w):
        self.t += T["grip"]
        if w == "close":
            if self.hold:
                return self.w
            if self.best is not None and self.pos[0] < 330:          # 적재대(X 229~280)에서 집음. 인도는 X 355 넘음
                self.hold, self.w = True, sum(SQ.HELD[self.d]) / 2
                self.counts[self.best] -= 1
            else:
                self.w = 1.4                                         # 빈손으로 다묾 (누르기 전)
            return self.w
        self.hold, self.w = False, float(w)
        if float(w) in SQ.OPEN.values():
            self.d = "H" if float(w) == SQ.OPEN["H"] else "V"
        return self.w

    def width(self):
        return self.w

    # ---- 카메라
    def scan(self):
        self.go((*RACK_CAPTURE, None), 250)
        self.t += T["grab"] + T["measure"]
        out = []
        for i, n in enumerate(self.counts):
            x, y = ((280.01, 152.38), (280.01, 40.01), (229.01, 152.38), (229.01, 40.01))[i]
            z = 11.0 + SQ.THICK * n
            out.append({"slot": i + 1, "count": n, "ok": True, "why": "", "defect": None,
                        "top_z": z, "pick": [x, y, z, 90.0] if n else None})
        good = [i for i, n in enumerate(self.counts) if n]
        self.best = max(good, key=lambda i: (self.counts[i], -i)) if good else None
        return out

    def view(self, area="upper"):
        self.go((*PL.BEDS[area]["view"], SQ.Z_HIGH, None), 250)

    def xy(self):
        return tuple(self.pos[:2])

    def height(self):
        return float(self.pos[2])

    # ---- sequence 가 부르는 것
    def phase(self, text, k=None):
        if k is not None:
            self.cur = k
        self.marks.append((self.t, self.cur, text))

    def report_stock(self, slots):
        pass

    def placed(self, k):
        pass

    def ask(self, e):
        if e.code == "NO_STOCK":                    # 다 쓰면 채웠다고 보고 계속 (채우는 시간은 작업자 몫이라 안 셈)
            self.counts, self.refills = [self.refill] * 4, self.refills + 1
            return
        raise e

    def prepare(self, blocks):
        self.t += T["path"]
        for area in dict.fromkeys(b["area"] for b in blocks):
            self.view(area)
            self.t += T["grab"] + T["measure"]
        self.marks.append((self.t, None, "준비끝"))

    def finish(self, area):
        self.marks.append((self.t, None, "끝"))
        self.view(area)


def blocks_for(plan):
    """node.apply 와 같은 방법으로 설치할 블록 목록과 칸 순서."""
    areas = PL.areas(plan)
    codes = {a: PL.pattern_code(plan, a) for a in areas}
    blocks = [b for a in areas for b in PL.layout(codes[a], a)]
    order = PL.cell_order(plan.get("rows", 4), plan.get("cols", 3), len(areas))
    return blocks, order


def simulate(plan, counts=None, speed_pct=100.0):
    """반환 {"blocks": [{"k", "cell", "dir", "집기", "내려놓기", "누르기"}], "prep", "finish", "total", "refills"}.
    plan 이 잘못되면 ValueError/TypeError (node.apply 와 같음)."""
    blocks, order = blocks_for(plan)
    bot = TimingBot(counts, speed_pct / 100.0)
    fin = bot.finish
    bot.finish = lambda: fin(blocks[-1]["area"])
    SQ.install(bot, [dict(b) for b in blocks], set())
    end = bot.t
    out = [{"k": k, "cell": order[k], "dir": b["dir"], **{p: 0.0 for p in PHASES}} for k, b in enumerate(blocks)]
    marks = bot.marks + [(end, None, "_")]
    fin_t = 0.0
    for (t0, k, name), (t1, _, _) in zip(marks, marks[1:]):
        if name in PHASES and k is not None:
            out[k][name] += t1 - t0
        elif name == "끝":
            fin_t += t1 - t0
    prep = next((t for t, _, n in bot.marks if n == "준비끝"), 0.0)
    for r in out:
        for p in PHASES:
            r[p] = round(r[p], 2)
    return {"blocks": out, "prep": round(prep, 2), "finish": round(fin_t, 2), "total": round(end, 2),
            "refills": bot.refills, "speed_pct": speed_pct}


def main():
    import json
    import sys
    plan = {"area": sys.argv[1] if len(sys.argv) > 1 else "upper", "rows": 4, "cols": 3, "pattern": "1",
            "patterns": {"upper": {"id": "1"}, "lower": {"id": "3"}}}
    r = simulate(plan, speed_pct=float(sys.argv[2]) if len(sys.argv) > 2 else 100.0)
    for b in r["blocks"]:
        print(b["k"] + 1, b["dir"], *(f"{p} {b[p]:5.1f}s" for p in PHASES))
    print(json.dumps({k: v for k, v in r.items() if k != "blocks"}, ensure_ascii=False))


if __name__ == "__main__":
    main()
