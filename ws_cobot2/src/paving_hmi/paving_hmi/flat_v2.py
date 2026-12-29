"""② 평탄화 v2 화면 (12-29 chan, 사용자 "평탄화 AR 2D 3D 화면 구성 반영", 구성안 flat_screens.pdf).

평탄화는 v2 하나 (paving_flatten flatten_serve). 계획의 횟수 = 인도 하나의 쓸기 한도 (요청 "last", 1~50).
v2 의 답 /paving/flat_result (TRANSIENT_LOCAL) 을 HMI 가 직접 받아 그림:
  {"req_id", "state": accepted|running|done|rejected|failed, "area"(both 일 때), "strokes", "worst_mm", "measured",
   "phase": "judge"(찍은 지도로 판정·길 계산) | "sweep"(쓸기), "limit", "target_z",
   "map": {"cell", "d": [[목표와 차이 mm | None]], "geom": {"center", "length", "width", "yaw"}} (찍은 지도일 때만),
   "next": [x0, y0, x1, y1] (다음 쓸기 BASE), "pass", "holding", "reason", "areas": {이름: 결과} (both 의 마지막 답)}
세 화면이 같은 V2State 를 그림:
  2D: A 위에서 본 높이 지도(색 = 목표와 차이, 다음 쓸기 화살표) · B 단면(가운데 줄, 1배) · C 인도 카드·단계 · 최대 차이 추이 · 찍기 전·후
  3D: 아래 칸 = 높이 지도 면(등각, 높이 1배, 색), 위 칸 = 지금 3D 작업장(로봇·스크래퍼, sand_view.RealFlat3D)
  AR: 인도 자리 상태색 테두리 + 지도 반투명 + 다음 쓸기 화살표 + 글 상자 (ar_items, ar_view 가 투영)
"""
import json
import math
import os
import time

from PyQt5.QtCore import QPointF, QRectF, Qt
from PyQt5.QtGui import QColor, QFont, QPainter, QPen, QPolygonF
from PyQt5.QtWidgets import QVBoxLayout, QWidget

from paving_hmi import protocol as P

FONT = "NanumSquare"
FLAT_RESULT_TOPIC = "/paving/flat_result"
PASS_MM = 1.5                     # v2 합격 기준 (paving_flatten repair.PASS)
RANGE_MM = 3.0                    # 색 끝 (±3 mm)
ORDER = ("lower", "upper")        # v2 의 both 순서
SURF_Z = 27.0                     # 목표 높이를 모를 때 AR 높이 [mm]
COL = {"wait": "#95a5a6", "run": "#e67e22", "pass": "#28b463", "fail": "#c0392b", "ended": "#5d6d7e"}
CHIPS = ("찍기", "판정·길 계산", "쓸기", "끝")


# ---- 계산 (Qt 없이, 시험용)
def diff_color(d):
    """목표와 차이 d [mm] → (r, g, b). 파랑 낮음 · 흰 목표 · 주황 높음."""
    if d is None:
        return (127, 140, 141)
    t = max(-1.0, min(1.0, d / RANGE_MM))
    if t < 0:
        a = -t
        return (int(255 - 214 * a), int(255 - 127 * a), int(255 - 70 * a))
    return (int(255 - 25 * t), int(255 - 129 * t), int(255 - 221 * t))


def to_base(geom, u, v):
    """인도 안 좌표 (u 길이, v 폭) → BASE (x, y). paving_flatten site.Area.to_base 와 같음."""
    c, s = math.cos(math.radians(geom["yaw"])), math.sin(math.radians(geom["yaw"]))
    du, dv = u - geom["length"] / 2, v - geom["width"] / 2
    return geom["center"][0] + c * du - s * dv, geom["center"][1] + s * du + c * dv


def to_local(geom, x, y):
    c, s = math.cos(math.radians(geom["yaw"])), math.sin(math.radians(geom["yaw"]))
    dx, dy = x - geom["center"][0], y - geom["center"][1]
    return c * dx + s * dy + geom["length"] / 2, -s * dx + c * dy + geom["width"] / 2


def load_beds():
    """paving_flatten/config/areas.json 의 인도 자리 → {이름: geom}. 없으면 {}."""
    try:
        from ament_index_python.packages import get_package_share_directory
        path = os.path.join(get_package_share_directory("paving_flatten"), "config", "areas.json")
        with open(path, encoding="utf-8") as f:
            d = json.load(f)
    except Exception:                                   # noqa: BLE001  패키지가 없는 PC
        return {}
    out = {}
    for k in ORDER:
        b = (d.get(k) or {}).get("bed")
        if b:
            out[k] = {"center": [(b["x0"] + b["x1"]) / 2, (b["y0"] + b["y1"]) / 2], "length": b["x1"] - b["x0"],
                      "width": b["y1"] - b["y0"], "yaw": b.get("yaw", 0.0)}
    return out


class V2State:
    """v2 답을 인도별로 모음. 새 req_id 가 오면 처음부터."""

    def __init__(self):
        self.reset()

    def reset(self, rid=None):
        self.rid, self.areas, self.cur, self.t, self.accepted = rid, {}, None, 0.0, False

    def rec(self, name):
        return self.areas.setdefault(name, {"state": "wait", "strokes": 0, "worst": None, "limit": None, "phase": None,
                                            "map": None, "first": None, "first_worst": None, "next": None, "trend": [],
                                            "pass": None, "holding": False, "reason": "", "target_z": None,
                                            "t0": None, "t1": None})

    def feed(self, m, default_area="lower"):
        rid = m.get("req_id")
        if not rid:
            return False
        if rid != self.rid:
            self.reset(rid)
        self.t = time.time()
        st = m.get("state")
        if st == "accepted":
            self.accepted = True
            return True
        parts = m.get("areas") if isinstance(m.get("areas"), dict) else None
        if parts:                                           # both 의 마지막 답: 인도마다 결과
            for name, d in parts.items():
                self._apply(name, dict(d, state=d.get("state", st)), final=True)
            return True
        name = m.get("area") or self.cur or default_area
        self._apply(name, m, final=st in ("done", "rejected", "failed"))
        return True

    def _apply(self, name, m, final):
        r = self.rec(name)
        st = m.get("state")
        if st == "running":
            prev = self.areas.get(self.cur) if self.cur and self.cur != name else None
            if prev and prev["state"] == "run":           # both: 앞 인도 끝. 합격 여부는 양쪽이 끝난 답(areas)에 옴
                prev.update(state="ended", next=None, phase=None, t1=prev["t1"] or time.time())
            self.cur = name
            r["state"] = "run"
            r["t0"] = r["t0"] or time.time()                  # 인도 하나 걸린 시간 (FlatEta 배우기)
        elif final:
            r["state"] = "pass" if m.get("pass") else "fail"
            r["t1"] = r["t1"] or time.time()
            r["next"], r["phase"] = None, None
        for k_in, k in (("strokes", "strokes"), ("worst_mm", "worst"), ("limit", "limit"), ("target_z", "target_z"),
                        ("reason", "reason")):
            if m.get(k_in) is not None:
                r[k] = m[k_in]
        r["holding"] = bool(m.get("holding")) or (r["holding"] and not final)
        if m.get("pass") is not None:
            r["pass"] = bool(m["pass"])
        if st == "running":
            r["phase"] = m.get("phase") or r["phase"]
            r["next"] = m.get("next") if m.get("phase") == "sweep" else None
        if m.get("map"):
            r["map"] = m["map"]
            if r["first"] is None:
                r["first"], r["first_worst"] = m["map"], m.get("worst_mm")
        if m.get("measured") and m.get("worst_mm") is not None:
            n = int(m.get("strokes") or 0)
            if not r["trend"] or r["trend"][-1][0] != n:
                r["trend"].append((n, float(m["worst_mm"])))

    def finished(self, names):
        return bool(names) and all((self.areas.get(a) or {}).get("state") in ("pass", "fail") for a in names)

    def remain(self, names, feta, limit):
        """② 남은 초 (FlatEta). 끝난 인도 0, 하는 중인 인도는 쓴 횟수만큼 빼고."""
        sec = 0.0
        for a in names:
            r = self.areas.get(a) or {}
            if r.get("state") in ("pass", "fail", "ended"):
                continue
            sec += feta.area(r.get("limit") or limit, r.get("strokes") or 0 if r.get("state") == "run" else 0)
        return sec

    def chip(self, name):
        """단계 칩 번호 (CHIPS)."""
        r = self.areas.get(name)
        if not r or r["state"] == "wait":
            return 0 if self.accepted and name == (self.cur or name) else -1
        if r["state"] in ("pass", "fail", "ended"):
            return 3
        return 2 if r["phase"] == "sweep" else 1

    def status_text(self, name, limit=None):
        r = self.areas.get(name)
        lim = (r or {}).get("limit") or limit
        if not r or r["state"] == "wait":
            return "대기" + (f" · 최대 {lim}번" if lim else "")
        w = f" · 최대 차이 {r['worst']:.1f} mm" if r["worst"] is not None else ""
        head = {"run": "쓸기 중" if r["phase"] == "sweep" else "판정·길 계산", "pass": "합격", "fail": "불합격",
                "ended": "끝 · 판정은 양쪽이 끝나면"}[r["state"]]
        return f"{head} · 쓸기 {r['strokes']}" + (f" / 최대 {lim}" if lim else "") + w


def ar_items(state, beds, plan_areas, limit=None):
    """AR 에 그릴 것 (BASE mm): ("poly", 점들, 색, 굵기, 글자, 깜빡임, 채움 알파) / ("arrow", 시작, 끝, 색).
    인도 자리 = v2 지도의 geom (있으면) 아니면 areas.json."""
    out = []
    for name in plan_areas:
        r = state.areas.get(name) or {}
        m = r.get("map")
        geom = (m or {}).get("geom") or beds.get(name)
        if not geom:
            continue
        z = r.get("target_z") or SURF_Z
        key = r.get("state", "wait")
        corners = [(*to_base(geom, u, v), z) for u, v in ((0, 0), (geom["length"], 0), (geom["length"], geom["width"]),
                                                          (0, geom["width"]))]
        if m and m.get("d"):
            c = m["cell"]
            for i, row in enumerate(m["d"]):
                for j, d in enumerate(row):
                    if d is None:
                        continue
                    q = [(*to_base(geom, (i + a) * c, (j + b) * c), z) for a, b in ((0, 0), (1, 0), (1, 1), (0, 1))]
                    out.append(("poly", q, "#%02x%02x%02x" % diff_color(d), 0, "", False, 110))
        txt = "\n".join([f"② {P.AREAS.get(name, name)}"] + state.status_text(name, limit).split(" · ", 1))   # AR 글 상자 220 px: 줄 나눔
        txt = txt.replace(" · 최대 차이 ", " · ").replace("끝\n판정은 양쪽이 끝나면 · ", "끝 · 판정 대기\n")
        out.append(("poly", corners, COL[key], 4, txt, key == "run", 0))
        if r.get("next"):
            x0, y0, x1, y1 = r["next"]
            out.append(("arrow", (x0, y0, z), (x1, y1, z), "#d2b4de"))
    return out


# ---- 그리기
def _qc(rgb, a=255):
    c = QColor(*rgb)
    c.setAlpha(a)
    return c


class Flat2DV2(QWidget):
    """2D: A 높이 지도 · B 단면 · C 진행 / 오른쪽 추이·찍기 전후."""

    def __init__(self):
        super().__init__()
        self.state, self.areas, self.limit, self.blade, self.tamp = V2State(), [], None, None, ""
        self.setMinimumHeight(320)

    def set_view(self, state, plan_areas, limit=None, blade=None, tamp=""):
        self.state, self.areas, self.limit, self.blade, self.tamp = state, list(plan_areas), limit, blade, tamp
        self.update()

    def focus(self):
        s = self.state
        if s.cur in self.areas:
            return s.cur
        done = [a for a in self.areas if (s.areas.get(a) or {}).get("map")]
        return done[-1] if done else (self.areas[0] if self.areas else None)

    def paintEvent(self, ev):
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)
        W, H = self.width(), self.height()
        p.fillRect(self.rect(), QColor("#f4f6f7"))
        name = self.focus()
        if name is None:
            p.setFont(QFont(FONT, 11))
            p.drawText(self.rect(), Qt.AlignCenter, "시공 계획 없음")
            return
        r = self.state.areas.get(name) or {}
        right = max(170.0, W * 0.27)
        lw = W - right - 24
        y = 6.0
        p.setFont(QFont(FONT, 10, QFont.Bold))
        p.setPen(QColor("#1c2833"))
        p.drawText(QRectF(10, y, lw, 18), Qt.AlignLeft | Qt.AlignVCenter,
                   f"A. {P.AREAS.get(name, name)} 높이 지도 (찍은 값 − 목표, 1배)")
        hA = max(80.0, (H - 40) * 0.42)
        self.draw_map(p, QRectF(10, y + 20, lw, hA - 36), r.get("map"), r.get("next"), big=True)
        y += hA + 4
        hB = max(50.0, (H - 40) * 0.2)
        p.setFont(QFont(FONT, 9, QFont.Bold))
        p.setPen(QColor("#1c2833"))
        p.drawText(QRectF(10, y, lw, 16), Qt.AlignLeft | Qt.AlignVCenter, "B. 단면 (가운데 줄, 높이 1배) · 날 위치는 관절값")
        self.draw_section(p, QRectF(10, y + 18, lw, hB - 18), r)
        y += hB + 4
        self.draw_progress(p, QRectF(10, y, lw, H - y - 6), name)
        x = W - right - 6
        self.draw_trend(p, QRectF(x, 6, right, (H - 18) * 0.45), r)
        self.draw_before_after(p, QRectF(x, 12 + (H - 18) * 0.45, right, (H - 18) * 0.55), r)

    def draw_map(self, p, rc, m, nxt=None, big=False):
        p.setPen(QPen(QColor("#2c3e50"), 1.5))
        p.setBrush(QColor("#d5d8dc"))
        if not m or not m.get("d"):
            p.drawRect(rc)
            p.setPen(QColor("#566573"))
            p.setFont(QFont(FONT, 9 if big else 8))
            p.drawText(rc, Qt.AlignCenter, "아직 찍은 지도 없음" if big else "-")
            return
        g, c, d = m["geom"], m["cell"], m["d"]
        nu, nv = len(d), len(d[0]) if d else 0
        sx, sy = rc.width() / max(g["length"], 1), rc.height() / max(g["width"], 1)
        p.setPen(Qt.NoPen)
        for i, row in enumerate(d):
            for j, v in enumerate(row):
                p.setBrush(_qc(diff_color(v)))
                # 위 = 먼 쪽(v 큰 쪽)이 위로 오게 뒤집음, 왼쪽 = 로봇 쪽 (u 작음)
                p.drawRect(QRectF(rc.left() + i * c * sx, rc.bottom() - (j + 1) * c * sy, c * sx + 0.6, c * sy + 0.6))
        p.setBrush(Qt.NoBrush)
        p.setPen(QPen(QColor("#2c3e50"), 1.5))
        p.drawRect(rc)
        if nxt and big:
            a, b = to_local(g, nxt[0], nxt[1]), to_local(g, nxt[2], nxt[3])
            pa = QPointF(rc.left() + a[0] * sx, rc.bottom() - a[1] * sy)
            pb = QPointF(rc.left() + b[0] * sx, rc.bottom() - b[1] * sy)
            self.arrow(p, pa, pb, QColor("#8e44ad"), 3)
            p.setFont(QFont(FONT, 9, QFont.Bold))
            p.setPen(QColor("#6c3483"))
            p.drawText(QPointF((pa.x() + pb.x()) / 2 - 30, (pa.y() + pb.y()) / 2 - 6), "다음 쓸기")
        if big:
            p.setFont(QFont(FONT, 8))
            p.setPen(QColor("#566573"))
            p.drawText(QPointF(rc.left() + 2, rc.bottom() + 12), "로봇 쪽")
            p.drawText(QPointF(rc.right() - 34, rc.bottom() + 12), "먼 쪽")
            lx = rc.center().x() - 70
            for k in range(13):
                p.fillRect(QRectF(lx + k * 11, rc.bottom() + 4, 11, 7), _qc(diff_color(-3 + k * 0.5)))
            p.drawText(QPointF(lx - 40, rc.bottom() + 12), "−3 낮음")
            p.drawText(QPointF(lx + 146, rc.bottom() + 12), "+3 mm 높음")

    @staticmethod
    def arrow(p, a, b, col, w):
        p.setPen(QPen(col, w, Qt.SolidLine, Qt.RoundCap))
        p.drawLine(a, b)
        ang = math.atan2(b.y() - a.y(), b.x() - a.x())
        h = 9
        pts = [b, QPointF(b.x() - h * math.cos(ang - 0.45), b.y() - h * math.sin(ang - 0.45)),
               QPointF(b.x() - h * math.cos(ang + 0.45), b.y() - h * math.sin(ang + 0.45))]
        p.setBrush(col)
        p.drawPolygon(QPolygonF(pts))

    def draw_section(self, p, rc, r):
        p.setPen(QPen(QColor("#bdc3c7"), 1))
        p.setBrush(QColor("#ffffff"))
        p.drawRect(rc)
        m = r.get("map")
        if not m or not m.get("d"):
            return
        g, c, d = m["geom"], m["cell"], m["d"]
        j = len(d[0]) // 2
        sx = rc.width() / max(g["length"], 1)
        sz = sx                                                   # 1배: 세로 mm = 가로 mm
        base = rc.center().y() + 4
        pts = [QPointF(rc.left(), rc.bottom())]
        for i, row in enumerate(d):
            v = row[j] if row[j] is not None else 0.0
            pts.append(QPointF(rc.left() + (i + 0.5) * c * sx, base - v * sz))
        pts.append(QPointF(rc.right(), rc.bottom()))
        p.setPen(QPen(QColor("#a0784a"), 1))
        p.setBrush(QColor("#d5b893"))
        p.drawPolygon(QPolygonF(pts))
        p.setPen(QPen(QColor("#2e86c1"), 1.2, Qt.DashLine))
        p.drawLine(QPointF(rc.left(), base), QPointF(rc.right(), base))
        p.setFont(QFont(FONT, 8))
        p.setPen(QColor("#2e86c1"))
        tz = r.get("target_z")
        p.drawText(QPointF(rc.right() - 110, base - 4), "목표" + (f" z {tz:.1f}" if tz is not None else ""))
        if self.blade is not None:
            u, _ = to_local(g, self.blade[0], self.blade[1])
            if 0 <= u <= g["length"]:
                x = rc.left() + u * sx
                p.fillRect(QRectF(x - 3, rc.top() + 2, 6, base - rc.top() - 2), QColor("#566573"))
                p.setPen(QColor("#1c2833"))
                p.drawText(QPointF(x + 5, rc.top() + 12), "날")

    def draw_progress(self, p, rc, focus):
        p.setFont(QFont(FONT, 9, QFont.Bold))
        p.setPen(QColor("#1c2833"))
        p.drawText(QRectF(rc.left(), rc.top(), rc.width(), 16), Qt.AlignLeft | Qt.AlignVCenter, "C. 진행")
        names = [a for a in ORDER if a in self.areas]
        cw = (rc.width() - 8) * 0.5
        ch = max(26.0, (rc.height() - 22) / max(len(names), 1) - 4)
        for k, name in enumerate(names):
            r = self.state.areas.get(name) or {}
            box = QRectF(rc.left(), rc.top() + 20 + k * (ch + 4), cw, ch)
            key = r.get("state", "wait")
            p.setPen(QPen(QColor(COL[key]), 2 if name == focus else 1))
            p.setBrush(QColor("#ffffff"))
            p.drawRoundedRect(box, 4, 4)
            p.setPen(QColor("#1c2833"))
            p.setFont(QFont(FONT, 9, QFont.Bold))
            p.drawText(box.adjusted(6, 2, -4, -box.height() / 2), Qt.AlignLeft | Qt.AlignVCenter, P.AREAS.get(name, name))
            p.setFont(QFont(FONT, 8))
            p.drawText(box.adjusted(6, box.height() / 2 - 2, -4, -2), Qt.AlignLeft | Qt.AlignVCenter,
                       self.state.status_text(name, self.limit) + (" · 스크래퍼를 쥔 채 멈춤" if r.get("holding") else ""))
            lim = r.get("limit") or self.limit
            if lim:
                bar = QRectF(box.right() - 90, box.top() + 6, 82, 7)
                p.fillRect(bar, QColor("#e5e8e8"))
                p.fillRect(QRectF(bar.left(), bar.top(), bar.width() * min(1.0, (r.get("strokes") or 0) / lim), bar.height()),
                           QColor(COL[key]))
        x0 = rc.left() + cw + 8
        p.setFont(QFont(FONT, 8, QFont.Bold))
        p.setPen(QColor("#1c2833"))
        p.drawText(QPointF(x0, rc.top() + 32), "지금 단계")
        k = self.state.chip(focus) if focus else -1
        bw = (rc.width() - cw - 12) / len(CHIPS)
        for i, t in enumerate(CHIPS):
            b = QRectF(x0 + i * bw, rc.top() + 38, bw - 4, 18)
            p.setPen(Qt.NoPen)
            p.setBrush(QColor("#e67e22" if i == k else "#d5d8dc"))
            p.drawRoundedRect(b, 3, 3)
            p.setPen(QColor("#ffffff" if i == k else "#2c3e50"))
            p.setFont(QFont(FONT, 8))
            p.drawText(b, Qt.AlignCenter, t)
        p.setPen(QColor("#566573"))
        p.drawText(QPointF(x0, rc.top() + 72), "평탄화 중 일시정지 안 됨 · 멈추려면 [정지]")
        if self.tamp:
            p.drawText(QPointF(x0, rc.top() + 88), f"다지기: {self.tamp}")

    def draw_trend(self, p, rc, r):
        p.setPen(QPen(QColor("#bdc3c7"), 1))
        p.setBrush(QColor("#ffffff"))
        p.drawRoundedRect(rc, 4, 4)
        p.setPen(QColor("#1c2833"))
        p.setFont(QFont(FONT, 8, QFont.Bold))
        p.drawText(QRectF(rc.left() + 6, rc.top() + 2, rc.width(), 16), Qt.AlignLeft | Qt.AlignVCenter, "최대 차이 추이 (찍을 때마다)")
        tr = r.get("trend") or []
        lim = max(r.get("limit") or 10, max([n for n, _ in tr] or [1]))
        top = max(5.0, max([w for _, w in tr] or [0]) * 1.1)
        g = rc.adjusted(10, 22, -10, -16)
        y = lambda w: g.bottom() - w / top * g.height()               # noqa: E731
        p.setPen(QPen(QColor("#28b463"), 1, Qt.DashLine))
        p.drawLine(QPointF(g.left(), y(PASS_MM)), QPointF(g.right(), y(PASS_MM)))
        p.setFont(QFont(FONT, 7))
        p.drawText(QPointF(g.right() - 56, y(PASS_MM) - 3), f"합격 {PASS_MM} mm")
        pts = [QPointF(g.left() + n / lim * g.width(), y(w)) for n, w in tr]
        p.setPen(QPen(QColor("#e67e22"), 2))
        for a, b in zip(pts, pts[1:]):
            p.drawLine(a, b)
        p.setBrush(QColor("#e67e22"))
        for q in pts:
            p.drawEllipse(q, 2.5, 2.5)
        p.setPen(QColor("#566573"))
        p.drawText(QPointF(g.left(), rc.bottom() - 4), f"쓸기 0 → {lim}번 (가로) · mm (세로)")

    def draw_before_after(self, p, rc, r):
        p.setPen(QPen(QColor("#bdc3c7"), 1))
        p.setBrush(QColor("#ffffff"))
        p.drawRoundedRect(rc, 4, 4)
        p.setPen(QColor("#1c2833"))
        p.setFont(QFont(FONT, 8, QFont.Bold))
        p.drawText(QRectF(rc.left() + 6, rc.top() + 2, rc.width(), 16), Qt.AlignLeft | Qt.AlignVCenter, "찍기 전 · 지금")
        h = (rc.height() - 52) / 2
        for k, (m, cap) in enumerate(((r.get("first"), f"쓸기 0번 · 최대 {r['first_worst']:.1f} mm" if r.get("first_worst") is not None else "처음"),
                                      (r.get("map"), f"쓸기 {r.get('strokes', 0)}번 · 최대 {r['worst']:.1f} mm" if r.get("worst") is not None else "지금"))):
            box = QRectF(rc.left() + 6, rc.top() + 20 + k * (h + 16), rc.width() - 12, h)
            self.draw_map(p, box, m)
            p.setFont(QFont(FONT, 7))
            p.setPen(QColor("#566573"))
            p.drawText(QPointF(box.left(), box.bottom() + 11), cap)


class FlatMapIso(QWidget):
    """3D 아래 칸: 높이 지도 면 (등각, 높이 1배, 색 = 목표와 차이) + 다음 쓸기 화살표."""

    def __init__(self):
        super().__init__()
        self.state, self.areas, self.limit = V2State(), [], None
        self.setMinimumHeight(150)

    def set_view(self, state, plan_areas, limit=None, **_):
        self.state, self.areas, self.limit = state, list(plan_areas), limit
        self.update()

    def paintEvent(self, ev):
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)
        p.fillRect(self.rect(), QColor("#1c2833"))
        maps = [(a, (self.state.areas.get(a) or {})) for a in ORDER if a in self.areas]
        have = [(a, r) for a, r in maps if r.get("map")]
        p.setFont(QFont(FONT, 9, QFont.Bold))
        p.setPen(QColor("#ecf0f1"))
        p.drawText(QRectF(8, 4, self.width(), 18), Qt.AlignLeft | Qt.AlignVCenter, "높이 지도 (등각 · 높이 1배 · 색 = 목표와 차이)")
        if not have:
            p.drawText(self.rect(), Qt.AlignCenter, "아직 찍은 지도 없음")
            return
        geoms = [r["map"]["geom"] for _, r in have]
        xs = [to_base(g, u, v)[0] for g in geoms for u, v in ((0, 0), (g["length"], g["width"]))]
        ys = [to_base(g, u, v)[1] for g in geoms for u, v in ((0, 0), (g["length"], g["width"]))]
        cx, cy = (min(xs) + max(xs)) / 2, (min(ys) + max(ys)) / 2
        span = max(max(xs) - min(xs), (max(ys) - min(ys)) * 1.6, 1.0)
        k = self.width() * 0.8 / span
        ox, oy = self.width() / 2, self.height() / 2 + 10

        def iso(x, y, z):                                         # 로봇 X → 오른쪽 아래, Y → 오른쪽 위
            dx, dy = (x - cx) * k, (y - cy) * k
            return QPointF(ox + dx * 0.87 + dy * 0.6, oy + dx * 0.35 - dy * 0.5 - z * k)
        for name, r in have:
            m, g = r["map"], r["map"]["geom"]
            c, d = m["cell"], m["d"]
            quads = []
            for i, row in enumerate(d):
                for j, v in enumerate(row):
                    z = [0.0 if (x is None) else x for x in (v,)][0]
                    pts = [iso(*to_base(g, (i + a) * c, (j + b) * c), z) for a, b in ((0, 0), (1, 0), (1, 1), (0, 1))]
                    quads.append((-(j - i), pts, v))
            for _, pts, v in sorted(quads, key=lambda q: q[0]):
                p.setPen(QPen(QColor(120, 130, 135, 120), 0.4))
                p.setBrush(_qc(diff_color(v)))
                p.drawPolygon(QPolygonF(pts))
            corners = [iso(*to_base(g, u, v), 0) for u, v in ((0, 0), (g["length"], 0), (g["length"], g["width"]), (0, g["width"]))]
            p.setBrush(Qt.NoBrush)
            p.setPen(QPen(QColor(COL[r.get("state", "wait")]), 2))
            p.drawPolygon(QPolygonF(corners))
            p.setPen(QColor("#ecf0f1"))
            p.setFont(QFont(FONT, 8, QFont.Bold))
            p.drawText(corners[3] + QPointF(-10, -8), f"{P.AREAS.get(name, name)} · {self.state.status_text(name, self.limit)}")
            if r.get("next"):
                x0, y0, x1, y1 = r["next"]
                Flat2DV2.arrow(p, iso(x0, y0, 2), iso(x1, y1, 2), QColor("#d2b4de"), 3)


class FlatV2Panel2D(QWidget):
    """DualView 2D 자리. set_data(snap) 한 벌로 받음 (snap = MainWindow.flat_snap)."""

    def __init__(self):
        super().__init__()
        self.view = Flat2DV2()
        v = QVBoxLayout(self)
        v.setContentsMargins(0, 0, 0, 0)
        v.addWidget(self.view)
        self.tamp = ""

    def set_extra(self, **kw):
        pass

    def set_tamp(self, st, tcp=None):
        st = st or {}
        self.tamp = "" if not st.get("state") or st.get("state") == "idle" else \
            f"{st.get('msg') or st.get('state')}" + (f" ({st.get('done')}/{st.get('spots')})" if st.get("spots") else "")

    def set_data(self, snap=None, *a, **kw):
        if snap:
            self.view.set_view(snap["state"], snap["areas"], snap.get("limit"), snap.get("blade"), self.tamp)


class FlatV2Panel3D(QWidget):
    """3D: 위 = 지금 작업장 3D (로봇·스크래퍼·다지기, sand_view.RealFlat3D), 아래 = 높이 지도 면."""

    def __init__(self):
        super().__init__()
        from paving_hmi.sand_view import RealFlat3D
        self.top, self.map = RealFlat3D(), FlatMapIso()
        self.top.setMinimumSize(300, 150)
        v = QVBoxLayout(self)
        v.setContentsMargins(0, 0, 0, 0)
        v.setSpacing(4)
        v.addWidget(self.top, 1)
        v.addWidget(self.map, 1)

    def set_extra(self, **kw):
        pass

    def set_tamp(self, st, tcp):
        self.top.set_tamp(st, tcp)

    def set_data(self, snap=None, *a, **kw):
        if not snap:
            return
        self.top.set_data(snap.get("runs"), snap.get("fplan"), snap.get("blade"), snap.get("legacy"))
        self.map.set_view(snap["state"], snap["areas"], snap.get("limit"))

    def animate(self, dt):
        self.top.animate(dt)

    def intro(self, from_top=True):
        self.top.intro(from_top)
