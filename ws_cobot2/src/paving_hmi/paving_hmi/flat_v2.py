"""② 평탄화 v2 화면 (12-29 chan, 사용자 "평탄화 AR 2D 3D 화면 구성 반영", 구성안 flat_screens.pdf).

평탄화는 v2 하나 (paving_flatten flatten_serve). 계획의 횟수 = 인도 하나의 쓸기 한도 (요청 "last", 1~50).
v2 의 답 /paving/flat_result (TRANSIENT_LOCAL) 을 HMI 가 직접 받아 그림:
  {"req_id", "state": accepted|running|done|rejected|failed, "area"(both 일 때), "strokes", "worst_mm", "measured",
   "phase": "judge"(찍은 지도로 판정·길 계산) | "sweep"(쓸기), "limit", "target_z",
   "map": {"cell", "d": [[목표와 차이 mm | None]], "geom": {"center", "length", "width", "yaw"}} (찍은 지도일 때만),
   "next": [x0, y0, x1, y1] (다음 쓸기 BASE), "pass", "holding", "reason", "areas": {이름: 결과} (both 의 마지막 답)}
세 화면이 같은 V2State 를 그림:
  2D: A 위에서 본 높이 지도(색 = 목표와 차이, 다음 쓸기 화살표) · B 단면(가운데 줄, 높이 배율 sand_view.Z_EX) · C 인도 카드·단계 · 최대 차이 추이 · 찍기 전·후
  3D: 아래 칸 = 높이 지도 면(등각, 높이 sand_view.Z_EX 배, 색), 위 칸 = 지금 3D 작업장(로봇·스크래퍼, sand_view.RealFlat3D)
  AR: 인도 자리 상태색 테두리 + 지도 반투명 + 다음 쓸기 화살표 + 글 상자 (ar_items, ar_view 가 투영)
"""
import html
import json
import math
import re
import os
import time
from types import SimpleNamespace
from collections import deque

import numpy as np
from PyQt5.QtCore import QPointF, QRectF, Qt, QTimer
from PyQt5.QtGui import QColor, QFont, QImage, QPainter, QPainterPath, QPen, QPolygonF, QTransform
from PyQt5.QtWidgets import QVBoxLayout, QWidget

from paving_hmi import protocol as P

FONT = "NanumSquare"
FLAT_RESULT_TOPIC = "/paving/flat_result"
PASS_MM = 1.5                     # v2 합격 기준 (paving_flatten repair.PASS)
RANGE_MM = 3.0                    # 색 끝 (±3 mm)
ORDER = ("lower", "upper")        # v2 의 both 순서
SURF_Z = 27.0                     # 목표 높이를 모를 때 AR 높이 [mm]
COL = {"wait": "#95a5a6", "run": "#e67e22", "pass": "#28b463", "fail": "#c0392b", "ended": "#5d6d7e", "swept": "#2e86c1"}
ENDED = ("pass", "fail", "swept")      # swept: 끝까지 쓸고 잼. 합격 여부는 다진 뒤에 정함 (12-29 사용자 "다진 뒤만 보면 되지")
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


# ---- 12-29 chan (사용자 "너무 각지게 나오네 곡선으로"): 8 mm 칸 값을 보간한 부드러운 그림 한 장
UP = 6                            # 칸 하나를 6×6 화소로 (그 뒤 Qt 가 부드럽게 늘림)


def smooth_grid(d, up=UP):
    """칸 값 [[mm|None]] (칸 가운데 값) → (보간한 값 (nu*up, nv*up), 찍힌 정도 0~1). 못 찍은 칸은 이웃 평균으로 채우고 투명도로 표시."""
    a = np.array([[np.nan if v is None else float(v) for v in row] for row in d], float)
    ok = np.isfinite(a)
    if not ok.any():
        return None, None
    f = np.where(ok, a, np.nanmean(a))
    for _ in range(3):                                        # 못 찍은 칸 = 이웃 평균 (테두리 번짐 줄이기)
        pad = np.pad(np.where(ok, a, np.nan), 1, mode="edge")
        nb = np.nanmean(np.stack([pad[:-2, 1:-1], pad[2:, 1:-1], pad[1:-1, :-2], pad[1:-1, 2:]]), 0) \
            if np.isfinite(pad).any() else f
        f = np.where(ok, a, np.where(np.isfinite(nb), nb, f))
    nu, nv = a.shape
    xu = (np.arange(nu * up) + 0.5) / up - 0.5                 # 화소 가운데의 칸 좌표 (칸 가운데 = 정수)
    xv = (np.arange(nv * up) + 0.5) / up - 0.5

    def lerp(g):                                               # 두 축 선형 보간 (가장자리는 끝 값): 찍힌 정도에만
        g1 = np.array([np.interp(xv, np.arange(nv), row) for row in g])
        return np.array([np.interp(xu, np.arange(nu), col) for col in g1.T]).T
    return cubic(cubic(f, xu, 0), xv, 1), np.clip(lerp(ok.astype(float)) * 1.6 - 0.3, 0.0, 1.0)


def cubic(g, x, axis):
    """한 축 3차 보간 (Catmull-Rom). 칸 경계에서 기울기도 이어져서 줄무늬가 안 생김. x = 칸 좌표 (칸 가운데 = 정수)."""
    g = np.moveaxis(np.asarray(g, float), axis, 0)
    n = g.shape[0]
    i = np.floor(x).astype(int)
    t = (x - i)[:, None] if g.ndim > 1 else x - i
    idx = lambda k: np.clip(i + k, 0, n - 1)                  # noqa: E731  가장자리 = 끝 값
    p0, p1, p2, p3 = g[idx(-1)], g[idx(0)], g[idx(1)], g[idx(2)]
    out = 0.5 * (2 * p1 + (-p0 + p2) * t + (2 * p0 - 5 * p1 + 4 * p2 - p3) * t ** 2 + (-p0 + 3 * p1 - 3 * p2 + p3) * t ** 3)
    return np.moveaxis(out, 0, axis)


AR_LOW, AR_HIGH = (60, 200, 255), (235, 70, 200)   # 범례 대표색
AR_RAMP = ((-3.0, (0, 70, 230)), (-1.5, (40, 170, 255)), (-0.3, (170, 235, 255)),      # 12-29 사용자 "AR 은 그라데이션 없던데"
           (0.3, (255, 190, 235)), (1.5, (240, 80, 200)), (3.0, (170, 0, 130)))       # 낮음 = 연하늘 → 진파랑, 높음 = 연분홍 → 진자홍


def ar_color(z):
    """목표와 차이 z [mm] 배열 → (…, 3) 색 (AR_RAMP 사이 선형)."""
    xs = np.array([k for k, _ in AR_RAMP])
    cs = np.array([c for _, c in AR_RAMP], float)
    zc = np.clip(z, xs[0], xs[-1])
    return np.stack([np.interp(zc, xs, cs[:, i]) for i in range(3)], -1)    # AR: 하늘색 = 낮음(채울 곳), 자홍 = 높음(깎을 곳). 주황 모래와 안 겹침


AR_ALPHA = 110                     # AR 지도 최대 불투명도 (0~255): 모래가 비쳐 보이게


CONTOUR_MM = 0.5                   # 등고선 간격 [mm] (12-29 사용자 "왜 납작하게 나오냐? 등고선이라도")


def z_ex():
    """평탄화 높이 그림 세로 배율 (sand_view.Z_EX 하나로: 2D 단면·3D 높이 지도·날 높이·웹). 12-29 사용자 "2배 주고"."""
    from paving_hmi.sand_view import Z_EX
    return Z_EX


def contour_mask(z, step=CONTOUR_MM):
    """등고선 화소: 이웃과 높이 층(step 간격)이 다른 곳. 0 mm 선(목표 높이)은 따로 굵게. 반환 (선, 0 선)."""
    lv = np.floor(z / step)
    edge = np.zeros(z.shape, bool)
    edge[1:, :] |= lv[1:, :] != lv[:-1, :]
    edge[:, 1:] |= lv[:, 1:] != lv[:, :-1]
    sg = z >= 0
    zero = np.zeros(z.shape, bool)
    zero[1:, :] |= sg[1:, :] != sg[:-1, :]
    zero[:, 1:] |= sg[:, 1:] != sg[:, :-1]
    zero[:-1, :] |= zero[1:, :].copy()                         # 0 선 = 2 화소
    zero[:, :-1] |= zero[:, 1:].copy()
    return edge & ~zero, zero


def map_image(m, up=UP, alpha=255, shade=True, ar=False, contour=True):
    """지도 → QImage. 화소 (x, y) = 인도 안 (u 길이 = x, v 폭 = y, 아래로 v 증가). 빛은 왼쪽 위에서 (높이 1배, 그림자만 살짝).
    ar=True (12-29 사용자 "AR 색이 너무 흐림, 주황 자갈모래라 다른 색"): 목표 근처는 투명, 차이가 클수록 진한 하늘색·자홍."""
    z, ok = smooth_grid(m["d"], up)
    if z is None:
        return None
    t = np.clip(z / RANGE_MM, -1.0, 1.0)
    if ar:
        col = ar_color(z)
        a = np.clip((np.abs(z) - 0.3) / (PASS_MM - 0.3), 0.0, 1.0) ** 0.7 * AR_ALPHA * ok    # 0.3 mm 안 = 투명, 1.5 mm 넘어도 반투명 (12-29 사용자 "너무 진함")
        if contour:                                            # 12-29 사용자 "AR 에도 반영": 등고선 (남색) · 목표 높이 선 (흰색 굵게)
            line, zero = contour_mask(z)
            col = np.where(line[..., None], np.array([25.0, 30.0, 70.0]), col)
            col = np.where(zero[..., None], np.array([255.0, 255.0, 255.0]), col)
            a = np.where(line, 150.0 * ok, a)
            a = np.where(zero, 210.0 * ok, a)
        rgba = np.dstack([col[..., 0], col[..., 1], col[..., 2], a]).astype(np.uint8)
        rgba = np.ascontiguousarray(rgba.transpose(1, 0, 2))
        h, w = rgba.shape[:2]
        return QImage(rgba.data, w, h, 4 * w, QImage.Format_RGBA8888).copy()
    neg, pos = np.clip(-t, 0, 1), np.clip(t, 0, 1)
    r = 255 - 214 * neg - 25 * pos
    g = 255 - 127 * neg - 129 * pos
    b = 255 - 70 * neg - 221 * pos
    if shade:                                                  # 기울기 음영: mm 당 mm 라 작아서 보기용으로 키움 (모양은 그대로)
        cell = m["cell"] / up
        gu, gv = np.gradient(z, cell)
        lit = np.clip(1.0 - 8.0 * (gu * 0.7 - gv * 0.7), 0.88, 1.08)    # 빛 = 왼쪽 위 (그림 위 = v 큰 쪽), 살짝만
        r, g, b = r * lit, g * lit, b * lit
    if contour:                                                # 등고선: 0.5 mm 마다 진하게, 목표(0 mm) 선은 굵은 남색
        line, zero = contour_mask(z)
        k = np.where(line, 0.55, 1.0)
        r, g, b = r * k, g * k, b * k
        r, g, b = np.where(zero, 30, r), np.where(zero, 50, g), np.where(zero, 80, b)
    a = ok * alpha
    rgba = np.dstack([np.clip(c, 0, 255) for c in (r, g, b)] + [a]).astype(np.uint8)
    rgba = np.ascontiguousarray(rgba.transpose(1, 0, 2))      # (v, u, 4): 행 = v
    h, w = rgba.shape[:2]
    img = QImage(rgba.data, w, h, 4 * w, QImage.Format_RGBA8888).copy()
    return img


def draw_relief(p, img, m, iso, ex):
    """지도 그림을 굴곡 있는 면으로: 칸(8 mm)마다 네 모서리 높이(이웃 평균 × ex)로 조각을 원근 맞춤해 그림.
    먼 칸부터 (등각에서 화면 아래 = 가까움). iso(x, y, z) → QPointF."""
    d, c, g = m["d"], m["cell"], m["geom"]
    nu, nv = len(d), len(d[0])
    zc, _ = smooth_grid(d, 1)
    if zc is None:
        return
    pad = np.pad(zc, 1, mode="edge")
    zk = (pad[:-1, :-1] + pad[1:, :-1] + pad[:-1, 1:] + pad[1:, 1:]) / 4 * ex      # (nu+1, nv+1) 모서리
    su, sv = img.width() / nu, img.height() / nv
    pts = [[iso(*to_base(g, i * c, j * c), float(zk[i, j])) for j in range(nv + 1)] for i in range(nu + 1)]
    order = sorted(((i, j) for i in range(nu) for j in range(nv)), key=lambda ij: pts[ij[0]][ij[1]].y())
    p.save()
    p.setRenderHint(QPainter.SmoothPixmapTransform)
    for i, j in order:
        src = QRectF(i * su, j * sv, su, sv)
        T = QTransform()
        if not QTransform.quadToQuad(QPolygonF([src.topLeft(), src.topRight(), src.bottomRight(), src.bottomLeft()]),
                                     QPolygonF([pts[i][j], pts[i + 1][j], pts[i + 1][j + 1], pts[i][j + 1]]), T):
            continue
        p.setTransform(T)
        p.drawImage(src.adjusted(-0.6, -0.6, 0.6, 0.6), img, src.adjusted(-0.6, -0.6, 0.6, 0.6))    # 이음새 안 보이게 살짝 겹침
    p.restore()


def draw_on_quad(p, img, quad, opacity=1.0):
    """그림을 화면의 네 점 (u0v0, u1v0, u1v1, u0v1 순) 에 원근으로 맞춰 그림 (평면이라 정확)."""
    w, h = img.width(), img.height()
    T = QTransform()
    if not QTransform.quadToQuad(QPolygonF([QPointF(0, 0), QPointF(w, 0), QPointF(w, h), QPointF(0, h)]),
                                 QPolygonF(list(quad)), T):
        return False
    p.save()
    p.setRenderHint(QPainter.SmoothPixmapTransform)
    p.setTransform(T, True)
    p.setOpacity(opacity)
    p.drawImage(QPointF(0, 0), img)
    p.restore()
    return True


def smooth_path(pts):
    """점들을 지나는 곡선 (Catmull-Rom → 3차 베지어)."""
    path = QPainterPath(pts[0])
    for k in range(len(pts) - 1):
        p0, p1, p2 = pts[max(k - 1, 0)], pts[k], pts[k + 1]
        p3 = pts[min(k + 2, len(pts) - 1)]
        path.cubicTo(p1 + (p2 - p0) / 6.0, p2 - (p3 - p1) / 6.0, p2)
    return path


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


def judged(m):
    """끝까지 쓸고 잰 결과인지 (못 재거나 스크래퍼를 쥔 채 멈춘 실패가 아님)."""
    return "judged_mm2" in m and not m.get("holding")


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
            r["state"] = "pass" if m.get("pass") else "swept" if judged(m) else "fail"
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
            if m.get("phase") == "judge" and (r["phase"] != "judge" or m.get("measured")):
                r["think"] = time.time()                      # 새 지도로 생각하기 시작한 시각
            r["phase"] = m.get("phase") or r["phase"]
            r["next"] = m.get("next") if m.get("phase") == "sweep" else None
            r["swept"] = r.get("swept") or m.get("phase") == "sweep"     # 12-30: 첫 쓸기부터 스크래퍼를 쥠 (3D 손)
        if st == "running" and m.get("phase") == "sweep" and m.get("expect"):
            r["expect"], r["expect_n"] = m["expect"], m.get("strokes")      # 이 쓸기 뒤의 예상 지도 (LiveSand)
        if m.get("map"):
            r["map"], r["expect"] = m["map"], None
            if r["first"] is None:
                r["first"], r["first_worst"] = m["map"], m.get("worst_mm")
        if m.get("measured") and m.get("worst_mm") is not None:
            n = int(m.get("strokes") or 0)
            if not r["trend"] or r["trend"][-1][0] != n:
                r["trend"].append((n, float(m["worst_mm"])))

    def set_tamped(self, tamped):
        """작업 노드가 다진 뒤 다시 잰 면 {인도: {"lo", "hi", "bad": [칸 번호]}}. 새로 들어온 인도 이름들을 돌려줌."""
        new = []
        for name, d in (tamped or {}).items():
            r = self.areas.get(name)
            if r and r["state"] in ENDED and r.get("tamp") != d:
                r["tamp"], r["state"] = d, "fail" if d.get("bad") else "pass"
                new.append(name)
        return new

    def finished(self, names):
        return bool(names) and all((self.areas.get(a) or {}).get("state") in ENDED for a in names)

    def remain(self, names, feta, limit):
        """② 남은 초 (FlatEta). 끝난 인도 0, 하는 중인 인도는 쓴 횟수만큼 빼고."""
        sec = 0.0
        for a in names:
            r = self.areas.get(a) or {}
            if r.get("state") in (*ENDED, "ended"):
                continue
            sec += feta.area(r.get("limit") or limit, r.get("strokes") or 0 if r.get("state") == "run" else 0)
        return sec

    def chip(self, name):
        """단계 칩 번호 (CHIPS)."""
        r = self.areas.get(name)
        if not r or r["state"] == "wait":
            return 0 if self.accepted and name == (self.cur or name) else -1
        if r["state"] in (*ENDED, "ended"):
            return 3
        return 2 if r["phase"] == "sweep" else 1

    def status_text(self, name, limit=None):
        r = self.areas.get(name)
        lim = (r or {}).get("limit") or limit
        if not r or r["state"] == "wait":
            return "대기" + (f" · 최대 {lim}번" if lim else "")
        if d := r.get("tamp"):
            return (f"다진 뒤 불합격 · 고르지 않은 칸 {', '.join(map(str, d['bad']))}번" if d.get("bad") else "다진 뒤 합격") + f" · 칸 높이 {d['lo']:+.1f} ~ {d['hi']:+.1f} mm"
        w = f" · 최대 차이 {r['worst']:.1f} mm" if r["worst"] is not None else ""
        head = {"run": "쓸기 중" if r["phase"] == "sweep" else "판정·길 계산", "pass": "합격", "fail": "불합격",
                "swept": "쓸기 끝, 다진 뒤 판단", "ended": "끝 · 판정은 양쪽이 끝나면"}[r["state"]]
        return f"{head} · 쓸기 {r['strokes']}" + (f" / 최대 {lim}" if lim else "") + w


class LiveSand:
    """쓰는 동안의 모래 그림 (12-29 사용자 "쓸 때 실시간으로 평평해지는 것"). 날이 지나간 칸부터 v2 가 계산해 둔 쓸기 뒤의
    예상 높이(expect)로 바꿈. 측정이 아니라 예상: 새로 찍은 지도가 오면 그 값으로 다시 맞춤.
    날 높이로 직접 깎던 전 모델은 다음 사진과 잘 안 맞아 (상관 약 0.5, 예상 지도는 처음 다섯 번에 0.7~0.9) 바꿈."""
    TOUCH_MM = 6.0                 # 날끝이 목표보다 이만큼 위 안이면 쓰는 중 (실제 쓸 때 1.1 ~ 5.8 mm)
    HALF = 40.0                    # 날 반 길이 [mm]

    def __init__(self):
        self.g, self.out = {}, {}

    def reset(self):
        self.g, self.out = {}, {}

    def update(self, state, blade, plate=None):
        """blade = 스크래퍼 날 끝 (쥔 동안만, x, y, z, 날 방향 ax, ay), plate = 다짐판 밑면 (다지는 동안만). BASE mm."""
        for name, r in state.areas.items():
            m = r.get("map")
            if not m or not m.get("d"):
                continue
            g = self.g.get(name)
            if g is None or g["key"] != id(m):             # 새로 찍은 지도 → 측정값으로
                z = self.grid(m)
                g = self.g[name] = {"key": id(m), "z": z, "base": z.copy(), "m": m, "exp": None, "n": None, "last": None, "ver": 0}
            self.sweep(g, r, blade if name == state.cur and r.get("state") == "run" else None)
            if plate is not None:
                self.press(g, r, plate)
            key = (round(float(np.nansum(g["z"])), 3), g["ver"])
            if g.get("outkey") != key or name not in self.out:   # 바뀔 때만 새 객체 (그림 쪽이 객체로 다시 그릴지 정함)
                g["outkey"] = key
                self.out[name] = self.view(g)

    @staticmethod
    def grid(m):
        return np.array([[np.nan if v is None else float(v) for v in row] for row in m["d"]], float)

    def sweep(self, g, r, blade):
        e, n = r.get("expect"), r.get("expect_n")
        if e is not None and g["exp"] is not e and len(e.get("d") or []) == g["z"].shape[0]:
            if g["exp"] is not None:                       # 앞 쓸기가 끝났으면 그 예상 전체로, 하지 않은 쓸기면 쓸기 전으로
                g["z"] = g["full"].copy() if n != g["n"] else g["base"].copy()
            full = self.grid(e)
            g["base"] = g["z"].copy()
            g["full"] = np.where(np.isfinite(full), full, g["z"])
            g["exp"], g["n"], g["last"], g["ver"] = e, n, None, g["ver"] + 1
        tz = r.get("target_z")
        if blade is None or tz is None or g["exp"] is None or float(blade[2]) - float(tz) > self.TOUCH_MM:
            g["last"] = None
            return
        geo, c = g["m"]["geom"], g["m"]["cell"]
        u, v = to_local(geo, blade[0], blade[1])
        nu, nv = g["z"].shape
        if not (-c <= u <= nu * c + c and -c <= v <= nv * c + c):
            g["last"] = None
            return
        yaw = math.radians(geo.get("yaw", 0.0))
        ax, ay = (blade[3], blade[4]) if len(blade) >= 5 else (-math.sin(yaw), math.cos(yaw))     # 날이 뻗은 방향 (인도 좌표로)
        du, dv = ax * math.cos(yaw) + ay * math.sin(yaw), -ax * math.sin(yaw) + ay * math.cos(yaw)
        last, g["last"] = g["last"] or (u, v), (u, v)
        U, V = np.meshgrid((np.arange(nu) + .5) * c, (np.arange(nv) + .5) * c, indexing="ij")
        hit = np.zeros(g["z"].shape, bool)
        for t in np.linspace(0.0, 1.0, max(2, int(math.hypot(u - last[0], v - last[1]) / (c / 2)) + 1)):
            pu, pv = U - (last[0] + (u - last[0]) * t), V - (last[1] + (v - last[1]) * t)
            hit |= (abs(pu * du + pv * dv) <= self.HALF) & (abs(pv * du - pu * dv) <= c * 0.75)
        if hit.any():
            g["z"][hit] = g["full"][hit]
            g["touched"] = g["guess"] = True

    PLATE_DOWN = 3.0               # 판 밑면이 목표보다 이만큼 위 안이면 땅에 닿은 것으로 봄
    SNAP_MM = 20.0                 # 판 가장자리가 인도 끝·옆에서 이만큼 안이면 끝까지 눌림 (그림)

    def press(self, g, r, plate):
        """12-29 사용자 "모래 눌리는 것도": 다짐판 밑면(TCP z) 아래 칸을 판 높이까지 누름. 판 밖은 그대로 (그림 모델)."""
        tz = r.get("target_z")
        if tz is None:
            return
        m, c = g["m"], g["m"]["cell"]
        u, v = to_local(m["geom"], plate[0], plate[1])
        pz = float(plate[2]) - float(tz)
        if pz > self.PLATE_DOWN:
            return
        hu, hv = TampTrack.PLATE[0] / 2, TampTrack.PLATE[1] / 2
        nu, nv = g["z"].shape
        L, Wd = nu * c, nv * c
        u0, u1, v0, v1 = u - hu, u + hu, v - hv, v + hv
        # 12-29 사용자 "탬핑 양끝 남는다, 근처 눌리면 눌리게": 판이 끝·옆 가장자리 근처면 그 끝까지 눌린 것으로
        if u0 < self.SNAP_MM:
            u0 = 0.0
        if u1 > L - self.SNAP_MM:
            u1 = L
        if v0 < self.SNAP_MM:
            v0 = 0.0
        if v1 > Wd - self.SNAP_MM:
            v1 = Wd
        for i in range(max(0, int(u0 // c)), min(nu, int(math.ceil(u1 / c)))):
            for j in range(max(0, int(v0 // c)), min(nv, int(math.ceil(v1 / c)))):
                if np.isfinite(g["z"][i, j]) and g["z"][i, j] > pz:
                    g["z"][i, j] = pz
                    g["touched"] = True

    def view(self, g):
        return {"cell": g["m"]["cell"], "geom": g["m"]["geom"], "live": True, "touched": bool(g.get("touched")), "guess": bool(g.get("guess")),
                "d": [[None if not np.isfinite(x) else round(float(x), 2) for x in row] for row in g["z"]]}


V2_TCP_MM = 228.0                  # 플랜지 → GripperDA_v1 (paving_flatten.gripper.LENGTH)
V2_BLADE_MM = 47.3                 # 기준점 → 스크래퍼 날끝 (gripper.BLADE). 플랜지에서 275.3 mm
V2_CAM_HIGH = 9.7                  # 카메라로 잰 높이 − 로봇 높이 (gripper.CAMERA_HIGH). v2 지도·target_z 는 카메라 높이
PLATE_TCP_MM = 35.0                # 판 바닥이 카메라 높이 h 에 닿을 때 TCP z = h + 이 값 (paving_task level.PLATE_TCP)


def v2_tools(q_deg):
    """12-29 사용자 "스크래퍼 방향 제대로, 3D 에서 뚫고 들어감": 관절값 → v2 와 같은 기준의 날끝·판 바닥 (카메라 높이).
    반환 {"blade": [x, y, z, ax, ay], "plate": [x, y, z, ax, ay]} (x, y 로봇 BASE mm, z 카메라 높이 mm,
    (ax, ay) = 공구 x 축의 바닥 방향 = 날이 뻗은 방향, v2 gripper.from_stroke 와 같음). 못 구하면 None.
    예전 HMI 는 플랜지 + 281 mm (TCP 280 시절) 와 로봇 높이로 그려서 날이 약 15 mm 낮게 (2배면 30 mm 파고듦) 보였음."""
    if not q_deg or len(q_deg) < 6:
        return None
    from paving_hmi import robot_model
    m = robot_model.load()
    if m is None:
        return None
    F = m.fk(q_deg[:6])[m.flange]
    ax, ay = float(F[0, 0]), float(F[1, 0])
    n = math.hypot(ax, ay) or 1.0
    tip = F @ np.array([0.0, 0.0, (V2_TCP_MM + V2_BLADE_MM) / 1000.0, 1.0])
    tcp = F @ np.array([0.0, 0.0, V2_TCP_MM / 1000.0, 1.0])
    return {"blade": [tip[0] * 1000.0, tip[1] * 1000.0, tip[2] * 1000.0 + V2_CAM_HIGH, ax / n, ay / n],
            "plate": [tcp[0] * 1000.0, tcp[1] * 1000.0, tcp[2] * 1000.0 - PLATE_TCP_MM, ax / n, ay / n]}


class TampTrack:
    """12-29 chan (jhk b80128a: ② 쓸기 뒤 작업 노드가 인도 전체를 직접 다짐. 다짐판 노드 상태 토픽이 없음):
    동작 글자 "다짐판 집기" / "다지기 i/n" / "다짐판 돌려놓기" 와 관절값 TCP 로 다지기 상태와 두드린 자리를 만듦.
    자리 = 그 "다지기 i/n" 동안 TCP 가 가장 낮았던 곳 (판이 땅에 닿은 곳). 다짐판 노드 상태와 같은 꼴로 돌려줌."""
    RE = re.compile(r"다지기 (\d+)/(\d+)")
    PLATE = (70.0, 76.0)           # 판 [mm] (06_tamper: 길이 방향 70, 폭 방향 76)

    def __init__(self):
        self.reset()

    def reset(self):
        self.st, self.spots, self.cur, self.on = {}, [], None, False

    def update(self, action, tcp):
        a = action or ""
        m = self.RE.search(a)
        if "다짐판 집기" in a:
            if not self.on:                                    # 새 다지기 → 지난 자국 지움
                self.spots, self.cur = [], None
            self.on = True
            self.st = {"state": "running", "phase": "pick", "msg": "다짐판 집기", "done": 0, "spots": 0}
        elif m and self.on:
            i, n = int(m.group(1)), int(m.group(2))
            if self.cur is None or self.cur[0] != i:
                self.cur = (i, None)
            if tcp is not None and (self.cur[1] is None or tcp[2] < self.cur[1][2]):
                self.cur = (i, (float(tcp[0]), float(tcp[1]), float(tcp[2])))
                self.spots = [sp for sp in self.spots if sp[0] != i] + [(i, *self.cur[1][:2])]
            self.st = {"state": "running", "phase": "press", "holding": True, "msg": f"다지기 {i}/{n}",
                       "done": i - 1, "spots": n, "spot": i - 1}
        elif "다짐판 돌려놓기" in a and self.on:
            self.st = dict(self.st, state="running", phase="return", msg="다짐판 돌려놓기", done=self.st.get("spots", 0))
        elif self.on and a:                                    # 다른 동작 → 끝 (자국은 다음 다지기까지 남김)
            self.on = False
            self.st = dict(self.st, state="done", msg="다지기 끝", holding=False)
        return self.st

    def marks(self):
        return [(x, y) for _, x, y in self.spots]


def draw_plate_marks(p, pts, to_px, cur=None):
    """다짐판 자국: 두드린 자리 = 회색 네모, 지금 자리 = 노란 테두리. to_px(x, y) → QPointF (로봇 좌표 → 화면)."""
    hu, hv = TampTrack.PLATE[0] / 2, TampTrack.PLATE[1] / 2
    for k, (x, y) in enumerate(pts):
        q = QPolygonF([to_px(x + a, y + b) for a, b in ((-hu, -hv), (hu, -hv), (hu, hv), (-hu, hv))])
        last = cur and k == len(pts) - 1
        p.setPen(QPen(QColor("#f1c40f" if last else "#5d6d7e"), 2 if last else 1))
        p.setBrush(QColor(90, 100, 110, 45 if last else 20))       # 자국 바탕은 옅게 (지도 색이 보이게)
        p.drawPolygon(q)


THINK = ("높이 지도를 읽는 중", "높은 곳과 낮은 곳을 비교하는 중", "어디를 어느 방향으로 쓸지 계산하는 중")


def thinking(state, now=None):
    """로봇이 찍은 지도로 다음 쓸기를 계산하는 동안만 (제목, 설명). 아니면 None. (12-29 사용자 "Thinking... 띄우자")"""
    r = state.areas.get(state.cur) or {}
    if r.get("state") != "run" or r.get("phase") != "judge" or not r.get("think"):
        return None
    t = max(0.0, (now or time.time()) - r["think"])
    n, lim = int(r.get("strokes") or 0), r.get("limit")
    return ("Thinking" + "." * (1 + int(t * 2.5) % 3),
            THINK[min(int(t / 1.5), len(THINK) - 1)],
            f"{P.AREAS.get(state.cur, state.cur)} · {n + 1}번째 쓸기 계획" + (f" (최대 {lim}번)" if lim and n < lim else "") + f" · {t:.0f}초"
            if not lim or n < lim else f"{P.AREAS.get(state.cur, state.cur)} · 마지막 결과 확인 · {t:.0f}초")


def paint_thinking(w, p, state, rc=None):
    """화면 가운데의 생각 중 카드: 도는 점 8개 + 글. 그리는 동안 스스로 다시 그림."""
    t = thinking(state)
    if t is None:
        return False
    rc = rc or QRectF(w.rect())
    box = QRectF(0, 0, min(340.0, rc.width() - 12), 84)
    box.moveCenter(rc.center())
    p.save()
    p.setPen(QPen(QColor("#8e7cf0"), 2))
    p.setBrush(QColor(23, 28, 48, 225))
    p.drawRoundedRect(box, 12, 12)
    c, k = QPointF(box.left() + 42, box.center().y()), int(time.time() * 10)
    p.setPen(Qt.NoPen)
    for i in range(8):
        a, col = math.pi / 4 * i, QColor("#b8acff")
        col.setAlpha(255 - 30 * ((k - i) % 8))
        p.setBrush(col)
        p.drawEllipse(QPointF(c.x() + 17 * math.cos(a), c.y() + 17 * math.sin(a)), 4, 4)
    x, wd = box.left() + 78, box.width() - 86
    for dy, h, size, bold, col, txt in ((8, 26, 14, True, "#ffffff", t[0]), (36, 18, 9, False, "#d6d0ff", t[1]), (56, 18, 8, False, "#9aa5c4", t[2])):
        p.setFont(QFont(FONT, size, QFont.Bold if bold else QFont.Normal))
        p.setPen(QColor(col))
        p.drawText(QRectF(x, box.top() + dy, wd, h), Qt.AlignLeft | Qt.AlignVCenter, txt)
    p.restore()
    QTimer.singleShot(100, w.update)
    return True


class MapThinking(QWidget):
    """OpenGL 3D 높이 지도 위의 생각 중 카드 (12-29 jhk: FlatMapIso → FlatMapGL 로 바뀌며 3D 에서만 빠졌던 것)."""

    def __init__(self, parent):
        super().__init__(parent)
        self.state = V2State()
        self.setAttribute(Qt.WA_TransparentForMouseEvents)      # 뒤의 3D 를 그대로 돌릴 수 있게
        self.hide()

    def follow(self, state):
        self.state = state
        on = thinking(state) is not None
        if on:
            w = min(352, self.parent().width())
            self.setGeometry((self.parent().width() - w) // 2, max(0, (self.parent().height() - 96) // 2), w, 96)
            self.raise_()
        self.setVisible(on)

    def paintEvent(self, _):
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)
        paint_thinking(self, p, self.state)


class ThinkingCard(QWidget):
    """③ 메꾸기의 생각 중 카드. 부모 화면(2D·3D·AR) 위쪽에 떠 있고 마우스는 통과시킴."""

    def __init__(self, parent):
        super().__init__(parent)
        self.setAttribute(Qt.WA_TransparentForMouseEvents)
        self.state = None
        self.hide()

    def set_think(self, t):
        """t: {"cells", "n": 몇 번째 쓸기, "max"} 또는 None."""
        if not t:
            self.state = None
            return self.hide()
        name, n = f"{t['cells']} 메꾸기", int(t["n"]) - 1
        old = ((self.state and self.state.areas.get(name)) or {})
        since = old["think"] if old.get("strokes") == n else time.time()
        self.state = SimpleNamespace(cur=name, areas={name: {"state": "run", "phase": "judge", "think": since, "strokes": n, "limit": t.get("max")}})
        w = min(352, self.parent().width())
        self.setGeometry((self.parent().width() - w) // 2, 48, w, 92)
        self.show()
        self.raise_()

    def paintEvent(self, _):
        if self.state:
            paint_thinking(self, QPainter(self), self.state)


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
        if m and m.get("d"):                                   # 12-29 chan: 보간한 그림 한 장을 인도 면에 (칸 사각형 대신)
            L, Wd = len(m["d"]) * m["cell"], len(m["d"][0]) * m["cell"]
            q = [(*to_base(geom, u, v), z) for u, v in ((0, 0), (L, 0), (L, Wd), (0, Wd))]
            out.append(("mapimg", q, m))
        txt = "\n".join([f"② {P.AREAS.get(name, name)}"] + state.status_text(name, limit).split(" · ", 1))   # AR 글 상자 220 px: 줄 나눔
        txt = txt.replace(" · 최대 차이 ", " · ").replace("끝\n판정은 양쪽이 끝나면 · ", "끝 · 판정 대기\n")
        out.append(("poly", corners, COL[key], 4, txt, key == "run", 0))
        if r.get("next"):
            x0, y0, x1, y1 = r["next"]
            out.append(("arrow", (x0, y0, z), (x1, y1, z), "#d2b4de"))
    if any(it[0] == "poly" for it in out):                      # 12-29 사용자 "AR 이든 3D 든 쓸기·평탄화 횟수 띄워": 화면 위 크게
        out.append(("banner", stroke_banner(state, plan_areas, limit)))
    return out


def stroke_banner(state, plan_areas, limit=None):
    """인도마다 "위쪽 인도 쓸기 3 / 최대 10회" 를 한 줄로 (지금 쓰는 인도 먼저). [(글, 색)]."""
    names = [a for a in ORDER if a in plan_areas]
    if state.cur in names:
        names = [state.cur] + [a for a in names if a != state.cur]
    out = []
    for a in names:
        r = state.areas.get(a) or {}
        lim = r.get("limit") or limit
        out.append((f"{P.AREAS.get(a, a)} 쓸기 {r.get('strokes') or 0}" + (f" / 최대 {lim}회" if lim else "회"), COL[r.get("state", "wait")]))
    return out


# ---- 그리기
def _qc(rgb, a=255):
    c = QColor(*rgb)
    c.setAlpha(a)
    return c


ORDER_SHOW = ("upper", "lower")          # 2D 에 쌓는 차례: 로봇에서 먼 위쪽 인도가 위


class Flat2DV2(QWidget):
    """2D: A 높이 지도 · B 단면 · C 진행 / 오른쪽 추이·찍기 전후."""

    def __init__(self):
        super().__init__()
        self.state, self.areas, self.limit, self.blade, self.tamp, self.live = V2State(), [], None, None, "", {}
        self.tmarks, self.tcur = [], False
        self.setMinimumHeight(320)

    def set_view(self, state, plan_areas, limit=None, blade=None, tamp="", live=None):
        self.state, self.areas, self.limit, self.blade, self.tamp = state, list(plan_areas), limit, blade, tamp
        self.live = live or {}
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
        # 12-30 사용자 "양쪽이고 왜 한쪽만 하는지 양쪽 다 보여줘야지": 양쪽 인도면 A 지도를 둘 다 (위쪽 인도 위, 아래쪽 인도 아래).
        #   지금 쓰는 인도는 굵은 테두리. B 단면·오른쪽 추이는 지금 인도 것
        names = [a for a in ORDER_SHOW if a in self.areas] or [name]
        hA = max(80.0, (H - 40) * (0.5 if len(names) > 1 else 0.42))
        h1 = (hA - 4) / len(names)
        for k, a in enumerate(names):
            ra = self.state.areas.get(a) or {}
            ya = y + k * h1
            p.setFont(QFont(FONT, 10, QFont.Bold))
            p.setPen(QColor("#1c2833"))
            p.drawText(QRectF(10, ya, lw, 18), Qt.AlignLeft | Qt.AlignVCenter,
                       ("A. " if k == 0 else "") + f"{P.AREAS.get(a, a)} 높이 지도" + (" (찍은 값 − 목표)" if k == 0 else "")
                       + (" · 지금" if len(names) > 1 and a == name else ""))
            lim = ra.get("limit") or self.limit                # 12-29 chan (사용자 "쓸기 횟수 없어졌네"): 크게
            p.setFont(QFont(FONT, 12 if len(names) == 1 else 11, QFont.Bold))
            p.setPen(QColor(COL[ra.get("state", "wait")]) if ra.get("state") not in (None, "wait") else QColor("#566573"))
            p.drawText(QRectF(10, ya - 2, lw, 22), Qt.AlignRight | Qt.AlignVCenter,
                       f"쓸기 {ra.get('strokes', 0)}" + (f" / 최대 {lim}회" if lim else "회"))
            live = self.live.get(a)                            # 날이 깎았거나 판이 누른 뒤: 찍은 지도 + 모델 (실시간)
            live = live if live and live.get("touched") else None
            rc = QRectF(10, ya + 20, lw, h1 - 38)               # 아래 16 = 범례
            self.draw_map(p, rc, live or ra.get("map"), ra.get("next"), big=True)
            if len(names) > 1 and a == name:
                p.setPen(QPen(QColor("#f39c12"), 2.5))
                p.setBrush(Qt.NoBrush)
                p.drawRect(rc.adjusted(-2, -2, 2, 2))
        live = self.live.get(name)
        live = live if live and live.get("touched") else None
        y += hA + 4
        hB = max(50.0, (H - 40) * 0.2)
        p.setFont(QFont(FONT, 9, QFont.Bold))
        p.setPen(QColor("#1c2833"))
        p.drawText(QRectF(10, y, lw, 16), Qt.AlignLeft | Qt.AlignVCenter, f"B. {P.AREAS.get(name, name) + ' ' if len(names) > 1 else ''}단면 (가운데 줄, 높이 {z_ex():g}배) · 날 위치는 관절값"
                   + (" · 예상 높이 (사진을 찍으면 실제 값으로)" if live and live.get("guess") else " · 판이 누른 자리 반영" if live else ""))
        self.draw_section(p, QRectF(10, y + 18, lw, hB - 18), dict(r, map=live or r.get("map")))
        y += hB + 4
        self.draw_progress(p, QRectF(10, y, lw, H - y - 6), name)
        x = W - right - 6
        self.draw_trend(p, QRectF(x, 6, right, (H - 18) * 0.45), r)
        self.draw_before_after(p, QRectF(x, 12 + (H - 18) * 0.45, right, (H - 18) * 0.55), r)
        k = names.index(name) if name in names else 0
        paint_thinking(self, p, self.state, QRectF(10, 26 + k * h1, lw, h1 - 30))

    def draw_map(self, p, rc, m, nxt=None, big=False):
        self._draw_map(p, rc, m, nxt, big)
        b = getattr(self, "blade", None)
        if big and m and m.get("d") and b is not None and len(b) >= 5:     # 12-29: 날 (위에서 본 방향 그대로)
            g = m["geom"]
            sx, sy = rc.width() / max(g["length"], 1), rc.height() / max(g["width"], 1)
            h = FlatMapIso.BLADE_MM / 2
            ends = [to_local(g, b[0] + k * h * b[3], b[1] + k * h * b[4]) for k in (-1, 1)]
            p.save()
            p.setClipRect(rc)
            p.setPen(QPen(QColor("#f1c40f"), 5, Qt.SolidLine, Qt.RoundCap))
            p.drawLine(*[QPointF(rc.left() + u * sx, rc.bottom() - v * sy) for u, v in ends])
            p.setPen(QPen(QColor("#7d6608"), 1.5))
            p.drawLine(*[QPointF(rc.left() + u * sx, rc.bottom() - v * sy) for u, v in ends])
            p.restore()
        if big and m and m.get("d") and getattr(self, "tmarks", None):   # 12-29 chan: 다짐판 자국
            g = m["geom"]
            sx, sy = rc.width() / max(g["length"], 1), rc.height() / max(g["width"], 1)

            def px(x, y):
                u, v = to_local(g, x, y)
                return QPointF(rc.left() + u * sx, rc.bottom() - v * sy)
            inside = [(x, y) for x, y in self.tmarks if -40 <= to_local(g, x, y)[0] <= g["length"] + 40
                      and -40 <= to_local(g, x, y)[1] <= g["width"] + 40]
            p.save()
            p.setClipRect(rc)
            draw_plate_marks(p, inside, px, self.tcur)
            p.restore()

    def _draw_map(self, p, rc, m, nxt=None, big=False):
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
        up = 16 if big else UP                                 # 큰 지도는 촘촘히 (등고선이 번지지 않게)
        if not big:
            pass
        elif getattr(self, "_img_m", None) is not m:           # 지도 객체를 쥐고 있어 같은 id 가 다시 쓰이지 않음
            self._img_m, self._img = m, map_image(m, up)
        img = self._img if big else map_image(m, up)
        if img is not None:                                    # 위 = 먼 쪽(v 큰 쪽), 왼쪽 = 로봇 쪽 (u 작음)
            ex = QRectF(rc.left(), rc.bottom() - nv * c * sy, nu * c * sx, nv * c * sy)
            draw_on_quad(p, img, (ex.bottomLeft(), ex.bottomRight(), ex.topRight(), ex.topLeft()))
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
            p.drawText(QPointF(lx + 214, rc.bottom() + 12), f"· 등고선 {CONTOUR_MM:g} mm · 굵은 남색 = 목표 높이")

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
        sz = sx * z_ex()                                          # 세로 mm = 가로 mm × 배율 (12-29: 2배)
        base = rc.center().y() + 4
        zs, _ = smooth_grid(d, 1)                              # 못 찍은 칸은 이웃 값 (곡선이 끊기지 않게)
        line = [QPointF(rc.left() + (i + 0.5) * c * sx, base - float(zs[i][j]) * sz) for i in range(len(d))]
        line = [QPointF(rc.left(), line[0].y())] + line + [QPointF(rc.right(), line[-1].y())]
        path = smooth_path(line)                               # 12-29 chan: 꺾은선 → 곡선
        fill = QPainterPath(path)
        fill.lineTo(rc.right(), rc.bottom())
        fill.lineTo(rc.left(), rc.bottom())
        fill.closeSubpath()
        p.setPen(Qt.NoPen)
        p.setBrush(QColor("#d5b893"))
        p.drawPath(fill)
        p.setPen(QPen(QColor("#a0784a"), 1.5))
        p.setBrush(Qt.NoBrush)
        p.drawPath(path)
        p.setPen(QPen(QColor("#2e86c1"), 1.2, Qt.DashLine))
        p.drawLine(QPointF(rc.left(), base), QPointF(rc.right(), base))
        p.setFont(QFont(FONT, 8))
        p.setPen(QColor("#2e86c1"))
        tz = r.get("target_z")
        p.drawText(QPointF(rc.right() - 110, base - 4), "목표" + (f" z {tz:.1f}" if tz is not None else ""))
        pl = getattr(self, "plate", None)
        if pl is not None and tz is not None:                 # 12-29: 다짐판 (판 밑면 = TCP, 높이 배율 같게)
            u, v = to_local(g, pl[0], pl[1])
            if -40 <= u <= g["length"] + 40 and -40 <= v <= g["width"] + 40:
                hu = TampTrack.PLATE[0] / 2
                yb = max(rc.top() + 4, base - (float(pl[2]) - tz) * sz)
                p.fillRect(QRectF(rc.left() + (u - hu) * sx, yb - 6, 2 * hu * sx, 6), QColor("#7d6608"))
                p.fillRect(QRectF(rc.left() + u * sx - 3, rc.top() + 2, 6, max(yb - 6 - rc.top() - 2, 0)), QColor("#9a7d0a"))
                p.setPen(QColor("#7d6608"))
                p.drawText(QPointF(rc.left() + (u + hu) * sx + 4, yb - 2), "다짐판")
        if self.blade is not None and tz is not None:          # 12-29: 날끝 높이 그대로 (그 전엔 늘 바닥까지 그려 파고든 것처럼 보임)
            u, v = to_local(g, self.blade[0], self.blade[1])
            if -20 <= u <= g["length"] + 20 and -40 <= v <= g["width"] + 40:
                x = rc.left() + u * sx
                yb = min(max(rc.top() + 14, base - (float(self.blade[2]) - tz) * sz), rc.bottom() - 2)
                p.fillRect(QRectF(x - 2, rc.top() + 2, 4, yb - rc.top() - 2 - 10), QColor("#566573"))
                p.fillRect(QRectF(x - 2.5, yb - 10, 5, 10), QColor("#f1c40f"))
                p.setPen(QColor("#1c2833"))
                p.drawText(QPointF(x + 5, rc.top() + 12), f"날 {float(self.blade[2]) - tz:+.1f} mm")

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
            if lim:                                            # 쓸기 칸: 한도만큼 칸, 쓴 만큼 채움 (예전 회차 칸처럼)
                n = int(r.get("strokes") or 0)
                bw = min(14.0, (box.width() * 0.5 - 8) / lim)
                x0 = box.right() - 8 - bw * lim
                for k in range(int(lim)):
                    cell = QRectF(x0 + k * bw, box.top() + 6, max(bw - 2, 1.5), 10)
                    p.fillRect(cell, QColor(COL[key]) if k < n else QColor("#e5e8e8"))
                p.setFont(QFont(FONT, 8, QFont.Bold))
                p.setPen(QColor("#1c2833"))
                p.drawText(QRectF(x0 - 70, box.top() + 2, 66, 18), Qt.AlignRight | Qt.AlignVCenter, f"{n} / {lim}회")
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
            p.drawText(QPointF(x0, rc.top() + 88), self.tamp if "다지" in self.tamp or "다짐" in self.tamp else f"다지기: {self.tamp}")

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


TRAIL_NEAR_MM = 8.0                # 날 자취는 날끝이 목표에서 이만큼 안일 때만 (든 채 옮길 때는 안 남김)


class FlatMapIso(QWidget):
    """3D 아래 칸: 높이 지도 면 (등각, 높이 1배, 색 = 목표와 차이, 보간한 부드러운 면) + 다음 쓸기 화살표
    + 스크래퍼 날 (관절값 순기구학) 과 지나간 자취. 12-29 chan (사용자 "3d 높이지도 각지게", "스크래퍼 움직이는 거 안 나옴")."""
    TRAIL = 400                    # 자취 점 수 (10 Hz 면 40초)
    BLADE_MM = 80.0                # 그림용 날 길이

    def __init__(self):
        super().__init__()
        self.state, self.areas, self.limit, self.blade = V2State(), [], None, None
        self.trail, self.trail_rid, self.imgs, self.live = deque(maxlen=self.TRAIL), None, {}, {}
        self.setMinimumHeight(150)

    def set_view(self, state, plan_areas, limit=None, blade=None, live=None, **_):
        self.state, self.areas, self.limit, self.blade = state, list(plan_areas), limit, blade
        self.live = live or {}
        if state.rid != self.trail_rid:                       # 새 평탄화 요청 = 자취 새로
            self.trail_rid = state.rid
            self.trail.clear()
        if blade is not None and (not self.trail or math.hypot(blade[0] - self.trail[-1][0], blade[1] - self.trail[-1][1]) > 2.0):
            self.trail.append(tuple(blade[:3]))
        self.update()

    def image(self, name, m):
        if self.imgs.get(name, (None,))[0] is not m:          # 지도가 바뀔 때만 다시 만듦 (객체를 쥐어 id 재사용 없음)
            self.imgs[name] = (m, map_image(m, 12))
        return self.imgs[name][1]

    def paintEvent(self, ev):
        self.paint_map(ev)
        if thinking(self.state):
            paint_thinking(self, QPainter(self), self.state)

    def paint_map(self, ev):
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)
        p.fillRect(self.rect(), QColor("#1c2833"))
        maps = [(a, (self.state.areas.get(a) or {})) for a in ORDER if a in self.areas]
        have = [(a, r) for a, r in maps if r.get("map")]
        p.setFont(QFont(FONT, 9, QFont.Bold))
        p.setPen(QColor("#ecf0f1"))
        p.drawText(QRectF(8, 4, self.width(), 18), Qt.AlignLeft | Qt.AlignVCenter,
                   f"높이 지도 (등각 · 높이 {z_ex():g}배 · 색 = 목표와 차이) · 스크래퍼 날·자취")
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
        tz = None
        for name, r in have:
            m, g = r["map"], r["map"]["geom"]
            tz = r.get("target_z") if r.get("target_z") is not None else tz
            nu, nv = len(m["d"]), len(m["d"][0])
            L, Wd = nu * m["cell"], nv * m["cell"]
            corners = [iso(*to_base(g, u, v), 0) for u, v in ((0, 0), (g["length"], 0), (g["length"], g["width"]), (0, g["width"]))]
            lm = self.live.get(name)
            img = self.image(name, lm if lm and lm.get("touched") else m)
            if img is not None:                               # 12-29: 높이 배율만큼 굴곡을 줘서 면으로 (칸마다 조각)
                draw_relief(p, img, lm if lm and lm.get("touched") else m, iso, z_ex())
            p.setBrush(Qt.NoBrush)
            p.setPen(QPen(QColor(COL[r.get("state", "wait")]), 2))
            p.drawPolygon(QPolygonF(corners))
            p.setPen(QColor("#ecf0f1"))
            p.setFont(QFont(FONT, 8, QFont.Bold))
            at = corners[3] + QPointF(-10, -8)
            p.drawText(QPointF(max(at.x(), 8.0), max(at.y(), 36.0)), f"{P.AREAS.get(name, name)} · {self.state.status_text(name, self.limit)}")    # 제목과 안 겹치게
            if r.get("next"):
                x0, y0, x1, y1 = r["next"]
                Flat2DV2.arrow(p, iso(x0, y0, 2), iso(x1, y1, 2), QColor("#d2b4de"), 3)
        if getattr(self, "tmarks", None):                      # 12-29 chan: 다짐판 자국
            draw_plate_marks(p, self.tmarks, lambda x, y: iso(x, y, 0.5), getattr(self, "tcur", False))
        self.draw_blade(p, iso, tz)
        p.setFont(QFont(FONT, 12, QFont.Bold))                 # 12-29: 쓸기 횟수 (오른쪽 위)
        for k, (t, c) in enumerate(stroke_banner(self.state, self.areas, self.limit)):
            p.setPen(QColor(c))
            p.drawText(QRectF(0, 24 + 20 * k, self.width() - 10, 20), Qt.AlignRight | Qt.AlignVCenter, t)

    def draw_blade(self, p, iso, tz):
        """날 끝 (BASE x, y, z) → 자취 (흐려지는 선) + 날 (인도 폭 방향 막대) + 손목까지 기둥. 높이 = 날 z − 목표 z (1배)."""
        ex = z_ex()                                              # 면과 같은 배율 (날이 면에 닿아 보이게)
        h = (lambda z: max(0.0, min(80.0, (z - tz) * ex))) if tz is not None else (lambda z: 0.0)
        tr = list(self.trail)
        near = (lambda z: tz is not None and z - tz < TRAIL_NEAR_MM)                 # 든 채 옮긴 길은 안 그림
        for a, b, n in zip(tr, tr[1:], range(len(tr))):
            if not (near(a[2]) and near(b[2])):
                continue
            p.setPen(QPen(QColor(241, 196, 15, int(40 + 180 * n / max(len(tr), 1))), 2))
            p.drawLine(iso(a[0], a[1], h(a[2])), iso(b[0], b[1], h(b[2])))
        if self.blade is None:
            return
        x, y, z = self.blade[:3]
        half = self.BLADE_MM / 2
        a, b = iso(x, y - half, h(z)), iso(x, y + half, h(z))    # 날은 인도 폭(Y) 방향으로 섬
        top = iso(x, y, h(z) + 70.0)
        p.setPen(QPen(QColor("#566573"), 4, Qt.SolidLine, Qt.RoundCap))
        p.drawLine(iso(x, y, h(z)), top)
        p.setPen(QPen(QColor("#f4d03f"), 5, Qt.SolidLine, Qt.RoundCap))
        p.drawLine(a, b)
        p.setPen(QColor("#f4d03f"))
        p.setFont(QFont(FONT, 8, QFont.Bold))
        p.drawText(top + QPointF(6, 0), "스크래퍼")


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
            self.view.tmarks, self.view.tcur = snap.get("tamp_marks") or [], bool(snap.get("tamp_on"))
            self.view.plate = snap.get("plate")
            self.view.set_view(snap["state"], snap["areas"], snap.get("limit"), snap.get("blade"), self.tamp, snap.get("live"))


class FlatV2Panel3D(QWidget):
    """3D: 위 = 지금 작업장 3D (로봇·스크래퍼·다지기, sand_view.RealFlat3D), 아래 = 높이 지도 면."""

    def __init__(self):
        super().__init__()
        from paving_hmi.sand_view import RealFlat3D
        self.top, self.map = RealFlat3D(), (FlatMapGL or FlatMapIso)()      # 12-29: 예전 3D 모래 지도처럼 OpenGL 면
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
        self.map.tmarks, self.map.tcur = snap.get("tamp_marks") or [], bool(snap.get("tamp_on"))
        self.map.plate = snap.get("plate")
        self.map.set_view(snap["state"], snap["areas"], snap.get("limit"), snap.get("blade"), snap.get("live"))

    def animate(self, dt):
        self.top.animate(dt)

    def intro(self, from_top=True):
        self.top.intro(from_top)


def contour_segments(Z, xs, ys, levels):
    """격자 Z[i, j] (x = xs[i], y = ys[j]) 의 등고선 선분 (마칭 스퀘어, numpy). 반환 {level: [(x, y), ...] 짝수 개 = 선분}."""
    Z = np.asarray(Z, float)
    X, Y = np.meshgrid(np.asarray(xs, float), np.asarray(ys, float), indexing="ij")
    corner = lambda A: (A[:-1, :-1], A[1:, :-1], A[1:, 1:], A[:-1, 1:])     # noqa: E731  칸 네 모서리 (반시계)
    cx, cy = corner(X), corner(Y)
    out = {}
    for lv in levels:
        cz = corner(Z - lv)
        px, py, ok = [], [], []
        for k in range(4):                                     # 네 변
            z0, z1 = cz[k], cz[(k + 1) % 4]
            hit = (z0 < 0) != (z1 < 0)
            t = np.where(hit, z0 / np.where(hit, z0 - z1, 1.0), 0.0)
            px.append(cx[k] + (cx[(k + 1) % 4] - cx[k]) * t)
            py.append(cy[k] + (cy[(k + 1) % 4] - cy[k]) * t)
            ok.append(hit)
        px, py, ok = (np.stack(a, -1).reshape(-1, 4) for a in (px, py, ok))
        n = ok.sum(1)
        seg = []
        for want in (2, 4):
            sel = n == want
            if not sel.any():
                continue
            idx = np.argsort(~ok[sel], axis=1, kind="stable")[:, :want]          # 지나는 변 먼저
            qx = np.take_along_axis(px[sel], idx, 1)
            qy = np.take_along_axis(py[sel], idx, 1)
            seg.append(np.stack([qx, qy], -1).reshape(-1, 2))
        if seg:
            out[lv] = [tuple(q) for q in np.concatenate(seg)]
    return out


from paving_hmi import view3d as V3      # noqa: E402

if V3.HAVE_3D:
    from PyQt5.QtGui import QVector3D
    from PyQt5.QtWidgets import QLabel
    gl = V3.gl

    class FlatMapGL(gl.GLViewWidget):
        """12-29 chan (사용자 "예전 3D 모래 지도는 잘 그렸으면서"): v2 높이 지도를 예전 SandMap3D 처럼 OpenGL 모래 덩어리로.
        인도마다 따로 (위쪽 인도를 뒤에, 아래쪽을 앞에 나란히). 장면 1 = 10 mm, x = 인도 길이(u, 로봇 쪽 0), y = 폭(v).
        높이 = 연석 반 높이 + (찍은 값 − 목표) × Z_EX. 면 색 = 목표와 차이 (sand_view._ramp) + 기울기 음영, 0.5 mm 등고선
        (1 mm 마다 진하게), 목표 높이 테, 앞 단면, 양 끝 벽, 다음 쓸기 화살표, 스크래퍼 날·자취, 다짐판 자국."""

        HW = 2.5                       # 연석(벽) 높이 25 mm (그림)
        GAP = 6.0                      # 두 인도 사이 (그림, 60 mm)
        UP = 3                         # 칸 하나를 3 x 3 점으로 (보간)
        ELEV, AZIM = 35.26, -55.0

        def __init__(self):
            super().__init__()
            self.setMinimumSize(300, 150)
            self.setBackgroundColor(V3.BG)
            self.opts["fov"] = 8
            self.setToolTip("왼쪽 끌기: 돌리기 · 휠: 확대·축소 · 가운데 끌기: 옮기기 · 더블클릭: 처음 시점")
            self.state, self.areas, self.limit, self.blade, self.live = V2State(), [], None, None, {}
            self.trail, self.trail_rid, self.tmarks, self.tcur = deque(maxlen=FlatMapIso.TRAIL), None, [], False
            self._dyn, self.sig, self.lay, self.fit = [], None, {}, None
            self.hud = QLabel(self)
            self.hud.setStyleSheet("color: #17202a; background: transparent;")
            self.hud.setFont(QFont(FONT, 10, QFont.Bold))
            self.hud.move(10, 6)
            self.leg = QLabel(self)
            self.leg.setStyleSheet("color: #424949; background: rgba(255,255,255,170); padding: 3px;")
            self.leg.setFont(QFont(FONT, 9))
            self.cnt = QLabel(self)
            self.cnt.setStyleSheet("background: rgba(255,255,255,200); padding: 4px 8px; border-radius: 4px;")
            self.cnt.setFont(QFont(FONT, 13, QFont.Bold))
            self.msg = QLabel("아직 찍은 지도 없음", self)
            self.msg.setStyleSheet("color: #7f8c8d; background: transparent;")
            self.msg.setFont(QFont(FONT, 13))
            self.msg.setAlignment(Qt.AlignCenter)
            self.think = MapThinking(self)

        def mouseDoubleClickEvent(self, ev):
            self.fit = None
            self.sig = None
            self.redraw()

        def resizeEvent(self, ev):
            super().resizeEvent(ev)
            self.msg.setGeometry(0, 0, self.width(), self.height())
            self.leg.adjustSize()
            self.leg.move(10, self.height() - self.leg.height() - 8)
            self.cnt.move(self.width() - self.cnt.width() - 10, 6)

        def set_view(self, state, plan_areas, limit=None, blade=None, live=None, **_):
            self.state, self.areas, self.limit, self.blade, self.live = state, list(plan_areas), limit, blade, live or {}
            if state.rid != self.trail_rid:
                self.trail.clear()
                self.trail_rid = state.rid
            if blade is not None and (not self.trail or math.dist(self.trail[-1][:2], blade[:2]) > 2.0):
                self.trail.append(tuple(blade[:3]))
            self.think.follow(state)
            self.redraw()

        # ---- 좌표
        def sz(self, d):
            return self.HW * 0.5 + d / 10.0 * z_ex()

        def to_scene(self, name, x, y):
            """로봇 (x, y) → 그 인도 장면 (x, y). 인도가 없으면 None."""
            L = self.lay.get(name)
            if not L:
                return None
            u, v = to_local(L["geom"], x, y)
            return u / 10.0, L["y0"] + v / 10.0

        def _add(self, it):
            if isinstance(it, (gl.GLLinePlotItem, gl.GLScatterPlotItem)):
                it.setGLOptions("translucent")
            self.addItem(it)
            self._dyn.append(it)

        def box(self, c, x0, x1, y0, y1, z0, z1, opts="opaque"):
            it = V3.FaceMesh(c, opts)
            self._add(it)
            V3.put(it, (x0 + x1) / 2, (y0 + y1) / 2, z0, x1 - x0, y1 - y0, z1 - z0)
            return it

        def scene_angle(self, name, t):
            """공구 x 축 (BASE ax, ay) → 그 인도 장면에서의 각 [deg]. 없으면 0 (장면 x = 인도 길이)."""
            if len(t) < 5:
                return 90.0
            yaw = math.radians(self.lay[name]["geom"].get("yaw", 0.0))
            u = t[3] * math.cos(yaw) + t[4] * math.sin(yaw)
            v = -t[3] * math.sin(yaw) + t[4] * math.cos(yaw)
            return math.degrees(math.atan2(v, u))

        def rbox(self, c, x, y, z0, lx, ly, lz, ang):
            """바닥 가운데 (x, y, z0), 크기 lx (각 ang 방향) x ly x lz 인 상자."""
            from PyQt5.QtGui import QMatrix4x4
            it = V3.FaceMesh(c)
            self._add(it)
            M = QMatrix4x4()
            M.translate(x, y, z0)
            M.rotate(ang, 0, 0, 1)
            M.scale(lx, ly, max(lz, 1e-4))
            it.setTransform(M)
            return it

        def line(self, pts, col, w=2, mode="line_strip"):
            self._add(gl.GLLinePlotItem(pos=np.array(pts, float), color=col, width=w, mode=mode))

        # ---- 그리기
        def redraw(self):
            maps = []
            for a in ORDER[::-1]:                              # 위쪽 인도 = 뒤 (y 큼)
                if a not in self.areas:
                    continue
                r = self.state.areas.get(a) or {}
                m = r.get("map")
                if m and m.get("d"):
                    lm = self.live.get(a)
                    maps.append((a, r, lm if lm and lm.get("touched") else m))
            b = self.blade
            sig = (tuple((a, id(m), r.get("state"), r.get("strokes"), tuple(r.get("next") or ())) for a, r, m in maps), self.limit)
            pl = getattr(self, "plate", None)
            tsig = (b and tuple(round(v) for v in b[:3]), len(self.trail), tuple(self.tmarks), self.tcur,
                    pl and tuple(round(v) for v in pl[:3]))
            if sig == self.sig:                                # 지도 그대로 → 날·자취·자국만 다시 (날은 자주 움직임)
                if tsig != getattr(self, "tsig", None):
                    self.tsig = tsig
                    self.clear_tools()
                    self.draw_tools(maps)
                return
            self.sig, self.tsig = sig, tsig
            self.clear_tools()
            for it in self._dyn:
                self.removeItem(it)
            self._dyn = []
            self.msg.setVisible(not maps)
            ex = z_ex()
            guess = any(m.get("guess") for _, _, m in maps)
            self.hud.setText((f"높이 지도 · 높이 차이 {ex:g}배" if ex != 1 else "높이 지도 · 실제 비율")
                             + (" · 예상 (사진을 찍으면 실제 값으로)" if guess else ""))
            self.hud.adjustSize()
            ban = stroke_banner(self.state, self.areas, self.limit)            # 12-29 사용자 "3D 에도 쓸기 횟수": 오른쪽 위 크게
            self.cnt.setText("<br>".join(f"<span style='color:{c}'>{html.escape(t)}</span>" for t, c in ban))
            self.cnt.adjustSize()
            self.cnt.move(self.width() - self.cnt.width() - 10, 6)
            self.leg.setText("색 = 목표와 차이: <span style='color:#2a6bb8'>■ 낮음(채울 곳)</span> "
                             "<span style='color:#b8a06e'>■ 목표 근처</span> <span style='color:#e67e22'>■ 높음(깎을 곳)</span>"
                             f" · 선 = {CONTOUR_MM:g} mm 등고선 · 주황 테 = 목표 높이 · 휠 = 확대·축소")
            self.leg.adjustSize()
            self.leg.move(10, self.height() - self.leg.height() - 8)
            if not maps:
                return
            from paving_hmi.sand_view import _ramp
            self.lay, y0, span_x = {}, 0.0, 0.0
            for a, r, m in maps[::-1]:                         # 아래쪽 인도부터 앞(y 작음)에
                g = m["geom"]
                self.lay[a] = {"geom": g, "y0": y0, "L": g["length"] / 10.0, "W": g["width"] / 10.0}
                y0 += g["width"] / 10.0 + self.GAP
                span_x = max(span_x, g["length"] / 10.0)
            span_y = y0 - self.GAP
            for a, r, m in maps:
                Lo = self.lay[a]
                z, ok = smooth_grid(m["d"], self.UP)
                if z is None:
                    continue
                c = m["cell"] / 10.0
                nu, nv = z.shape
                xs = (np.arange(nu) + 0.5) * c / self.UP
                ys = Lo["y0"] + (np.arange(nv) + 0.5) * c / self.UP
                Z = np.clip(self.sz(z), 0.05, self.HW * 2.0)
                col = _ramp(z)
                gx, gy = np.gradient(Z, xs, ys - Lo["y0"])
                shade = np.clip(1.0 - 0.6 * (gx * 0.7 - gy * 0.7), 0.72, 1.15)
                cc = np.empty(Z.shape + (4,))
                cc[..., :3] = np.clip(col * shade[..., None], 0, 1)
                cc[..., :3] = cc[..., :3] * ok[..., None] + np.array([0.80, 0.80, 0.78]) * (1 - ok[..., None])   # 못 찍은 곳 = 회색
                cc[..., 3] = 1.0
                self._add(gl.GLSurfacePlotItem(x=xs, y=ys, z=Z, colors=cc, shader=None, smooth=True, computeNormals=False))
                # 앞 단면 (y 작은 쪽): 모래 속
                fz = Z[:, 0]
                v = np.zeros((2 * nu, 3))
                v[0::2] = np.c_[xs, np.full(nu, ys[0]), np.zeros(nu)]
                v[1::2] = np.c_[xs, np.full(nu, ys[0]), fz]
                f = np.array([[2 * i, 2 * i + 2, 2 * i + 1] for i in range(nu - 1)] + [[2 * i + 1, 2 * i + 2, 2 * i + 3] for i in range(nu - 1)])
                vc = np.zeros((2 * nu, 4))
                vc[0::2] = (0.55, 0.45, 0.30, 1)
                vc[1::2, :3] = cc[:, 0, :3] * 0.85
                vc[1::2, 3] = 1
                self._add(gl.GLMeshItem(meshdata=gl.MeshData(vertexes=v, faces=f, vertexColors=vc), smooth=True, shader=None, glOptions="opaque"))
                # 바닥판·양 끝 벽 (로봇 쪽 u = 0, 먼 쪽 u = L)
                yA, yB = Lo["y0"], Lo["y0"] + Lo["W"]
                self.box(V3.rgba("#aeb6bf"), -0.8, Lo["L"] + 0.8, yA, yB, -0.4, 0.0)
                self.box(V3.rgba("#7f8c8d"), -0.8, 0.0, yA, yB, 0.0, self.HW)
                self.box(V3.rgba("#7f8c8d"), Lo["L"], Lo["L"] + 0.8, yA, yB, 0.0, self.HW)
                # 등고선
                lv = np.arange(math.floor(z.min() / CONTOUR_MM) * CONTOUR_MM, z.max() + 1e-6, CONTOUR_MM)
                minor, major = [], []
                for level, seg in contour_segments(z, xs, ys, lv).items():
                    zz = self.sz(level) + 0.03
                    (major if abs(level - round(level)) < 1e-6 else minor).extend((x, y, zz) for x, y in seg)
                if minor:
                    self.line(minor, (0.30, 0.22, 0.12, 0.5), 1, "lines")
                if major:
                    self.line(major, (0.20, 0.12, 0.05, 0.9), 2, "lines")
                zt = self.sz(0.0)                              # 목표 높이 테
                col_s = COL.get(r.get("state", "wait"), "#e67e22")
                q = V3.rgba(col_s)
                self.line([(0, yA, zt), (Lo["L"], yA, zt), (Lo["L"], yB, zt), (0, yB, zt), (0, yA, zt)], (0.9, 0.49, 0.13, 1.0), 2)
                self._add(gl.GLTextItem(pos=(0.0, yB + 0.6, self.HW + 0.6), color=(int(q[0] * 255), int(q[1] * 255), int(q[2] * 255), 255),
                                        text=f"{P.AREAS.get(a, a)} · {self.state.status_text(a, self.limit)}", font=QFont(FONT, 9, QFont.Bold)))
                if r.get("next"):                              # 다음 쓸기 화살표
                    p0, p1 = self.to_scene(a, *r["next"][:2]), self.to_scene(a, *r["next"][2:])
                    zz = self.HW + 0.8
                    dx, dy = p1[0] - p0[0], p1[1] - p0[1]
                    n = math.hypot(dx, dy) or 1.0
                    ux, uy = dx / n, dy / n
                    self.line([(*p0, zz), (*p1, zz), (*p1, zz), (p1[0] - 0.8 * ux + 0.4 * uy, p1[1] - 0.8 * uy - 0.4 * ux, zz),
                               (*p1, zz), (p1[0] - 0.8 * ux - 0.4 * uy, p1[1] - 0.8 * uy + 0.4 * ux, zz)], (0.56, 0.27, 0.68, 1.0), 3, "lines")
            self.draw_tools(maps)
            if self.fit != (span_x, span_y):                   # 지도 놓임이 바뀔 때만 시점을 맞춤 (돌려 본 시점은 유지)
                self.fit = (span_x, span_y)
                d = max(span_x, span_y * 1.6) + 6
                self.setCameraPosition(pos=QVector3D(span_x / 2, span_y / 2, 1.5),
                                       distance=d / (2 * math.tan(math.radians(self.opts["fov"] / 2))) * 1.25,
                                       elevation=self.ELEV, azimuth=self.AZIM)

        def area_at(self, x, y):
            for a in self.lay:
                u, v = to_local(self.lay[a]["geom"], x, y)
                if -60 <= u <= self.lay[a]["geom"]["length"] + 60 and -60 <= v <= self.lay[a]["geom"]["width"] + 60:
                    return a
            return None

        def clear_tools(self):
            for it in getattr(self, "_tools", []):
                self.removeItem(it)
            self._tools = []

        def draw_tools(self, maps):
            keep, self._dyn = self._dyn, []                    # 여기서 더한 것은 _tools 로 (지도와 따로 지움)
            try:
                self._draw_tools(maps)
            finally:
                self._tools, self._dyn = self._dyn, keep

        def _draw_tools(self, maps):
            tz = next((r.get("target_z") for a, r, m in maps if self.state.cur == a and r.get("target_z") is not None), None)
            if tz is None:
                tz = next((r.get("target_z") for a, r, m in maps if r.get("target_z") is not None), None)
            # 다짐판 자국
            hu, hv = TampTrack.PLATE[0] / 20.0, TampTrack.PLATE[1] / 20.0
            for k, (x, y) in enumerate(self.tmarks):
                a = self.area_at(x, y)
                if not a:
                    continue
                sx, sy = self.to_scene(a, x, y)
                last = self.tcur and k == len(self.tmarks) - 1
                zt = self.sz(0.0)                              # 목표 높이 면 바로 위에 판 테두리 (다진 자리)
                self.line([(sx - hu, sy - hv, zt + 0.08), (sx + hu, sy - hv, zt + 0.08), (sx + hu, sy + hv, zt + 0.08),
                           (sx - hu, sy + hv, zt + 0.08), (sx - hu, sy - hv, zt + 0.08)],
                          (0.95, 0.77, 0.06, 1.0) if last else (0.25, 0.30, 0.35, 0.9), 3 if last else 2)
            if tz is None:
                return
            pl = getattr(self, "plate", None)                  # 12-29: 다짐판 (판 밑면 = TCP), 손잡이 기둥
            a = pl is not None and self.area_at(pl[0], pl[1])
            if a:
                sx, sy = self.to_scene(a, pl[0], pl[1])
                zp = min(self.sz(float(pl[2]) - tz), self.HW * 4.0)
                ang = self.scene_angle(a, pl)
                self.rbox(V3.rgba("#7d6608"), sx, sy, zp, 2 * hu, 2 * hv, 0.8, ang)           # 판 (공구 x = 판 길이 70)
                self.rbox(V3.rgba("#9a7d0a"), sx, sy, zp + 0.8, 0.8, 0.8, 6.5, ang)
                self._add(gl.GLTextItem(pos=(sx + hu + 0.3, sy, zp + 1.0), text="다짐판", color=(125, 102, 8, 255), font=QFont(FONT, 9, QFont.Bold)))
            # 스크래퍼 자취·날
            seg, prev = [], None                               # 12-29 사용자 "노란 선 솟아있는 건": 날이 모래 근처일 때만, 든 동안은 끊음
            for t in self.trail:
                a = self.area_at(t[0], t[1])
                cur = (*self.to_scene(a, t[0], t[1]), self.sz(t[2] - tz) + 0.05) if a and t[2] - tz < TRAIL_NEAR_MM else None
                if cur and prev:
                    seg += [prev, cur]
                prev = cur
            if seg:
                self.line(seg, (0.95, 0.77, 0.06, 0.8), 2, "lines")
            b = self.blade
            a = b is not None and self.area_at(b[0], b[1])
            if a:
                sx, sy = self.to_scene(a, b[0], b[1])
                zb = min(self.sz(b[2] - tz), self.HW * 4.0)
                ang = self.scene_angle(a, b)                   # 날 = 공구 x 축 방향 (v2 가 쥐는 대로)
                self.rbox(V3.rgba("#f1c40f"), sx, sy, zb, FlatMapIso.BLADE_MM / 10.0, 0.3, 3.0, ang)     # 날 판 75 x 3 x 30 mm
                self.rbox(V3.rgba("#5d6d7e"), sx, sy, zb + 3.0, 0.6, 0.6, 5.0, ang)
                self._add(gl.GLTextItem(pos=(sx + 0.6, sy, zb + 7.2), text="스크래퍼", color=(183, 149, 11, 255), font=QFont(FONT, 9, QFont.Bold)))
else:
    FlatMapGL = None
