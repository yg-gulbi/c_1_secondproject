"""④ 깊이 단차 결과 그림 (2026-12-28 chan, 사용자 "단차검사 할때 이렇게 측정하는데 이걸 2D 3D ar에 반영").

작업 노드(block_place_stock, jhk a26eab8)가 깊이로 잰 결과는 /paving/inspect_result 의 csv 칸에 결과 파일 경로
(~/c1_logs/depth_step/depth_시각.json, 옆에 같은 이름 .npz = 깊이 원본·K·카메라 자세)로 온다. HMI 는 그 파일을 직접 읽는다
(사용자 "a": 팀원 코드 안 고침 → HMI 와 작업 노드가 같은 PC 일 때만 보임. 파일이 없으면 칸 색만 예전처럼).

  칸 자리·줄눈 자리: paving_inspect 의 scene()·joints() 그대로 (검사 그림 depth_step_view.render 와 같은 BASE 좌표)
  높이 지도: render 와 같은 계산 (깊이 프레임 중앙값 → BASE 점 → 기준면에서 벗어난 높이, 1 mm 격자). .npz 가 없으면 칸 높이로 평평하게
  칸 번호: 결과의 #n (그 인도 설치 번호) → HMI 번호 = 인도 순서 × 칸 수 + n (hmi_state.pos_index 와 같은 규칙)

그림: DepthMap2D (④ 2D 아래 칸, 롤러 단면 자리), DepthMap3D (④ 3D 아래 칸, 평탄화처럼 위 = 로봇 장면), ar_items (AR 줄눈).
색: 높이 = 파랑(-4) · 흰색(0) · 빨강(+4 mm), 줄눈 = 초록 합격 · 빨강 넘음 · 노랑 애매(재측정) · 회색 못 잼. 넘음·애매는 깜빡임.
"""
import json
import math
import os
import threading

import numpy as np
from PyQt5.QtCore import QPointF, QRectF, Qt, QTimer
from PyQt5.QtGui import QColor, QFont, QImage, QPainter, QPen, QPolygonF
from PyQt5.QtWidgets import QWidget

FONT = "NanumSquare"
RANGE = 4.0                                   # 색 범위 ±mm (검사 그림과 같음)
MARGIN = 6.0                                  # 블록 바깥 여유 mm
J_OK, J_OVER, J_UNC, J_MISS = "OK", "OVER", "UNCERTAIN", "MISSING"
J_COLOR = {J_OK: "#27a844", J_OVER: "#d9342b", J_UNC: "#e8a800", J_MISS: "#8a8a8a"}
J_KO = {J_OK: "합격", J_OVER: "넘음", J_UNC: "애매(재측정)", J_MISS: "못 잼"}
BLINK = (J_OVER, J_UNC)
BLINK_S = 0.4                                 # 켜짐·꺼짐 각 0.4 s (AR 지금 자리 반짝임과 같은 박자)


def heat_rgb(dev):
    """높이(mm, NaN 가능) 배열 → RGB uint8. 파랑-흰색-빨강 (depth_step_view._colors 와 같은 색, RGB 순서)."""
    t = np.clip(np.nan_to_num(dev) / RANGE, -1, 1)[..., None]
    hi, lo, mid = np.array([215, 60, 50.]), np.array([40, 110, 200.]), np.array([245, 245, 245.])
    out = np.where(t >= 0, mid + (hi - mid) * t, mid - (lo - mid) * t)
    out[~np.isfinite(dev)] = (200, 203, 207)
    return out.astype(np.uint8)


def hmi_no(area_index, cid, per):
    return area_index * per + int(cid)


def inside(px, py, quad):
    """점들이 볼록 사각형 안인가 (꼭짓점 순서 무관하게 같은 쪽)."""
    s = []
    for k in range(4):
        (x0, y0), (x1, y1) = quad[k], quad[(k + 1) % 4]
        s.append((x1 - x0) * (py - y0) - (y1 - y0) * (px - x0))
    s = np.stack(s)
    return (s >= 0).all(0) | (s <= 0).all(0)


def _geometry(area, code, shift=(0.0, 0.0)):
    """paving_inspect 설정·코드로 칸 꼭짓점 {cid: (4,2)} 와 줄눈 [(a, b, [가운데, 끝1, 끝2])] (BASE mm).
    shift: 검사가 블록 자리를 영상에 맞춘 양 (결과의 shift_mm, 인도 좌표 u·v mm). 12-30 사용자 "블럭에 그리게 해주면 안됨, 임의로 그린거잖아":
    예전엔 설계 자리(scene) 그대로 그려 실제 블록과 어긋났음 → 검사(measure_aligned)와 같게 옮긴 자리에 그림."""
    from paving_inspect.depth_hmi import DepthInspect
    from paving_inspect.depth_step import joints
    from paving_inspect.depth_step_node import scene
    from paving_inspect.pattern_cells import cell_size
    di = DepthInspect(None)
    cells, frame, block = scene(di.insp, area, [], code, di.cfg["layout"])
    du, dv = (float(q) for q in (shift or (0.0, 0.0))[:2])
    for c in cells:                                  # depth_step.measure_aligned 의 move() 와 같음
        c.center_uv = (c.center_uv[0] + du, c.center_uv[1] + dv)
    boxes = {}
    for c in cells:
        u, v = c.center_uv
        a, b = (q / 2 for q in cell_size(c, block))
        boxes[c.cell_id] = np.array([frame.to_base(u + i * a, v + j * b) for i, j in ((1, 1), (1, -1), (-1, -1), (-1, 1))])
    edge = float(di.cfg["surface"]["edge_mm"])
    return boxes, [(a, b, [tuple(q) for q in xys]) for a, b, xys in joints(cells, frame, block, edge)]


def _grid(npz, res, bbox):
    """render 와 같은 높이 지도 (1 mm). bbox = (x0, y0, x1, y1). 반환 (격자[행=+Y 위부터, 열=+X], x0, y1)."""
    with np.load(npz) as z:
        d, K, T = z["depths"].astype(np.float32), z["K"], z["T"]
    d[d == 0] = np.nan
    seen = np.isfinite(d).any(0)
    v, u = np.nonzero(seen)
    with np.errstate(all="ignore"):
        zz = np.nanmedian(d[:, v, u], 0).astype(float)
    p = T[:3, :3] @ np.stack([(u - K[0, 2]) * zz / K[0, 0], (v - K[1, 2]) * zz / K[1, 1], zz]) + T[:3, 3:4]
    x0, y0, x1, y1 = bbox
    gw, gh = int(math.ceil(x1 - x0)), int(math.ceil(y1 - y0))
    gx, gy = np.floor(p[0] - x0).astype(int), np.floor(y1 - p[1]).astype(int)
    k = (gx >= 0) & (gx < gw) & (gy >= 0) & (gy < gh)
    ref = (res.get("level") or {}).get("coef")
    dev = p[2, k] - ((ref[0] * p[0, k] + ref[1] * p[1, k] + ref[2]) if ref else (np.median(p[2, k]) if k.any() else 0.0))
    s, n = np.zeros((gh, gw)), np.zeros((gh, gw))
    np.add.at(s, (gy[k], gx[k]), dev)
    np.add.at(n, (gy[k], gx[k]), 1)
    return np.where(n > 0, s / np.maximum(n, 1), np.nan)


def load(path, geometry=_geometry):
    """결과 파일 → 그릴 값 dict. 칸·줄눈 자리를 못 구하면 ValueError."""
    with open(path, encoding="utf-8") as f:
        r = json.load(f)
    area, code = r.get("area") or "upper", str(r.get("pattern") or "2")
    shift = r.get("shift_mm") or (0.0, 0.0)
    try:
        boxes, jgeo = geometry(area, code, shift)
    except TypeError:                               # 시험용 geometry(area, code)
        boxes, jgeo = geometry(area, code)
    cells = {c["cell_id"]: c for c in r.get("cells") or []}
    jres = {(j["cell_a"], j["cell_b"]): j for j in r.get("joints") or []}
    allp = np.concatenate(list(boxes.values()))
    (x0, y0), (x1, y1) = allp.min(0) - MARGIN, allp.max(0) + MARGIN
    bbox = (float(x0), float(y0), float(x1), float(y1))
    grid, real = None, False
    npz = os.path.splitext(path)[0] + ".npz"
    if os.path.exists(npz):
        try:
            grid, real = _grid(npz, r, bbox), True
        except Exception:                        # noqa: BLE001  깨진 원본이면 칸 높이로
            grid = None
    gh, gw = int(math.ceil(y1 - y0)), int(math.ceil(x1 - x0))
    gx, gy = np.meshgrid(x0 + np.arange(gw) + 0.5, y1 - np.arange(gh) - 0.5)
    inb = np.zeros((gh, gw), bool)
    flat = np.full((gh, gw), np.nan)
    for cid, b in boxes.items():
        m = inside(gx, gy, b)
        inb |= m
        dev = (cells.get(cid) or {}).get("dev_mm")
        if dev is not None:
            flat[m] = dev
    if grid is None:
        grid = flat
    joints = []
    for a, b, xys in jgeo:
        j = jres.get((a, b)) or {}
        st = j.get("status") or J_UNC
        tilt = j.get("cause") == "tilt"
        val = j.get("worst_mm") if tilt else j.get("step_mm")
        joints.append({"a": a, "b": b, "status": st, "val": val, "tilt": tilt,
                       "high": (a if (val or 0) > 0 else b) if val is not None else None,
                       "mid": xys[0], "p0": xys[1], "p1": xys[2], "err": j.get("err_mm"), "reason": j.get("reason")})
    return {"path": path, "area": area, "pattern": code, "boxes": boxes, "cells": cells, "joints": joints,
            "grid": grid, "inb": inb, "real": real, "bbox": bbox, "level": r.get("level") or {},
            "judge": r.get("judge") or {}, "tol": (r.get("joint") or {}).get("limit_mm")}


def joint_text(j, no):
    """검사 그림과 같은 줄눈 글자: '2.9 H5 T' (단차 mm · 높은 블록 HMI 번호 · 기울어짐)."""
    if j["val"] is None:
        return "-"
    return f"{abs(j['val']):.1f} H{no(j['high'])}" + (" T" if j["tilt"] else "")


def blink_on(t):
    return int(t / BLINK_S) % 2 == 0


def encode(res, names, per, seq=0, step=2):
    """웹으로 보낼 그림 값 (protocol.DEPTH_VIEW_TOPIC). 높이 격자는 step mm 로 줄이고 int8 (mm × 20)."""
    import base64
    out = []
    for a, d in enumerate(res):
        if not d:
            out.append(None)
            continue
        no = lambda cid, a=a: hmi_no(a, cid, per)               # noqa: E731
        g = d["grid"][step // 2::step, step // 2::step]
        q = np.where(np.isfinite(g), np.clip(np.round(np.nan_to_num(g) * 20), -127, 127), -128).astype(np.int8)
        x0, y0, x1, y1 = d["bbox"]
        out.append({"name": names[a] if a < len(names) else d["area"], "area": d["area"], "real": d["real"],
                    "bbox": [round(v, 1) for v in d["bbox"]],
                    "boxes": [[no(cid), [[round(float(x), 1), round(float(y), 1)] for x, y in b],
                               (d["cells"].get(cid) or {}).get("dev_mm") if (d["cells"].get(cid) or {}).get("status") == J_OK else None]
                              for cid, b in d["boxes"].items()],
                    "joints": [{"p0": [round(v, 1) for v in j["p0"]], "p1": [round(v, 1) for v in j["p1"]],
                                "mid": [round(v, 1) for v in j["mid"]], "status": j["status"], "text": joint_text(j, no)}
                               for j in d["joints"]],
                    "grid": {"w": int(q.shape[1]), "h": int(q.shape[0]), "step": step, "x0": round(x0, 1), "y1": round(y1, 1),
                             "b64": base64.b64encode(q.tobytes()).decode()}})
    return {"seq": seq, "per": per, "areas": out}


class DepthStore:
    """인도마다 마지막 결과. want(path) 는 바로 돌아오고 읽기는 따로 (깊이 원본 압축 풀기가 길어 화면이 멈추지 않게)."""

    def __init__(self, loader=load):
        self.loader = loader
        self.by_area, self.err = {}, {}
        self.busy, self.ver = set(), 0
        self.lock = threading.Lock()

    def clear(self):
        with self.lock:
            self.by_area, self.err = {}, {}
            self.ver += 1

    def want(self, path, sync=False):
        if not path or not str(path).endswith(".json"):
            return False
        with self.lock:
            if path in self.busy or path in self.err or any(d["path"] == path for d in self.by_area.values()):
                return False
            self.busy.add(path)
            ver = self.ver
        if sync:
            self._load(path, ver)
        else:
            threading.Thread(target=self._load, args=(path, ver), daemon=True).start()
        return True

    def _load(self, path, ver):
        try:
            d, e = (self.loader(path) if os.path.exists(path) else None), (None if os.path.exists(path) else "파일 없음 (작업 노드가 다른 PC?)")
        except Exception as ex:                  # noqa: BLE001
            d, e = None, f"{type(ex).__name__}: {ex}"
        with self.lock:
            self.busy.discard(path)
            if ver != self.ver:
                return                           # 그 사이 새 계획
            if d is not None:
                self.by_area[d["area"]] = d
                self.ver += 1
            else:
                self.err[path] = e

    def results(self, areas):
        with self.lock:
            return [self.by_area.get(a) for a in areas]


class DepthMap2D(QWidget):
    """④ 2D 아래 칸: 높이 지도 위에 칸 윤곽·높이·줄눈. 왼쪽 = 로봇 쪽, 오른쪽 = +X, 위 = +Y, 양쪽 인도는 위아래 (위 격자와 같은 배치)."""

    def __init__(self):
        super().__init__()
        self.setMinimumHeight(170)
        self.res, self.names, self.per, self.note = [], [], 0, ""
        self.imgs = {}
        self.timer = QTimer(self)
        self.timer.timeout.connect(self._blink)
        self.on = True

    def set_depth(self, res, names, per, note=""):
        """res: 인도 순서 [결과 dict 또는 None], names: 인도 이름, per: 인도 한 곳 칸 수."""
        self.res, self.names, self.per, self.note = list(res), list(names), per, note
        if any(j["status"] in BLINK for d in self.res if d for j in d["joints"]):
            if not self.timer.isActive():
                self.timer.start(int(BLINK_S * 1000))
        else:
            self.timer.stop()
            self.on = True
        self.update()

    def _blink(self):
        self.on = not self.on
        self.update()

    def _img(self, d):
        key = id(d["grid"])
        if key not in self.imgs:
            rgb = np.ascontiguousarray(heat_rgb(d["grid"]))
            h, w = rgb.shape[:2]
            self.imgs = {key: QImage(rgb.data, w, h, 3 * w, QImage.Format_RGB888).copy()}
        return self.imgs[key]

    def paintEvent(self, _):
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)
        p.fillRect(self.rect(), QColor("#fdfefe"))
        shown = [(a, d) for a, d in enumerate(self.res) if d]
        if not shown:
            p.setPen(QColor("#7f8c8d"))
            p.setFont(QFont(FONT, 11))
            p.drawText(self.rect(), Qt.AlignCenter | Qt.TextWordWrap,
                       self.note or "깊이 단차 높이 지도: 검사가 끝나면 보입니다")
            return
        foot, lab, band, gap = 30, 22, 16, 10
        n = len(self.res)
        area_h = (self.height() - 8 - foot - n * band - (n - 1) * gap) / n
        span_x = max(d["bbox"][2] - d["bbox"][0] for _, d in shown)
        span_y = max(d["bbox"][3] - d["bbox"][1] for _, d in shown)
        s = min((self.width() - 16 - lab) / span_x, area_h / span_y)
        left = 8 + lab + (self.width() - 16 - lab - span_x * s) / 2
        for a in range(n):
            d = self.res[a]
            ay = 4 + a * (area_h + band + gap)
            p.setPen(QColor("#5d6d7e"))
            p.setFont(QFont(FONT, 9, QFont.Bold))
            name = self.names[a] if a < len(self.names) else ""
            if not d:
                p.drawText(QRectF(left, ay, span_x * s, band), Qt.AlignLeft | Qt.AlignVCenter, f"{name} · 결과 없음")
                continue
            x0, y0, x1, y1 = d["bbox"]
            tag = "" if d["real"] else " · 깊이 원본 없음 → 칸 높이로"
            p.drawText(QRectF(left, ay, span_x * s, band), Qt.AlignLeft | Qt.AlignVCenter, f"{name} 높이 지도{tag}")
            top = ay + band + (area_h - (y1 - y0) * s) / 2
            sx = lambda x: left + (x - x0) * s                  # noqa: E731
            sy = lambda y: top + (y1 - y) * s                   # noqa: E731
            p.drawImage(QRectF(sx(x0), sy(y1), (x1 - x0) * s, (y1 - y0) * s), self._img(d))
            no = lambda cid, a=a: hmi_no(a, cid, self.per)      # noqa: E731
            for cid, b in d["boxes"].items():
                poly = QPolygonF([QPointF(sx(q[0]), sy(q[1])) for q in b])
                p.setPen(QPen(QColor("#4d5656"), 1))
                p.setBrush(Qt.NoBrush)
                p.drawPolygon(poly)
                c = d["cells"].get(cid) or {}
                r = poly.boundingRect()
                val = (f"{c['dev_mm']:+.1f}" if c.get("dev_mm") is not None and c.get("status") == J_OK
                       else str(c.get("status") or "-")[:4])
                p.setPen(QColor("#17202a"))
                if s < 1.6:                                 # 아주 작으면 번호만
                    p.setFont(QFont(FONT, 7, QFont.Bold))
                    p.drawText(r, Qt.AlignCenter, f"{no(cid)}")
                elif r.width() < r.height():                # 세로 블록: 가운데는 줄눈 글자 자리 → 번호 위, 높이 아래
                    p.setFont(QFont(FONT, max(7, min(10, int(r.width() / 3.2))), QFont.Bold))
                    p.drawText(QRectF(r.left(), r.top() + r.height() * 0.12, r.width(), r.height() * 0.25), Qt.AlignCenter, f"{no(cid)}")
                    p.setFont(QFont(FONT, max(7, min(9, int(r.width() / 3.6)))))
                    p.drawText(QRectF(r.left(), r.top() + r.height() * 0.63, r.width(), r.height() * 0.25), Qt.AlignCenter, val)
                else:                                       # 가로 블록: 한 줄로
                    p.setFont(QFont(FONT, max(7, min(10, int(r.height() / 2.6))), QFont.Bold))
                    p.drawText(r, Qt.AlignCenter, f"{no(cid)}번  {val}")
            p.setFont(QFont(FONT, 7, QFont.Bold))
            small = s < 2.2                                     # 12-28: 그림이 작으면(px/mm) 합격 줄눈 글자는 숨김 (문제 줄눈만)
            for j in sorted(d["joints"], key=lambda j_: j_["status"] in BLINK):   # 문제 줄눈을 위에
                col = QColor(J_COLOR.get(j["status"], "#8a8a8a"))
                if j["status"] in BLINK and not self.on:
                    col.setAlpha(60)
                p.setPen(QPen(col, 3.2, Qt.SolidLine, Qt.RoundCap))
                p.drawLine(QPointF(sx(j["p0"][0]), sy(j["p0"][1])), QPointF(sx(j["p1"][0]), sy(j["p1"][1])))
                if small and j["status"] == J_OK:
                    continue
                t = joint_text(j, no)
                w = p.fontMetrics().horizontalAdvance(t) + 6
                r = QRectF(sx(j["mid"][0]) - w / 2, sy(j["mid"][1]) - 7, w, 14)
                p.fillRect(r, col)
                p.setPen(QColor("white"))
                p.drawText(r, Qt.AlignCenter, t)
        self._robot(p, left - 4, 4, self.height() - foot - 8)
        self._legend(p, self.height() - foot + 4)

    def _robot(self, p, x, top, h):
        p.save()
        p.setPen(QColor("#5d6d7e"))
        p.setFont(QFont(FONT, 9))
        p.drawText(QRectF(x - 18, top + h / 2 - 40, 16, 16), Qt.AlignCenter, "◀")
        p.translate(x - 4, top + h / 2 + 8)
        p.rotate(-90)
        p.drawText(QRectF(-40, -14, 80, 14), Qt.AlignCenter, "로봇 쪽")
        p.restore()

    def _legend(self, p, y):
        bar = np.linspace(-RANGE, RANGE, 120)[None].repeat(10, 0)
        rgb = np.ascontiguousarray(heat_rgb(bar))
        img = QImage(rgb.data, 120, 10, 360, QImage.Format_RGB888).copy()
        p.drawImage(QRectF(30, y, 120, 10), img)
        p.setFont(QFont(FONT, 8))
        p.setPen(QColor("#424949"))
        p.drawText(QRectF(0, y - 2, 28, 14), Qt.AlignRight | Qt.AlignVCenter, f"-{RANGE:g}")
        p.drawText(QRectF(152, y - 2, 60, 14), Qt.AlignLeft | Qt.AlignVCenter, f"+{RANGE:g} mm")
        x = 220
        for k in (J_OK, J_OVER, J_UNC, J_MISS):
            p.fillRect(QRectF(x, y, 14, 10), QColor(J_COLOR[k]))
            p.drawText(QRectF(x + 18, y - 2, 90, 14), Qt.AlignLeft | Qt.AlignVCenter, J_KO[k])
            x += 30 + p.fontMetrics().horizontalAdvance(J_KO[k])
        p.drawText(QRectF(x, y - 2, self.width() - x - 4, 14), Qt.AlignLeft | Qt.AlignVCenter,
                   "줄눈 글자: 단차 mm · H = 높은 블록 · T = 기울어짐")


def ar_items(res, per, z0=39.0):
    """AR 에 겹칠 줄눈·칸: [("seg", p0, p1, 색, 글자, 깜빡임?)], [("box", 꼭짓점들)]. BASE (x, y, z). 순수 계산 (시험용)."""
    segs, boxes = [], []
    for a, d in enumerate(res):
        if not d:
            continue
        no = lambda cid, a=a: hmi_no(a, cid, per)               # noqa: E731
        for cid, b in d["boxes"].items():
            dev = (d["cells"].get(cid) or {}).get("dev_mm") or 0.0
            boxes.append([(float(q[0]), float(q[1]), z0 + dev) for q in b])
        for j in d["joints"]:
            ca, cb = (d["cells"].get(k) or {} for k in (j["a"], j["b"]))
            z = z0 + max(ca.get("dev_mm") or 0.0, cb.get("dev_mm") or 0.0) + 0.5
            segs.append(("seg", (*j["p0"], z), (*j["p1"], z), J_COLOR.get(j["status"], "#8a8a8a"), joint_text(j, no),
                         j["status"] in BLINK, (*j["mid"], z)))
    return segs, boxes


try:
    import pyqtgraph.opengl as gl
    from PyQt5.QtGui import QVector3D
    from paving_hmi import view3d as V3
except Exception:                                # noqa: BLE001
    gl = None

if gl is not None:
    class DepthMap3D(gl.GLViewWidget):
        """④ 3D 아래 칸: 블록 윗면 = 높이 지도(색 그라데이션, 높이 EXAG 배), 블록 사이는 홈. 줄눈 선, 넘음·애매는 깜빡임.
        좌표: 1 = 1 mm, x·y = BASE, 등각에 가까운 좁은 화각 (평탄화 높이 지도와 같은 보기)."""

        EXAG = 2.0               # real3d.RealInspect3D.EXAG 와 같음 (12-16 사용자 "단차 과장도 2배로")
        GROOVE = -12.0           # 블록 밖 (홈·바닥) 그림 높이 mm (과장 안 함, 블록이 도드라지게)
        STEP = 2                 # 2 mm 마다 한 점
        ELEV, AZIM = 35.26, -70.0

        def __init__(self):
            super().__init__()
            self.setMinimumSize(300, 150)
            self.setBackgroundColor(V3.BG)
            self.opts["fov"] = 8
            self.setToolTip("왼쪽 끌기: 돌리기 · 휠: 확대·축소 · 가운데 끌기: 옮기기 · 더블클릭: 처음 시점")
            self.res, self.per, self.sig = [], 0, None
            self._dyn, self.jl = [], []
            self.center, self.span = (507.0, 0.0), 300.0
            from PyQt5.QtWidgets import QLabel
            self.msg = QLabel(self)
            self.msg.setStyleSheet("color: #7f8c8d; background: transparent;")
            self.msg.setFont(QFont(FONT, 12))
            self.msg.setAlignment(Qt.AlignCenter)
            self.msg.setText("깊이 단차 높이 지도: 검사가 끝나면 보입니다")
            self.leg = QLabel(self)
            self.leg.setStyleSheet("color: #424949; background: rgba(255,255,255,170); padding: 3px;")
            self.leg.setFont(QFont(FONT, 9))
            self.leg.setText("<span style='color:#2868c8'>■ 낮음</span> ■ 0 <span style='color:#d73c32'>■ 높음</span> (±4 mm)"
                             f" · 높이 {self.EXAG:g}배 과장 · 줄눈 <span style='color:#27a844'>■ 합격</span> "
                             "<span style='color:#d9342b'>■ 넘음</span> <span style='color:#e8a800'>■ 애매</span> (깜빡임)")
            self.on, self.timer = True, QTimer(self)
            self.timer.timeout.connect(self._blink)
            self.intro()

        # DualView·패널이 부르는 것
        def set_extra(self, **kw):
            pass

        def set_data(self, *a, **kw):
            pass

        def animate(self, dt):
            pass

        def intro(self):
            self.setCameraPosition(pos=QVector3D(self.center[0], self.center[1], 0), distance=self._dist(),
                                   elevation=self.ELEV, azimuth=self.AZIM)

        def _dist(self):
            # pyqtgraph fov 는 가로 기준 → 넓은 칸이면 세로가 모자람. 두 인도(Y 로 272 mm 떨어짐)가 위아래로 다 보이게
            k = max(1.0, self.width() / max(self.height(), 1) * 0.75)
            return self.span / (2 * math.tan(math.radians(self.opts["fov"] / 2))) * 1.1 * k

        def mouseDoubleClickEvent(self, ev):
            self.intro()

        def resizeEvent(self, ev):
            super().resizeEvent(ev)
            self.msg.setGeometry(0, 0, self.width(), self.height())
            self.leg.adjustSize()
            self.leg.move(10, self.height() - self.leg.height() - 8)

        def set_depth(self, res, names, per, note=""):
            sig = tuple(d["path"] if d else None for d in res)
            self.per = per
            if sig == self.sig:
                return
            self.sig, self.res = sig, list(res)
            for it in self._dyn:
                self.removeItem(it)
            self._dyn, self.jl = [], []
            shown = [d for d in self.res if d]
            self.msg.setVisible(not shown)
            if not shown:
                self.msg.setText(note or "깊이 단차 높이 지도: 검사가 끝나면 보입니다")
                self.timer.stop()
                return
            xs = [v for d in shown for v in (d["bbox"][0], d["bbox"][2])]
            ys = [v for d in shown for v in (d["bbox"][1], d["bbox"][3])]
            self.center = ((min(xs) + max(xs)) / 2, (min(ys) + max(ys)) / 2)
            self.span = max(max(xs) - min(xs), (max(ys) - min(ys)) * 0.9)
            for a, d in enumerate(self.res):
                if d:
                    self._area(a, d)
            if any(j["status"] in BLINK for d in shown for j in d["joints"]):
                self.timer.start(int(BLINK_S * 1000))
            else:
                self.timer.stop()
            self.intro()

        def _area(self, a, d):
            x0, y0, x1, y1 = d["bbox"]
            g, inb, st = d["grid"], d["inb"], self.STEP
            sub = lambda m: m[st // 2::st, st // 2::st]          # noqa: E731
            gs, ins = sub(g), sub(inb)
            ny, nx = gs.shape
            xs = x0 + (np.arange(nx) * st + st / 2)
            ys = y1 - (np.arange(ny) * st + st / 2)
            dev = np.where(np.isfinite(gs), gs, 0.0)
            z = np.where(ins, np.clip(dev, -RANGE * 2, RANGE * 2) * self.EXAG, self.GROOVE)
            rgb = heat_rgb(np.where(ins, gs, np.nan)).astype(float) / 255.0
            rgb[~ins] = (0.80, 0.81, 0.83)
            # GLSurfacePlotItem: x 오름차순, y 오름차순 → 행을 뒤집어 y 오름차순으로
            z, rgb, ys = z[::-1].T, rgb[::-1].transpose(1, 0, 2), ys[::-1]
            cols = np.concatenate([rgb, np.ones(rgb.shape[:2] + (1,))], 2).reshape(-1, 4)
            surf = gl.GLSurfacePlotItem(x=xs, y=ys, z=z, colors=cols, shader=None, smooth=False)
            surf.setGLOptions("opaque")
            self.addItem(surf)
            self._dyn.append(surf)
            no = lambda cid: hmi_no(a, cid, self.per)            # noqa: E731
            for cid, b in d["boxes"].items():
                c = d["cells"].get(cid) or {}
                dev = c.get("dev_mm") or 0.0
                cx, cy = b.mean(0)
                t = gl.GLTextItem(pos=(cx - 6, cy, dev * self.EXAG + 6), text=f"{no(cid)}",
                                  color=V3.T_MAIN, font=QFont(FONT, 9, QFont.Bold))
                self.addItem(t)
                self._dyn.append(t)
            for j in d["joints"]:
                ca, cb = (d["cells"].get(k) or {} for k in (j["a"], j["b"]))
                zz = max(ca.get("dev_mm") or 0.0, cb.get("dev_mm") or 0.0) * self.EXAG + 1.5
                pts = np.array([(*j["p0"], zz), (*j["p1"], zz)], float)
                ln = gl.GLLinePlotItem(pos=pts, color=QColor(J_COLOR.get(j["status"], "#8a8a8a")).getRgbF(), width=4,
                                       antialias=True)
                ln.setGLOptions("translucent")
                self.addItem(ln)
                self._dyn.append(ln)
                self.jl.append((ln, j["status"]))
                if j["status"] != J_OK:
                    t = gl.GLTextItem(pos=(j["mid"][0], j["mid"][1], zz + 4), text=joint_text(j, no),
                                      color=QColor(J_COLOR[j["status"]]), font=QFont(FONT, 9, QFont.Bold))
                    self.addItem(t)
                    self._dyn.append(t)

        def _blink(self):
            self.on = not self.on
            for ln, st in self.jl:
                if st in BLINK:
                    c = list(QColor(J_COLOR[st]).getRgbF())
                    c[3] = 1.0 if self.on else 0.15
                    ln.setData(color=tuple(c))
else:
    DepthMap3D = None
