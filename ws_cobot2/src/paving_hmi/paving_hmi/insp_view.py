"""④ 단차 검사 롤러 단면 (2026-12-16, 사용자 "얘도 평탄화처럼 만들 수 있어?" → "2D 단면 + 3D 둘 다").

평탄화 자갈 단면(sand_view.SandSection)처럼 인도를 옆에서 자른 그림을 롤러가 굴리는 줄마다 하나씩 쌓는다.
  가로 = 로봇 X (왼쪽 로봇 쪽 벽 354.6 · 오른쪽 먼 쪽 벽 659.4), 세로 = 높이 mm × Z_EX (단차 과장 2배, 3D 와 같음)
  - 블록: 칸마다 설계 길이 75 mm 상자. 윗면 = 기준(전체 평균) + 단차, 색 = 판정 (2D 격자와 같은 색), 글자 = 칸 번호·단차
  - 굴린 높이 선: 검사 노드가 보내는 바퀴 바닥 z (x 2 mm 칸 평균, /paving/inspect_result roller.lines)
  - 허용 띠: 기준 ± 허용값. 기준은 검사 노드 ref_z(손끝 기준) + to_finger (바퀴 바닥 기준으로 옮김), 없으면 선의 중앙값
  - 롤러: 쥐고 굴리는 중이면 그 줄에 바퀴(지름 64)를 그림
데이터: 검사 노드 상태(dict) 그대로. 칸 위치는 3D 와 같은 real3d.cell_xy.
"""
import statistics

from PyQt5.QtCore import QPointF, QRectF, Qt
from PyQt5.QtGui import QColor, QFont, QPainter, QPainterPath, QPen
from PyQt5.QtWidgets import QVBoxLayout, QWidget

from paving_hmi import protocol as P
from paving_hmi.real3d import cell_xy

FONT = "NanumSquare"
Z_EX = 2.0              # 단차 과장 (12-16 사용자 "단차 과장도 2배로", real3d.RealInspect3D.EXAG 와 같음)
WHEEL_R = 32.0          # 롤러 바퀴 반지름 (rg2_roller_v6_d64, 지름 64)
BLOCK_L = 75.0
JUDGE_FILL = {P.J_NONE: "#d5d8dc", P.J_PASS: "#58d68d", P.J_FAIL: "#ec7063", P.J_ACCEPT: "#d2b4de",
              P.J_MEAS_FAIL: "#f5cba7", P.J_NOT_INST: "#85929e"}


class InspectSection(QWidget):
    def __init__(self):
        super().__init__()
        self.setMinimumHeight(150)
        self.m = None            # 검사 노드 상태
        self.labels = []         # HMI 칸 글자 (2D 격자와 같은 "n번")
        self.rows = self.cols = 0
        self.side, self.shift = "upper", False

    def set_state(self, m, rows, cols, labels, side="upper", shift=False):
        self.m, self.rows, self.cols, self.labels, self.side, self.shift = m, rows, cols, labels, side, shift
        self.update()

    # 줄(롤러가 굴리는 y) 마다 칸 [(HMI 칸 인덱스, x)]
    def lanes(self):
        out = {}
        for r in range(self.rows):
            for c in range(self.cols):
                x, y = cell_xy(self.side, r, self.cols - 1 - c, self.shift, self.cols)
                out.setdefault(c, {"y": y, "cells": []})["cells"].append((r * self.cols + c, x))
        return [out[c] for c in sorted(out, key=lambda c: -out[c]["y"])]       # 위 = y 큰 줄 (바깥 벽 쪽)

    def paintEvent(self, _):
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)
        p.fillRect(self.rect(), QColor("#fdfefe"))
        m = self.m or {}
        if self.rows * self.cols == 0 or not m:
            p.setPen(QColor("#7f8c8d"))
            p.setFont(QFont(FONT, 11))
            p.drawText(self.rect(), Qt.AlignCenter, "롤러 단면: 검사 노드 소식 없음")
            return
        rol = m.get("roller") or {}
        lines = rol.get("lines") or []
        to_f = float(rol.get("to_finger", 38.5))
        allz = [z for ln in lines for _, z in ln.get("pts", [])]
        ref = m.get("ref_z")
        ref = ref + to_f if ref is not None else (statistics.median(allz) if allz else None)
        tol = m.get("tol")
        dz, jd = m.get("dz") or [], m.get("judge") or []
        lanes = self.lanes()

        p.setFont(QFont(FONT, 9, QFont.Bold))
        p.setPen(QColor("#34495e"))
        now = ""
        if rol.get("held") and rol.get("rolling") and m.get("state") in ("measuring", "deciding"):
            now = f" · {rol.get('row')}번 줄 굴리는 중 x {rol.get('x', 0):.0f}"
        elif rol.get("held"):
            now = " · 롤러 쥠"
        p.drawText(QRectF(8, 2, self.width() - 16, 18), Qt.AlignLeft | Qt.AlignVCenter, "롤러 단면 (줄마다)" + now)
        p.setFont(QFont(FONT, 8))
        p.setPen(QColor("#909497"))
        p.drawText(QRectF(8, 2, self.width() - 16, 18), Qt.AlignRight | Qt.AlignVCenter,
                   f"세로 {Z_EX:g}배 과장" + (f" · 허용 ±{tol:g} mm" if tol else ""))

        L, R, top, bot = 70.0, self.width() - 10.0, 22.0, self.height() - 16.0
        kx = (R - L) / (P.FLAT_X_FAR - P.FLAT_X_NEAR)
        kz = kx * Z_EX
        sx = lambda x: L + (x - P.FLAT_X_NEAR) * kx            # noqa: E731
        h = (bot - top) / max(len(lanes), 1)
        p.setFont(QFont(FONT, 8))
        for x in range(400, 660, 50):
            p.setPen(QColor("#909497"))
            p.drawText(QRectF(sx(x) - 20, bot, 40, 14), Qt.AlignCenter, str(x))

        for k, lane in enumerate(lanes):
            T, B = top + k * h + 2, top + (k + 1) * h - 2
            mid = (T + B) / 2
            zc = ref if ref is not None else 28.0
            sz = lambda z: mid - (z - zc) * kz                   # noqa: E731
            p.save()
            p.setClipRect(QRectF(L, T, R - L, B - T))
            p.fillRect(QRectF(L, T, R - L, B - T), QColor("#f8f9f9"))
            ln = min(lines, key=lambda q: abs(q.get("y", 1e9) - lane["y"]), default=None)
            if ln is not None and abs(ln.get("y", 1e9) - lane["y"]) > 12.0:
                ln = None                                          # 이 줄은 아직 안 굴림
            if ref is not None and tol:                            # 허용 띠
                p.fillRect(QRectF(L, sz(ref + tol), R - L, sz(ref - tol) - sz(ref + tol)), QColor(61, 165, 255, 40))
            for i, x in lane["cells"]:
                j = jd[i] if i < len(jd) else P.J_NONE
                if j == P.J_NOT_INST:
                    continue
                d = dz[i] if i < len(dz) and dz[i] is not None else 0.0
                ztop = sz(zc + d)
                p.setPen(QPen(QColor("#7f8c8d"), 1))
                p.setBrush(QColor(JUDGE_FILL.get(j, "#d5d8dc")))
                p.drawRect(QRectF(sx(x - BLOCK_L / 2) + 1, ztop, BLOCK_L * kx - 2, B - ztop + 2))
            if ref is not None:
                p.setPen(QPen(QColor("#2e86c1"), 1, Qt.DashLine))
                p.drawLine(QPointF(L, sz(ref)), QPointF(R, sz(ref)))
            if ln and ln.get("pts"):                               # 굴린 높이 선
                path = QPainterPath()
                for n, (x, z) in enumerate(ln["pts"]):
                    (path.lineTo if n else path.moveTo)(QPointF(sx(x), sz(z)))
                p.setBrush(Qt.NoBrush)
                p.setPen(QPen(QColor("#1b2631"), 1.6))
                p.drawPath(path)
            if (rol.get("held") and rol.get("rolling") and ln is not None and rol.get("row") == ln.get("row")
                    and m.get("state") in ("measuring", "deciding")):
                x, z = float(rol.get("x", 0)), float(rol.get("z", zc))
                p.setPen(QPen(QColor("#a04000"), 1.5))
                p.setBrush(QColor(211, 84, 0, 60))        # 연하게 (블록·선이 보이게)
                p.drawEllipse(QPointF(sx(x), sz(z + WHEEL_R)), WHEEL_R * kx, WHEEL_R * kz)
            p.restore()
            p.setPen(QColor("#5d6d7e"))
            p.setFont(QFont(FONT, 8, QFont.Bold))
            name = f"{ln['row']}번 줄" if ln else "줄"
            p.drawText(QRectF(2, T, L - 6, B - T), Qt.AlignRight | Qt.AlignVCenter, f"{name}\ny {lane['y']:.0f}")
            p.setFont(QFont(FONT, 8))
            for i, x in lane["cells"]:                             # 칸 번호·단차
                j = jd[i] if i < len(jd) else P.J_NONE
                d = dz[i] if i < len(dz) else None
                head = self.labels[i].split("\n")[0] if i < len(self.labels) else ""
                txt = head + (" 미설치" if j == P.J_NOT_INST else (f" {d:+.2f}" if d is not None else ""))
                p.setPen(QColor("#1b2631"))
                p.drawText(QRectF(sx(x - BLOCK_L / 2), T, BLOCK_L * kx, 14), Qt.AlignCenter, txt)


class InspectPanel2D(QWidget):
    """④ 2D: 위 = 예전 칸 격자(GridView), 아래 = 롤러 단면. 평탄화 FlatPanel2D 와 같은 배치."""

    def __init__(self, grid):
        super().__init__()
        self.grid, self.section = grid, InspectSection()
        self.grid.setMinimumHeight(200)
        v = QVBoxLayout(self)
        v.setContentsMargins(0, 0, 0, 0)
        v.setSpacing(4)
        v.addWidget(self.grid, 2)        # 12-23 chan: 실제 배치 그림이 작아 글자가 겹쳐서 격자를 더 크게
        v.addWidget(self.section, 1)

    def set_data(self, *a, **kw):
        self.grid.set_data(*a, **kw)

    def set_roller(self, *a, **kw):
        self.section.set_state(*a, **kw)

    def set_extra(self, **kw):
        """12-23 chan: 칸마다 실제 블록 자리·방향을 격자에도 (설치 탭과 같은 그림)."""
        self.grid.set_extra(**kw)
