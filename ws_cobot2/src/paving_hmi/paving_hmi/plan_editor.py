"""시공 계획 창 (12-23 chan).

사용자 12-23: "시공계획 좌상단걸 없애고 버튼으로 눌러서 팝업을 띄워 시공 세부 계획을 짜게",
"좌표를 직접 교시하지 않고 블럭 포설 패턴 설정과 함께 시공계획을 짤 수 있게", "BCD를 채택하는데 그걸 123으로".

사용자 12-23 추가: "사진 넣지 말고 너가 맵 그림 그리고 거기에 패턴을 보여주는걸로", "패턴을 각각 알려주고 블록수를 알려주고",
"평탄화 정밀을 디폴트, 템핑도 우선 유지".
위에서 본 맵 그림(BASE mm 그대로, 로봇 왼쪽·+Y 위)에 인도별 패턴의 블록을 그리고,
평탄화(+다지기)·단차 허용·공정 단계를 같은 창에서 정한다. 블록 좌표는 패턴과 인도 경계로 계산 (pattern.py).
결과는 /paving/cmd plan 에 그대로 실린다 (protocol.py 머리말).
"""

from PyQt5.QtCore import QPointF, Qt
from PyQt5.QtCore import QRectF, QSize
from PyQt5.QtGui import QColor, QFont, QIcon, QPainter, QPainterPath, QPen, QPixmap, QPolygonF
from PyQt5.QtWidgets import (
    QCheckBox, QComboBox, QDialog, QDoubleSpinBox, QFormLayout, QGroupBox, QHBoxLayout,
    QHeaderView, QLabel, QPushButton, QSpinBox, QSplitter, QTableWidget, QTableWidgetItem, QVBoxLayout, QWidget,
)

from paving_hmi import pattern as PT
from paving_hmi import protocol as P

FONT = "NanumSquare"
H_FILL, V_FILL, SEL = QColor("#ead7b0"), QColor("#b98b5a"), QColor("#e74c3c")
AREA_TEXT = {"upper": "위쪽 인도", "lower": "아래쪽 인도"}
STEP_TEXT = ["① 적재대 확인", "② 바닥 평탄화 + 다지기", "③ 블록 설치", "④ 단차 검사"]


def mic_icon(color="#2c3e50", size=64):
    """마이크 아이콘 (12-23 chan, 사용자 "마이크라고 적지 말고 아이콘"). 글꼴·이미지 파일 없이 직접 그림."""
    pm = QPixmap(size, size)
    pm.fill(Qt.transparent)
    qp = QPainter(pm)
    qp.setRenderHint(QPainter.Antialiasing)
    c = QColor(color)
    u = size / 64.0
    qp.setPen(Qt.NoPen); qp.setBrush(c)
    qp.drawRoundedRect(QRectF(22 * u, 6 * u, 20 * u, 32 * u), 10 * u, 10 * u)      # 머리
    pen = QPen(c, 4.5 * u); pen.setCapStyle(Qt.RoundCap)
    qp.setPen(pen); qp.setBrush(Qt.NoBrush)
    path = QPainterPath()
    path.moveTo(14 * u, 28 * u)
    path.arcTo(QRectF(14 * u, 12 * u, 36 * u, 34 * u), 180, 180)                 # 받침 고리
    qp.drawPath(path)
    qp.drawLine(QPointF(32 * u, 46 * u), QPointF(32 * u, 56 * u))                 # 기둥
    qp.drawLine(QPointF(22 * u, 57 * u), QPointF(42 * u, 57 * u))                 # 발
    qp.end()
    return QIcon(pm)


def set_mic_button(btn, rec=False, busy=False):
    """마이크 버튼 모양: 평소 = 어두운 아이콘, 듣는 중 = 빨간 바탕 흰 아이콘, 글자로 바꾸는 중 = 회색."""
    btn.setText("")
    btn.setIcon(mic_icon("white" if rec else ("#95a5a6" if busy else "#2c3e50")))
    btn.setIconSize(QSize(24, 24))
    btn.setToolTip("음성 명령: 누르고 말한 뒤 다시 누르기" + (" (듣는 중)" if rec else " (바꾸는 중)" if busy else ""))
    btn.setStyleSheet("QPushButton { background: #e74c3c; border-radius: 6px; }" if rec else "")


class MapView(QWidget):
    """위에서 본 맵 그림 (12-23 chan 다시 그림, 사용자 "그림이 완전 별로").
    BASE X → 오른쪽, +Y → 위 (맵 사진과 같은 방향), mm 그대로. 50 mm 모눈, 인도 치수, 남는 길이, 놓는 순서 번호."""
    VIEW = (150.0, 700.0, -235.0, 235.0)        # x0, x1, y0, y1 [mm]
    BG, GRID, GRID5 = QColor("#f7f8fa"), QColor("#eceff3"), QColor("#dfe3e9")
    WALL, BED, ROAD = QColor("#9aa5b1"), QColor("#f3ead9"), QColor("#d5dae1")
    INK, SUB, BLUE = QColor("#1f2937"), QColor("#6b7280"), QColor("#2563eb")
    HB, VB = QColor("#e2c79b"), QColor("#b4875a")

    def __init__(self):
        super().__init__()
        self.setMinimumSize(360, 240)              # 작은 창에서도 아래 표·설명과 안 겹치게
        self.blocks, self.areas, self.sel, self.on_pick = {}, [], None, None
        self.slack = {}
        self.fill = {}           # 12-23 chan: (인도, 번호) → 블록 색 (HMI 설치 탭이 칸 상태로 칠함). 없으면 가로·세로 색
        self.legend = True

    def set_plan(self, areas, blocks, sel=None, slack=None):
        self.areas, self.blocks, self.sel = areas, blocks, sel
        self.slack = slack or {}
        self.update()

    def _xf(self):
        x0, x1, y0, y1 = self.VIEW
        m = 24
        s = min((self.width() - 2 * m) / (x1 - x0), (self.height() - 2 * m) / (y1 - y0))
        ox = (self.width() - (x1 - x0) * s) / 2 - x0 * s
        oy = (self.height() - (y1 - y0) * s) / 2 + y1 * s
        return s, ox, oy

    def _pt(self, x, y, xf):
        s, ox, oy = xf
        return QPointF(ox + x * s, oy - y * s)

    def _rect(self, x0, x1, y0, y1, xf):
        from PyQt5.QtCore import QRectF
        return QRectF(self._pt(x0, y1, xf), self._pt(x1, y0, xf))

    def paintEvent(self, _):
        from PyQt5.QtCore import QRectF
        qp = QPainter(self)
        qp.setRenderHint(QPainter.Antialiasing)
        xf = self._xf()
        s = xf[0]
        X0, X1, Y0, Y1 = self.VIEW
        frame = self._rect(X0, X1, Y0, Y1, xf)
        qp.fillRect(self.rect(), QColor("white"))
        qp.setPen(Qt.NoPen); qp.setBrush(self.BG)
        qp.drawRoundedRect(frame, 10, 10)
        # 모눈 50 mm (250 mm 마다 진하게)
        for gx in range(int(X0 // 50 + 1) * 50, int(X1), 50):
            qp.setPen(QPen(self.GRID5 if gx % 250 == 0 else self.GRID, 1))
            qp.drawLine(self._pt(gx, Y0, xf), self._pt(gx, Y1, xf))
        for gy in range(int(Y0 // 50 + 1) * 50, int(Y1), 50):
            qp.setPen(QPen(self.GRID5 if gy % 250 == 0 else self.GRID, 1))
            qp.drawLine(self._pt(X0, gy, xf), self._pt(X1, gy, xf))
        f = QFont(FONT, 9)
        qp.setFont(f)
        # 로봇 방향 표시 (왼쪽 밖)
        qp.setPen(self.SUB)
        qp.drawText(self._rect(X0 + 4, X0 + 60, -12, 12, xf), Qt.AlignLeft | Qt.AlignVCenter, "◀ 로봇")
        # 적재대: 2 x 2 칸
        rk = self._rect(200, 312, 30, 190, xf)
        qp.setPen(QPen(QColor("#4b5563"), 1.2)); qp.setBrush(QColor("#374151"))
        qp.drawRoundedRect(rk, 6, 6)
        qp.setPen(QPen(QColor("#6b7280"), 1)); qp.setBrush(QColor("#4b5563"))
        for cx in (230, 282):
            for cy in (70, 150):
                qp.drawRoundedRect(self._rect(cx - 20, cx + 20, cy - 30, cy + 30, xf), 3, 3)
        qp.setPen(self.SUB)
        qp.drawText(QRectF(rk.left() - 20, rk.bottom() + 2, rk.width() + 40, 18), Qt.AlignCenter, "적재대")
        # 도로
        uy0, ly1 = PT.BEDS["upper"][2], PT.BEDS["lower"][3]
        road = self._rect(341, 673, ly1 + 14, uy0 - 14, xf)
        qp.setPen(Qt.NoPen); qp.setBrush(self.ROAD)
        qp.drawRect(road)
        qp.setPen(QPen(QColor("white"), 2, Qt.DashLine))
        ym = (uy0 + ly1) / 2
        qp.drawLine(self._pt(345, ym, xf), self._pt(675, ym, xf))
        qp.setPen(self.SUB)
        qp.drawText(road, Qt.AlignCenter, "도로")
        # 인도
        for area in ("upper", "lower"):
            x0, x1, y0, y1 = PT.BEDS[area]
            on = area in self.areas
            wall = self._rect(x0 - 14, x1 + 14, y0 - 14, y1 + 14, xf)
            qp.setPen(Qt.NoPen); qp.setBrush(QColor("#c3ccd6") if on else QColor("#e5e9ee"))
            qp.drawRoundedRect(wall, 4, 4)
            bed = self._rect(x0, x1, y0, y1, xf)
            qp.setBrush(self.BED if on else QColor("#f3f4f6"))
            qp.drawRect(bed)
            # 이름 + 치수
            qp.setFont(QFont(FONT, 10, QFont.Bold))
            qp.setPen(self.INK if on else self.SUB)
            ty = wall.top() - 22 if area == "upper" else wall.bottom() + 4
            qp.drawText(QRectF(wall.left(), ty, wall.width(), 18), Qt.AlignLeft | Qt.AlignVCenter, AREA_TEXT[area])
            qp.setFont(f)
            qp.setPen(self.SUB)
            dim = f"안쪽 {x1 - x0:.0f} × {y1 - y0:.0f} mm" + ("" if PT.BED_MEASURED[area] else " · 경계 추정값")
            qp.drawText(QRectF(wall.left(), ty, wall.width(), 18), Qt.AlignRight | Qt.AlignVCenter, dim)
            if not on:
                qp.drawText(bed, Qt.AlignCenter, "이번 계획에 없음")
                continue
            # 블록
            bs = self.blocks.get(area, [])
            for b in bs:
                poly = QPolygonF([self._pt(x, y, xf) for x, y, _ in PT.corners(b)])
                sel = self.sel == (area, b["order"])
                qp.setPen(QPen(self.BLUE if sel else QColor("#7a5a35"), 3.5 if sel else 1))
                qp.setBrush(self.fill.get((area, b["order"])) or (self.HB if b["dir"] == "H" else self.VB))
                qp.drawPolygon(poly)
                c = poly.boundingRect().center()
                r = max(6.0, min(9.0, 9 * s))
                qp.setPen(Qt.NoPen)
                qp.setBrush(self.BLUE if sel else QColor(255, 255, 255, 225))
                qp.drawEllipse(c, r, r)
                qp.setPen(QColor("white") if sel else self.INK)
                qp.setFont(QFont(FONT, 8, QFont.Bold))
                qp.drawText(QRectF(c.x() - r, c.y() - r, 2 * r, 2 * r), Qt.AlignCenter, str(b["order"]))
                qp.setFont(f)
            # 남는 길이 (먼 쪽 벽 앞)
            left = self.slack.get(area)
            if bs and left is not None and left > 0:
                gap = self._rect(x1 - left, x1, y0, y1, xf)
                qp.setPen(Qt.NoPen); qp.setBrush(QColor(37, 99, 235, 40))
                qp.drawRect(gap)
                qp.setPen(self.BLUE)
                qp.drawText(QRectF(gap.right() + 16, gap.top(), 70, gap.height()), Qt.AlignLeft | Qt.AlignVCenter,
                            f"여유\n{left:.1f} mm")
        # 범례
        if not self.legend:
            qp.end()
            return
        lx, ly = frame.left() + 12, frame.bottom() - 22
        for i, (fill, txt) in enumerate(((self.HB, "가로 (긴 변이 인도 방향)"), (self.VB, "세로"))):
            qp.setPen(QPen(QColor("#7a5a35"), 1)); qp.setBrush(fill)
            qp.drawRect(QRectF(lx, ly, 22, 12))
            qp.setPen(self.SUB)
            qp.drawText(QPointF(lx + 28, ly + 11), txt)
            lx += 190 if i == 0 else 70
        qp.drawText(QPointF(lx + 20, ly + 11), "번호 = 놓는 순서 · 모눈 50 mm")
        qp.end()

    def mousePressEvent(self, e):
        xf = self._xf()
        for area in self.areas:
            for b in self.blocks.get(area, []):
                poly = QPolygonF([self._pt(x, y, xf) for x, y, _ in PT.corners(b)])
                if poly.containsPoint(QPointF(e.pos()), Qt.OddEvenFill):
                    if self.on_pick:
                        self.on_pick(area, b["order"])
                    return


class AreaBox(QGroupBox):
    """인도 하나의 패턴 고르기 + 사용자 정의 만들기."""

    def __init__(self, area, changed):
        super().__init__(AREA_TEXT[area])
        self.area, self.changed = area, changed
        self.custom = PT.PATTERNS["1"][1]
        v = QVBoxLayout(self)
        self.cb = QComboBox()
        for k, (name, code, desc) in PT.PATTERNS.items():
            n, nh, nv = PT.count(code)
            self.cb.addItem(f"{name}  {desc}  · {n}장 (가로 {nh}, 세로 {nv})", k)
        self.cb.addItem("사용자 정의 (세로 1장·가로 3장 이어 붙이기)", PT.CUSTOM)
        self.cb.setSizeAdjustPolicy(QComboBox.AdjustToMinimumContentsLengthWithIcon)   # 긴 이름 때문에 칸이 넓어져 잘렸음
        self.cb.setMinimumContentsLength(18)
        self.cb.currentIndexChanged.connect(self._sync)
        v.addWidget(self.cb)
        row = QHBoxLayout()
        self.btns = []
        for text, fn in (("+ 세로 1장", lambda: self._add("V")), ("+ 가로 3장", lambda: self._add("HHH")),
                         ("마지막 빼기", self._pop), ("비우기", self._clear)):
            b = QPushButton(text)
            b.clicked.connect(fn)
            row.addWidget(b)
            self.btns.append(b)
        v.addLayout(row)
        self.lbl_code = QLabel()
        self.lbl_code.setTextFormat(Qt.RichText)
        self.lbl_code.setFont(QFont("Monospace", 10))
        self.lbl_state = QLabel()
        self.lbl_state.setWordWrap(True)
        v.addWidget(self.lbl_code)
        v.addWidget(self.lbl_state)
        self._sync()

    def pid(self):
        return self.cb.currentData()

    def code(self):
        return PT.code_of(self.pid(), self.custom)

    def set(self, pid, code=""):
        if pid == PT.CUSTOM:
            self.custom = code
        i = self.cb.findData(pid)
        if i >= 0:
            self.cb.setCurrentIndex(i)
        self._sync()

    def _add(self, u):
        if len(self.custom) + len(u) <= PT.N_BLOCKS:
            self.custom += u
        self._sync()

    def _pop(self):
        us = PT.units(self.custom) if self.custom else []
        self.custom = "".join(us[:-1])
        self._sync()

    def _clear(self):
        self.custom = ""
        self._sync()

    def _sync(self, *_):
        custom = self.pid() == PT.CUSTOM
        for b in self.btns:
            b.setEnabled(custom)
        code = self.code()
        chips = " ".join("<span style='background:#ead7b0'>═══</span>" if u == "HHH"
                         else "<span style='background:#b98b5a;color:white'>║</span>"
                         for u in (PT.units(code) if code else []))
        self.lbl_code.setText(f"로봇 쪽 → 먼 쪽: {chips or '(비어 있음)'}")
        left, why = PT.check(code, self.area)
        n, nh, nv = PT.count(code)
        cnt = f"블록 {n}장 (가로 {nh}, 세로 {nv})"
        if why:
            txt, color = f"{cnt} · {why}", "#c0392b"
        elif left < 3.0:
            txt, color = (f"{cnt} · 남는 길이 {left:.1f} mm (빠듯함: 실측 안쪽 길이 301.7 mm 에서는 "
                          "안 들어갈 수 있음)"), "#b9770e"
        else:
            txt, color = f"{cnt} · 남는 길이 {left:.1f} mm", "#1e8449"
        self.lbl_state.setText(txt)
        self.lbl_state.setStyleSheet(f"color:{color};")
        self.changed()

    def problem(self):
        return PT.check(self.code(), self.area)[1]


class PlanEditor(QDialog):
    """values() 가 /paving/cmd plan 에 실을 dict. warn: 위에 빨갛게 띄울 문구."""

    def __init__(self, parent, plan=None, warn="", mic=None):
        super().__init__(parent)
        self.setWindowTitle("시공 계획")
        # 12-23 chan (사용자 "일반창으로 열고 그다음에 최대화 반영"): 일반 창으로 열고, 최대화·F11 전체화면이면
        #   맵·표가 늘어남 (오른쪽 칸은 폭 고정 비율, 작은 화면이면 스크롤)
        self.setWindowFlags(self.windowFlags() | Qt.WindowMaximizeButtonHint | Qt.WindowMinimizeButtonHint)
        self.setMinimumSize(900, 560)
        self.blocks = {}
        outer = QVBoxLayout(self)
        if warn:
            w = QLabel(f"<b style='color:#c0392b'>{warn}</b>")
            w.setWordWrap(True)
            outer.addWidget(w)
        split = QSplitter(Qt.Horizontal)
        outer.addWidget(split, 1)

        left = QWidget()
        lv = QVBoxLayout(left)
        lv.setContentsMargins(0, 0, 0, 0)
        self.map = MapView()
        self.map.on_pick = self.pick
        lv.addWidget(self.map, 5)
        hint = QLabel("블록을 누르면 아래 표에서 좌표를 보여 줍니다. 좌표 = 패턴 + 인도 경계 "
                      "(놓기 직전 2차 포설 노드가 카메라로 경계를 다시 맞춤)")
        hint.setWordWrap(True)
        hint.setStyleSheet("color:#5d6d7e;")
        lv.addWidget(hint)
        self.tbl = QTableWidget(0, 6)
        self.tbl.setHorizontalHeaderLabels(["순서", "인도", "방향", "X (mm)", "Y (mm)", "각도 (°)"])
        self.tbl.horizontalHeader().setSectionResizeMode(QHeaderView.Stretch)
        self.tbl.verticalHeader().setVisible(False)
        self.tbl.setEditTriggers(QTableWidget.NoEditTriggers)
        self.tbl.setSelectionBehavior(QTableWidget.SelectRows)
        self.tbl.itemSelectionChanged.connect(self.table_sel)
        self.tbl.setMinimumHeight(110)
        lv.addWidget(self.tbl, 2)
        split.addWidget(left)

        right = QWidget()
        rv_outer = QVBoxLayout(right)
        rv_outer.setContentsMargins(0, 0, 0, 0)
        from PyQt5.QtWidgets import QFrame, QScrollArea
        scroll = QScrollArea()
        scroll.setWidgetResizable(True)
        scroll.setFrameShape(QFrame.NoFrame)
        scroll.setHorizontalScrollBarPolicy(Qt.ScrollBarAlwaysOff)
        inner = QWidget()
        rv = QVBoxLayout(inner)
        scroll.setWidget(inner)
        rv_outer.addWidget(scroll, 1)
        g = QGroupBox("설치 구역")
        f = QFormLayout(g)
        self.cb_area = QComboBox()
        for k, t in P.AREAS.items():
            self.cb_area.addItem(t, k)
        self.cb_area.currentIndexChanged.connect(self.refresh)
        f.addRow("구역", self.cb_area)
        f.addRow(QLabel("양쪽이면 위쪽 인도부터 (기존 순서)"))
        rv.addWidget(g)
        self.box = {a: AreaBox(a, self.refresh) for a in ("upper", "lower")}
        for b in self.box.values():
            rv.addWidget(b)

        g2 = QGroupBox("공정")
        f2 = QFormLayout(g2)
        self.cb_flat = QComboBox()
        for k, t in P.FLAT_MODES.items():
            self.cb_flat.addItem(t, k)
        self.cb_flat.setCurrentIndex(self.cb_flat.findData("precise"))   # 12-23 사용자: 정밀이 기본
        self.sp_passes = QSpinBox(); self.sp_passes.setRange(1, 9); self.sp_passes.setValue(4)
        self.sp_tol = QDoubleSpinBox(); self.sp_tol.setRange(0.2, 5.0); self.sp_tol.setSingleStep(0.1)
        self.sp_tol.setValue(1.0); self.sp_tol.setSuffix(" mm")
        self.sp_passes.setEnabled(self.cb_flat.currentData() == "fast")
        self.cb_flat.currentIndexChanged.connect(lambda *_: self.sp_passes.setEnabled(self.cb_flat.currentData() == "fast"))
        self.cb_flat.currentIndexChanged.connect(self.refresh)
        f2.addRow("평탄화 모드", self.cb_flat)
        f2.addRow("평탄화 횟수", self.sp_passes)
        f2.addRow(QLabel("다지기(탬핑)는 평탄화에 포함 (기존 그대로)"))
        f2.addRow("단차 허용", self.sp_tol)
        rv.addWidget(g2)

        g3 = QGroupBox("공정 단계 (끈 단계는 건너뜀, 2차 노드가 읽음)")
        v3 = QVBoxLayout(g3)
        self.chk = []
        for t in STEP_TEXT:
            c = QCheckBox(t)
            c.setChecked(True)
            c.toggled.connect(self.refresh)
            v3.addWidget(c)
            self.chk.append(c)
        rv.addWidget(g3)

        self.lbl_sum = QLabel()
        self.lbl_sum.setWordWrap(True)
        self.lbl_sum.setTextFormat(Qt.RichText)
        rv.addWidget(self.lbl_sum)
        rv.addStretch(1)
        rv = rv_outer                                  # 아래 버튼 줄은 스크롤 밖 (항상 보임)
        row2 = QHBoxLayout()
        self.btn_ok = QPushButton("이 계획 적용")
        self.btn_ok.setStyleSheet("font-weight:bold; padding:8px;")
        self.btn_ok.clicked.connect(self.accept)
        b = QPushButton("취소")
        b.clicked.connect(self.reject)
        row2.addWidget(self.btn_ok, 2)
        row2.addWidget(b, 1)
        self.btn_mic = QPushButton()                    # 오른쪽 아래. 창이 떠 있는 동안 HMI 마이크 대신 (같은 Listener)
        set_mic_button(self.btn_mic)
        self.btn_mic.setToolTip("음성: '위쪽 패턴 1', '아래쪽 패턴 3', '패턴 1' (켜진 인도 모두)")
        self.btn_mic.setVisible(mic is not None)
        if mic:
            self.btn_mic.clicked.connect(mic)
        self.btn_mic.setFixedSize(48, 38)
        row2.addWidget(self.btn_mic, 0)
        rv.addLayout(row2)
        split.addWidget(right)
        split.setStretchFactor(0, 7)
        split.setStretchFactor(1, 3)
        right.setMinimumWidth(460)
        inner.setMinimumWidth(430)

        if plan:
            self.set_values(plan)
        self.refresh()

    # ---- 값 ----
    def areas(self):
        return P.plan_areas({"area": self.cb_area.currentData()})

    def values(self):
        areas = self.areas()
        pats = {a: {"id": self.box[a].pid(), "code": self.box[a].code()} for a in ("upper", "lower")}
        return dict(area=self.cb_area.currentData(), rows=P.PLAN_ROWS, cols=P.PLAN_COLS,
                    pattern=pats[areas[0]]["id"], patterns={a: pats[a] for a in areas},
                    passes=self.sp_passes.value(), tol=round(self.sp_tol.value(), 2),
                    flat_mode=self.cb_flat.currentData(), steps=[c.isChecked() for c in self.chk],
                    blocks={a: self.blocks.get(a, []) for a in areas})

    def set_values(self, plan):
        for cb, key in ((self.cb_area, "area"), (self.cb_flat, "flat_mode")):
            i = cb.findData(plan.get(key))
            if i >= 0:
                cb.setCurrentIndex(i)
        for sp, key in ((self.sp_passes, "passes"), (self.sp_tol, "tol")):
            if plan.get(key) is not None:
                sp.setValue(plan[key])
        pats = plan.get("patterns") or {}
        for a, box in self.box.items():
            p = pats.get(a) or ({"id": plan.get("pattern")} if plan.get("pattern") in PT.PATTERNS else None)
            if p:
                box.set(p.get("id"), p.get("code", ""))
        for c, on in zip(self.chk, plan.get("steps") or []):
            c.setChecked(bool(on))

    def problem(self):
        bad = [f"{AREA_TEXT[a]}: {self.box[a].problem()}" for a in self.areas() if self.box[a].problem()]
        if not any(c.isChecked() for c in self.chk):
            bad.append("공정 단계를 하나 이상 켜야 합니다")
        return bad

    def showEvent(self, e):
        super().showEvent(e)
        if not getattr(self, "_sized", False):          # 처음엔 일반 창 (화면의 80 % 크기, 가운데). 최대화는 사용자가
            self._sized = True
            scr = self.screen().availableGeometry() if self.screen() else None
            if scr is not None:
                w, h = int(scr.width() * 0.8), int(scr.height() * 0.85)
                self.setGeometry(scr.x() + (scr.width() - w) // 2, scr.y() + (scr.height() - h) // 2, w, h)

    def keyPressEvent(self, e):
        if e.key() == Qt.Key_F11:
            self.setWindowState(self.windowState() ^ Qt.WindowFullScreen)
            return
        super().keyPressEvent(e)

    # ---- 음성 (12-23 chan) ----
    def set_mic_state(self, rec, busy):
        set_mic_button(self.btn_mic, rec, busy)

    def voice_plan(self, kw):
        """12-23 chan: 음성 키워드(plan_voice) 를 창에 반영. 바꾼 것 설명을 돌려줌. do=apply 는 문제 없을 때만 적용."""
        done = []
        if "area" in kw:
            self.cb_area.setCurrentIndex(self.cb_area.findData(kw["area"]))
            done.append(P.AREAS[kw["area"]])
        for a in ("upper", "lower"):
            if a in kw:
                self.box[a].set(kw[a])
                done.append(f"{AREA_TEXT[a]} {PT.PATTERNS[kw[a]][0]}")
        if "pattern" in kw:
            done.append(self.voice_pattern(None, kw["pattern"]))
        if "flat" in kw:
            self.cb_flat.setCurrentIndex(self.cb_flat.findData(kw["flat"]))
            done.append(P.FLAT_MODES[kw["flat"]])
        if "passes" in kw:
            self.sp_passes.setValue(kw["passes"])
            done.append(f"평탄화 {kw['passes']}회")
        if "tol" in kw:
            self.sp_tol.setValue(kw["tol"])
            done.append(f"단차 ±{kw['tol']} mm")
        if "steps" in kw:
            for c, on in zip(self.chk, kw["steps"]):
                c.setChecked(on)
            done.append("공정 " + ", ".join(t for t, on in zip(STEP_TEXT, kw["steps"]) if on))
        self.refresh()
        if kw.get("do") == "cancel":
            self.reject()
            done.append("취소")
        elif kw.get("do") == "apply":
            bad = self.problem()
            if bad:
                done.append("적용 못 함: " + bad[0])
            else:
                self.accept()
                done.append("적용")
        return " / ".join(done) if done else "바꾼 것 없음"

    def voice_pattern(self, area, pid):
        """음성 '위쪽 패턴 3' → 그 인도 패턴을 바꿈. area None 이면 켜진 인도 모두. 결과 문구를 돌려줌."""
        if pid not in PT.PATTERNS:
            return f"패턴 {pid}은(는) 없습니다 ({', '.join(PT.PATTERNS)} 중에서 고르세요)"
        targets = [area] if area else self.areas()
        targets = [a for a in targets if a in self.areas()]
        if not targets:
            return f"{AREA_TEXT.get(area, area)}는 지금 설치 구역이 아닙니다"
        for a in targets:
            self.box[a].set(pid)
        self.refresh()
        return ", ".join(AREA_TEXT[a] for a in targets) + f" → {PT.PATTERNS[pid][0]}"

    # ---- 화면 ----
    def refresh(self, *_):
        if not hasattr(self, "chk"):
            return
        areas = self.areas()
        for a, box in self.box.items():
            box.setEnabled(a in areas)
        self.blocks = {}
        for a in areas:
            if not self.box[a].problem():
                try:
                    self.blocks[a] = PT.layout(self.box[a].code(), a)
                except ValueError:
                    pass
        self.map.set_plan(areas, self.blocks, self.map.sel,
                          {a: PT.check(self.box[a].code(), a)[0] for a in self.blocks})
        rows = [(a, b) for a in areas for b in self.blocks.get(a, [])]
        self.tbl.blockSignals(True)
        self.tbl.setRowCount(len(rows))
        for r, (a, b) in enumerate(rows):
            vals = [b["order"], AREA_TEXT[a], "가로" if b["dir"] == "H" else "세로",
                    f"{b['x']:.1f}", f"{b['y']:.1f}", f"{b['angle']:.1f}"]
            for c, val in enumerate(vals):
                it = QTableWidgetItem(str(val))
                it.setTextAlignment(Qt.AlignCenter)
                it.setData(Qt.UserRole, (a, b["order"]))
                self.tbl.setItem(r, c, it)
        self.tbl.blockSignals(False)
        bad = self.problem()
        kw = self.values()
        steps = " → ".join(t for t, on in zip(STEP_TEXT, kw["steps"]) if on)
        flat = f"고속 {kw['passes']}회" if kw["flat_mode"] == "fast" else "정밀"
        pats = "<br>".join(f"{AREA_TEXT[a]}: {self.box[a].cb.currentText().split('  ')[0]} {len(self.box[a].code())}장"
                           for a in areas)
        self.lbl_sum.setText(
            f"<b>{P.AREAS[kw['area']]} · 블록 {sum(len(self.box[a].code()) for a in areas)}장</b><br>{pats}<br>"
            f"평탄화 {flat} + 다지기 · 단차 ±{kw['tol']:.1f} mm<br>{steps}"
            + (f"<br><b style='color:#c0392b'>{'<br>'.join(bad)}</b>" if bad else ""))
        self.btn_ok.setEnabled(not bad)

    def pick(self, area, order):
        self.map.sel = (area, order)
        self.map.update()
        for r in range(self.tbl.rowCount()):
            if self.tbl.item(r, 0).data(Qt.UserRole) == (area, order):
                self.tbl.blockSignals(True)
                self.tbl.selectRow(r)
                self.tbl.blockSignals(False)
                self.tbl.scrollToItem(self.tbl.item(r, 0))

    def table_sel(self):
        items = self.tbl.selectedItems()
        if items:
            self.map.sel = items[0].data(Qt.UserRole)
            self.map.update()

    # ---- 파일 ----
