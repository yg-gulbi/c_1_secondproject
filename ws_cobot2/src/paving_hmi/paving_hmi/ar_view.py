"""AR 화면 (12-24 chan, 사용자 "2D / 3D / AR 토글, 뎁스 카메라 컴프레스로 받아서 / 적재대도 위에 숫자 뜨게").

손목 D435 컬러 영상(압축 JPEG 토픽)을 배경으로, 로봇 좌표의 물체를 화면에 투영해서 겹쳐 그린다.
  투영: 카메라 자세 = posx_to_T(TCP) @ T_gripper2camera (작업 노드와 같은 hand-eye), 내부 파라미터 = camera_info.
  적재대: 칸마다 맨 위 윗면(적재판 Z + 15 × 개수) 위에 개수 숫자 (실패는 '?', 빨강).
  평탄화: 카메라 영상만 (12-24 사용자 "평탄화에도 AR 포함만 해두자", 겹칠 것은 아직 없음).
  설치·검사: 지금 작업할 자리 하나만 반짝임 + "포설 위치 N번 / X Y 각도", "단차 측정 N번 / X Y / 단차" (작업 노드 plan.layout 실제 좌표).
  TCP 는 AR 이 보일 때만 guard 가 10 Hz 로 읽음 (want_tcp). 이동 중에도 그대로 그림 (사용자 "흐리게 하지 마").
뎁스는 아직 안 씀 (컬러만, 높이 색 겹치기는 나중).
12-28 chan (사용자 "단차검사 … 2D 3D ar에 반영", "깜빡이게 해"): 검사 탭은 깊이 단차 결과가 있으면 칸 윤곽(얇은 흰 선)과
  줄눈 선(합격 초록 · 넘음 빨강 · 애매 노랑, 넘음·애매는 깜빡임) + 단차 글자 "2.9 H5 T" 를 겹침 (depth_view.ar_items, 검사와 같은 BASE 좌표).
"""
import time

import numpy as np
from PyQt5.QtCore import QPointF, QRectF, Qt, QTimer
from PyQt5.QtGui import QColor, QFont, QImage, QPainter, QPen, QPolygonF
from PyQt5.QtWidgets import QWidget
from paving_hmi import protocol as P

FONT = "NanumSquare"
TOPICS = ("/camera/camera/color/image_raw/compressed", "/camera/color/image_raw/compressed")
INFO_TOPICS = ("/camera/camera/color/camera_info", "/camera/color/camera_info")
BLOCK_L, BLOCK_W, TOP_Z = 75.0, 24.0, 39.0          # 놓인 블록 윗면 Z (sequence.TOP)
RACK_BASE_Z, THICK = 11.0, 15.0
RACK_SLOTS = {1: (280.01, 152.38), 2: (280.01, 40.01), 3: (229.01, 152.38), 4: (229.01, 40.01)}   # stock_depth 와 같음
STALE = 1.5                                          # 영상·TCP 가 이보다 오래되면 안내만


def zyz_T(p):
    """두산 posx (x, y, z, a, b, c ZYZ 도) → 4x4."""
    a, b, c = np.radians(p[3:6])
    ca, sa, cb, sb, cc, sc = np.cos(a), np.sin(a), np.cos(b), np.sin(b), np.cos(c), np.sin(c)
    Rz1 = np.array([[ca, -sa, 0], [sa, ca, 0], [0, 0, 1]])
    Ry = np.array([[cb, 0, sb], [0, 1, 0], [-sb, 0, cb]])
    Rz2 = np.array([[cc, -sc, 0], [sc, cc, 0], [0, 0, 1]])
    T = np.eye(4)
    T[:3, :3] = Rz1 @ Ry @ Rz2
    T[:3, 3] = p[:3]
    return T


TCP_LEN = 228.0          # 12-28 chan: TCP GripperDA_v1 = 플랜지에서 툴 z 로 228 mm (block_locator tcp_length, 손-눈 보정 기준)


def tcp_T_from_joints(q_deg):
    """12-28 chan: 관절 [deg] x6 → BASE→TCP(GripperDA_v1) 4x4 [mm]. URDF(dsr_description2 m0609) 순기구학. 모델 없으면 None.
    두산 posx 와 같은 값인지는 에뮬레이터에서 확인 (doc/paving_hmi.md 12-28 AR)."""
    from paving_hmi import robot_model
    m = robot_model.load()
    if m is None:
        return None
    T = m.fk(q_deg)[m.flange].copy()
    T[:3, 3] *= 1000.0
    return T @ np.array([[1, 0, 0, 0], [0, 1, 0, 0], [0, 0, 1, TCP_LEN], [0, 0, 0, 1]], float)


def load_g2c():
    """TCP → 카메라. 작업 노드와 같은 파일 (paving_vision/config), 없으면 paving_stock 값. 못 찾으면 None."""
    try:
        from ament_index_python.packages import get_package_share_directory
        return np.load(get_package_share_directory("paving_vision") + "/config/T_gripper2camera.npy")
    except Exception:                                        # noqa: BLE001
        pass
    try:
        from paving_stock.stock_depth import load_handeye
        return load_handeye()
    except Exception:                                        # noqa: BLE001
        return None


def project(pts, K, T_bc, w=None, h=None):
    """BASE 점들 (N,3) → 화면 픽셀 (N,2). 카메라 뒤는 None. K = (fx, fy, cx, cy), T_bc = BASE→카메라 자세."""
    Tcb = np.linalg.inv(T_bc)
    P = (Tcb[:3, :3] @ np.asarray(pts, float).T).T + Tcb[:3, 3]
    out = []
    for x, y, z in P:
        if z <= 1.0:
            out.append(None)
        else:
            out.append((K[0] * x / z + K[2], K[1] * y / z + K[3]))
    return out


def block_corners(x, y, angle, z=TOP_Z):
    """블록 윗면 꼭짓점 (angle 0 = 긴 변이 X)."""
    a = np.radians(angle)
    u = np.array([np.cos(a), np.sin(a)]) * BLOCK_L / 2
    v = np.array([-np.sin(a), np.cos(a)]) * BLOCK_W / 2
    c = np.array([x, y])
    return [(*(c + s * u + t * v), z) for s, t in ((1, 1), (1, -1), (-1, -1), (-1, 1))]


def overlay_items(kind, s, blocks=None, cell_color=None, judge_color=None):
    """그릴 것 목록: ("poly", 점들, 채움색, 테두리 굵기, 글자) / ("label", 점, 글자, 색). 순수 계산 (시험용)."""
    out = []
    if not s:
        return out
    if kind == "stock":
        st = s.get("stock") or {}
        if st.get("piles"):
            # 12-29 chan (사용자 "평탄화 빼고 전부 반영"): 3장 적재(stack:=triple)면 4칸 대신 더미 하나.
            #   맨 위 블록마다 윗면 테두리 (불량 빨강, 정상 초록), 더미 가운데에 층수, 꺼내 둔 더미에는 장수
            m = P.main_pile(st["piles"])
            for pl in st["piles"]:
                lines = P.pile_lines(pl)
                for b in pl.get("blocks") or []:
                    z = RACK_BASE_Z + THICK * max(lines or [int(pl.get("layers") or 1)])
                    out.append(("poly", block_corners(b["x"], b["y"], b.get("angle", pl.get("angle", 0.0)), z),
                                "#e74c3c" if b.get("defect") is True else "#58d68d", 2, ""))
                top = RACK_BASE_Z + THICK * max(lines or [0])
                if pl is m:
                    out.append(("label", (pl["x"], pl["y"], top), f"{max(lines)}",
                                "#f7dc6f", f"{max(lines)}층 · 줄별 {'·'.join(map(str, lines))}"))
                else:
                    out.append(("label", (pl["x"], pl["y"], top), f"{int(pl.get('total') or 0)}",
                                "#85c1e9", "꺼내 둔 블록" if pl.get("where", "rack") == "rack" else "도로에 둠"))
            return out
        counts, failed = st.get("counts") or [None] * 4, st.get("failed") or [False] * 4
        for i, (x, y) in RACK_SLOTS.items():
            n = counts[i - 1] if i - 1 < len(counts) else None
            bad = (failed[i - 1] if i - 1 < len(failed) else False) or n is None
            z = RACK_BASE_Z + THICK * (n or 0)
            out.append(("label", (x, y, z), "?" if bad else f"{n}", "#e74c3c" if bad else "#f7dc6f", f"{i}번"))
        return out
    if kind == "flat":                 # 12-29 chan: v2 인도 자리·지도·다음 쓸기 (flat_v2.ar_items). ctx 의 flat 한 벌은 paintEvent 가 넘김
        return out
    if not blocks:
        return out
    # 12-24 사용자 "해당 위치만 반짝거리게 / 포설 위치 이렇게 정량적인 단어로": 지금 작업할 자리 하나만, 번호·좌표(·단차)
    pl, ins = s.get("place") or {}, s.get("inspect") or {}
    cur = (ins if kind == "inspect" else pl).get("current", -1)
    if kind != "inspect":
        # 12-28 chan (사용자 "3개 한번에 놓으니까 AR 에서 3개 깜빡거리게"): 작업 중인 칸 전부 (3장 한 번에 = 3칸). 글자는 가운데 한 칸에만
        cells = pl.get("cells") or []
        doing = [x for x in blocks if x["cell"] < len(cells) and cells[x["cell"]] == P.CELL_DOING]
        if len(doing) > 1:
            doing.sort(key=lambda x: x["no"])
            mid = doing[len(doing) // 2]
            nos = "·".join(str(x["no"]) for x in doing)
            for x in doing:
                txt = (f"포설 위치 {nos}번 ({len(doing)}장 한 번에)\nX {mid['x']:.1f}  Y {mid['y']:.1f}\n{mid['angle']:.1f}°"
                       if x is mid else "")
                out.append(("poly", block_corners(x["x"], x["y"], x["angle"]), "#f5b041", 3, txt))
            return out
    b = next((x for x in blocks if x["cell"] == cur), None)
    if b is None:
        return out
    if kind == "inspect":
        dz = ins.get("dz") or []
        d = dz[cur] if cur < len(dz) else None
        txt = f"단차 측정 {b['no']}번\nX {b['x']:.1f}  Y {b['y']:.1f}" + ("" if d is None else f"\n{d:+.2f} mm")
        col = "#5dade2"
    else:
        txt = f"포설 위치 {b['no']}번\nX {b['x']:.1f}  Y {b['y']:.1f}\n{b['angle']:.1f}°"     # 12-30: 칸 위 글자라 각도는 셋째 줄
        col = "#f5b041"
    out.append(("poly", block_corners(b["x"], b["y"], b["angle"]), col, 3, txt))
    return out


class ArView(QWidget):
    """kind: stock | place | inspect. ctx() → {"status", "tcp", "tcp_t", "jpeg", "jpeg_t", "K", "node"}."""

    def __init__(self, kind, ctx, cell_color=None, judge_color=None):
        super().__init__()
        self.kind, self.ctx = kind, ctx
        self.cell_color, self.judge_color = cell_color or {}, judge_color or {}
        self.g2c = load_g2c()
        self.img, self.img_t, self.jpeg_id = None, 0.0, None
        self.blocks, self.plan_key = None, None
        self.c = {}
        self.setMinimumSize(320, 240)
        self.timer = QTimer(self)
        self.timer.timeout.connect(self.tick)

    # DualView 가 부르는 것 (AR 은 상태를 ctx 에서 직접 읽으므로 값은 안 씀)
    def set_data(self, *a, **kw):
        pass

    def set_extra(self, **kw):
        pass

    def animate(self, *_):
        pass

    def intro(self):
        pass

    def showEvent(self, ev):
        super().showEvent(ev)
        # 12-30 chan (2차 점검 28): 다시 열면 지난 영상을 버리고 새 JPEG 이 온 뒤에만 그림 (닫기 전 장면이 남던 것)
        c = self.ctx() or {}
        jp = c.get("jpeg")
        self.img, self.jpeg_id = None, (id(jp) if jp is not None else None)
        self.show_t = time.time()
        self.timer.start(50)                    # 20 Hz (12-28 chan: 10 → 20, 이동 중 더 매끄럽게)
        self._want(True)

    def hideEvent(self, ev):
        super().hideEvent(ev)
        self.timer.stop()
        self._want(False)

    def _want(self, on):
        c = self.ctx() or {}
        node = c.get("node")
        if node is not None and hasattr(node, "ar_want"):
            node.ar_want(self, on)

    def tick(self):
        self.c = self.ctx() or {}
        jp = self.c.get("jpeg")
        if jp is not None and id(jp) != self.jpeg_id and self.c.get("jpeg_t", time.time()) >= getattr(self, "show_t", 0) - 0.5:
            self.jpeg_id = id(jp)
            self.img = self.decode(jp)
            self.img_t = self.c.get("jpeg_t", time.time())
        plan = (self.c.get("status") or {}).get("plan")
        key = repr(plan)
        if self.kind != "stock" and key != self.plan_key:
            self.plan_key, self.blocks = key, self.make_blocks(plan)
        self.update()

    @staticmethod
    def decode(jpeg):
        try:
            import cv2
            a = cv2.imdecode(np.frombuffer(bytes(jpeg), np.uint8), cv2.IMREAD_COLOR)
            if a is None:
                return None
            a = cv2.cvtColor(a, cv2.COLOR_BGR2RGB)
            h, w = a.shape[:2]
            return QImage(a.data, w, h, 3 * w, QImage.Format_RGB888).copy()
        except Exception:                                    # noqa: BLE001
            return None

    @staticmethod
    def make_blocks(plan):
        """작업 노드와 같은 실제 자리 (paving_task.eta_sim.blocks_for = node.apply 규칙). no = 놓는 순서 번호."""
        if not plan:
            return None
        try:
            from paving_task import eta_sim
            blocks, order = eta_sim.blocks_for(plan)
        except Exception:                                    # noqa: BLE001
            return None
        return [{"x": b["x"], "y": b["y"], "angle": b["angle"], "cell": order[k], "no": k + 1} for k, b in enumerate(blocks)]

    # ---- 그리기
    def paintEvent(self, ev):
        self.paint_scene(ev)
        fs = self.c.get("flat") if self.kind == "flat" else None
        if fs and self.img is not None:                     # 12-29: 쓸 자리를 계산하는 동안
            from paving_hmi.flat_v2 import paint_thinking, thinking
            if thinking(fs["state"]):
                paint_thinking(self, QPainter(self), fs["state"], QRectF(0, 48, self.width(), 96))      # 위쪽 경고 글을 안 가리게

    def paint_scene(self, ev):
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)
        p.fillRect(self.rect(), QColor("#17202a"))
        c, now = self.c, time.time()
        if self.img is None:
            self.note(p, "카메라 영상 없음\n(realsense 압축 토픽 …/color/image_raw/compressed 확인)")
            return
        iw, ih = self.img.width(), self.img.height()
        sc = min(self.width() / iw, self.height() / ih)
        ox, oy = (self.width() - iw * sc) / 2, (self.height() - ih * sc) / 2
        p.drawImage(QRectF(ox, oy, iw * sc, ih * sc), self.img)
        why = []
        if now - self.img_t > STALE:
            why.append("영상이 멈춤")
        K, tcp = c.get("K"), c.get("tcp")
        if K is None:
            why.append("camera_info 없음")
        if tcp is None or now - c.get("tcp_t", 0.0) > STALE:
            why.append("로봇 TCP 값 없음 (두산 서비스)")
        if self.g2c is None:
            why.append("카메라 보정(hand-eye) 파일 없음")
        if why:
            self.note(p, " · ".join(why), top=True)
            return
        T_bc = (c["tcp_T"] if c.get("tcp_T") is not None else zyz_T(tcp)) @ self.g2c     # 12-28 chan: 관절값 순기구학 우선
        items = overlay_items(self.kind, c.get("status"), self.blocks, self.cell_color, self.judge_color)
        if self.kind == "flat" and c.get("flat"):
            from paving_hmi.flat_v2 import ar_items
            fs = c["flat"]
            items += ar_items(fs["state"], fs.get("beds") or {}, fs.get("areas") or [], fs.get("limit"))
        if self.kind == "inspect" and c.get("repair") and self.blocks:    # 12-28 chan: 부분 보수 중인 칸 (주황, 단계 글자)
            rp = c["repair"]
            for b in self.blocks:
                if b.get("no") in rp["nos"]:
                    # 12-30 사용자 "검은 박스 말고 반짝이는 칸에 포개서": 글자를 그 칸 위에 (끝 True = 칸 위 글자)
                    items.append(("poly", block_corners(b["x"], b["y"], b["angle"]), "#f39c12", 3,
                                  f"{b['no']}번\n{rp['text'].replace('보수: ', '')}", True, None, True))
        tf = lambda q: QPointF(ox + q[0] * sc, oy + q[1] * sc)       # noqa: E731
        if self.kind == "inspect" and c.get("depth"):
            self.paint_depth(p, c["depth"], K, T_bc, tf, now)
        if any(it[0] == "mapimg" for it in items):           # 12-29 chan: 평탄화 지도 색 설명 (주황 모래와 안 겹치는 색)
            self.flat_legend(p)
        for it in items:
            if it[0] == "mapimg":                            # 12-29 chan: 평탄화 높이 지도 (보간한 그림, 인도 면에 원근으로)
                q = project(it[1], K, T_bc)
                if any(x is None for x in q):
                    continue
                from paving_hmi.flat_v2 import draw_on_quad, map_image
                if getattr(self, "_flat_img", (None,))[0] is not it[2]:      # 객체를 쥐어 id 재사용 없음
                    self._flat_img = (it[2], map_image(it[2], 12, ar=True))      # 촘촘히 (등고선이 안 번지게)
                if self._flat_img[1] is not None:
                    draw_on_quad(p, self._flat_img[1], [tf(x) for x in q])
                continue
            if it[0] == "banner":                            # 12-29 사용자 "AR 에도 쓸기 횟수": 화면 아래 가운데 크게
                self.flat_banner(p, it[1])
                continue
            if it[0] == "arrow":                             # 12-29 chan: 평탄화 다음 쓸기
                q = project([it[1], it[2]], K, T_bc)
                if any(x is None for x in q):
                    continue
                from paving_hmi.flat_v2 import Flat2DV2
                Flat2DV2.arrow(p, tf(q[0]), tf(q[1]), QColor(it[3]), 5)
                continue
            if it[0] == "poly":
                pts = project(it[1], K, T_bc)
                if any(q is None for q in pts):
                    continue
                poly = QPolygonF([tf(q) for q in pts])
                blink = it[5] if len(it) > 5 else True       # 12-29 chan: 평탄화 지도 칸·끝난 인도는 안 깜빡임
                on = int(now * 2.5) % 2 == 0 if blink else True
                col = QColor(it[2])
                if len(it) > 6 and it[6] is not None:        # 채움 알파를 정한 것 (지도 칸 반투명, 테두리만)
                    p.setPen(QPen(col, it[3]) if it[3] else Qt.NoPen)
                    col.setAlpha(it[6] if (on or not blink) else 30)
                    p.setBrush(col if it[6] else Qt.NoBrush)
                    if blink and not on:
                        p.setPen(QPen(QColor(it[2]).lighter(160), it[3]))
                else:
                    p.setPen(QPen(QColor("white") if on else col, it[3]))
                    col.setAlpha(170 if on else 40)
                    p.setBrush(col)
                p.drawPolygon(poly)
                if not it[4]:                              # 12-28 chan: 여러 칸이면 글자는 한 칸에만
                    continue
                if (len(it) > 7 and it[7]) or self.kind in ("place", "inspect"):     # 12-30 사용자 "나머지 전부": 설치·검사 칸 글자도 칸 위
                    self.cell_text(p, poly, it[4])
                    continue
                box = poly.boundingRect()
                p.setFont(QFont(FONT, 10, QFont.Bold))
                r = QRectF(box.center().x() - 110, box.bottom() + 6, 220, 58)
                p.fillRect(r, QColor(0, 0, 0, 160))
                p.setPen(QColor("white"))
                p.drawText(r, Qt.AlignCenter, it[4])
            else:
                q = project([it[1]], K, T_bc)[0]
                if q is None:
                    continue
                pt = tf(q)
                r = 26 * max(sc, 0.6)
                p.setPen(QPen(QColor("black"), 2))
                p.setBrush(QColor(it[3]))
                p.drawEllipse(pt, r, r)
                p.setFont(QFont(FONT, int(r * 0.8), QFont.Bold))
                p.drawText(QRectF(pt.x() - r, pt.y() - r, 2 * r, 2 * r), Qt.AlignCenter, it[2])
                p.setPen(QColor("white"))
                p.setFont(QFont(FONT, 9, QFont.Bold))
                p.drawText(QRectF(pt.x() - 80, pt.y() + r, 160, 18), Qt.AlignCenter, it[4])   # 12-29: 3장 적재 글자가 길어 넓힘

    @staticmethod
    def cell_text(p, poly, txt):
        """12-30: 칸(다각형) 한가운데에 글자. 상자 없이 검은 테두리 글씨로 (깜빡이는 칸과 같이 보이게). 칸 크기에 맞춰 글자 크기."""
        box = poly.boundingRect()
        lines = txt.split("\n")
        size = 18
        while size > 11:                     # 칸 폭·높이에 들어가는 가장 큰 글자 (작아도 11pt: 칸을 조금 넘쳐도 읽히게)
            p.setFont(QFont(FONT, size, QFont.Bold))
            fm = p.fontMetrics()
            if max(fm.horizontalAdvance(t) for t in lines) <= box.width() * 1.05 and fm.height() * len(lines) <= box.height() * 1.1:
                break
            size -= 1
        p.setFont(QFont(FONT, size, QFont.Bold))
        r = QRectF(box.center().x() - 160, box.center().y() - box.height() - 40, 320, 2 * box.height() + 80)
        p.setPen(QColor(0, 0, 0, 230))
        for dx, dy in ((-2, 0), (2, 0), (0, -2), (0, 2), (-1, -1), (1, 1), (-1, 1), (1, -1)):
            p.drawText(r.translated(dx, dy), Qt.AlignCenter, txt)
        p.setPen(QColor("white"))
        p.drawText(r, Qt.AlignCenter, txt)

    def flat_banner(self, p, rows):
        p.setFont(QFont(FONT, 15, QFont.Bold))
        fm = p.fontMetrics()
        w = max(fm.horizontalAdvance(t) for t, _ in rows) + 28
        h = 30 * len(rows) + 10
        r = QRectF((self.width() - w) / 2, 8, w, h)                        # 위 가운데 (인도 글 상자와 안 겹치게)
        p.setPen(Qt.NoPen)
        p.setBrush(QColor(0, 0, 0, 175))
        p.drawRoundedRect(r, 6, 6)
        for k, (t, c) in enumerate(rows):
            p.setPen(QColor(c) if k == 0 else QColor("#d5d8dc"))
            p.drawText(QRectF(r.left(), r.top() + 5 + 30 * k, r.width(), 30), Qt.AlignCenter, t)

    def flat_legend(self, p):
        """12-29: AR 평탄화 색 설명 (그라데이션 막대 −3 ~ +3 mm, 가운데 투명 = 목표, 선 = 0.5 mm 등고선)."""
        from paving_hmi.flat_v2 import AR_ALPHA, CONTOUR_MM, PASS_MM, ar_color
        import numpy as np
        r = QRectF(10, self.height() - 40, 540, 30)
        p.fillRect(r, QColor(0, 0, 0, 170))
        p.setFont(QFont(FONT, 9, QFont.Bold))
        p.setPen(QColor("white"))
        p.drawText(QRectF(r.left() + 6, r.top(), 70, r.height()), Qt.AlignVCenter, "−3 낮음")
        bar = QRectF(r.left() + 64, r.top() + 9, 180, 12)
        n = 90
        zs = np.linspace(-3, 3, n)
        cs = ar_color(zs)
        for k in range(n):
            a = min(1.0, max(0.0, (abs(zs[k]) - 0.3) / (PASS_MM - 0.3))) ** 0.7 * AR_ALPHA
            p.fillRect(QRectF(bar.left() + bar.width() * k / n, bar.top(), bar.width() / n + 0.5, bar.height()),
                       QColor(int(cs[k][0]), int(cs[k][1]), int(cs[k][2]), int(max(a, 25) * 2)))
        p.setPen(QColor("white"))
        p.drawText(QRectF(bar.right() + 6, r.top(), 290, r.height()), Qt.AlignVCenter,
                   f"+3 mm 높음 · 흰 선 = 목표 · 선 {CONTOUR_MM:g} mm")

    def paint_depth(self, p, depth, K, T_bc, tf, now):
        """12-28 chan: 깊이 단차 칸 윤곽·줄눈. 문제 줄눈(넘음·애매)은 굵게 깜빡이고 글자를 크게, 합격은 얇게."""
        from paving_hmi.depth_view import ar_items, blink_on
        res, per = depth
        segs, boxes = ar_items(res, per, TOP_Z)
        p.setBrush(Qt.NoBrush)
        p.setPen(QPen(QColor(255, 255, 255, 150), 1))
        for b in boxes:
            pts = project(b, K, T_bc)
            if all(q is not None for q in pts):
                p.drawPolygon(QPolygonF([tf(q) for q in pts]))
        on = blink_on(now)
        for _, a, b, col, txt, blink, mid in sorted(segs, key=lambda s_: s_[5]):     # 문제 줄눈을 위에
            q = project([a, b, mid], K, T_bc)
            if any(x is None for x in q):
                continue
            c = QColor(col)
            if blink and not on:
                c.setAlpha(50)
            p.setPen(QPen(c, 5 if blink else 2, Qt.SolidLine, Qt.RoundCap))
            p.drawLine(tf(q[0]), tf(q[1]))
            if blink:
                p.setFont(QFont(FONT, 10, QFont.Bold))
                w = p.fontMetrics().horizontalAdvance(txt) + 10
                pt = tf(q[2])
                r = QRectF(pt.x() - w / 2, pt.y() - 10, w, 20)
                bg = QColor(col)
                bg.setAlpha(230 if on else 120)
                p.fillRect(r, bg)
                p.setPen(QColor("white"))
                p.drawText(r, Qt.AlignCenter, txt)

    def note(self, p, text, top=False):
        p.setPen(QColor("#f7dc6f"))
        p.setFont(QFont(FONT, 11, QFont.Bold))
        r = QRectF(0, 0, self.width(), 40) if top else QRectF(self.rect())
        if top:
            p.fillRect(r, QColor(0, 0, 0, 150))
        p.drawText(r, Qt.AlignCenter | Qt.TextWordWrap, text)
