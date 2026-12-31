"""단계별 탭 3D 보기 (HMI V2, 2026-12-14, 브랜치 chan-hmi-v2).

각 단계 탭(① 적재대 ② 평탄화 ③ 설치 ④ 단차 검사) 오른쪽 위 [2D | 3D] 버튼으로 같은 자리에서 그림을 바꾼다.
  - 데이터는 2D 와 똑같이 /paving/status (작업 노드) · 재고 측정 노드 · 단차 검사 노드 값을 쓴다. 새 토픽 없음.
  - DualView.set_data(...) 가 2D 그림과 3D 장면에 같은 값을 넘긴다. 3D 에만 필요한 값(칸 상태, 동작 단계, 단차 mm)은
    set_extra(...) 로 먼저 넘긴다 (hmi_main.update_place / update_inspect).
  - 화면 느낌: 흰 배경 + 회색 모델, 지금 작업 중인 것만 색으로 빛나게 (테슬라 차량 화면 같은 느낌).
    (12-14: 처음엔 검정 배경이었으나 흰 배경으로 바꿈. 빛 테두리도 더하기 섞기 → 반투명)
    값이 바뀌면 툭 바뀌지 않고 이어서 움직인다 (블록 쌓기·내려앉기, 판 미끄러짐, 단차 막대 차오름).
    3D 로 바꾸면 위에서 내려다본 시점(2D 와 같은 방향)에서 비스듬한 시점으로 카메라가 돈다.
    작업 중인 것이 없으면 카메라가 천천히 공전. 마우스로 돌리면(왼쪽 끌기)·확대(휠) 6초 동안 공전 멈춤, 더블클릭 = 처음 시점.
  - 방향: 2D 그림의 아래쪽 = 로봇 쪽 = 3D 의 앞쪽(-Y). 칸 번호·위치는 2D GridView 와 같다.
  - 길이 단위는 그림용 (블록 길이 1.0). 블록 두께·단차는 잘 보이게 과장했다 (실제 mm 비율 아님, 단차는 화면에 배율 표시).
  - 모양 (12-14 사용자 요청으로 바꿈):
      블록은 모두 젠가 모양 (길쭉한 직육면체). ① 적재대는 2x2 칸에 몇 층이든 쌓인 만큼.
      ② 평탄화는 앞·뒤로 튀어나온 연석 사이 울퉁불퉁한 모래를 평탄화 판이 연석을 타고 슥삭슥삭 밀어 고름.
      ③ 설치·④ 단차도 같은 연석 + 고른 모래 위에 블록. 모래 높이 = 연석 - 블록 두께 → 놓인 블록 윗면 = 연석 윗면.

필요한 패키지 (없으면 3D 버튼만 꺼지고 2D 는 그대로 동작):
  sudo apt install python3-pyqtgraph python3-opengl python3-pyqt5.qtopengl
"""
import math
import os
import time

from PyQt5.QtCore import QSettings, Qt, QTimer
from PyQt5.QtGui import QColor, QFont, QMatrix4x4, QVector3D
from PyQt5.QtWidgets import QButtonGroup, QHBoxLayout, QLabel, QPushButton, QStackedWidget, QVBoxLayout, QWidget

try:
    import numpy as np
    # 12-31 chan (CPU 측정): PyOpenGL 은 GL 명령마다 glGetError 를 불러서 3D CPU 의 큰 몫 (20초에 35만 번).
    #   OpenGL.GL 을 처음 부르기 전에 꺼야 함. GL 오류를 찾을 땐 PAVING_GL_CHECK=1
    import OpenGL
    OpenGL.ERROR_CHECKING = os.environ.get("PAVING_GL_CHECK") == "1"
    import pyqtgraph.opengl as gl
    HAVE_3D, WHY_NO_3D = True, ""
except Exception as e:          # 패키지 없음 → 2D 만
    gl = None
    HAVE_3D, WHY_NO_3D = False, f"3D 패키지 없음 ({e}). sudo apt install python3-pyqtgraph python3-opengl python3-pyqt5.qtopengl"

from paving_hmi import protocol as P
from paving_hmi import robot_model

# 관절값 공급: () -> [J1..J6 deg] 또는 None(로봇 값 없음). None 이면 홈 자세로 서 있음
# V2 는 아무도 안 넣음 → 로봇은 홈 자세 고정. V3 (브랜치 chan-hmi-v3) 에서 hmi_main 이 /dsr01/joint_states 를 넣음
JOINT_SOURCE = None
# 12-15: 그리퍼 열고 닫기 그림. hmi_main 이 상태의 gripper_closed 를 넣음 (True 다묾 / False 벌림 / None 모름 → 벌림)
GRIP_SOURCE = None
TAMPER_SOURCE = None     # 12-16: () → 다짐판을 쥐었나 (hmi_main 이 /paving/tamp_status holding 으로 정함)
ROLLER_SOURCE = None     # 12-16: () → ④ 롤러를 쥐었나 (hmi_main 이 /paving/inspect_result roller.held 로 정함)
PILES_SOURCE = None      # 12-28 chan: () → 작업 노드 stock.piles (3장씩 쌓는 적재대, 찾은 자리). 실좌표 3D 탭 모두에 그림
ASIDE_SOURCE = None      # 12-28 chan: () → 07 부분 보수가 빼 둔 블록 [{xy, n, angle, where, cells}]
SCRAPER_SOURCE = None    # 12-15: () → 스크래퍼를 쥐었나 (hmi_main 이 작업 노드 평탄화 tool 로 정함). 모든 3D 탭 팔에 그림

if HAVE_3D:
    # 탭 4개의 3D 장면이 OpenGL 셰이더를 같이 쓰게 함. QApplication 만들기 전에 켜야 해서 import 할 때 켠다
    # (안 켜면 두 번째 3D 장면부터 glUseProgram invalid value 로 안 그려짐, 2026-12-14 시험에서 확인)
    from PyQt5.QtCore import QCoreApplication
    QCoreApplication.setAttribute(Qt.AA_ShareOpenGLContexts)

FONT = "NanumSquare"
BG = "#f4f6f7"          # 12-14: 검정 → 흰 배경 (사용자 요청, 2D 그림 배경과 같은 색)
BLOCK_MM = 15.0      # 블록 두께 [mm] (rokey BLOCK_H). 그림 블록 두께 BH 가 이 값에 해당 → 단차 과장 배율 표시용


def rgba(h, a=1.0, k=1.0):
    """'#rrggbb' → (r, g, b, a) 0~1. k 는 밝기 배율."""
    c = QColor(h)
    return (min(c.redF() * k, 1.0), min(c.greenF() * k, 1.0), min(c.blueF() * k, 1.0), a)


def mix(c1, c2, t):
    return tuple(a + (b - a) * t for a, b in zip(c1, c2))


def approach(cur, tgt, dt, rate=7.0):
    """cur 를 tgt 로 부드럽게 (지수 감쇠). 프레임 수와 상관없이 같은 빠르기."""
    return tgt + (cur - tgt) * math.exp(-rate * dt)


def ease(t):
    t = max(0.0, min(1.0, t))
    return 1 - (1 - t) ** 3


# 3D 색 (흰 배경용, 12-14 변경). 의미는 2D 범례와 같은 색 계열
C_PAD = rgba("#d5d8dc")           # 빈 칸·기둥 받침 (2D 대기 회색)
C_BLOCK = rgba("#f2b880")         # 놓인 블록: 연한 주황 (12-14 사용자, 그 전엔 콘크리트 회색 #aeb6bf)
C_BLOCK_DIM = rgba("#f7dcc0")     # 설치됐지만 아직 안 잰 블록 (주황을 더 연하게)
C_DOING = rgba("#f5b041")         # 작업 중 (2D 주황)
C_DONE = rgba("#58d68d")          # 완료·합격 (2D 초록)
C_FAIL = rgba("#ec7063")          # 실패·불합격 (2D 빨강)
C_SKIP = rgba("#85929e")          # 건너뜀·미설치 (2D 와 같은 진회색)
C_ACCEPT = rgba("#d2b4de")        # 통과(작업자)
C_MEASFAIL = rgba("#f5cba7")      # 측정 실패
C_ACCENT = rgba("#3da5ff")        # 다음·측정 장치
C_STEEL = rgba("#5d6d7e")
T_MAIN = (23, 32, 42, 255)        # 글자 (흰 배경이라 진하게)
T_DIM = (127, 140, 141, 255)
T_ON = (23, 32, 42, 255)          # 블록 위 글자
C_CURB = rgba("#c9cccd")          # 연석 (12-14: 조금 밝게, 그 전엔 #b3b6b7)
C_SAND = rgba("#d9c49a")          # 모래
C_BASE = rgba("#b49f7f")          # 기층 (모래 밑)
C_PAVED = rgba("#f5d2ae")         # 이미 포장된 인도 (보도블럭과 같은 주황 계열, 연하게)
C_ROAD = rgba("#868e92")          # 차도 (아스팔트, 흰 테마라 밝게)
C_LINE_Y = rgba("#f4c20d")        # 중앙선
C_LINE_W = rgba("#fbfcfc")        # 가장자리선
C_SLOT = rgba("#c4ad83")          # 모래 위 빈 칸 표시 (모래보다 조금 진하게)

# 모양 (12-14 사용자 요청: 젠가 모양 블록, 연석 + 모래). 길이 단위는 그림용
# 블록 = 실제 보도블럭 비율 200 x 100 x 60 mm (12-14 사용자 요청, 그 전엔 젠가 비율). 그림 길이 1 = 블록 길이
BL, BW, BT = 1.0, 0.5, 0.3        # 블록 길이(X) · 폭(Y) · 두께(Z). 적재대·설치·단차 모두 같은 블록
PX, PY = BL + 0.025, BW + 0.025   # 설치 칸 간격 (줄눈 5 mm)
# 거리 (12-14 사용자 요청: 한국 연석 + 가운데 차도). 길이는 블록 길이 200 mm = 1 기준
#   보차도 경계석 (차도 쪽): 윗폭 180 mm, 높이 250 mm, 1 m 마다 이음매, 차도 위로 100 mm 튀어나옴 (규격 150 → 사용자 요청)
#   보도 경계블록 (인도 바깥쪽): 폭 120 mm, 윗면은 인도와 같음
#   차도 폭은 실제(6~7 m)대로면 화면을 다 차지해서 줄여 그림 (600 mm 상당, 중앙선·가장자리선만)
CURB_H, CURB_W = 1.25, 0.9        # 보차도 경계석 높이·윗폭 (인도 앞·뒤로 튀어나옴)
EDGE_W = 0.6                      # 보도 경계블록 폭
CURB_SEG = 5.0                    # 연석 한 개 길이 (1 m)
ROAD_W = 3.0                      # 차도 폭 (줄여 그림)
ROAD_Z = CURB_H - 0.5             # 차도 윗면 (연석이 100 mm 튀어나오게, 12-14 사용자: 150 mm 는 너무 깊어 보여서)
SAND_T = 0.15                     # 모래 두께 30 mm (그 밑은 기층)
SAND_L = CURB_H - BT              # 고른 모래 높이 = 연석 윗면 - 블록 두께 → 놓인 블록 윗면 = 연석 윗면
UNIT_MM = 75.0                    # 그림 길이 1 = 75 mm (젠가 블록 길이). M0609 를 실제 비율로 그릴 때 씀
NEAR_MM = 354.0                   # 로봇 받침 중심 ~ 작업 구역 앞 끝 (평탄화 시작 X 354 mm 기준, 대략)


def _box_md():
    """밑면 중심이 원점인 1 x 1 x 1 상자 (z 0~1). 면 순서: 아래 2, 위 2, 앞(-Y) 2, 뒤(+Y) 2, 왼쪽(-X) 2, 오른쪽(+X) 2."""
    v = np.array([[x, y, z] for z in (0, 1) for y in (-.5, .5) for x in (-.5, .5)], dtype=float)
    f = np.array([[0, 2, 1], [1, 2, 3], [4, 5, 6], [5, 7, 6], [0, 1, 4], [1, 5, 4],
                  [2, 6, 3], [3, 6, 7], [0, 4, 2], [2, 4, 6], [1, 3, 5], [3, 7, 5]])
    return gl.MeshData(vertexes=v, faces=f)


# 면 밝기 (직접 칠하는 조명). pyqtgraph 기본 조명(shaded)은 회색 블록이 너무 어두워서 바꿈 (2026-12-14 시험)
FACE_SHADE = [0.40, 0.40, 1.00, 1.00, 0.80, 0.80, 0.88, 0.88, 0.64, 0.64, 0.72, 0.72]


def put(item, x, y, z, sx=1.0, sy=1.0, sz=1.0):
    """item 을 (x, y, z) 에 놓고 (sx, sy, sz) 로 늘림."""
    m = QMatrix4x4()
    m.translate(x, y, z)
    m.scale(sx, sy, max(sz, 1e-4))
    item.setTransform(m)


if HAVE_3D:
    # 12-31 chan (사용자 "30 프레임 말고 20 으로"): 3D 는 초당 최대 FPS_3D 번만 그림. 물체가 보내는 그리기 요청은
    #   모아 두었다가 다음 틱에 한 번 (예전엔 타이머 30 + 물체마다 따로 → 초당 31~41번). 바꾸려면 PAVING_3D_FPS
    FPS_3D = max(5, min(60, int(os.environ.get("PAVING_3D_FPS", "20") or 20)))
    FRAME_MS = int(round(1000.0 / FPS_3D))
    ORBIT_DT = 0.9 / FPS_3D                               # 공전도 틱마다 (FPS_3D)
    ALWAYS_REDRAW = os.environ.get("PAVING_3D_ALWAYS") == "1"
    from pyqtgraph import functions as _pgfn
    from pyqtgraph.Transform3D import Transform3D as _T3

    class QMesh(gl.GLMeshItem):
        """12-31 chan: 위치·보이기가 그대로면 아무것도 안 함 (같은 값을 매 프레임 넣어도 다시 그리기 요청이 안 감)."""

        def setTransform(self, tr):
            tr = _T3(tr)
            if tr == self.transform():
                return
            super().setTransform(tr)

        def setVisible(self, vis):
            if bool(vis) == self.visible():
                return
            super().setVisible(vis)

    class QText(gl.GLTextItem):
        """12-31 chan: 글자·자리·색·글꼴이 그대로면 아무것도 안 함."""

        def setData(self, **kw):
            if kw and all(self._same(k, v) for k, v in kw.items()):
                return
            super().setData(**kw)

        def _same(self, k, v):
            cur = getattr(self, k, None)
            if cur is None:
                return False
            try:
                if k == "pos":
                    return len(cur) == len(v) and all(float(a) == float(b) for a, b in zip(cur, v))
                if k == "color":
                    return _pgfn.mkColor(v) == cur
                return v == cur
            except (TypeError, ValueError):
                return False

        def setVisible(self, vis):
            if bool(vis) == self.visible():
                return
            super().setVisible(vis)

    def _cam_key(o):
        c = o["center"]
        return (o["distance"], o["elevation"], o["azimuth"], o.get("fov"), c.x(), c.y(), c.z())

    class FaceMesh(QMesh):
        """상자 하나. 색을 주면 면마다 밝기를 달리 칠한다 (윗면 밝게, 옆면 어둡게). 같은 색이면 다시 안 칠함."""

        SHADE = np.array(FACE_SHADE)

        def __init__(self, color, gl_options="opaque"):
            super().__init__(meshdata=_box_md(), shader=None, smooth=False, glOptions=gl_options, computeNormals=False)
            self._c = None
            self.setColor(color)

        def setColor(self, c):
            c = tuple(round(float(x), 3) for x in c)
            if c == self._c:
                return
            self._c = c
            fc = np.empty((12, 4))
            fc[:, :3] = np.clip(np.array(c[:3])[None, :] * self.SHADE[:, None], 0, 1)
            fc[:, 3] = c[3]
            self.opts["meshdata"].setFaceColors(fc)
            self.meshDataChanged()

    class Scene3D(gl.GLViewWidget):
        """3D 장면 공통: 어두운 배경, 바닥 격자, 글자판(HUD), 카메라 이동·공전, 30 fps 애니메이션."""

        ELEV, AZIM = 42.0, -110.0      # 처음 시점: 로봇 쪽(-Y)에서 왼쪽으로 조금 돌아 비스듬히 (12-14: 30° → 42°, 앞 연석이 칸을 가려서)

        def __init__(self, empty_text=""):
            super().__init__()
            self.setMinimumSize(420, 300)
            self.setBackgroundColor(BG)
            self.setToolTip("왼쪽 끌기: 돌리기 · 휠: 확대 · 가운데 끌기: 옮기기 · 더블클릭: 처음 시점")
            self.opts["fov"] = 40
            self.empty_text = empty_text
            self.extra = {}                    # set_extra 로 받는 3D 전용 값
            self.t, self._last, self.user_t, self.tween = 0.0, time.time(), 0.0, None
            self._dirty = True                # 12-31 chan: 다음 틱에 그릴 것이 있음
            self.home_dist, self.home_center = 10.0, QVector3D(0, 0, 0)
            self.arm = None                    # M0609 (place_robot 에서 만듦)
            self.world = None                  # 거리 묶음 (make_world). 만들어지는 것들이 여기 붙음 → 통째로 돌림
            g = gl.GLGridItem(color=(0, 0, 0, 22))
            g.setSize(40, 40)
            g.setSpacing(1, 1)
            self.addItem(g)
            self.hud = QLabel(self)            # 왼쪽 위 글자 (이 장면의 요약)
            self.hud.setStyleSheet("color: #17202a; background: transparent;")
            self.hud.setFont(QFont(FONT, 11, QFont.Bold))
            self.hud.move(12, 10)
            self.msg = QLabel(self)            # 가운데 글자 (데이터 없을 때)
            self.msg.setStyleSheet("color: #7f8c8d; background: transparent;")
            self.msg.setFont(QFont(FONT, 13))
            self.msg.setAlignment(Qt.AlignCenter)
            self.setCameraPosition(distance=self.home_dist, elevation=self.ELEV, azimuth=self.AZIM)
            self.timer = QTimer(self)
            self.timer.timeout.connect(self._tick)
            self.timer.start(FRAME_MS)     # 12-31 chan: 33 ms(30 fps) → FPS_3D

        # ---- 만들기 도우미
        def mesh(self, color=C_BLOCK, shader="faces", opts="opaque", depth=0, md=None):
            if shader == "faces" and md is None:
                it = FaceMesh(color, opts)
            else:
                it = QMesh(meshdata=md or _box_md(), color=color, shader=shader, smooth=False, glOptions=opts)
            it.setDepthValue(depth)
            self.addItem(it)
            if self.world is not None:
                it.setParentItem(self.world)
            return it

        def glow(self):
            """빛나는 테두리: 반투명 색 상자 (흰 배경에서는 더하기 섞기가 안 보여서 반투명으로, 12-14)."""
            return self.mesh(color=(0.24, 0.65, 1.0, 0.3), shader=None, opts="translucent", depth=20)

        def text(self, size=10, color=T_MAIN, bold=False):
            it = QText(text="", color=color, font=QFont(FONT, size, QFont.Bold if bold else QFont.Normal))
            it.setDepthValue(30)
            self.addItem(it)
            if self.world is not None:
                it.setParentItem(self.world)
            return it

        def drop(self, items):
            for it in items:
                it.setParentItem(None)
                self.removeItem(it)

        # 거리 방향 (12-14 사용자: "도로 반대야, 90도만 돌려") → 거리·칸·평탄화 판을 통째로 +90° 돌림.
        # 묶음 안 좌표(x, y) → 장면 좌표 (-y, x): 차도가 로봇 쪽(-Y)으로 뻗고, 위쪽 인도는 왼쪽(-X), 아래쪽 인도는 오른쪽(+X).
        # 로봇(M0609)·카메라는 묶음 밖 (장면 좌표).
        STREET_DEG = 90.0

        def make_world(self):
            """이 뒤로 mesh/glow/text 로 만드는 것은 모두 거리 묶음에 붙음."""
            self.world = gl.GLGraphicsItem.GLGraphicsItem()
            self.world.rotate(self.STREET_DEG, 0, 0, 1)
            self.world.setDepthValue(10)       # 로봇보다 뒤에 그려서 반투명 빛·글자가 로봇에 안 가려짐
            self.addItem(self.world)

        def to_local(self, x, y):
            """장면 좌표 → 거리 묶음 안 좌표 (STREET_DEG 반대로 돌림)."""
            a = math.radians(-self.STREET_DEG)
            return x * math.cos(a) - y * math.sin(a), x * math.sin(a) + y * math.cos(a)

        def set_message(self, text):
            self.msg.setText(text)
            self.msg.setVisible(bool(text))

        def set_hud(self, text):
            self.hud.setText(text)
            self.hud.adjustSize()

        def resizeEvent(self, ev):
            super().resizeEvent(ev)
            self.msg.setGeometry(0, 0, self.width(), self.height())

        def set_extra(self, **kw):
            self.extra.update(kw)

        # ---- 카메라
        def set_home(self, dist, center=(0, 0, 0)):
            self.home_dist, self.home_center = dist, QVector3D(*center)

        def intro(self, from_top=True):
            """3D 로 바꿀 때: 위에서 내려다본 시점(2D 와 같은 방향) → 비스듬한 시점으로 1초 동안."""
            o = self.opts
            o["center"] = QVector3D(self.home_center)
            start = (self.home_dist * 1.15, 89.0, -90.0) if from_top else (o["distance"], o["elevation"], o["azimuth"])
            o["distance"], o["elevation"], o["azimuth"] = start
            self.tween = (time.time(), 1.0, start, (self.home_dist, self.ELEV, self.AZIM))
            self.user_t = 0.0

        def busy(self):
            """작업 중인 것이 있으면 True (그때는 공전하지 않음)."""
            return False

        def _camera(self, dt):
            o = self.opts
            if self.tween:
                t0, dur, a, b = self.tween
                k = ease((time.time() - t0) / dur)
                d_az = (b[2] - a[2] + 180) % 360 - 180                # 방위각은 가까운 쪽으로 돈다
                o["distance"] = a[0] + (b[0] - a[0]) * k
                o["elevation"] = a[1] + (b[1] - a[1]) * k
                o["azimuth"] = a[2] + d_az * k
                if k >= 1.0:
                    self.tween = None
            elif not self.busy() and time.time() - self.user_t > 6.0:
                # 천천히 공전 (4°/s). 12-31 chan: 15 fps 로만 돌림 (공전 때문에 30 fps 로 계속 다시 그리던 것)
                self._orbit_dt = getattr(self, "_orbit_dt", 0.0) + dt
                if self._orbit_dt >= ORBIT_DT:
                    o["azimuth"] = (o["azimuth"] + 4.0 * self._orbit_dt + 180) % 360 - 180
                    self._orbit_dt = 0.0

        def mousePressEvent(self, ev):
            self.user_t, self.tween = time.time(), None
            super().mousePressEvent(ev)

        def mouseMoveEvent(self, ev):
            self.user_t = time.time()
            super().mouseMoveEvent(ev)

        def wheelEvent(self, ev):
            self.user_t = time.time()
            super().wheelEvent(ev)

        def mouseDoubleClickEvent(self, ev):
            self.intro(from_top=False)

        # ---- 매 프레임
        def _tick(self):
            now = time.time()
            dt = min(now - self._last, 0.1)
            self._last = now
            if not self.isVisible():           # 안 보이는 탭은 계산하지 않음
                return
            self.t += dt
            if self.arm:
                self.arm.update(dt)
            self.animate(dt)
            if hasattr(self, "world_tick"):    # 12-28 chan: 실좌표 탭 공통 (더미·보수로 뺀 블록)
                self.world_tick()
            # 12-31 chan (CPU 측정: 3D 를 켜면 HMI 가 코어 하나를 100%): 예전엔 안 바뀌어도 매 프레임 다시 그림.
            #   물체(팔·블록·색·글자·보이기)는 바꿀 때 pyqtgraph 가 알아서 다시 그리기를 요청하므로,
            #   여기선 카메라가 움직였을 때만 요청. 예전처럼 늘 그리려면 PAVING_3D_ALWAYS=1
            cam = _cam_key(self.opts)
            self._camera(dt)
            if ALWAYS_REDRAW or self._dirty or _cam_key(self.opts) != cam:
                self._dirty = False
                self._redraw()

        def update(self):
            """12-31 chan: 물체·마우스가 부르는 그리기 요청 → 표시만 (실제 그리기는 _tick, 초당 최대 FPS_3D 번)."""
            self._dirty = True

        def _redraw(self):
            gl.GLViewWidget.update(self)

        def animate(self, dt):
            pass

        def place_robot(self, box, label, front_y, center_y=0.0, span=4.0):
            """로봇 자리 (front_y = 작업 구역 앞 끝). M0609 모델이 있으면 실제 크기 팔, 없으면 상자 받침.
            카메라 처음 시점도 로봇까지 들어오게 잡는다. 반환: 로봇 받침 Y."""
            if self.arm is None and robot_model.load() is not None:
                self.arm = RobotArm(self)
            if self.arm:
                y = front_y - NEAR_MM / UNIT_MM
                self.arm.set_base(y)
                box.hide()
                label.hide()
                cy = (center_y + span / 2 + y) / 2
                # 로봇이 앞(-Y)에 있어 앞에서 보면 팔이 구역을 가림 → 오른쪽 옆(+X)에서 조금 앞쪽으로 봄 (12-14)
                self.ELEV, self.AZIM = 30.0, -20.0
                self.set_home(max(span, center_y + span / 2 - y) * 1.9 + 16.0, (0, cy, 4.0))
                return y
            y = front_y - 0.9
            put(box, 0, y, 0, 0.7, 0.7, 0.5)
            label.setData(pos=(-0.25, y - 0.75, 0.05), text="로봇")
            return y

        def robot_marks(self, box, label):
            """보였다 숨겼다 할 로봇 표시 (M0609 가 있으면 상자 받침은 안 씀)."""
            return [] if self.arm else [box, label]

        def pulse(self, speed=3.0, lo=0.15, hi=0.45):
            return lo + (hi - lo) * (0.5 + 0.5 * math.sin(self.t * speed))

    from pyqtgraph.opengl import shaders as _sh
    # 로봇 메시용 밝은 조명 (pyqtgraph 'shaded' 는 흰 로봇이 회색으로 어둡게 나와서). 빛은 보는 쪽 위에서
    BRIGHT = _sh.ShaderProgram("paving_bright", [
        _sh.VertexShader("""
            varying vec3 normal;
            void main() {
                normal = normalize(gl_NormalMatrix * gl_Normal);
                gl_FrontColor = gl_Color;
                gl_BackColor = gl_Color;
                gl_Position = ftransform();
            }"""),
        _sh.FragmentShader("""
            varying vec3 normal;
            void main() {
                float p = abs(dot(normal, normalize(vec3(0.35, 0.55, 1.0))));
                vec4 c = gl_Color;
                gl_FragColor = vec4(c.rgb * (0.45 + 0.6 * p), c.a);
            }"""),
    ])

    def _np_mat(m):
        return QMatrix4x4(*[float(v) for v in np.asarray(m).ravel()])

    class RobotArm:
        """M0609 (두산 공식 메시, 실제 비율). 관절값(JOINT_SOURCE)을 따라 RViz 처럼 움직임, 없으면 홈 자세.
        로봇 X(앞) → 장면 +Y(작업 구역 쪽), 로봇 Y → 장면 -X, 1 m = 1000/UNIT_MM.
        그리퍼 = OnRobot RG2 공식 메시 (12-14, 그 전엔 상자 3개. 못 찾으면 상자로). hold=True 면 손가락 사이에 블록."""

        S = 1000.0 / UNIT_MM
        BASE_Z = 0.045                   # base_link 원점이 바닥에서 45 mm 위 (메시 아래 끝 -45 mm)

        def __init__(self, scene):
            self.scene, self.model = scene, robot_model.load()
            self.q = list(robot_model.HOME_DEG)
            self.live, self.hold, self.base_y, self.visible = False, False, -6.0, True
            self.hold_dir = "H"      # 12-23 chan: 쥔 블록 방향 (2차 작업 노드: H 는 길이를, V 는 폭을 잡음)
            self.parts = []
            for name, parts in self.model.links:
                for v, f, org in parts:
                    it = QMesh(meshdata=gl.MeshData(vertexes=v, faces=f), color=rgba("#f2f4f5"),
                                       shader=BRIGHT, smooth=False, glOptions="opaque")
                    scene.addItem(it)
                    self.parts.append((name, org, it))
            self.rg2 = robot_model.load_rg2()
            if self.rg2:                       # (메시 항목, 플랜지 기준 4x4)
                self.grip = []
                for v, f, kind, tf in self.rg2.parts:
                    it = QMesh(meshdata=gl.MeshData(vertexes=v, faces=f), shader=BRIGHT, smooth=False,
                                       color=rgba("#e5e8e8" if kind == "body" else "#2c3e50"), glOptions="opaque")
                    scene.addItem(it)
                    self.grip.append((it, tf))
            else:                              # 상자 3개 (몸체, 손가락 2개)
                self.grip = [(scene.mesh(rgba("#566573")), None), (scene.mesh(rgba("#7f8c8d")), None),
                             (scene.mesh(rgba("#7f8c8d")), None)]
            self.block = scene.mesh(C_BLOCK)
            self.block.hide()
            # 12-31 사용자 "집은 개수대로 1개 2개 3개": 3장 적재 방식은 한 번에 1~3장 (불량을 빼면 1·2장) → 쥔 장수만큼 그림
            self.hold_n = 1
            self.block_more = [scene.mesh(C_BLOCK), scene.mesh(C_BLOCK)]
            for it in self.block_more:
                it.hide()
            # 스크래퍼 (12-15): 손가락 사이에서 툴 z 방향으로 날 끝까지 P.FLAT_TCP_MM. scraper=True 일 때만 보임
            self.scraper = False
            self.scr = [scene.mesh(rgba("#566573")), scene.mesh(rgba("#2c3e50"))]   # 손잡이 막대, 날 판
            # 12-15 사용자 "스크래퍼 받침 CAD 있을 텐데": 파트1 CAD 스크래퍼 V5 메시가 있으면 상자 대신 그것
            cad = robot_model.cad_stl("rg2_scraper_v5")
            if cad is not None:
                for it in self.scr:
                    scene.removeItem(it)
                it = QMesh(meshdata=gl.MeshData(vertexes=cad[0] / 1000.0, faces=cad[1]), shader=BRIGHT,
                                   smooth=False, color=rgba("#2c3e50"), glOptions="opaque")
                scene.addItem(it)
                self.scr = [it]
            for it in self.scr:
                it.hide()
            # 12-16 다짐판 (사용자 "3D 랑 2D 에 탬핑 모션, 스크래퍼처럼"): 파트1 CAD 06_tamper (판 70 x 76 x 8, 손잡이 위 65).
            #   CAD 원점 = 판 밑면 가운데, 쥐는 TCP = 판 밑면 + P.TAMP_PLATE_OFFSET. 메시가 없으면 상자 (판 + 손잡이)
            self.tamper = False
            tcad = robot_model.cad_stl("rg2_tamper_06")
            if tcad is not None:
                it = QMesh(meshdata=gl.MeshData(vertexes=tcad[0] / 1000.0, faces=tcad[1]), shader=BRIGHT,
                                   smooth=False, color=rgba("#7d6608"), glOptions="opaque")
                scene.addItem(it)
                self.tmp = [it]
            else:
                self.tmp = [scene.mesh(rgba("#7d6608")), scene.mesh(rgba("#9a7d0a"))]
            for it in self.tmp:
                it.hide()
            # 12-16 ④ 롤러 (사용자 "롤러도 cad 있음"): origin/main rg2_roller_v6_d64. CAD 원점 = 바퀴 바닥 가운데, Y = 바퀴 축(손가락 닫힘),
            #   Z 위. 바퀴 바닥 = TCP 에서 공구 축으로 P.ROLLER_WHEEL_FROM_TCP 더 (roller_test.py tcp_to_wheel)
            self.roller = False
            self.rol = []
            for name, col in (("rg2_roller_fork_v6", "#34495e"), ("rg2_roller_wheel_v6", "#d35400")):
                rc = robot_model.cad_stl(name)
                if rc is not None:
                    it = QMesh(meshdata=gl.MeshData(vertexes=rc[0] / 1000.0, faces=rc[1]), shader=BRIGHT,
                                       smooth=False, color=rgba(col), glOptions="opaque")
                    scene.addItem(it)
                    it.hide()
                    self.rol.append(it)
            self.gq = robot_model.RG2.Q_OPEN if self.rg2 else 0.0
            self._sig = None

        def set_base(self, y):
            self.base_y = y
            self._sig = None

        def set_visible(self, on):
            self.visible = on
            for _, _, it in self.parts:
                it.setVisible(on)
            for it, _ in self.grip:
                it.setVisible(on)
            if not on:
                self.block.hide()
                for it in self.block_more:
                    it.hide()

        def base_tf(self):
            m = np.eye(4)
            m[:3, :3] = np.array([[0, -1, 0], [1, 0, 0], [0, 0, 1]]) * self.S      # 로봇 X → 장면 +Y
            m[:3, 3] = (0.0, self.base_y, self.BASE_Z * self.S)
            return m

        def update(self, dt):
            if not self.visible:
                return
            src = JOINT_SOURCE() if JOINT_SOURCE else None
            self.live = src is not None and len(src) >= 6
            tgt = src[:6] if self.live else robot_model.HOME_DEG
            self.q = [approach(a, b, dt, 12.0) for a, b in zip(self.q, tgt)]     # 10 Hz 값 사이를 부드럽게
            closed = GRIP_SOURCE() if GRIP_SOURCE else None
            if SCRAPER_SOURCE:
                self.scraper = bool(SCRAPER_SOURCE())
            if TAMPER_SOURCE:
                self.tamper = bool(TAMPER_SOURCE()) and not self.scraper
            if ROLLER_SOURCE:
                self.roller = bool(ROLLER_SOURCE()) and not (self.scraper or self.tamper)
            if self.scraper or self.tamper or self.roller:
                closed = True        # 12-15: 스크래퍼를 쥐면 손가락 닫힘 (평탄화 노드 집기는 작업 노드 gripper_closed 에 안 잡힘)
            if self.rg2:                                                          # 손가락 천천히 (약 0.5 s)
                # 12-15 사용자 "블록 쥔 동안은 집은 자세로": 쥔 판단 = 작업 노드 gripper_closed + 단계 이동·내려놓기 (hold).
                #   쥔 동안 손끝 간격 = 그림 블록 폭(BW·75 = 37.5 mm) → 손가락 관절 0.42 (RG2 메시로 잰 값: 0.40 → 39.7, 0.45 → 34.5 mm).
                #   전엔 끝까지(0.75, 2.3 mm) 닫혀 손가락이 블록을 뚫고 들어가 보였음
                #   12-15 다시 (사용자 "블럭도 90도 돌려서 잡네"): 손가락은 블록 길이(75 mm)를 잡음 → 손끝 간격 75 mm = 관절 0.01 (0.0 → 75.6)
                tgt = 0.01 if self.hold else (robot_model.RG2.Q_CLOSED if closed else robot_model.RG2.Q_OPEN)
                self.gq = approach(self.gq, tgt, dt, 8.0)
            sig = (tuple(round(v, 2) for v in self.q), self.base_y, self.hold, round(self.gq, 3), self.scraper, self.tamper, self.roller, self.hold_dir, self.hold_n)
            if sig == self._sig:
                return
            self._sig = sig
            B = self.base_tf()
            fk = self.model.fk(self.q)
            for name, org, it in self.parts:
                it.setTransform(_np_mat(B @ fk[name] @ org))
            F = B @ fk[self.model.flange]                                         # 플랜지 (z = 툴 방향)

            def box(cx, cy, z0, sx, sy, sz):        # 플랜지 좌표 [m] 상자 (밑면 z0, 두께 sz)
                m = np.eye(4)
                m[:3, 3] = (cx, cy, z0)
                return F @ m @ np.diag([sx, sy, sz, 1.0])
            if self.rg2:
                for (it, _), tf in zip(self.grip, self.rg2.tfs(self.gq)):
                    it.setTransform(_np_mat(F @ tf))
            else:
                self.grip[0][0].setTransform(_np_mat(box(0, 0, 0.0, 0.075, 0.09, 0.13)))     # RG2 몸체 (대략)
                self.grip[1][0].setTransform(_np_mat(box(0, 0.03, 0.13, 0.02, 0.012, 0.07)))  # 손가락
                self.grip[2][0].setTransform(_np_mat(box(0, -0.03, 0.13, 0.02, 0.012, 0.07)))
            tip = self.rg2.tip if self.rg2 else 0.2
            L = P.FLAT_TCP_MM / 1000.0
            for it in self.scr:
                it.setVisible(self.scraper)
            if self.scraper:     # 날 판: 폭 75 mm (flatten.yaml plate.width), 두께 3 mm, 높이 30 mm
                # 12-15 사용자 "잡으니까 90도 돔": 폭을 플랜지 Y 로 그렸음. 집는·긁는 자세(171.80, 179.02, 82.32)에서
                #   플랜지 X = 로봇 −Y (인도 폭 방향), 플랜지 Y = 로봇 −X (긁는 방향) → 폭은 플랜지 X (받침에 놓인 모양과 같음)
                if len(self.scr) == 1:    # CAD: 날끝 = TCP(플랜지 z L), CAD Y(날 폭) = 플랜지 X, CAD X = 플랜지 Y, CAD Z(위) = −플랜지 z
                    T = np.array([[0, 1, 0, 0], [1, 0, 0, 0], [0, 0, -1, L], [0, 0, 0, 1]], dtype=float)
                    self.scr[0].setTransform(_np_mat(F @ T))
                else:
                    self.scr[0].setTransform(_np_mat(box(0, 0, tip - 0.03, 0.012, 0.012, L - tip + 0.0)))
                    self.scr[1].setTransform(_np_mat(box(0, 0, L - 0.03, 0.075, 0.003, 0.03)))
            for it in self.tmp:
                it.setVisible(self.tamper)
            if self.tamper:      # 12-16: 쥐는 자세 orient (0, 180, 0): 플랜지 x = 로봇 −X, y = 로봇 Y, z = 아래 → CAD X(판 70) = −플랜지 x
                # 판 밑면 = TCP (스크래퍼 날끝 = TCP 와 같은 약속). 다짐판 노드가 바닥에 닿았을 때 TCP z ≈ bed_z + 31.2 = 5.7
                #   = HMI 바닥 Z_STUD 5.79 라서 이렇게 그려야 판이 그림 바닥에 닿음 (CAD 대로 31.2 아래로 그리면 바닥을 뚫음)
                Lp = L
                if len(self.tmp) == 1:
                    T = np.array([[-1, 0, 0, 0], [0, 1, 0, 0], [0, 0, -1, Lp], [0, 0, 0, 1]], dtype=float)
                    self.tmp[0].setTransform(_np_mat(F @ T))
                else:
                    self.tmp[0].setTransform(_np_mat(box(0, 0, Lp - 0.008, 0.070, 0.076, 0.008)))
                    self.tmp[1].setTransform(_np_mat(box(0, 0, tip, 0.020, 0.020, Lp - 0.008 - tip)))
            for it in self.rol:
                it.setVisible(self.roller)
            if self.roller:      # 12-16: 집는·굴리는 자세 = 스크래퍼와 같은 (171.80, 179.02, 82.32) → 바퀴 축(CAD Y) = 플랜지 X = 로봇 Y
                T = np.array([[0, 1, 0, 0], [1, 0, 0, 0], [0, 0, -1, L + P.ROLLER_WHEEL_FROM_TCP / 1000.0], [0, 0, 0, 1]],
                             dtype=float)
                for it in self.rol:
                    it.setTransform(_np_mat(F @ T))
            if self.hold:
                bl, bw, bt = BL * UNIT_MM / 1000, BW * UNIT_MM / 1000, BT * UNIT_MM / 1000
                tip = self.rg2.tip if self.rg2 else 0.2
                # 손가락 끝 사이. 12-15 사용자 "블럭도 90도 돌려서 잡네": 블록 길이를 플랜지 Y 로 그렸음.
                #   놓는 자세(PLACE_ORI 131.15, 179.97, 131.66)에서 플랜지 X = 로봇 −X = 설치 블록 길이 방향,
                #   잡는 자세(RZ + 90)에서 플랜지 X = 로봇 Y = 적재대 블록 길이 방향 → 길이는 플랜지 X (손가락이 길이를 잡음)
                # 12-23 chan (사용자 "포설 위치는 가로인데 세로로 꼬라박고 있네"): 2차 작업 노드는 H 는 95 mm 로 벌려 길이를,
                #   V 는 45 mm 로 벌려 폭을 잡고 놓을 때 그리퍼 각은 같음 (paving_task sequence OPEN·place). → V 는 길이가 플랜지 Y
                n = max(1, min(3, int(self.hold_n or 1)))
                if n > 1:
                    # 3장 적재: 손가락이 블록 폭 n 장을 한꺼번에 물음 (폭 방향 = 손가락 방향 = 플랜지 X), 길이는 플랜지 Y
                    pos = [(k - (n - 1) / 2) * bw for k in range(n)]
                    for it, cx in zip([self.block] + self.block_more, pos):
                        it.setTransform(_np_mat(box(cx, 0, tip - bt - 0.004, bw * 0.96, bl, bt)))
                        it.show()
                    for it in self.block_more[n - 1:]:
                        it.hide()
                else:
                    if self.hold_dir == "V":
                        bl, bw = bw, bl
                    self.block.setTransform(_np_mat(box(0, 0, tip - bt - 0.004, bl, bw, bt)))
                    self.block.show()
                    for it in self.block_more:
                        it.hide()
            else:
                self.block.hide()
                for it in self.block_more:
                    it.hide()

    # ------------------------------------------------------------------ ① 적재대
    class Stock3D(Scene3D):
        """적재대 2x2: 칸마다 젠가 모양 블록이 쌓임 (몇 층이든 그만큼, 가이드 기둥도 그 높이까지).
        측정 중인 칸은 빛나고 측정 장치가 위에서 눌러 봄. 측정 실패 칸은 빨간 받침, 다음에 집을 칸은 파란 받침.
        set_data(slots[(개수|None, 높이 mm|None, 측정 실패)], current, max_stack, nxt) = 2D StockView 와 같음.
        칸 번호: 기둥 1 2 (뒤) / 3 4 (앞, 로봇 쪽, 12-14 사용자 확인). 앞쪽에 로봇 받침 표시. 4칸이 아니면 한 줄."""

        SX, SY = BL + 0.55, BW + 0.75          # 칸 간격

        def __init__(self, empty_text="작업 노드·재고 측정 노드 없음"):
            super().__init__(empty_text)
            self.slots, self.current, self.next, self.max_stack, self.key, self.cols = [], -1, None, 3, None, []
            self.base = self.mesh(rgba("#d5d8dc"))
            self.probe = self.mesh(C_ACCENT)
            self.probe_z = 3.0
            self.robot = self.mesh(rgba("#aab7b8"))          # 로봇 받침: 3 4 쪽(앞)에 (12-14 사용자 확인: 3 4 가 로봇에 가까움)
            self.robot_lbl = self.text(10, T_DIM)
            self.robot.hide()
            self.robot_lbl.hide()
            self.base.hide()
            self.probe.hide()
            self.set_message(empty_text)

        def busy(self):
            return self.current >= 0

        def _pos(self, i, n):
            if n == 4:                                                   # 2x2 적재대 (12-14 사용자 규격)
                return (i % 2 - 0.5) * self.SX, (0.5 - i // 2) * self.SY
            return (i - (n - 1) / 2) * self.SX, 0.0

        def _build(self, n):
            for c in self.cols:
                self.drop(c["items"] + c["blocks"])
            self.cols = []
            for i in range(n):
                x, y = self._pos(i, n)
                c = {"x": x, "y": y, "pad": self.mesh(C_PAD), "posts": [self.mesh(C_STEEL), self.mesh(C_STEEL)],
                     "blocks": [], "halo": self.glow(), "label": self.text(10), "shown": 0.0}
                put(c["pad"], x, y, 0.06, BL + 0.16, BW + 0.16, 0.02)
                c["items"] = [c["pad"], c["label"]] + c["posts"] + [c["halo"]]      # 앞 2개만 set_data 에서 켬
                self.cols.append(c)
            xs = [c["x"] for c in self.cols]
            ys = [c["y"] for c in self.cols]
            put(self.base, (min(xs) + max(xs)) / 2, (min(ys) + max(ys)) / 2, 0,
                max(xs) - min(xs) + BL + 0.6, max(ys) - min(ys) + BW + 0.8, 0.06)
            span = max(max(xs) - min(xs) + BL, max(ys) - min(ys) + BW + 1.5, 2.5)
            self.set_home(span * 2.0 + 4.0, (0, -0.5, 0.5))
            self.place_robot(self.robot, self.robot_lbl, min(ys) - BW / 2 - 0.4, (min(ys) + max(ys)) / 2,
                             max(ys) - min(ys) + BW + 0.8)

        def set_data(self, slots, current=-1, max_stack=3, nxt=None):
            self.slots, self.current, self.next, self.max_stack = slots, current, nxt, max_stack
            if not slots:
                self.set_message(self.empty_text)
                self.set_hud("")
                for c in self.cols:
                    for it in c["items"] + c["blocks"]:
                        it.hide()
                for it in (self.base, self.probe, self.robot, self.robot_lbl):
                    it.hide()
                if self.arm:
                    self.arm.set_visible(False)
                return
            self.set_message("")
            if self.key != len(slots):
                first = self.key is None
                self.key = len(slots)
                self._build(len(slots))
                if first and self.isVisible():
                    self.intro()
            for it in [self.base] + self.robot_marks(self.robot, self.robot_lbl):
                it.show()
            if self.arm:
                self.arm.set_visible(True)
            for c in self.cols:
                for it in c["items"][:2]:          # 빛 테두리·블록은 animate 가 켜고 끔 (여기서 켜면 깜빡임, 12-14 시험)
                    it.show()
            have = sum(c or 0 for c, _, _ in slots)
            self.set_hud(f"적재대 블록 {have}개" + (f" · 기둥 {current + 1} 측정 중" if current >= 0 else ""))

        def animate(self, dt):
            if not self.slots or len(self.cols) != len(self.slots):
                return
            for i, (c, (cnt, h, failed)) in enumerate(zip(self.cols, self.slots)):
                n = cnt or 0
                while len(c["blocks"]) < n:                                  # 몇 층이든 그만큼 만듦
                    c["blocks"].append(self.mesh(C_BLOCK))
                c["shown"] = approach(c["shown"], float(n), dt, 5.0)        # 블록이 한 층씩 쌓이고 빠짐
                for k, b in enumerate(c["blocks"]):
                    f = max(0.0, min(1.0, c["shown"] - k))
                    if f <= 0.01:
                        b.hide()
                        continue
                    b.show()
                    put(b, c["x"], c["y"], 0.08 + k * BT + (1.0 - f) * 0.8, BL, BW, BT * 0.94 * f)
                    b.setColor(C_BLOCK if k % 2 == 0 else rgba("#f6c99a"))  # 층마다 살짝 다른 색 (젠가 느낌)
                top = 0.08 + c["shown"] * BT
                post_h = max(n, self.max_stack, 1) * BT + 0.3                 # 가이드 기둥: 쌓인 높이까지
                for s, p in zip((-1, 1), c["posts"]):
                    p.show()
                    put(p, c["x"] + s * (BL / 2 + 0.06), c["y"], 0.06, 0.06, 0.06, post_h)
                if failed:
                    c["pad"].setColor(C_FAIL)
                elif i == self.next:
                    c["pad"].setColor(C_ACCENT)
                else:
                    c["pad"].setColor(C_PAD)
                if i == self.current:
                    c["halo"].show()
                    c["halo"].setColor((0.24, 0.65, 1.0, self.pulse()))
                    put(c["halo"], c["x"], c["y"], 0.06, BL + 0.3, BW + 0.3, max(top, 0.1))
                else:
                    c["halo"].hide()
                if failed:
                    t, col = "측정 실패", (192, 57, 43, 255)
                elif cnt is None:
                    t, col = "측정 전", T_DIM
                else:
                    t, col = f"{cnt}개" + (f" · {h:.1f} mm" if h is not None else ""), T_MAIN
                c["label"].setData(pos=(c["x"] - BL / 2, c["y"] - BW / 2 - 0.3, 0.07), text=f"기둥 {i + 1}  {t}", color=col)
            if 0 <= self.current < len(self.cols):                                # 측정 장치: 위에서 내려와 눌러 봄
                c = self.cols[self.current]
                top = 0.08 + c["shown"] * BT
                self.probe_z = approach(self.probe_z, top + 0.12 + 0.35 * (0.5 + 0.5 * math.sin(self.t * 2.5)), dt, 6)
                self.probe.show()
                put(self.probe, c["x"], c["y"], self.probe_z, 0.16, 0.16, 0.6)
            else:
                self.probe.hide()
                self.probe_z = 3.0

    # ------------------------------------------------------------------ 거리 (②·③·④ 공용)
    def side_of(name):
        """인도 이름(P.AREAS 값 또는 키) → 'upper' / 'lower'."""
        return "lower" if name in ("lower", P.AREAS.get("lower")) else "upper"

    def build_street(scene, width, depth, work):
        """거리 (12-14 사용자 요청: 실제 보도블럭·한국 연석·가운데 차도, 크기는 모형 비율).
        뒤(+Y)부터: 보도 경계블록 | 위쪽 인도 | 보차도 경계석 | 차도(노란 중앙선) | 보차도 경계석 | 아래쪽 인도 | 보도 경계블록.
        아래쪽 인도 앞(-Y)이 로봇 쪽. width·depth = 인도 안쪽 크기. work = {'upper'|'lower': 'sand'|'base'|'paved'}
          sand  = 고른 모래 (윗면 SAND_L, ③·④)   base = 모래 밑 바닥만 (② 가 모래 표면을 따로 그림)
          paved = 이번 계획에 없는 인도 (이미 포장된 윗면 CURB_H)
        반환: (만든 것들, geo). geo['upper'|'lower'] = (뒤 끝 Y, 앞 끝 Y), geo['front'] = 맨 앞 Y, geo['total'],
              geo['curbs'][인도] = ((바깥 쪽 연석 중심 Y, 폭), (차도 쪽 연석 중심 Y, 폭)), geo['length'] = 연석·차도 길이"""
        items = []
        total = 2 * EDGE_W + 2 * depth + 2 * CURB_W + ROAD_W
        L = width + 2.6                                              # 평탄화 판 보관 자리까지 길게
        geo = {"total": total, "front": -total / 2, "length": L, "curbs": {}}

        def curb(cy, w):                                             # 연석: 1 m(5칸) 마다 이음매
            n = max(1, int(math.ceil(L / CURB_SEG)))
            seg = L / n
            for k in range(n):
                it = scene.mesh(C_CURB)
                put(it, -L / 2 + (k + 0.5) * seg, cy, 0, seg - 0.03, w, CURB_H)
                items.append(it)
            return cy

        y = total / 2
        c_out_u = curb(y - EDGE_W / 2, EDGE_W)
        y -= EDGE_W
        geo["upper"] = (y, y - depth)
        y -= depth
        c_road_u = curb(y - CURB_W / 2, CURB_W)
        y -= CURB_W
        road = (y, y - ROAD_W)
        y -= ROAD_W
        c_road_l = curb(y - CURB_W / 2, CURB_W)
        y -= CURB_W
        geo["lower"] = (y, y - depth)
        y -= depth
        c_out_l = curb(y - EDGE_W / 2, EDGE_W)
        geo["curbs"]["upper"] = ((c_out_u, EDGE_W), (c_road_u, CURB_W))
        geo["curbs"]["lower"] = ((c_out_l, EDGE_W), (c_road_l, CURB_W))
        rc = (road[0] + road[1]) / 2
        a = scene.mesh(C_ROAD)                                       # 차도 (보차도 경계석이 150 mm 튀어나오게)
        put(a, 0, rc, 0, L, ROAD_W, ROAD_Z)
        items.append(a)
        for yy, col, w in ((rc - 0.06, C_LINE_Y, 0.05), (rc + 0.06, C_LINE_Y, 0.05),     # 노란 중앙선 두 줄
                           (road[0] - 0.18, C_LINE_W, 0.05), (road[1] + 0.18, C_LINE_W, 0.05)):   # 흰 가장자리선
            ln = scene.mesh(col)
            put(ln, 0, yy, ROAD_Z, L, w, 0.008)
            items.append(ln)
        for side in ("upper", "lower"):
            yb, yf = geo[side]
            kind = work.get(side, "paved")
            cy = (yb + yf) / 2
            top = {"sand": SAND_L - SAND_T, "base": SAND_L - 0.03}.get(kind, CURB_H - BT)
            it = scene.mesh(C_BASE)                                  # 기층 (자갈·흙)
            put(it, 0, cy, 0, width, depth, top)
            items.append(it)
            if kind == "sand":                                       # 고른 모래 30 mm
                it = scene.mesh(C_SAND)
                put(it, 0, cy, top, width, depth, SAND_T)
                items.append(it)
            elif kind == "paved":                                    # 이미 깔린 보도블럭 (이번 계획에 없는 인도)
                it = scene.mesh(C_PAVED)
                put(it, 0, cy, top, width, depth, BT)
                items.append(it)
        return items, geo

    # ------------------------------------------------------------------ ② 평탄화
    class Flat3D(Scene3D):
        """평탄화: 인도 앞·뒤 연석(보차도 경계석·보도 경계블록) 사이 모래를 평탄화 판이 연석을 타고 좌우로 밀며 고름.
        판 날 끝 = 연석 윗면 - 블록 두께 → 다 밀면 모래 위에 블록을 놓았을 때 연석과 높이가 같음.
        모래는 울퉁불퉁 → 판이 지나간 뒤는 덜 울퉁불퉁 (회차마다 줄어 마지막엔 평평). 판 앞에는 밀린 모래가 둔덕으로 쌓임.
        판은 조금씩 앞뒤로 흔들며(슥삭) 나아감. 홀수 회차 왼→오, 짝수 회차 오→왼.
        계획이 양쪽 인도면 두 인도 모두 모래·판 (진행도는 작업 노드 값 하나라 둘이 같이 움직임).
        set_data(passes, done, prog, tool, ratio) = 2D FlatView 와 같음. set_extra(rows, cols, sides) 로 시공 구역."""

        NX = 72

        def __init__(self, empty_text="시공 계획을 적용하세요"):
            super().__init__(empty_text)
            self.passes, self.done, self.prog, self.tool, self.ratio = 0, 0, 0.0, "보관", 0.75
            self.key, self.ground, self.work = None, [], []        # work: 인도마다 {모래 표면, 판, 받침 ...}
            self.robot = self.mesh(rgba("#aab7b8"))          # M0609 모델이 없을 때만 쓰는 상자 받침 (장면 좌표)
            self.robot_lbl = self.text(10, T_DIM)
            self.make_world()                                # 이 뒤로 만드는 것은 거리 묶음 (90° 돌림)
            self.arrow = self.text(16, (40, 116, 166, 255), bold=True)
            self.robot.hide()
            self.robot_lbl.hide()
            self.pads, self.bar_x, self.sweep, self.sig = [], None, 0.0, None
            self.W, self.geo = 4.0, None
            self.set_message(empty_text)
            self._show(False)

        def busy(self):
            return self.prog > 0 and self.done < self.passes

        def _show(self, on):
            """on: 거리·모래·판만 켬. 빛 테두리·화살표는 animate 가 켜고 끔 (깜빡임 방지)."""
            for it in self.ground:
                it.setVisible(on)
            for w in self.work:
                for it in [w["sand"], w["blade"], w["rail"]] + w["shoes"]:
                    it.setVisible(on)
                if not on:
                    w["halo"].hide()
            for p, t in self.pads:
                p.setVisible(on)
                t.setVisible(on)
            for it in self.robot_marks(self.robot, self.robot_lbl):
                it.setVisible(on)
            if self.arm:
                self.arm.set_visible(on)
            if not on:
                self.arrow.hide()

        def _build(self, rows, cols, sides):
            self.drop(self.ground)
            for w in self.work:
                self.drop([w["sand"], w["blade"], w["rail"], w["halo"]] + w["shoes"])
            W, D = rows * PX + 0.06, cols * PY + 0.06               # ③과 같은 인도 크기 (길이 = 줄 수, 폭 = 칸 수, 12-14)
            self.W = W
            self.ground, geo = build_street(self, W, D, {s: "base" for s in sides})
            self.geo = geo
            nx = self.NX
            ny = max(14, int(nx * D / W))
            self.xs = np.linspace(-W / 2, W / 2, nx)
            yl = np.linspace(-D / 2, D / 2, ny)
            X, Y = np.meshgrid(self.xs, yl, indexing="ij")
            self.work = []
            for k, side in enumerate(sides):
                rng = np.random.default_rng(7 + k)                       # 울퉁불퉁 모양 (매번 같게, 인도마다 다르게)
                n = np.zeros_like(X)
                for _ in range(7):
                    fx, fy = rng.uniform(1.0, 4.0), rng.uniform(1.0, 5.0)
                    n += rng.uniform(0.4, 1.0) * np.sin(fx * X + rng.uniform(0, 6.3)) * np.sin(fy * Y + rng.uniform(0, 6.3))
                n += 0.25 * rng.standard_normal(X.shape)
                kk = np.ones(5) / 5                                      # 잔 노이즈 부드럽게
                n = np.apply_along_axis(lambda r: np.convolve(r, kk, mode="same"), 0, n)
                n = np.apply_along_axis(lambda r: np.convolve(r, kk, mode="same"), 1, n)
                yb, yf = geo[side]
                ys = yl + (yb + yf) / 2
                sand = gl.GLSurfacePlotItem(x=self.xs, y=ys, z=np.full(X.shape, SAND_L), shader=None,
                                            smooth=True, computeNormals=False)
                self.addItem(sand)
                sand.setParentItem(self.world)
                (co, wo), (cr, wr) = geo["curbs"][side]
                top, bot = max(co + wo / 2, cr + wr / 2), min(co - wo / 2, cr - wr / 2)
                self.work.append({"side": side, "ys": ys, "noise": (n - n.min()) / (n.max() - n.min() + 1e-9) - 0.25,
                                  "sand": sand, "blade": self.mesh(C_STEEL), "rail": self.mesh(C_STEEL),
                                  "shoes": [self.mesh(C_STEEL), self.mesh(C_STEEL)], "halo": self.glow(),
                                  "span": (top + bot) / 2, "len": top - bot + 0.1, "curb_y": (co, cr), "curb_w": (wo, wr)})
            self.sig = None
            self.set_home(max(W, geo["total"]) * 1.6 + 3.5, (0, -0.3, 0.6))
            self.place_robot(self.robot, self.robot_lbl, -geo["length"] / 2, 0.0, geo["length"])   # 돌린 뒤 앞 끝 = 연석 끝

        def set_data(self, passes, done, prog, tool, ratio):
            changed = passes != self.passes
            self.passes, self.done, self.prog, self.tool, self.ratio = passes, done, prog, tool, ratio
            if passes == 0:
                self.set_message(self.empty_text)
                self._show(False)
                self.set_hud("")
                return
            self.set_message("")
            rows, cols = self.extra.get("rows") or 3, self.extra.get("cols") or 4
            sides = tuple(side_of(s) for s in (self.extra.get("sides") or ["upper"]))
            key = (rows, cols, sides)
            if key != self.key:
                first = self.key is None
                self.key = key
                self._build(rows, cols, sides)                           # 시공 구역 = 설치 칸 크기 (③과 같음)
                if first and self.isVisible():
                    self.intro()
            if changed or len(self.pads) != passes:
                for p, t in self.pads:
                    self.drop([p, t])
                self.pads = [(self.mesh(C_PAD), self.text(10)) for _ in range(passes)]
            self._show(True)
            self.set_hud(f"평탄화 {done} / {passes} 회 · 평탄화 판: {tool}"
                         + (" · 양쪽 인도" if len(sides) == 2 else ""))

        def amp(self, k):
            """k 회 민 뒤 남은 울퉁불퉁 크기 (마지막 회차 뒤 0)."""
            return 0.22 * max(0.0, 1.0 - k / max(self.passes, 1)) ** 1.3

        def animate(self, dt):
            if self.passes == 0 or not self.work:
                return
            W = self.W
            active = self.busy()
            to_left = self.done % 2 == 1
            if active:
                self.sweep = approach(self.sweep, self.prog, dt, 6.0)
                tx = W / 2 - W * self.sweep if to_left else -W / 2 + W * self.sweep
                tx += 0.05 * math.sin(self.t * 10.0)                     # 슥삭 (앞뒤로 조금씩)
            else:
                self.sweep = 0.0
                tx = -W / 2 - 0.75                                       # 쉬는 중: 왼쪽 연석 끝 (보관 자리)
            self.bar_x = tx if self.bar_x is None else approach(self.bar_x, tx, dt, 9.0)
            bx = self.bar_x
            self._sand(active, to_left, bx)
            col = mix(C_STEEL, C_ACCENT, 0.55) if active else C_STEEL
            for w in self.work:
                # 평탄화 판: 날(세로 판) + 손잡이 + 연석 위 받침 2개. 날 끝 = 모래 고를 높이(SAND_L)
                put(w["blade"], bx, w["span"], SAND_L, 0.05, w["len"], CURB_H - SAND_L + 0.14)
                put(w["rail"], bx, w["span"], CURB_H + 0.14, 0.16, w["len"] + 0.1, 0.05)
                for cy, cw, sh in zip(w["curb_y"], w["curb_w"], w["shoes"]):
                    put(sh, bx, cy, CURB_H, 0.3, cw, 0.04)
                for it in [w["blade"], w["rail"]] + w["shoes"]:
                    it.setColor(col)
                w["halo"].setVisible(active)
                if active:
                    w["halo"].setColor((0.24, 0.65, 1.0, self.pulse(4.0, 0.12, 0.35)))
                    put(w["halo"], bx, w["span"], SAND_L - 0.02, 0.22, w["len"] + 0.15, CURB_H - SAND_L + 0.24)
            self.arrow.setVisible(active)
            if active:
                w = self.work[0]
                self.arrow.setData(pos=(bx + (-0.55 if to_left else 0.25), w["span"] - w["len"] / 2 - 0.1, CURB_H + 0.3),
                                   text="◀" if to_left else "▶")
            n = self.passes
            pw = min(0.9, (W - (n - 1) * 0.15) / n)
            y = self.geo["front"] - 0.5
            for i, (p, t) in enumerate(self.pads):                      # 회차 표시 (거리 맨 앞)
                x = -W / 2 + pw / 2 + i * (pw + 0.15)
                if i < self.done:
                    c = C_DONE
                elif i == self.done and active:
                    c = mix(C_PAD, C_DOING, 0.5 + 0.5 * math.sin(self.t * 4))
                else:
                    c = C_PAD
                p.setColor(c)
                put(p, x, y, 0, pw, 0.3, 0.04)
                t.setData(pos=(x - 0.08, y - 0.45, 0.05), text="▶" if i % 2 == 0 else "◀",
                          color=T_MAIN if i <= self.done else T_DIM)

        def _sand(self, active, to_left, bx):
            """모래 높이·색 다시 계산 (바뀐 게 없으면 안 함)."""
            sig = (self.done, active, to_left, round(bx, 3), round(self.sweep, 3), self.passes)
            if sig == self.sig:
                return
            self.sig = sig
            X = self.xs[:, None]
            a0, a1 = self.amp(self.done), self.amp(self.done + 1)
            base = np.array(C_SAND[:3])
            for w in self.work:
                z = SAND_L + a0 * w["noise"]
                swept = np.zeros(z.shape, bool)
                if active:
                    ahead = (bx - X) if to_left else (X - bx)            # 판 앞쪽까지 거리 (+ 가 아직 안 민 쪽)
                    swept = np.broadcast_to(ahead < 0, z.shape)
                    z = np.where(swept, SAND_L + a1 * w["noise"], z)
                    berm = (0.03 + 1.2 * (a0 - a1)) * min(1.0, self.sweep * 5)   # 밀린 모래 둔덕
                    z = z + np.where(ahead >= 0, berm * np.exp(-(ahead / 0.25) ** 2), 0.0)
                z = np.minimum(z, CURB_H + 0.12)
                gx, gy = np.gradient(z, self.xs, w["ys"])                # 기울기로 밝기 (빛: 왼쪽 앞 위)
                lx, ly, lz = -0.45, -0.55, 0.70
                b = (-gx * lx - gy * ly + lz) / np.sqrt(gx ** 2 + gy ** 2 + 1)
                b = np.clip(0.55 + 0.6 * b, 0.5, 1.1)
                b = np.where(swept, b * 0.95, b)                         # 민 자리는 살짝 진하게 (다져짐)
                colors = np.empty(z.shape + (4,))
                colors[..., :3] = np.clip(base[None, None, :] * b[..., None], 0, 1)
                colors[..., 3] = 1.0
                w["sand"].setData(z=z, colors=colors)

    # ------------------------------------------------------------------ ③ 설치 · ④ 단차 공용
    class Grid3D(Scene3D):
        """시공 구역: 거리(build_street) 의 인도에 보도블럭 칸 (2D GridView 와 같은 위치·번호).
        모래 높이 = 연석 윗면 - 블록 두께 → 놓인 블록 윗면이 연석과 같음. 계획에 없는 인도는 포장된 모습.
        앞쪽(-Y, 아래쪽 인도 앞)에 로봇 자리. 인도: areas 이름(위쪽/아래쪽) → 없으면 extra['sides'] → 위쪽."""

        def __init__(self, empty_text):
            super().__init__(empty_text)
            self.key, self.cells_it, self.pos, self.ground = None, [], [], []
            self.rows = self.cols = 0
            self.current, self.labels_text = -1, []
            self.robot = self.mesh(rgba("#aab7b8"))          # 로봇 받침 (M0609 모델이 없을 때만, 장면 좌표)
            self.robot_lbl = self.text(10, T_DIM)
            self.robot_y = -3.0
            self.make_world()                                # 이 뒤로 만드는 것(거리·칸·블록)은 거리 묶음 (90° 돌림)
            self.set_message(empty_text)
            self.robot.hide()
            self.robot_lbl.hide()

        def busy(self):
            return self.current >= 0

        def _layout(self, rows, cols, sides, shift):
            key = (rows, cols, sides, shift)
            if key == self.key:
                return False
            self.key = key
            for c in self.cells_it:
                self.drop(c["items"])
            self.drop(self.ground)
            self.cells_it, self.pos = [], []
            # 12-14: 실제 로봇과 같게 — 줄은 로봇에서 멀어지는 방향(거리 묶음 x → 장면 +Y), 칸은 옆 방향(묶음 y → 장면 -X).
            #   r=0 = 처음 까는 줄 = 로봇에서 가장 가까운 줄 (jhk 1줄 X 415 mm). 줄마다 왼쪽(장면 -X)이 1번 (jhk 1번 Y 175)
            #   블록 긴 쪽은 로봇에서 멀어지는 방향 (jhk 줄 간격 80 mm > 칸 간격 25 mm)
            depth = cols * PY + (0.5 * PY if shift else 0.0) + 0.06      # 인도 폭 (옆 방향) = 칸 수
            width = rows * PX + 0.06                                     # 인도 길이 (로봇 → 먼 쪽) = 줄 수
            self.ground, geo = build_street(self, width, depth, {s: "sand" for s in sides})
            for side in sides:
                yc = (geo[side][0] + geo[side][1]) / 2                    # 이 인도 가운데 (묶음 y)
                for r in range(rows):
                    for c in range(cols):
                        sx = (0.5 if (shift and r % 2) else 0.0) - (0.25 if shift else 0.0)   # 엇갈림: 옆으로 반 칸
                        x = (r - (rows - 1) / 2) * PX                     # r=0 이 로봇 쪽 (묶음 -x = 장면 -Y)
                        y = yc - ((cols - 1) / 2 - c - sx) * PY           # c 큰 쪽(1번)이 왼쪽 (묶음 +y = 장면 -X, 12-14 사용자)
                        self.pos.append((x, y))
                        it = {"pad": self.mesh(C_PAD), "block": self.mesh(C_BLOCK), "halo": self.glow(),
                              "label": self.text(9), "h": 0.0, "drop": 0.0}
                        put(it["pad"], x, y, SAND_L - 0.004, BL + 0.02, BW + 0.02, 0.012)
                        it["items"] = [it["pad"], it["label"], it["block"], it["halo"]]
                        self.cells_it.append(it)
            self.set_home(max(width, geo["total"]) * 1.6 + 3.5, (0, -0.4, 0.6))
            self.robot_y = self.place_robot(self.robot, self.robot_lbl, -geo["length"] / 2, 0.0, geo["length"])
            return True

        def set_data(self, rows, cols, cells, current=-1, shift=False, areas=None):
            if areas:
                sides = tuple(side_of(a) for a in areas)
            else:
                sides = tuple(side_of(s) for s in (self.extra.get("sides") or ["upper"]))[:1]
            n_areas = len(sides)
            if rows * cols == 0 or len(cells) < rows * cols * n_areas:
                self.rows = self.cols = 0
                self.set_message(self.empty_text)
                self.set_hud("")
                for c in self.cells_it:
                    for it in c["items"]:
                        it.hide()
                for it in self.ground + [self.robot, self.robot_lbl]:
                    it.hide()
                if self.arm:
                    self.arm.set_visible(False)
                self.current = -1
                return
            self.set_message("")
            first = self.key is None
            built = self._layout(rows, cols, sides, shift)
            if built and first and self.isVisible():
                self.intro()
            for c in self.cells_it:
                for it in c["items"][:2]:          # 블록·빛 테두리는 animate 가 켜고 끔
                    it.show()
            for it in self.ground + self.robot_marks(self.robot, self.robot_lbl):
                it.show()
            if self.arm:
                self.arm.set_visible(True)
            self.rows, self.cols, self.current = rows, cols, current
            self.labels_text = [t.replace("\n", " ") for _, t in cells]
            self.update_cells(built)

        def update_cells(self, built):
            pass

    class Place3D(Grid3D):
        """③ 설치: 완료 칸은 블록이 놓여 있고, 지금 칸은 빛나며 블록이 로봇 쪽에서 날아와 내려앉음.
        set_extra(states=[CELL_*], phase="집기"|"이동"|"내려놓기"|"누르기") 를 set_data 전에."""

        def __init__(self, empty_text="시공 계획을 적용하세요"):
            super().__init__(empty_text)
            self.states, self.prev, self.phase = [], [], ""
            self.fly = self.mesh(C_BLOCK)
            self.fly_halo = self.glow()
            self.fly_pos, self.fly_cell = None, -1
            self.fly.hide()
            self.fly_halo.hide()

        def update_cells(self, built):
            n = len(self.cells_it)
            st = list(self.extra.get("states") or [P.CELL_WAIT] * n)[:n]
            st += [P.CELL_WAIT] * (n - len(st))
            for i, it in enumerate(self.cells_it):
                was = self.prev[i] if (not built and i < len(self.prev)) else st[i]
                if st[i] == P.CELL_DONE and was != P.CELL_DONE:
                    it["drop"] = 0.9                                   # 방금 놓인 블록: 위에서 내려앉음
                if built:
                    it["h"] = 1.0 if st[i] == P.CELL_DONE else 0.0
            self.prev, self.states = st, st
            self.phase = self.extra.get("phase") or ""
            ok = sum(1 for s in st if s == P.CELL_DONE)
            no = self.labels_text[self.current].split(" ")[0] if 0 <= self.current < len(self.labels_text) else ""
            self.set_hud(f"설치 {ok} / {n} 칸" + (f" · 지금 {no}번 칸 {self.phase}" if no and self.busy() else ""))

        def busy(self):
            return 0 <= self.current < len(self.states) and self.states[self.current] == P.CELL_DOING

        def animate(self, dt):
            if not self.rows or len(self.states) != len(self.cells_it):
                return
            for i, (it, s) in enumerate(zip(self.cells_it, self.states)):
                x, y = self.pos[i]
                it["h"] = approach(it["h"], 1.0 if s == P.CELL_DONE else 0.0, dt, 8.0)
                it["drop"] = approach(it["drop"], 0.0, dt, 5.0)
                pad = {P.CELL_DONE: C_DONE, P.CELL_FAIL: C_FAIL, P.CELL_SKIP: C_SKIP}.get(s, C_SLOT)
                if s == P.CELL_DOING:
                    pad = mix(C_SLOT, C_DOING, 0.5 + 0.5 * math.sin(self.t * 4))
                it["pad"].setColor(pad)
                if it["h"] > 0.02:
                    it["block"].show()
                    put(it["block"], x, y, SAND_L + it["drop"], BL, BW, BT * it["h"])
                else:
                    it["block"].hide()
                if s == P.CELL_DOING:
                    it["halo"].show()
                    it["halo"].setColor((1.0, 0.69, 0.25, self.pulse(4.0)))
                    put(it["halo"], x, y, SAND_L, BL + 0.08, BW + 0.08, 0.08)
                else:
                    it["halo"].hide()
                col = T_ON if (it["h"] > 0.5 or s == P.CELL_DOING) else (T_DIM if s == P.CELL_SKIP else T_MAIN)
                it["label"].setData(pos=(x - 0.1, y - 0.06, SAND_L + BT * it["h"] + 0.02 + it["drop"]),
                                    text=self.labels_text[i].split(" ")[0], color=col)
            self._fly(dt)

        def _fly(self, dt):
            """지금 칸으로 가는 블록: 집기(로봇 위) → 이동(칸 위) → 내려놓기 → 누르기.
            로봇 관절값이 들어오면(arm.live) 가짜 블록 대신 실제 자세의 그리퍼가 블록을 든 모습 (이동·내려놓기 중)."""
            live = bool(self.arm and self.arm.live)
            if self.arm:
                self.arm.hold = live and self.busy() and self.phase in ("이동", "내려놓기")
            if not self.busy() or live:
                self.fly.hide()
                self.fly_halo.hide()
                self.fly_cell = -1
                return
            x, y = self.pos[self.current]
            hi = CURB_H + 1.2
            # M0609 가 있으면 홈 자세 그리퍼 끝 (플랜지 X 368 mm, Z 424 mm - 그리퍼 약 200 mm)
            pick = (0.0, self.robot_y + 4.9, 3.4) if self.arm else (0.0, self.robot_y + 0.2, hi)
            pick = (*self.to_local(pick[0], pick[1]), pick[2])                # 날아오는 블록은 거리 묶음 안
            tgt = {"집기": pick, "이동": (x, y, hi), "내려놓기": (x, y, SAND_L + 0.2),
                   "누르기": (x, y, SAND_L + 0.015 * math.sin(self.t * 14))}.get(self.phase, pick)
            if self.fly_cell != self.current or self.fly_pos is None:
                self.fly_cell, self.fly_pos = self.current, list(pick)
            # 이동 중에는 먼저 위로, 그다음 옆으로 (부딪히지 않게 들어 올려 옮기는 느낌)
            rate = 4.0
            self.fly_pos[2] = approach(self.fly_pos[2], tgt[2], dt, rate * 1.6)
            if self.phase != "이동" or self.fly_pos[2] > hi - 0.3:
                self.fly_pos[0] = approach(self.fly_pos[0], tgt[0], dt, rate)
                self.fly_pos[1] = approach(self.fly_pos[1], tgt[1], dt, rate)
            fx, fy, fz = self.fly_pos
            self.fly.show()
            self.fly_halo.show()
            put(self.fly, fx, fy, fz, BL, BW, BT)
            self.fly_halo.setColor((1.0, 0.69, 0.25, self.pulse(5.0, 0.2, 0.45)))
            put(self.fly_halo, fx, fy, fz - 0.03, BL + 0.1, BW + 0.1, BT + 0.06)

    class Inspect3D(Grid3D):
        """④ 단차 검사: 칸마다 블록 윗면 높이 = 연석 높이 + 단차 x 배율. 허용 범위는 파란 반투명 판. 불합격 빨강.
        set_extra(dz=[mm|None], judges=[J_*], tol=mm, skip=[bool]) 를 set_data 전에."""

        EXAG = 0.04            # 단차 1 mm → 그림 0.04 (블록 두께 0.3 = 실습 블록 15 mm 기준 2배). 12-16 사용자 "단차 과장도 2배로" (그 전 0.10 = 5배)

        def __init__(self, empty_text="설치 후 검사합니다"):
            super().__init__(empty_text)
            self.dz, self.judges, self.tol, self.skip = [], [], None, []
            self.band = self.mesh((0.24, 0.65, 1.0, 0.16), shader=None, opts="translucent", depth=10)
            self.band.hide()
            self.probe = self.mesh(C_ACCENT)
            self.probe.hide()
            self.probe_z = 2.0

        def update_cells(self, built):
            n = len(self.cells_it)

            def fit(v, fill):
                v = list(v or [])[:n]
                return v + [fill] * (n - len(v))
            self.dz = fit(self.extra.get("dz"), None)
            self.judges = fit(self.extra.get("judges"), P.J_NONE)
            self.skip = fit(self.extra.get("skip"), False)
            self.tol = self.extra.get("tol")
            if built:
                for it in self.cells_it:
                    it["h"] = BT
            ok = sum(1 for j in self.judges if j == P.J_PASS)
            bad = sum(1 for j in self.judges if j == P.J_FAIL)
            self.set_hud(f"합격 {ok} · 불합격 {bad}"
                         + (f" · 허용 ±{self.tol:g} mm" if self.tol else "") + f" · 단차 높이 {self.EXAG / (BT / BLOCK_MM):.0f}배 과장")

        def animate(self, dt):
            if not self.rows or len(self.dz) != len(self.cells_it):
                return
            xs = [p[0] for p in self.pos]
            ys = [p[1] for p in self.pos]
            if self.tol:
                self.band.show()
                put(self.band, (min(xs) + max(xs)) / 2, (min(ys) + max(ys)) / 2, SAND_L + BT - self.tol * self.EXAG,
                    max(xs) - min(xs) + PX + 0.1, max(ys) - min(ys) + PY + 0.1, 2 * self.tol * self.EXAG)
            else:
                self.band.hide()
            for i, it in enumerate(self.cells_it):
                x, y = self.pos[i]
                dz, j = self.dz[i], self.judges[i]
                empty = j == P.J_NOT_INST or (j == P.J_NONE and self.skip[i])
                tgt = BT + (dz or 0.0) * self.EXAG
                it["h"] = approach(it["h"], max(tgt, 0.02), dt, 4.0)      # 블록 윗면이 단차만큼 오르내림
                col = {P.J_PASS: C_BLOCK, P.J_FAIL: C_FAIL, P.J_ACCEPT: C_ACCEPT,
                       P.J_MEAS_FAIL: C_MEASFAIL}.get(j, C_BLOCK_DIM)
                pad = {P.J_PASS: C_DONE, P.J_FAIL: C_FAIL}.get(j, C_SLOT if not empty else C_SKIP)
                it["pad"].setColor(pad)
                if empty:
                    it["block"].hide()
                else:
                    it["block"].show()
                    it["block"].setColor(col)
                    put(it["block"], x, y, SAND_L, BL, BW, it["h"])
                if i == self.current:
                    it["halo"].show()
                    it["halo"].setColor((0.24, 0.65, 1.0, self.pulse(4.0)))
                    put(it["halo"], x, y, SAND_L, BL + 0.08, BW + 0.08, it["h"] + 0.06)
                else:
                    it["halo"].hide()
                it["label"].setData(pos=(x - 0.3, y - 0.06, SAND_L + (0 if empty else it["h"]) + 0.02),
                                    text=self.labels_text[i],
                                    color=T_DIM if empty else T_ON)
            if 0 <= self.current < len(self.cells_it) and not (self.arm and self.arm.live):   # 측정 장치 (로봇 값 있으면 실제 팔이 보여 줌)
                x, y = self.pos[self.current]
                top = SAND_L + self.cells_it[self.current]["h"]
                self.probe_z = approach(self.probe_z, top + 0.08 + 0.3 * (0.5 + 0.5 * math.sin(self.t * 3)), dt, 6)
                self.probe.show()
                put(self.probe, x, y, self.probe_z, 0.12, 0.12, 0.6)
            else:
                self.probe.hide()
                self.probe_z = 2.0

else:                       # 3D 패키지 없음: hmi_main 이 이름은 가져갈 수 있게
    Stock3D = Flat3D = Place3D = Inspect3D = None


# ---------------------------------------------------------------------- 2D / 3D 전환 상자
class DualView(QWidget):
    """2D 그림과 3D 장면을 같은 자리에서 바꿔 본다. 오른쪽 위 [2D | 3D] 버튼.
    3D 장면은 처음 3D 로 보일 때 만든다 (그 전 값은 기억했다가 넘김). 패키지가 없으면 [3D] 버튼이 꺼진다.
    12-14 (사용자 "2D 3D 토글 유지"): 고른 보기를 모든 단계 탭이 같이 쓰고, ~/.config/paving_hmi/hmi.conf 에
    저장해서 HMI 를 다시 켜도 그대로. 안 보이는 탭은 그 탭이 보일 때 바꿈 (3D 장면을 한꺼번에 만들지 않게)."""

    _all = []                                  # 만들어진 DualView 전부 (보기를 같이 바꿈)
    KEY = "view/mode"

    STYLE = ("QPushButton { border: 1px solid #aab7b8; padding: 2px 10px; background: #f4f6f7; color: #34495e; }"
             "QPushButton:checked { background: #1b2631; color: white; border-color: #1b2631; }"
             "QPushButton:disabled { color: #b3b6b7; }")

    def __init__(self, view2d, make3d, make_ar=None):
        super().__init__()
        self.view2d, self.make3d, self.view3d = view2d, make3d, None
        self.make_ar, self.view_ar = make_ar, None          # 12-24 chan: [AR] (카메라 영상 위에 겹침). 없는 탭은 2D 로
        self.last_data, self.extra = None, {}
        v = QVBoxLayout(self)
        v.setContentsMargins(0, 0, 0, 0)
        v.setSpacing(2)
        bar = QHBoxLayout()
        bar.addStretch(1)
        self.b2, self.b3, self.bar_ = QPushButton("2D"), QPushButton("3D"), QPushButton("AR")
        grp = QButtonGroup(self)
        for b in (self.b2, self.b3) + ((self.bar_,) if make_ar else ()):
            b.setCheckable(True)
            b.setFont(QFont(FONT, 9, QFont.Bold))
            b.setStyleSheet(self.STYLE)
            grp.addButton(b)
            bar.addWidget(b)
        bar.setSpacing(0)
        self.b2.setChecked(True)
        if not HAVE_3D:
            self.b3.setEnabled(False)
            self.b3.setToolTip(WHY_NO_3D)
        v.addLayout(bar)
        self.stack = QStackedWidget()
        self.stack.addWidget(view2d)
        v.addWidget(self.stack, 1)
        self.mode = "2d"
        DualView._all.append(self)
        self.b2.clicked.connect(lambda: DualView.set_mode("2d"))
        self.b3.clicked.connect(lambda: DualView.set_mode("3d"))
        self.bar_.clicked.connect(lambda: DualView.set_mode("ar"))
        if self.saved_mode() == "3d" and HAVE_3D:
            self.mode = "3d"
            self.b3.setChecked(True)            # 실제 3D 장면은 이 탭이 처음 보일 때 (showEvent)
        elif self.saved_mode() == "ar":
            self.mode = "ar"
            (self.bar_ if make_ar else self.b2).setChecked(True)

    @staticmethod
    def settings():
        return QSettings("paving_hmi", "hmi")

    @classmethod
    def saved_mode(cls):
        return str(cls.settings().value(cls.KEY, "2d"))

    @classmethod
    def set_mode(cls, mode):
        """모든 탭의 보기를 mode 로 하고 저장."""
        if mode == "3d" and not HAVE_3D:
            return
        cls.settings().setValue(cls.KEY, mode)
        for d in cls._all:
            d.mode = mode
            (d.b3 if mode == "3d" else d.bar_ if mode == "ar" and d.make_ar else d.b2).setChecked(True)
            if d.isVisible():
                d.apply_mode()

    def apply_mode(self):
        if self.mode == "3d":
            if self.stack.currentWidget() is not self.view3d or self.view3d is None:
                self.show3d()
        elif self.mode == "ar" and self.make_ar:
            if self.view_ar is None:
                self.view_ar = self.make_ar()
                self.stack.addWidget(self.view_ar)
            self.stack.setCurrentWidget(self.view_ar)
        elif self.stack.currentIndex() != 0:
            self.show2d()

    def showEvent(self, ev):
        super().showEvent(ev)
        self.apply_mode()                       # 다른 탭에서 바꾼 보기 / 저장된 보기를 여기서 반영

    def show2d(self):
        self.stack.setCurrentIndex(0)

    def show3d(self):
        if not HAVE_3D:
            return
        if self.view3d is None:
            self.view3d = self.make3d()
            self.view3d.set_extra(**self.extra)
            if self.last_data:
                self.view3d.set_data(*self.last_data[0], **self.last_data[1])
            self.stack.addWidget(self.view3d)
        self.stack.setCurrentWidget(self.view3d)
        self.view3d.intro()

    def set_extra(self, **kw):
        """3D 에만 필요한 값 (set_data 보다 먼저 부름). 12-23 chan: 2D 그림도 set_extra 가 있으면 같이 받음 (패턴 자리)."""
        self.extra.update(kw)
        if hasattr(self.view2d, "set_extra"):
            self.view2d.set_extra(**kw)
        if self.view3d:
            self.view3d.set_extra(**kw)

    def set_data(self, *a, **kw):
        self.view2d.set_data(*a, **kw)
        self.last_data = (a, kw)
        if self.view3d:
            self.view3d.set_data(*a, **kw)
            self.view3d.animate(0.0)       # 받은 값을 바로 반영 (다음 프레임까지 어긋난 모습이 안 보이게)
